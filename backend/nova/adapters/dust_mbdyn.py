"""DUST–MBDyn coupled adapter: runs a Nova-written coupled rotor-head case (``nova.physics.dust_mbdyn``) and returns MBDyn's
outputs and the blade loads.

DUST (MIT), MBDyn (GPL 2.1) and preCICE (LGPL-3) are installed independently by the user and only executed: the configured
executable is a launcher that runs a command with the coupled installation on its path (DUST and dust_pre built with
preCICE, MBDyn with its Python socket interface ``mbc_py``, preCICE's Python bindings), for example a wrapper that runs it
in a container in the current directory. Nova never links or imports them. Two stages, each the driver the case carries:
``python3 nova_coupled.py vacuum`` (MBDyn without aerodynamics, the natural frequencies) and ``python3 nova_coupled.py
coupled`` (dust_pre, then DUST and MBDyn coupled through preCICE).
"""
import re
import shutil
import tempfile
from pathlib import Path

from nova.adapters.base import (
    AdapterDescriptor,
    AdapterError,
    ExternalAdapter,
    PreparedCase,
    safe_artifact,
)
from nova.adapters.process import ProcessFailure, ProcessSpec, run_process
from nova.core.data import Port
from nova.physics import dust_mbdyn, mbdyn_case

NAME = re.compile(r'^(?:(?:mbdyn|dust)/)?[A-Za-z0-9_.-]+$')
REQUIRED = (dust_mbdyn.DRIVER, dust_mbdyn.PRECICE, dust_mbdyn.INFO, 'mbdyn/rotor.mbd', 'mbdyn/rotor_vacuum.mbd',
            'mbdyn/refConfigNodes.in', 'dust/dust.in', 'dust/dust_pre.in', 'dust/References.in')
PROBE = ('import precice, mbc_py_interface, shutil, sys; missing = [p for p in ("dust", "dust_pre", "mbdyn") if not shutil.which(p)]; '
         'print("NOVA-PROBE", precice.__version__, " ".join(missing) or "-"); sys.exit(1 if missing else 0)')


def _case(case):
    root = Path(case.get('case_directory', ''))
    if not root.is_absolute() or not root.is_dir():
        raise AdapterError('DUST–MBDyn case directory must be an existing absolute path')
    names = dust_mbdyn.case_files(root)
    if any(not NAME.match(name) for name in names):
        raise AdapterError('A DUST–MBDyn case holds plain files at its root and in mbdyn/ and dust/')
    missing = [name for name in REQUIRED if name not in names]
    if missing:
        raise AdapterError(f'The DUST–MBDyn case misses {", ".join(missing)}')
    return root, names


class DustMbdynAdapter(ExternalAdapter):
    def describe(self):
        return AdapterDescriptor('dust_mbdyn', 'DUST–MBDyn coupled', '1.0',
                                 'Runs a Nova-written coupled rotor-head case: elastic blades in MBDyn, lifting lines and the '
                                 'vortex-particle wake in DUST, exchanged through preCICE; reads the blade loads, the blade motion '
                                 'and the natural frequencies.',
                                 'MIT (DUST), GPL-2.1 (MBDyn), LGPL-3 (preCICE): external programs, installed independently',
                                 ('local_executable',),
                                 {'case': Port('dust_mbdyn_case', 'native', shape='record')},
                                 {'result': Port('dust_mbdyn_rotor', 'native', shape='record', time_domain='time_series')})

    def probe(self, configuration):
        try:
            with tempfile.TemporaryDirectory(prefix='nova-dust-mbdyn-probe-') as temporary:
                result = run_process(ProcessSpec(configuration.executable, ('python3', '-c', PROBE), 120.0), Path(temporary))
            match = re.search(r'NOVA-PROBE (\S+)', result.log)
            return {'available': True, 'compatible': match is not None, 'version': f'preCICE {match[1]}' if match else None,
                    'message': result.log[-4000:]}
        except (OSError, ValueError, ProcessFailure) as exc:
            return {'available': False, 'compatible': False, 'version': None,
                    'message': f'The launcher must run python3 with preCICE and mbc_py, and dust, dust_pre and mbdyn on the path: {exc}'}

    def validate(self, case, configuration):
        if configuration.environment_kind != 'local_executable' or configuration.options:
            raise AdapterError('DUST–MBDyn accepts a local executable without adapter options')
        _case(case)

    def prepare(self, case, configuration, directory):
        root, names = _case(case)
        for name in names:
            (directory / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(root / name, directory / name)
        (directory / dust_mbdyn.DUST_DIR / 'Output').mkdir(exist_ok=True)
        timeout = float(case.get('timeout_seconds', 3600.0))
        if not 0 < timeout <= 3600:
            raise AdapterError('DUST–MBDyn timeout must be 0–3600 s')
        stages = tuple(ProcessSpec(Path(configuration.executable), ('python3', dust_mbdyn.DRIVER, stage), timeout if stage == 'coupled'
                                   else min(timeout, 600.0)) for stage in ('vacuum', 'coupled'))
        return PreparedCase(stages, tuple(names), tuple(dust_mbdyn.output_files()))

    def collect(self, directory, prepared):
        texts = {name: safe_artifact(directory, name).read_text(errors='replace') for name in prepared.expected_outputs}
        return {'texts': texts, 'info': safe_artifact(directory, dust_mbdyn.INFO).read_text(),
                'mbdyn_info': safe_artifact(directory, f'{dust_mbdyn.MBDYN_DIR}/{mbdyn_case.INFO}').read_text()}

    def normalize(self, output):
        return output
