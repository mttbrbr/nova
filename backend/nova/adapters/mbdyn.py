"""MBDyn adapter: runs a Nova-written rotor-head case (``nova.physics.mbdyn_case``) and returns the text outputs.

MBDyn (multibody solver, Politecnico di Milano, GPL 2.1) is installed independently by the user and only executed as an
external program: Nova never links or imports it. The configured executable is the ``mbdyn`` binary (or a wrapper that
runs it, e.g. in a container). Two stages: the aeroelastic run ``mbdyn -f rotor.mbd -o rotor`` and the run without
aerodynamics that measures the natural frequencies, ``mbdyn -f rotor_vacuum.mbd -o rotor_vacuum``.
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
from nova.physics import mbdyn_case

NAME = re.compile(r'^[A-Za-z0-9_.-]+$')
VERSION = re.compile(r'MBDyn\s*-\s*MultiBody Dynamics\s+(\S+)', re.I)
INPUTS = (f'{mbdyn_case.MAIN}.mbd', f'{mbdyn_case.VACUUM}.mbd', 'nova_polar.c81', mbdyn_case.INFO)


def _case(case):
    root = Path(case.get('case_directory', ''))
    if not root.is_absolute() or not root.is_dir():
        raise AdapterError('MBDyn case directory must be an existing absolute path')
    names = {p.name for p in root.iterdir() if p.is_file()}
    if not set(INPUTS) <= names:
        raise AdapterError(f'An MBDyn rotor case needs {", ".join(INPUTS)}')
    if case.get('case') not in mbdyn_case.CASES:
        raise AdapterError(f'case must be one of {", ".join(mbdyn_case.CASES)}')
    return root


class MBDynAdapter(ExternalAdapter):
    def describe(self):
        return AdapterDescriptor('mbdyn', 'MBDyn', '1.0',
                                 'Runs a Nova-written MBDyn rotor-head case (rigid or elastic blades on hinges, swashplate pitch, blade '
                                 'aerodynamics, rotor inflow) for helicopters and drones; reads loads, flapping, lag and the '
                                 'natural frequencies.', 'GPL-2.1 (external solver, installed independently)', ('local_executable',),
                                 {'case': Port('mbdyn_case', 'native', shape='record')},
                                 {'result': Port('mbdyn_rotor', 'native', shape='record', time_domain='time_series')})

    def probe(self, configuration):
        try:
            with tempfile.TemporaryDirectory(prefix='nova-mbdyn-probe-') as temporary:
                result = run_process(ProcessSpec(configuration.executable, ('-v',), 60.0), Path(temporary))
            match = VERSION.search(result.log)
            return {'available': True, 'compatible': match is not None, 'version': match[1] if match else None,
                    'message': result.log[-4000:], 'version_flag': '-v'}
        except (OSError, ValueError, ProcessFailure) as exc:
            return {'available': False, 'compatible': False, 'version': None, 'message': str(exc)}

    def validate(self, case, configuration):
        if configuration.environment_kind != 'local_executable' or configuration.options:
            raise AdapterError('MBDyn accepts a local executable without adapter options')
        _case(case)

    def prepare(self, case, configuration, directory):
        root = _case(case)
        for name in INPUTS:
            shutil.copy2(root / name, directory / name)
        timeout = float(case.get('timeout_seconds', 1800.0))
        if not 0 < timeout <= 3600:
            raise AdapterError('MBDyn timeout must be 0–3600 s')
        stages = tuple(ProcessSpec(Path(configuration.executable), ('-f', f'{name}.mbd', '-o', name), timeout)
                       for name in (mbdyn_case.VACUUM, mbdyn_case.MAIN))
        return PreparedCase(stages, INPUTS, tuple(mbdyn_case.output_files(case['case'], bool(case.get('elastic')))))

    def collect(self, directory, prepared):
        texts = {name: safe_artifact(directory, name).read_text(errors='replace') for name in prepared.expected_outputs}
        return {'texts': texts, 'info': safe_artifact(directory, mbdyn_case.INFO).read_text()}

    def normalize(self, output):
        return output
