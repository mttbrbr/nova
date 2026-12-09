# PyWake, OpenFAST, MBDyn and DUST integrations

NOVA includes integration code, not the external scientific programs. None of
PyWake, OpenFAST, MBDyn or DUST is a dependency of NOVA's bundled Python runtime. Configure
independently installed software in **Integrations**. The propeller workflow and
its aerodynamic implementations remain unchanged.

## PyWake

1. Create a separate Python environment and install PyWake there. The tested
   release is `py-wake==2.6.20`; the adapter checks the 2.6.x public APIs.
2. Select **PyWake**, enter the environment's `bin/python` path, detect it and
   save the configuration. Preserve this interpreter path, including its venv
   symlink; selecting the base interpreter loses that environment.
3. Enter turbine diameter/height, layout coordinates in metres, and a shared
   wind-speed/power/Ct curve. Power is in **W**, not kW. The provided UI curve
   is explicitly synthetic demonstration data.
   Use local Cartesian coordinates with x east and y north. Wind directions
   follow PyWake's meteorological convention: the direction the wind comes
   from, clockwise from north (270° blows towards positive x).
4. Enter wind directions, wind speeds, turbulence intensity and a matrix of
   joint probabilities: rows follow entered directions, columns follow speeds.
   Probabilities must sum to one; NOVA never silently normalizes them.
5. Run the case, inspect powers/effective wind speeds and per-turbine AEP,
   export CSV or reopen the persisted result.

The first adapter uses NOJ with `k=0.1`, flat terrain, no shear and a single
turbine type. Conditions are evaluated separately to preserve input ordering.
AEP is the sum of condition powers multiplied by the joint probabilities and
8760 hours/year. With/without-wake AEP uses the same distribution. Relative
wake loss is undefined (`null`) when the reference production is zero.
Power/Ct interpolation uses the selected PyWake implementation; conditions
outside the supplied curve coverage are rejected. No Weibull resource,
terrain import or farm-layout optimization is implied.

### Reusable case inputs

Select PyWake to use **Saved wind farm cases** even when PyWake is not installed.
Enter a name and notes, retain the demonstration-data label where appropriate,
and use **Save case copy**. Each save creates an immutable asset containing the
actual turbine curve, layout, discrete wind conditions and timeout, with a case
hash. The earlier saved copy remains unchanged. **Load saved case (replace
inputs)** explicitly restores those inputs without changing local software.

The preview uses equal scales on both axes, with x east/y north in metres;
turbine markers are schematic. Empty coordinates require completion and are not
silently converted to zero. In-session drafts, including selected local software,
survive workspace changes. Save a case copy before closing NOVA to retain its
scientific inputs; executable configurations remain separately managed.

`POST /api/v1/external-cases` accepts `{name, case, notes, demonstration}`;
`GET /api/v1/external-cases` lists saved PyWake cases and `GET .../{id}` restores
one. Saving validates the existing PyWake case contract without probing or
executing software. Cases contain no executable/environment configuration and
are not yet attached to a propeller project or automatically packaged with a
standalone result archive.

Limits: 128 turbines, 512 curve points, 8192 turbine-condition evaluations and
a configurable execution timeout of at most 3600 seconds.

Public interfaces and assumptions were checked against the
[PyWake turbine documentation](https://topfarm.pages.windenergy.dtu.dk/PyWake/notebooks/WindTurbines.html)
and [site documentation](https://topfarm.pages.windenergy.dtu.dk/pywake/api/Site.html).
PyWake is an optional MIT-licensed external program;
[its license](https://gitlab.windenergy.dtu.dk/TOPFARM/PyWake/-/blob/v2.6.19/LICENSE)
is separate from NOVA's integration code.

## OpenFAST output import

Import `.out` or `.outb` in Integrations without configuring or installing
OpenFAST. NOVA preserves raw bytes, SHA256, description, channel names and
original units. It supports ASCII output and little-endian binary IDs 1–4,
including packed time, compressed channels, uncompressed values and extended
channel names. Time must explicitly be in seconds and increase strictly.
The parser rejects malformed, truncated and nonfinite data.

Select a channel to inspect its actual time history and extrema. Plot sampling
is reduced for display; exported CSV preserves every sample. Unknown reference
frames and sign conventions remain explicitly unspecified. Import does not
infer the solver version or convert kW, degrees or other channel units to SI.

The HTTP import limit is 20 MiB. The parser's bounded limits are 100 MiB,
one million samples, 4096 channels and two million non-time values.

Binary decoding follows the
[official OpenFAST writer](https://github.com/OpenFAST/openfast/blob/main/modules/nwtc-library/src/NWTC_IO.f90).
An [official binary sample](https://raw.githubusercontent.com/OpenFAST/openfast_toolbox/main/openfast_toolbox/io/tests/example_files/FASTOutBin.outb)
was compared with the unmodified official reader: 201 samples × 10 channels,
zero difference across all time and channel values, matching names. Its
SHA256 is `d787c2cbdd31a98abb2d475c85a41a86220550f752eed7b399a97db9558f4a8f`.
The sample and reader are validation resources, not bundled solver code.

## OpenFAST case execution

Before running, **Inspect OpenFAST case** lists the selected input files, byte
counts and SHA256 fingerprint without requiring an executable. Changing case
paths, expected output or timeout clears the displayed inspection; a delayed
response cannot validate newer inputs. This is a bounded filesystem inspection,
not an OpenFAST syntax checker or numerical qualification. Submission validates
and snapshots the files again, so an earlier inspection cannot authorize changed
files implicitly.

Select a local executable, detect its version with the documented `-v` flag,
and save the configuration. Follow the
[official installation guide](https://openfast.readthedocs.io/en/main/source/install/index.html)
for the independent software installation.

Supply a complete case directory, a relative `.fst` input and expected relative
`.out`/`.outb` output. NOVA snapshots input files before queueing, verifies their
hashes, prepares an isolated execution directory and invokes the executable
without a shell. Editing original files after submission does not alter that
run. Existing `.out/.outb` files are excluded so stale results cannot satisfy a
successful execution. NOVA does not generate, upgrade or patch OpenFAST cases.

Cases must be self-contained: no symlinks, absolute/outside file references or
special files; at most 1000 files and 100 MiB. Relative paths within the selected
case are preserved. External controller/library dependencies must already be
available to the installed solver; NOVA does not bundle them. Timeout is at
most 3600 seconds. OpenFAST is licensed Apache-2.0 independently of NOVA.

Version detection establishes executable availability, not compatibility of
every OpenFAST module/case. On 2026-10-21, an independently built OpenFAST
**5.0.0** completed the shortened official `AOC_WSt` case through both NOVA's
source and rebuilt frozen desktop backend. In each check, a separate direct
execution of the same inspected inputs produced
identical time vectors, channel metadata and all values: **101 samples × 30
channels**, 0–5 seconds, maximum absolute difference **0**. The input hashes and
portable result export/import, including original output bytes, also matched.
This qualifies that execution path, not other cases or turbine physics. The
official case explicitly describes many parameters as fictional; startup also
reports low tip-speed ratio with BEM temporarily disabled. File-format
compatibility has separately been checked against the official reader/sample
described above.

### Local installation used for qualification

The independently installed workstation executable is
`~/.local/share/nova-external/openfast/5.0.0/bin/openfast`. Enter its expanded
absolute path in **Integrations → OpenFAST**, detect it and save the local
configuration. The prepared case directory is
`~/.local/share/nova-external/openfast/5.0.0/cases/aoc-steady`, with relative
input `AOC_WSt/AOC_WSt.fst` and output `AOC_WSt/AOC_WSt.outb`.
Select the `aoc-steady` directory rather than its `AOC_WSt` child: the sibling
`AOC` directory contains referenced model data. Inspect the case before running.

The source tag is `v5.0.0` (commit
`2895884d2be01862173c88d70f86b358d2f1a50a`), with matching official r-test
commit `dd5feaaaa500ba7283140107806300d551cff0a7`. Only `TMax=5`, `TStart=0`,
`OutFileFmt=3` and `Echo=False` were changed in the prepared input; untouched
originals, hashes, compiler settings, shared-library inspection and logs are
preserved under the external installation's `qualification/` and `reference/`
directories. The executable depends on this host's Fortran/BLAS/LAPACK runtime;
it is a local test installation, not a portable NOVA artifact. NOVA's package
installer neither downloads nor installs this program or its cases.

## Workflow and persistence

Each execution uses a typed two-node default workflow (case → adapter) through
the same DAG validator, executor and isolated job coordinator as native
propeller analyses. Wind-farm cases, OpenFAST cases and rotor results have
distinct ports and cannot be connected by silently reinterpreting quantities.
This increment supports one external case and one matching adapter per graph;
cross-tool coupling and arbitrary graph composition remain later work.

Local configurations are separate from immutable run inputs/results. Files live
under `external-runs/` beside the SQLite library. Retained artifacts include
raw/generated inputs, outputs, logs, result JSON, execution manifest and workflow
JSON for executed cases. Failures/cancellation retain diagnostics and inputs,
including when a worker exits before sending its final protocol message.
Cancellation stops the external process group and its descendants.

External runs reopen from Integrations. They are not included in propeller
`.nova` archives or static rotor comparisons. Dedicated wind-farm project editors,
portable editable case exchange, live OpenFAST progress interpretation and
coupled model execution remain subsequent work.

### Portable external results

Export a completed run with **Export external archive** and restore it with
**Open external archive**. The `.nova-run` ZIP preserves normalized results,
original scientific artifacts, versions, provenance and historical run state.
It omits local executable/environment configurations and known credentials;
raw scientific source files remain intact. Treat source files as the original
engineering data they contain, including any user-authored descriptions.

Import verifies the manifest, hashes, scientific shape/metadata, relative paths
and limits before committing a new run ID and private, nonexecutable artifacts.
Failure rolls back staged files and database writes. An imported archive is a
historical result: importing never launches software and does not restore an
executable configuration or promise that a case can be rerun on another machine.
Limits are 128 MiB ZIP, 100 MiB expanded content, 20 MiB per JSON document and
2048 files. Native propeller projects continue to use `.nova`.

APIs: `GET /api/v1/external-runs/{id}/archive` and
`POST /api/v1/external-runs/import` with `{content_base64}`. Restored source,
CSV and raw artifacts use the same endpoints as locally produced results.

The application monitors external jobs across workspace changes. The single
global **Cancel** remains available; opening an older result does not replace
the active job tracker. Returning to Integrations restores the tracked job.

Headless interfaces:

```sh
cd backend
python -m nova.cli import-openfast turbine.outb > time-series.json
python -m nova.cli run external-job.json > external-result.json
```

The execution document contains `workflow`, `inputs` (the external case) and
`external_job: {adapter_id, configuration: {executable, environment_kind,
options: {}}, artifact_root}`. Obtain the default graph from
`nova.workflow.engine.external_template('pywake' or 'openfast')`. The numerical
services do not import FastAPI or require Tauri.

API: `/api/v1/adapters`, `/integrations`, `/external-runs`, `/openfast/import`,
`POST /api/v1/openfast/inspect` with `{case: {...}}`,
`/runs/{id}` and `/runs/{id}/cancel`; external CSV/artifacts are below
`/external-runs/{id}`.

## Verification

### Independently installed OpenFAST

Keep OpenFAST executables, source checkouts, official cases and generated outputs
outside the NOVA repository and packages. NOVA's adapter does not redistribute
OpenFAST. The source-release checker rejects compiled executables/libraries and
binary simulation outputs accidentally added to source files.

With NOVA's Python dependencies available, qualify a local installation:

```sh
python qa/qualify_openfast.py \
  --executable "$HOME/.local/share/nova-external/openfast/5.0.0/bin/openfast" \
  --case-directory "$HOME/.local/share/nova-external/openfast/5.0.0/cases/aoc-steady" \
  --input-file AOC_WSt/AOC_WSt.fst \
  --output-file AOC_WSt/AOC_WSt.outb \
  --report /tmp/nova-openfast-qualification/source-qualification.json
```

The tool requires external paths and a new report filename. It independently
copies inspected inputs for a direct OpenFAST run, configures an isolated NOVA
library, runs the same case through the API/job engine, compares sampled values,
checks the queued input hashes and restores a portable result archive including
the original output bytes. It preserves reports, source/output files and logs
outside the repository. At least two time samples are required; inspect `TStart`,
`TMax` and `DT_Out` when preparing a short case. Input changes must be recorded
against their untouched originals. A direct-versus-adapter comparison tests the
execution path; both outputs use NOVA's importer, so it is not an independent
verification of that importer or of turbine physics.

Pass `--backend /path/to/nova-backend` to repeat against a rebuilt frozen NOVA
backend. No OpenFAST download or installation is performed by this tool, the app
or the NOVA package installer. Use the
[official installation documentation](https://openfast.readthedocs.io/en/main/source/install/index.html)
for an independently managed installation.

```sh
cd backend
NOVA_PYWAKE_PYTHON=/path/to/pywake-environment/bin/python \
  python -m unittest discover -s tests
```

Real PyWake tests additionally check isolated-turbine zero loss, downstream
NOJ loss and analytic no-wake AEP. Without the optional interpreter these real
tests are explicitly skipped; protocol/import tests still run. The browser
journey uses the same environment variable for real configuration, execution,
CSV and reopen checks. Packaging smoke tests distinguish execution fixtures
from scientific validation and verify that OpenFAST import needs no system
Python or OpenFAST installation.
The exact separately managed PyWake validation environment is recorded locally
in `.desktop-tools/qualification/integrations/pywake-2.6.20-requirements.txt`.

## MBDyn

MBDyn (multibody dynamics, Politecnico di Milano, GPL 2.1,
<https://www.mbdyn.org>) is the aeroelastic level of the helicopter rotor head
for drone projects (single rotor, coaxial, tandem). OpenFAST stays the
aeroelastic tool for wind turbines. NOVA never links or imports MBDyn: it writes
a self-contained case (`backend/nova/physics/mbdyn_case.py`), runs the
configured executable (`backend/nova/adapters/mbdyn.py`) as
`mbdyn -f rotor.mbd -o rotor`, then a run without aerodynamics
(`rotor_vacuum.mbd`) for the natural frequencies, and reads the text outputs.
The run is offered in **System → Rotor head → Aeroelastic check · MBDyn** and as
the `mbdyn_rotor` workflow block.

Cases: hover, cyclic step, forward flight and ground resonance (hub on the
landing-gear springs, pushed once). The model: rigid (or elastic, below) blades on flap and lag
hinges with springs and lag damper (teetering pair on one hinge), pitch imposed
at the bearing with δ₃ coupling, strip-theory blade aerodynamics with a C81
table written from the closed form's linear polar, uniform, Glauert or dynamic
inflow.

Trim: in hover, cyclic and forward flight Nova adjusts the collective over
successive MBDyn runs until the rotors carry the closed-form thrust (the weight
share) within 1 % (`trim_tolerance_pct`, at most `trim_runs` = 5 runs). The
first step uses the hover blade-element–momentum slope
dC_T/dθ₇₅ = (σa/6)/(1 + σa/(16λ)), the next ones a secant; the cyclic stays as
given, since the flapping is what is compared. Ground resonance is not trimmed.
In forward flight the closed-form reference is its own trim at the same speed
(rotor alone, cyclic held at zero), not the hover values. Natural frequencies are
compared with the closed form without aerodynamic stiffening, because the run
that measures them has no aerodynamics.

Flap stops: the flap hinge carries a dead-band spring (`nlsf viscoelastic` law
with a multilinear scalar function), zero between the stops and
100 I_β Ω² outside them. On the reference rotor with 8° of cyclic a blade that
flaps to −4.9° free is held at −2.6° by a stop at −2°; the result says which
stop is reached and by how much. Teetering rotors have no stops in the case.

Tail rotor (single rotor): in the MBDyn case the hub turns at constant speed on a
fixed body, so a tail rotor would not change the rotor response. Its thrust and
power are computed from the MBDyn torque with the closed-form tail model
(`helicopter.tail_for_torque`) and added to the power balance.

Elastic blades (**Rotor head → Blade structure → Elastic**, `blade_structure`
in the rotor head): outboard of the pitch bearing the rigid body becomes a string
of MBDyn three-node `beam3` elements (a root element from the bearing to the first
aerodynamic station when there is a gap, then `elements` equal elements, 4 by
default, 2–10), with `aerodynamic beam3` elements on them; hinges, springs,
stops, pitch drive and δ₃ are those of the rigid blade.

- Section law `linear viscoelastic generic`, diagonal: EA = GA_y = GA_z =
  100 max(EI, GJ)/c² (practically inextensible and rigid in shear), GJ,
  flapwise EI (about the chord), chordwise EI; stiffness-proportional damping
  with the given ratio (1 % by default) at the first elastic flap frequency.
- The structural axes are those of the blade at the bearing (pitched by the
  collective at 75 % R): the built-in twist turns the aerodynamic sections, not
  the structural axes, so there is no flap–lag coupling from the twist. Elastic
  axis, centre of mass and aerodynamic centre coincide (no chordwise offsets).
- Inertia lumped on the nodes as the MBDyn manual suggests (each element cut at
  ±ℓ/(2√3) from its mid node), uniform mass per length (the blade mass over the
  span from the inner hinge, as the closed form), torsional inertia
  i_θ = m' c²/24 per length; a thin section, so the inertia about the normal
  axis carries i_θ (the propeller moment of the torsion mode). The lumped masses
  add up to the blade mass.
- Empty stiffnesses are estimated and the notes say so: a thin-walled elliptical
  shell of the 75 % R chord, 12 % thick, wall 2 % of the chord, I = h∮y² ds,
  torsion by Bredt–Batho J = 4A²h/p (Megson, *Aircraft Structures for
  Engineering Students*), the wall a quasi-isotropic carbon/epoxy laminate of
  T300/5208 (E₁ 181 GPa, E₂ 10.3 GPa, G₁₂ 7.17 GPa, ν₁₂ 0.28; Tsai & Hahn,
  *Introduction to Composite Materials*, 1980) through the Tsai–Pagano
  invariants: E 69.7 GPa, G 26.9 GPa. An E-glass/epoxy wall would be about
  3.7 times softer. The section properties of the Structure section belong to
  the propeller/rotor simulations, not to the drone version: they are not used.
- With elastic blades the coning and the flapping harmonics are those of the
  tip path (flap hinge to tip); the main run also gives the tip deflection (flap,
  lag) from the straight line of the blade at the bearing and the tip twist,
  from the node orientations (`.mov`, orientation matrices).
- The run without aerodynamics kicks each mode with loads shaped as the closed-
  form mode (mass × φ on every node; torsional inertia × φ for the torsion), the
  hinge modes on blades 1 and 2, the elastic flap, lag and torsion on blades 3, 4
  and 1 (fewer blades share them), at 30 steps per cycle of the highest measured
  mode; the elastic frequencies come from the spectral peak of the beam moment
  (`.act`) where the mode bends most. Modes above 24/rev are not measured.
- Closed-form reference: Southwell's formula ω² = ω₀² + K Ω² (Southwell &
  Gough, ARC R&M 766, 1921; Johnson, *Rotorcraft Aeromechanics*, 2013; Bielawa,
  *Rotary Wing Structural Dynamics and Aeroelasticity*, 2006) with the
  non-rotating frequency of the uniform beam from the hinge to the tip, pinned
  with the hinge spring at the root (classical characteristic equation) and K by
  Rayleigh's quotient with that mode shape and the centrifugal tension at the
  hinge offset (1.193 for the first cantilever mode, 1 + 3/2 e/L for the rigid
  hinge mode); lag ω² = ω₀² + (K − 1)Ω²; torsion ω₀ = (π/2)√(GJ/i_θ)/L,
  ω² = ω₀² + Ω², clamped at the pitch bearing. The rotor head shows a fan plot
  of these against the rotor speed with the 1–5/rev lines and the MBDyn points.
- The beams need the full Newton–Raphson and initial derivatives as tight as
  the residuals (with the modified Newton, or the looser derivatives tolerance
  of the rigid case, a soft blade does not start).

Measured on the reference rotor (4 elements, `NOVA_MBDYN` tests):

| Case | MBDyn | Closed form / rigid blade |
|---|---|---|
| Estimated section (EI 5.2·10⁵, 1.9·10⁷, GJ 7.2·10⁵ N·m²) | flap 3.22, lag 12.13, torsion 16.95 /rev | Southwell 3.25, 12.24, 17.05 /rev (−0.8, −0.9, −0.6 %) |
| same, hover | tip −14 mm flap, −1.7 mm lag, −0.04° twist; thrust +1.0 %, tip-path coning +1.7 % | closed form |
| Stiff blade (EI 5·10⁷ / 2·10⁹, GJ 7·10⁷) against the rigid blade | thrust +0.4 %, coning −0.1 %, flap frequency +0.1 %, lag frequency −0.1 % | rigid MBDyn run |
| Soft blade (EI 5·10⁴ / 5·10⁵) | flap 2.61, lag 3.09, torsion 16.94 /rev; tip −17.7 mm flap, +5.0 mm lag | Southwell 2.68, 3.13, 17.05 (−2.7, −1.3, −0.7 %) |
| Default drone rotor (hingeless, 18 000 rpm), estimated | flap 4.83, torsion 13.32 /rev (lag 24/rev not measured) | Southwell 4.85, 13.39 |

Southwell with Rayleigh's K overestimates the higher modes of soft blades (the
pinned blade's first elastic mode tends to √6 = 2.45/rev as EI → 0, Rayleigh
gives √6.4). Rigid decks are byte-for-byte those of the rigid-only writer.

Not modelled: interaction between the rotors of a coaxial or tandem pair (the
DUST free wake below models it in hover). With elastic blades: chordwise offsets of the elastic axis, centre of mass and
aerodynamic centre, structural twist and flap–lag–torsion coupling of the
section, non-uniform blades (mass and stiffness are uniform), control-system
(pitch-link) flexibility, elastic blades on a teetering hub, unsteady airfoil
aerodynamics.

### Local installation used for qualification

MBDyn `develop`, commit `5373a64fa0e76f4832f31476031bd2f245066ed2`, built in an
`archlinux:base-devel` container limited to 2 CPU cores (no system packages
installed on the host). The build script, install tree and build logs are under
`~/.local/share/nova-external/mbdyn/develop-5373a64/`. The executable to enter
in **Integrations → MBDyn** is the wrapper `mbdyn-docker.sh` in that folder:
it runs the binary in the runtime image `nova-mbdyn:local` (`--cpus=2`) in the
case directory. It is a local test installation, not a portable NOVA artifact;
NOVA's package installer neither downloads nor installs MBDyn.

### Verification against the closed form

Reference rotor of the tests (`backend/tests/reference_rotor.py`, figures from
NASA TM-4446 and TM-4239, see `THIRD_PARTY_DATA.md`):

| Quantity | MBDyn against the closed form |
|---|---|
| Hover thrust | +0.5 % |
| Coning | +3.5 % |
| Flap frequency | −0.1 % |
| Lag frequency | −2.6 % |
| Torque | −8.9 % (the closed form carries κ = 1.15; about +1 % against κ = 1) |
| Cyclic flapping, gain and phase | 1.083 against 1.061; 88.4° against 84.6° |

These figures were taken before the reference rotor was moved to the cited NASA
values (blade weight 96 kg instead of 116 kg); the tests check the same
quantities within their tolerances on the current rotor.

With the trim, on the current reference rotor:

| Case | MBDyn runs | Collective, MBDyn / closed form | Other |
|---|---|---|---|
| Hover | 2 | 8.80° / 8.88° | thrust −0.1 %, coning +2.9 %, flap frequency −0.1 % |
| Hover, δ₃ = 30° | 2 | 10.72° / 10.93° | thrust +0.4 %, coning +1.0 % |
| Forward flight, 20 m/s | 2 | 6.73° / 6.92° | thrust −0.3 %, a₁ 1.42° / 1.54° |

Torque and power stay 10–14 % below the closed form, which carries the
induced-power factor κ = 1.15 and, in forward flight, the profile-power factor
1 + 4.65 μ². With δ₃ = 30° the closed form used to keep the collective of the
uncoupled rotor and reduce the coning; it now adds tan δ₃ (β₀ − β_p) to the
collective and keeps the coning of the thrust, as MBDyn shows. Coaxial and tandem
pairs carry the weight within 0.2 %. Ground resonance: a 2 Hz, 5 % damped gear
decays, a 3 Hz undamped gear on the regressing-lag crossing grows and is
reported unstable. On the default 254 mm drone rotor (about 18 000 rpm) thrust
is −5.5 % and flap frequency −0.2 % against the closed form.

Real-MBDyn tests run when `NOVA_MBDYN` names the executable or wrapper:

```sh
cd backend
NOVA_MBDYN=~/.local/share/nova-external/mbdyn/develop-5373a64/mbdyn-docker.sh \
  python -m pytest tests/test_mbdyn.py
```

Without it they are skipped; the deck writing and output reading are checked
against trimmed real outputs in `backend/tests/fixtures/mbdyn/`.

## DUST free wake (helicopter rotor heads)

DUST (mid-fidelity aerodynamics: lifting lines, vortex lattices and panels with
a vortex-particle wake; Politecnico di Milano, MIT licence,
<https://public.gitlab.polimi.it/DAER/dust>) is the free-wake level of the
rotor head: trimmed hover and forward flight of a single rotor, and the
rotor–rotor interaction of coaxial and tandem pairs. It is offered as the
**Rotor wake: DUST free wake** option of **System → Rotor head → Aeroelastic
check · MBDyn** (and `wake: dust` in the `mbdyn_rotor` workflow
block); MBDyn's momentum inflow stays the default. NOVA writes the case
(`backend/nova/physics/dust_rotorcraft.py`), runs `dust_pre`, `dust` and
`dust_post` through the DUST integration (`backend/nova/adapters/dust.py`,
executable `dust` with `dust_pre` and `dust_post` next to it) and reads the
integral loads of every rotor and the hinge moment of one blade of each
(`backend/nova/application/dust_rotor.py`).

Model, hover and forward flight: rigid blades as lifting lines at constant
rotor speed, the hub centres of the MBDyn case, the closed form's linear polar
as a C81 table (the same table as the MBDyn case), one wake-panel row then
vortex particles (fast multipole, stretching, diffusion), particles removed 4 R
below the lowest rotor and, in forward flight, 3 R downstream of the last disk
(`wake_depth_radii`, `wake_length_radii`); in hover the starting wake is pushed
down at the ideal induced velocity for the first three revolutions (DUST's
HCAS). Each blade hangs on two prescribed hinge motions of DUST's rotor
multiplicity (`n_dofs = 2`, `src/geo/mod_reference.f90`): the flap hinge at the
closed-form offset (the centre for a teetering rotor),
β = β₀ + β₁c cos ψ + β₁s sin ψ, and outboard of it the pitch bearing on the
quarter-chord line, θ₇₅ = θ₀ + θ₁c cos ψ + θ₁s sin ψ − tan δ₃ (β − β_p); the
blade itself carries only its built-in twist. ψ is the azimuth from +x (aft) in
the direction of rotation, as in the MBDyn case; in forward flight the free
stream blows along +x through the disk at the shaft tilt of the closed-form
trim (zero without a fuselage drag area, as the MBDyn case). The
counter-rotating rotor (coaxial lower, tandem rear) sits in a frame turned
upside down and carries the opposite twist, pitch and flapping: with the
symmetric polar this is the reflection of an ordinary rotor through the disk
plane. DUST's mesh mirror is not used, because it is made for wings and does
not give a lifting line whose leading edge leads (a first coaxial run with it
gave a negative thrust on the upper rotor). The rear rotor of a tandem sits
0.2 R above the front one (`tandem_gap_radii`, about the CH-47's): the closed
form and MBDyn put both disks in one plane, where the blades of overlapping
rotors cross each other's lifting lines and DUST stops at the first step (Mach
number above 1). Defaults: 12 revolutions of 36 steps in hover, 8 in forward
flight, means over the last two, 16 lifting-line elements per blade (the tip
region refined).

Read back: thrust F_z and torque −sign·M_z of each rotor in its hub frame, and
the aerodynamic moment about the flap hinge of blade 1 (`component =
Rotor1__01` in its flap frame `Rotor1_Body01_Mov01`) as mean and first
harmonics against the azimuth. The induced power is the DUST power less the
closed-form profile power ½ρNΩ³c_d0∫cr³dr (same polar, c_d = c_d0 below the
stall); the induced-power factor κ = P_i / (T^{3/2}/√(2ρA)), for a pair over
the sum of its rotors. For a pair in hover a run of one rotor alone at the
closed-form collective gives the isolated κ, and κ_pair / κ_alone is the
interference factor DUST predicts, compared with the closed form's 1.2808
(coaxial, Leishman ch. 3) or √(2A/(2A − A_ov)) (tandem overlap).

Trim (`trim`, on by default): as in the MBDyn check, the collective moves until
the rotors carry the closed-form thrust within `trim_tolerance_pct` = 1 %,
first by the hover blade-element–momentum slope (`mbdyn_rotor.thrust_slope`),
then by secant steps (`mbdyn_rotor.next_collective`), at most 4° a step and
`trim_runs` = 5 runs. A single rotor trims to the weight (in forward flight to
the closed-form trim thrust), each rotor of a tandem to half of it. A coaxial
pair trims the total thrust and balances the two rotor torques with the upper
and lower collectives (`coaxial_trim: torque`; a quasi-Newton step on both,
the Jacobian from the same slope and dQ/dθ = (3/2) κ v_i (dT/dθ)/Ω, updated by
Broyden's rule from the runs), or the total thrust at one collective
(`coaxial_trim: thrust`, also the fallback the result suggests when the torque
balance does not converge). Every trim step continues the previous run
(DUST's `restart_from_file` with `reset_time`: the last solution and wake,
`trim_revolutions` = 4 more revolutions) rather than starting again; the blade
geometry DUST takes from the previous run is the same, because pitch and
flapping are hinge motions, and the run ended on a whole revolution, so the
blades stand where they stood. Only the loads of the runs continued are kept.

Flapping: the hinge motions are prescribed, so at every run the flapping is
moved towards the one the hinge moment DUST returns balances, by harmonic
balance of the rigid flapping blade of the closed form (I_β, ν_β, spring,
δ₃; Johnson, *Rotorcraft Aeromechanics*, 2013, ch. 5 and 9):
I_β Ω² ν² β₀ − K_β β_p = M₀ and I_β Ω² (ν² − 1) β₁c,s = M₁c,s, with Newton
steps whose aerodynamic Jacobian is the hover flap damping γ/8 (and the coning
also following the collective step, Δβ₀ = (γ/8) Δθ / (ν² + (γ/8) tan δ₃)),
taken together with the collective steps until the flapping step is below `flap_tolerance_deg` =
0.1°. A teetering rotor keeps its coning at the precone. Forward flight starts
from the closed-form trim at the rotor head's forward speed, its collective and
flapping. With `cyclic_mode: zero` (default) the cyclic is held at zero as in
the MBDyn forward case, and the closed-form flapping a₁, b₁ with the hover
cyclic is the reference; with `cyclic_mode: trim` the cyclic is the closed-form
trim cyclic, which levels the tip-path plane with the shaft in the closed form
(a₁ = b₁ = 0 is the reference, DUST shows what is left).

Not modelled: lag, blade elasticity and the dynamics of the flapping (it is the
periodic balance, not a time response), fuselage, compressibility and stall
delay beyond the C81 table. Elastic blades fly the DUST–MBDyn coupling (see
below), in hover.

### Local installation used for qualification

DUST 0.8.2-b (tag `0.8.2-b`, commit
`b9e18655b76ac8ed0a2c0ae0c139676f02ef5958`, 19 May 2026, from the Politecnico
di Milano GitLab; the older gitlab.com/dust_group repository stops at 0.6.1-b
and uses the pre-0.7 CamelCase input keywords). Built in an `ubuntu:22.04`
container limited to 2 CPU cores: Ubuntu packages gfortran 11, CMake, LAPACK /
OpenBLAS, HDF5 1.10 and CGNS 4.2; preCICE 2.5.1 from its official
`libprecice2_2.5.1_jammy.deb` (LGPL-3; DUST 0.8.2-b uses the preCICE 2 API) and
pyprecice 2.5.0.4. The image is `nova-dust:local`
(`~/.local/share/nova-external/dust/0.8.2-b/Dockerfile`). Two builds of the same
commit, `install/` (standalone, `WITH_PRECICE=NO`) and `install-precice/`
(`WITH_PRECICE=YES`, which always couples and stops without
`../precice-config.xml`), with the build script `build.sh`, logs in
`qualification/` and the coupling adapter of `utils/adapter` in
`install-precice/adapter/`. The executable to enter in **Integrations → DUST**
is `~/.local/share/nova-external/dust/0.8.2-b/bin/dust`; `bin/dust_pre` and
`bin/dust_post` sit next to it. All three link to `dust-docker.sh`, which runs
the program of its name in `nova-dust:local` (`--cpuset-cpus=0,1 --cpus=2`, two
OpenMP threads)
in the case directory. DUST stops with exit code 0 on input errors; NOVA reports
the `ERROR` lines of its log when the loads file is missing. The wind-turbine
DUST block (`backend/nova/physics/dust_case.py`) now writes the 0.7+ keywords
as well.

The tutorial `examples/robin` (ROBIN fuselage and four-blade rotor, 27 m/s)
runs on this build (stopped after 107 of 201 steps, rotor thrust about 650–880 N
in the shaft frame). The wind-turbine case of the farm block runs as well
(default HAWT, 8 m/s, 107 rpm, 3 revolutions in 30 s: C_T 0.94 and C_P 0.54
against BEMT 0.80 and 0.39, positive thrust and power; three revolutions are
too few for the wake of a turbine at tip-speed ratio 7, run more before
comparing).

### Verification against the closed form

Reference rotor of the tests (`backend/tests/reference_rotor.py`, 4 blades,
R 8.18 m, 257.8 rpm, 7464 kg), sea level, default options (hover 12
revolutions of 36 steps, forward flight 8, each trim step 4 more continuing the
previous run, means over the last two, 16 elements per blade), trim on, DUST on
2 cores. The MBDyn column is the MBDyn check of the same head (momentum inflow,
`case: forward`, trimmed, cyclic zero). Forward flight with the rotor alone,
shaft tilt 0° (no fuselage drag area); a₁, b₁ in the closed-form convention
β = β₀ − a₁ cos ψ − b₁ sin ψ.

| Case | Quantity | DUST | Closed form | MBDyn |
|---|---|---|---|---|
| Hover, trimmed (3 runs, 2551 s) | collective θ₇₅ | 9.47° | 8.88° | — |
| | thrust | 73 241 N (+0.06 %) | 73 197 N | — |
| | torque | 49 373 N·m (+1.2 %) | 48 778 N·m | — |
| | coning | 3.83° | 3.55° | — |
| | κ, figure of merit | 1.167, 0.655 | 1.15, 0.663 | — |
| 20 m/s (μ 0.09), cyclic zero (5 runs, 1177 s) | collective | 6.95° | 6.92° | 6.73° |
| | thrust | 73 252 N (+0.08 %) | 73 197 N | 72 994 N (−0.3 %) |
| | main-rotor power | 856.7 kW (−4.0 %) | 892.2 kW | 768.2 kW (−13.9 %) |
| | coning | 3.48° | 3.33° | 3.38° |
| | a₁ (longitudinal) | 2.13° | 1.54° | 1.42° |
| | b₁ (lateral) | 3.11° | 0.28° | 0.41° |
| 40 m/s (μ 0.18), cyclic zero (4 runs, 533 s) | collective | 5.29° | 5.80° | 5.26° |
| | thrust | 73 192 N (−0.01 %) | 73 197 N | 73 193 N (0.0 %) |
| | main-rotor power | 523.3 kW (−20.6 %) | 659.0 kW | 458.7 kW (−30.4 %) |
| | coning | 3.31° | 3.09° | 3.14° |
| | a₁ | 2.86° | 2.88° | 2.41° |
| | b₁ | 2.18° | 0.51° | 0.69° |
| 40 m/s, closed-form trim cyclic θ₁s 2.66°, θ₁c 0.73° (4 runs, 538 s) | collective | 5.94° | 5.80° | — |
| | thrust | 72 661 N (−0.7 %) | 73 197 N | — |
| | main-rotor power | 648.9 kW (−1.5 %) | 659.0 kW | — |
| | coning | 3.25° | 3.09° | — |
| | a₁, b₁ (tip-path plane against the shaft) | 0.27°, 1.78° | 0°, 0° | — |

The trim reaches the thrust within 1 % in every case; MBDyn needs 2–3 runs of
4–6 s. The collective agrees with the closed form within 0.6° (in hover DUST's tip
loss and non-uniform inflow need 0.6° more; the figure of merit is within
1.1 %). With the cyclic
held at zero, as in the MBDyn forward case, the tip-path plane blows back by a₁
on an untilted shaft: the rotor carries a rearward H force (3.0 kN at 20 m/s,
4.4 kN at 40 m/s in DUST) and takes power from the free stream, so DUST and
MBDyn give less torque than the closed form, which prices the trimmed,
level-disk rotor; with the closed-form trim cyclic the disk is level again and
DUST is within 1.5 % of the closed-form power. The longitudinal flapping a₁
agrees at 40 m/s; the lateral flapping b₁ is where the free wake differs most:
its induced velocity grows from the front to the rear of the disk (the
longitudinal inflow gradient of the skewed wake, as in the linear inflow models
of Glauert and Drees; Leishman, *Principles of Helicopter Aerodynamics*, 2006,
ch. 3), which the uniform momentum inflow of the closed form and of MBDyn does
not have. That gradient flaps the blades sideways most at transition speeds
(3.1° at μ 0.09, 2.2° at μ 0.18): the transverse-flow effect, for which
helicopters need lateral cyclic in transition. Run time: the first run 190–280 s for 8 revolutions in forward
flight, 1306 s for 12 in hover (the hover wake stays below the disk and
keeps its particles), then 115–225 s per 4-revolution continuation; DUST keeps
up to 95 000 particles here.

Pairs, trimmed (small rotor of the fixtures: R 0.7 m, 3 blades, 1350 rpm,
5 kg, 8 revolutions of 24 steps, 10 elements, trim steps of 3 revolutions):

| Case | Quantity | DUST | Closed form |
|---|---|---|---|
| Coaxial (spacing 0.2 R), torque balance (5 runs, 855 s) | upper / lower collective | 3.92° / 4.63° | 3.21° each |
| | upper / lower thrust | 26.49 / 22.83 N (total 49.31 N, +0.57 %) | 24.52 N each (49.03 N) |
| | upper / lower torque | 2.112 / 2.116 N·m (difference −0.17 %) | 2.126 N·m each |
| | power, κ of the pair | 597.7 W, 1.430 | 601.2 W, 1.473 |
| Tandem (separation 1.7 R, rear 0.2 R higher), equal share (5 runs, 764 s) | front / rear collective | 3.16° / 3.13° | 3.21° each |
| | front / rear thrust | 24.74 / 24.41 N (total +0.2 %) | 24.52 N each |
| | front / rear torque | 1.944 / 1.936 N·m | 1.993 N·m each |
| | power | 548.5 W (−2.6 %) | 563.4 W |

The coaxial pair balances its torques with 0.71° more collective on the lower
rotor, which works in the upper rotor's slipstream and then carries 46 % of the
thrust (the closed form shares it equally); the pair's induced power is within
3 % of the closed form's 1.15 × 1.2808. The tandem rotors share the thrust
almost equally at the same collective.
In forward flight at 20 m/s (μ 0.20, 6 revolutions, cyclic zero) the coaxial
pair trims with the torques balanced in 4 runs (196 s): collectives
1.04° / 1.03° (closed form 1.23°), thrust 24.60 / 24.57 N (total +0.29 %),
torques 1.636 / 1.637 N·m (closed form 1.838 N·m each, −11 %, the blow-back of
the zero cyclic as above), a₁ 0.76° / 0.77° (0.67°), b₁ 0.56° / 0.57°
(−0.06°), each in its rotor's own azimuth. With the wake swept back the lower
rotor no longer works in the upper one's slipstream, and the two rotors share
the thrust at almost the same collective.

Untrimmed hover at the closed-form collective, rotor–rotor interference (the
reference rotor, 12 revolutions; run before the hinge motions, with the
closed-form coning built into the blades, so the single-rotor rows are
superseded by the trimmed ones above):

| Case | DUST | Closed form | Difference |
|---|---|---|---|
| Single rotor: thrust | 67 812 N | 73 197 N | −7.4 % |
| Single rotor: torque | 45 644 N·m | 48 778 N·m | −6.4 % |
| Single rotor: κ, figure of merit | 1.181, 0.632 | 1.15 | +2.7 % |
| Coaxial (spacing 0.2 R), one rotor alone at the pair's collective 5.41°: thrust, torque | 36 720 N, 24 548 N·m | 36 598 N, 24 975 N·m | +0.3 %, −1.7 % |
| Same, κ | 1.127 | 1.15 | −2.0 % |
| Coaxial pair: upper / lower thrust | 32 610 / 19 010 N | 36 598 N each | −10.9 / −48.1 % |
| Coaxial pair: upper / lower torque | 24 032 / 19 312 N·m | 24 975 N·m each | −3.8 / −22.7 % |
| Coaxial pair: κ of the pair | 1.450 | 1.15 × 1.2808 = 1.473 | −1.6 % |
| **Coaxial interference factor** (κ pair / κ alone) | **1.286** | **1.2808** | **+0.4 %** |
| Tandem (separation 1.7 R, rear rotor 0.2 R higher): front / rear thrust | 36 158 / 35 855 N | 36 598 N each | −1.2 / −2.0 % |
| Tandem: front / rear torque | 24 378 / 24 483 N·m | 24 975 N·m each | −2.4 / −2.0 % |
| Tandem: κ of the pair | 1.150 | 1.15 × 1.0175 = 1.170 | −1.7 % |
| **Tandem interference factor** (κ pair / κ alone, the same isolated run) | **1.020** | **1.0175** | **+0.3 %** |

Run times: single 716 s, coaxial pair 3122 s, tandem pair 1625 s, one rotor
alone 1091 s. The lower rotor at the same collective gives about half the upper
rotor's thrust; the induced power of the pair against its thrust matches
Leishman's interference factor. The tandem rotors lose about 2 % of induced
power to the overlap, as the momentum estimate says.

The test fixtures (`backend/tests/fixtures/dust/`, the small rotor, 8
revolutions of 24 steps, 10 elements, loads and hinge moments of blade 1 cut to
seven columns) are real DUST outputs: the coaxial pair in hover at the
closed-form collective 3.21° with the closed-form coning on the hinge (22.97 /
9.26 N, κ 1.286), one of its rotors alone (24.31 N against 24.52 N, κ 1.091;
interference factor 1.18: the coarse, short run underestimates it, use the
defaults for design numbers), and the single rotor at 20 m/s (μ 0.20) with the
closed-form trim collective 2.61° and blow-back, cyclic zero (55.7 N against
the closed-form 49.0 N, torque 1.67 against 2.01 N·m; hinge moment mean,
cos, sin 7.31, −2.88, 0.04 N·m). The counter-rotating rotor was checked against
an ordinary rotor on its own in forward flight (thrust and torque equal
within 10⁻⁴, hinge moment within 10⁻³).

Tests: `backend/tests/test_dust_rotorcraft.py` (case files, hinge motions,
frames, continued runs, polar, harmonics, flap balance, the collective trim of
every layout, the reader on the fixtures, the runner in hover and forward
flight and the workflow block with stand-in executables, error reporting).
Real runs, skipped by default:
`NOVA_DUST=~/.local/share/nova-external/dust/0.8.2-b/bin/dust pytest
tests/test_dust_rotorcraft.py` (short runs of the small rotor, among them a
trimmed forward flight and a torque-balanced coaxial hover; some minutes each
on 2 cores).

### DUST–MBDyn coupling (preCICE): elastic blades in the free wake

With **Blade structure → Elastic** the DUST free-wake option of the aeroelastic
check runs DUST and MBDyn together (`wake: dust` in the `mbdyn_rotor` block, the
same options as the rigid free wake plus `mbdyn_steps_per_revolution`, default
72, and `coupled_integration_id`). It needs the **DUST–MBDyn coupled**
integration (`backend/nova/adapters/dust_mbdyn.py`, adapter id `dust_mbdyn`):
a launcher that runs a command with DUST and `dust_pre` built with preCICE,
MBDyn with its Python socket interface (`mbc_py`) and preCICE's Python bindings
on the path. Locally that is
`~/.local/share/nova-external/dust/0.8.2-b/dust-mbdyn-coupled.sh`. Rigid blades
keep the DUST-only run above.

Model (`backend/nova/physics/dust_mbdyn.py`, runner
`backend/nova/application/dust_mbdyn_rotor.py`), hover, single rotor, coaxial
and tandem pairs:

- MBDyn flies the rotor head of the MBDyn check with elastic blades (hinges,
  springs, lag damper, pitch bearing, `beam3` blades; `mbdyn_case.write(coupled=True)`)
  without its own aerodynamics. An `external structural` force on every beam
  node (11 per blade) sends the node motion through a socket and takes the
  loads back.
- DUST flies every blade as a lifting-line component of its own, coupled by
  radial-basis interpolation to the beam nodes of its blade (`coupled = T`,
  `coupling_type = rbf`). The sections, polar, wake, time step and particles are
  those of the rigid free-wake case. The blade file and its
  `coupling_node_orientation` are written so that DUST rebuilds the MBDyn blade
  from the node positions and rotations (checked at the first step against
  DUST's own output: azimuth, pitch, trailing edge behind).
- A driver written into the case (`nova_coupled.py`, run with `python3` inside
  the coupled installation) runs `dust_pre`, starts DUST, MBDyn and the preCICE
  participant of MBDyn, and watches them. It ends the run on a DUST `ERROR`
  line, a solver stopping early or a stop request. The participant sums DUST's
  loads about each hub at every DUST step (`nova_loads.dat`), the source of
  thrust and torque. Coning, tip deflection and twist come from MBDyn's blade
  motion over the last revolution, the frequencies from the run without
  aerodynamics.
- Time stepping: serial-explicit coupling. MBDyn takes 72 steps a revolution,
  a whole number of substeps per DUST step: its elastic blade diverges within
  a few steps at DUST's 24–36, with or without DUST. MBDyn's socket is
  `coupling, loose` (loads read once per step, motion sent after the step).
  DUST 0.8.2 writes its loads after its preCICE exchange, so they reach MBDyn
  one window after the motion they belong to. To make up for this, the driver:
  - sends DUST the motion of the next step: each rotor is turned rigidly by
    Ω Δt about its hub, and the motion relative to the hub carries on at its
    rate;
  - turns DUST's loads with the rotor over MBDyn's substeps.

  Without this, the first elastic flap mode of the small test blade (5.5/rev,
  24 DUST steps a revolution) grew by about 18 % every half revolution. With
  it, at 36 DUST steps a revolution, it decays.
- MBDyn sends rotation vectors with the angle in [0, π]. Near half a turn,
  neighbouring nodes of one blade fall on either side of the branch, so the
  driver moves each node onto the branch of the blade's first node before DUST
  interpolates them.

Tried and dropped:

- Implicit coupling (`coupling, tight`, Aitken or IQN-ILS on the loads, one
  MBDyn step per window). At 24 steps a revolution MBDyn's Newton iterations
  diverged after 4–5 steps, as MBDyn alone does at that step. An implicit
  window cannot take MBDyn back over substeps.
- Rotation vectors in the convergence measure. They flip near half a turn.

Not modelled:

- forward flight and trim (the closed-form collective, as the rigid free wake);
- the isolated-rotor run of a pair (the interference factor comes from the rigid
  free-wake run);
- teetering hubs (no elastic blades there);
- MBDyn's hub reactions as loads. They carry the blade inertia of the lag
  transient, so thrust and torque are the DUST loads summed about the hub.

Stopping a run sends SIGTERM to the launcher: the driver is the container's
first process and stops DUST and MBDyn.

Local installation (on top of the DUST and MBDyn builds above):

- MBDyn at the commit of the standard build (`develop`,
  `5373a64fa0e76f4832f31476031bd2f245066ed2`, GPL-2.1), built again with the
  Python interface (`--enable-python`, SWIG) in `nova-dust:local`:
  `~/.local/share/nova-external/mbdyn/develop-5373a64-python/` (`build.sh`, logs
  in `qualification/`, `install/libexec/mbpy/mbc_py.py`). The standard build
  `develop-5373a64` is untouched.
- DUST `install-precice/` with the adapter of `utils/adapter` in
  `install-precice/adapter/`, preCICE 2.5.1 (LGPL-3, <https://precice.org>) and
  pyprecice 2.5.0.4 (LGPL-3) in the image.
- `~/.local/share/nova-external/dust/0.8.2-b/dust-mbdyn-coupled.sh` runs a
  command in the image with both installs mounted, on cores 0 and 1 (two OpenMP
  threads). It is the executable of **Integrations → DUST–MBDyn coupled**.

Check of the installation: the DUST example
`examples/coupled_examples/goland_wing`, shortened to 0.1 s (100 steps of
1 ms), runs coupled in 517 s:

- Goland wing, 6.1 m span: MBDyn beam model, DUST vortex-lattice wing;
- three implicit coupling iterations per window, MBDyn converged at every step;
- the tip node moves up to 4.4 mm out of plane;
- the wing lift at 180 m/s grows from 0.60 to 1.13 kN as the wake develops.

Logs are in `~/.local/share/nova-external/dust/0.8.2-b/qualification/goland-coupled/`.
MBDyn's final time is one step past DUST's. DUST then completes every window,
and MBDyn stops on the closed socket: exit code 255, or 2 "interrupted",
expected at the end of a coupled run.

#### Verification

Reference rotor of the tests (`backend/tests/reference_rotor.py`, 4 blades,
R 8.18 m, 257.8 rpm, 7464 kg), hover at sea level, closed-form collective
8.88°, 8 revolutions of 36 DUST steps (72 MBDyn steps), loads averaged over the
last two revolutions, blade motion over the last one, on 2 cores.

The columns are:

- **DUST rigid**: the free-wake run above, with the rigid blades at the
  closed-form coning 3.55°.
- **Coupled, stiff**: flap EI, lag EI and torsion GJ at 100 times the estimated
  section.
- **Coupled, estimated**: the estimated section, flap EI 5.18e5 N·m², lag EI
  1.90e7 N·m², GJ 7.21e5 N·m².
- **MBDyn, momentum**: the same elastic rotor head with MBDyn's own aerodynamics
  and uniform momentum inflow, 8 revolutions of 72 steps.

| Quantity | DUST rigid | Coupled, stiff | Stiff vs rigid | Coupled, estimated | MBDyn, momentum | Estimated: coupled vs momentum |
|---|---|---|---|---|---|---|
| Thrust | 67 631 N | 68 341 N | +1.0 % | 68 003 N | 73 934 N | −8.0 % |
| Torque | 45 954 N·m | 46 858 N·m | +2.0 % | 46 578 N·m | 44 717 N·m | +4.2 % |
| Coning (tip path) | 3.552° (imposed) | 3.544° | −0.2 % | 3.556° | 3.612° | −0.06° |
| Flap-hinge angle | (rigid) | 3.547° | | 3.382° | 3.726° | −0.34° |
| Induced-power factor κ | 1.196 | 1.209 | +1.0 % | 1.208 | | |
| Tip flap deflection (from the hinge chord, mean / range) | | +0.7 mm / 0.65 – 0.70 mm | | **+24.7 mm / 15.9 – 33.0 mm** | **−14.0 mm / −16.6 – −10.9 mm** | opposite sign |
| Tip lag deflection, tip twist | | 0.1 mm, −0.0004° | | 4.0 mm, −0.037° | −1.7 mm, −0.038° | |
| Thrust ripple (standard deviation) | 78 N | 2002 N | | 1957 N | | |
| Run time | 676 s | 722 s | | 713 s | 15 s | |

Stiff against rigid: the coupled run reproduces the rigid free wake within
2 % (thrust +1.0 %, torque +2.0 %, coning −0.2 %), the check of the coupling
itself. Part of the difference is the rigid blade's slightly longer span: its
regions take the coned span d / cos β, while the coupled blade sits on MBDyn's
nodes. Part is the flap transient: the thrust ripple of about 3 % comes from
the blades still flapping slowly on their hinges after the start, since the
free wake is not trimmed.

Estimated section: the coupled run gives the free-wake thrust (8 % below
MBDyn's momentum inflow at the same collective, as the rigid DUST run is 7.6 %
below the closed form). The blade bends tip-up by 24.7 mm (0.30 % R) about the
straight hinge-to-tip line, with the hinge 0.34° lower. With momentum inflow it
bends tip-down by 14 mm, with the hinge higher. The free wake loads the blade
further outboard than uniform inflow, and the coupled blade carries that load
in bending instead of on the hinge. The tip-path coning is the same within
0.06°. The tip flap oscillation settles: peak to peak 102 mm in the first half
revolution, 47 mm after one, 15 mm from the fourth revolution on, with no
growth. MBDyn's frequencies without aerodynamics are flap 3.22/rev, lag
12.13/rev and torsion 16.95/rev, against Southwell's 3.25, 12.24 and 17.05.

Small rotor of the tests (R 0.7 m, 3 blades, 1350 rpm, estimated section, flap
5.47/rev, 6 revolutions of 36 / 72 steps, closed-form collective 5.08° for
10 kg, 5 kg a rotor):

- coaxial pair (spacing 0.2 R): upper / lower 39.94 / 15.85 N and 2.67 / 1.97 N·m,
  tip flap 0.15 / 0.37 mm (609 s);
- tandem pair (separation 1.7 R, rear rotor 0.2 R higher): front / rear 41.87 / 41.57 N and 2.69 / 2.70 N·m, κ of the pair 1.246, tip flap 0.03 / 0.09 mm (637 s).

The fixture run (single rotor, 5 kg, 4 revolutions): 47.48 N (closed form
49.0 N), 2.78 N·m, coning 0.851° (MBDyn momentum inflow 0.86°). The tip flap
oscillation decays from 1.7 mm to 0.55 mm peak to peak (74 s).

Tests: `backend/tests/test_dust_mbdyn.py` covers:

- the MBDyn deck with the external force;
- the DUST blades on the MBDyn blades at the start, for every layout;
- the preCICE configuration and the driver's rotation, prediction and load
  turning;
- the reader on the trimmed outputs of a real coupled run
  (`backend/tests/fixtures/dust_mbdyn/`: the small rotor, 4 revolutions of 36
  DUST / 72 MBDyn steps);
- the adapter, runner and block with a stand-in launcher;
- error reporting.

Real runs are skipped by default:
`NOVA_DUST_MBDYN=~/.local/share/nova-external/dust/0.8.2-b/dust-mbdyn-coupled.sh
pytest tests/test_dust_mbdyn.py` (a few minutes each on 2 cores).
