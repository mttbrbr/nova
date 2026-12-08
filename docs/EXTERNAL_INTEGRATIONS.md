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
rotor head for the rotor–rotor interaction of coaxial and tandem pairs. It is
offered as the **Rotor wake: DUST free wake** option of **System → Rotor head →
Aeroelastic check · MBDyn** (and `wake: dust` in the `mbdyn_rotor` workflow
block); MBDyn's momentum inflow stays the default. NOVA writes the case
(`backend/nova/physics/dust_rotorcraft.py`), runs `dust_pre`, `dust` and
`dust_post` through the DUST integration (`backend/nova/adapters/dust.py`,
executable `dust` with `dust_pre` and `dust_post` next to it) and reads the
integral loads of every rotor (`backend/nova/application/dust_rotor.py`).

Model, hover only: rigid blades as lifting lines at the closed-form collective
and coning, constant rotor speed, the hub centres of the MBDyn case, the closed
form's linear polar as a C81 table (the same table as the MBDyn case), one
wake-panel row then vortex particles (fast multipole, stretching, diffusion),
particles removed 4 R below the lowest rotor, the starting wake pushed down at
the ideal induced velocity for the first three revolutions (DUST's HCAS). The
counter-rotating rotor (coaxial lower, tandem rear) sits in a frame turned
upside down and carries the opposite pitch and coning: with the symmetric polar
this is the reflection of an ordinary rotor through the disk plane. DUST's mesh
mirror is not used, because it is made for wings and does not give a lifting
line whose leading edge leads (a first coaxial run with it gave a negative
thrust on the upper rotor). The rear rotor of a tandem sits 0.2 R above the
front one (`tandem_gap_radii`, about the CH-47's): the closed form and MBDyn put
both disks in one plane, where the blades of overlapping rotors cross each
other's lifting lines and DUST stops at the first step (Mach number above 1).
Defaults: 12 revolutions of 36 steps, means over the last two, 16 lifting-line
elements per blade (the tip region refined).

Read back: thrust F_z and torque −sign·M_z of each rotor in its hub frame. The
induced power is the DUST power less the closed-form profile power
½ρNΩ³c_d0∫cr³dr (same polar, c_d = c_d0 below the stall); the induced-power
factor κ = P_i / (T^{3/2}/√(2ρA)), for a pair over the sum of its rotors. For a
pair a second run of one rotor alone at the same collective gives the isolated
κ, and κ_pair / κ_alone is the interference factor DUST predicts, compared with
the closed form's 1.2808 (coaxial, Leishman ch. 3) or √(2A/(2A − A_ov))
(tandem overlap). Not trimmed: the thrust is what the free wake gives at the
closed-form collective, which carries no interference in its inflow.

Not modelled: forward flight, cyclic, flapping and lag (the blades are rigid at
the closed-form coning), fuselage, compressibility and stall delay beyond the
C81 table, the DUST–MBDyn coupling (see below).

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
R 8.18 m, 257.8 rpm, 7464 kg), hover at sea level, 12 revolutions of 36 steps,
means over the last two, on 2 cores:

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
alone 1091 s (DUST on 2 cores; dust_pre and dust_post about a second). The
isolated run of the coaxial and of the tandem pair is the same case (the same
collective). The lower rotor works in the
upper rotor's contracted wake: at the same collective it gives about half the
upper rotor's thrust, so the closed form's equal sharing is not what an untrimmed
pair does; the induced power of the pair against its thrust, however, matches
Leishman's interference factor. Thrust ripple over the averaging window: 39 N
single, 490 / 885 N upper / lower, 1102 / 571 N front / rear. The tandem rotors
share the thrust almost equally and lose about 2 % of induced power to the
overlap, as the momentum estimate says.

The test fixtures (`backend/tests/fixtures/dust/`, R 0.7 m, 3 blades,
1350 rpm, spacing 0.2 R, 8 revolutions of 24 steps) are real DUST outputs of a
small coaxial rotor: one rotor alone 24.34 N at θ₇₅ 3.21° (closed form
24.52 N), κ 1.090; the pair 22.97 / 9.29 N, κ 1.286, interference factor 1.18.
The coarse, short run underestimates the interference; use the defaults for
design numbers. The counter-rotating rotor was checked against an ordinary rotor
on its own (5 revolutions): thrust 45.514 N and torque 2.7687 N·m in both. The
small tandem pair (separation 1.7 R, 8 revolutions of 24 steps, 127 s) gives
22.88 / 23.14 N and an interference factor of 1.042 (closed form 1.0175).

Tests: `backend/tests/test_dust_rotorcraft.py` (case files, frames, polar, the
reader on the fixtures, the runner and the workflow block with stand-in
executables, error reporting). Real runs, skipped by default:
`NOVA_DUST=~/.local/share/nova-external/dust/0.8.2-b/bin/dust pytest
tests/test_dust_rotorcraft.py` (short runs of the small rotor, some minutes each on 2
cores).

### DUST–MBDyn coupling (preCICE)

The documented route (DUST's `utils/adapter` and its `coupled_examples`) runs DUST and MBDyn side
by side: MBDyn's `external structural` force sends the node motion through a
socket to a Python adapter (`mbc_py`), which exchanges it with DUST through
preCICE (serial implicit coupling, Aitken acceleration) and returns DUST's
loads to MBDyn. It is built and runs locally, but it is not part of NOVA yet:
the free-wake level above flies rigid blades, and an elastic rotor through the
coupling (the MBDyn rotor model with an external force, the coupling-node files
of DUST, the hub motion) is the next step.

Installed for it:

- MBDyn at the commit of the standard build (`develop`,
  `5373a64fa0e76f4832f31476031bd2f245066ed2`, GPL-2.1) built again with the
  Python interface (`--enable-python`, SWIG) in `nova-dust:local`:
  `~/.local/share/nova-external/mbdyn/develop-5373a64-python/` (`build.sh`,
  logs in `qualification/`, `install/libexec/mbpy/mbc_py.py`); the standard
  build `develop-5373a64` is untouched.
- DUST `install-precice/` (above) with the adapter in `install-precice/adapter/`,
  preCICE 2.5.1 (LGPL-3, <https://precice.org>) and pyprecice 2.5.0.4 (LGPL-3)
  in the image.
- `~/.local/share/nova-external/dust/0.8.2-b/dust-mbdyn-coupled.sh`, which
  runs a command (the examples' `python3 main.py`) in the image with both
  installs mounted, on cores 0 and 1.

Check: the DUST example `examples/coupled_examples/goland_wing` (Goland wing,
6.1 m span, MBDyn beam model, DUST vortex-lattice wing), shortened to 0.1 s
(100 steps of 1 ms), runs coupled in 517 s: three implicit coupling iterations
per window, MBDyn converged at every step, the tip node moving up to 4.4 mm out
of plane, the wing lift (180 m/s) growing from 0.60 to 1.13 kN as the wake
develops; `dust_post` reads the coupled solution as usual (logs, loads and
settings in `~/.local/share/nova-external/dust/0.8.2-b/qualification/goland-coupled/`). With equal end times
MBDyn ends first and the adapter reports `got ABORT from peer` after DUST's 99th
window, so MBDyn's final time is set one step past DUST's: DUST then completes
all 100 windows and MBDyn stops on the closed socket (`ExtSocketHandler:
recv()=0`, exit code 255, expected at the end of a coupled run).

