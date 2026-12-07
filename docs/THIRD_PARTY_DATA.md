# Third-party validation data

The Apache-2.0 license applies to Nova Propellers source code. Experimental
datasets, propeller geometries, airfoil data, manufacturer files,
publications, and other third-party reference material retain their respective
ownership and licensing terms and are not automatically covered by the
project's Apache-2.0 license. Third-party validation data is intentionally not
distributed with this repository.

Public download access is not treated as permission to redistribute. Where no
explicit license has been verified, Nova records `license: unspecified` and
`redistribution: not assumed`. This is a conservative project policy, not a
legal conclusion. Users remain responsible for complying with upstream terms
and citation requirements.

Raw reference inputs go under `backend/validation/reference_data/`, and
derived plots/reports under `backend/validation/generated/`. Both are ignored
by Git (except the explanatory marker README). Do not force-add them. Case
manifests contain URLs and provenance, but no copied measurements.

## UIUC and APC sources

Benchmark 1 uses the UIUC Propeller Database, Volume 1, version 3. The online
performance and approximate digitized geometry files are separate source
records even though UIUC publishes both. No explicit redistribution license
was found for either, so both remain local-only.

APC also publishes manufacturer geometry downloads for analysis. Availability
for analysis is not interpreted as redistribution permission; no APC file is
required by or included in Benchmark 1, and any future APC file must remain
local unless explicit permission is documented.

Citation used by the case manifest:

- Brandt, J. B. and Selig, M. S., “Propeller Performance Data at Low Reynolds
  Numbers,” AIAA Paper 2011-1255, 2011.
- UIUC Propeller Database, Volume 1, version 3, with access date and URL.

Authoritative upstream locations:

- <https://m-selig.ae.illinois.edu/props/propDB.html>
- <https://m-selig.ae.illinois.edu/props/volume-1/propDB-volume-1.html>
- <https://www.apcprop.com/technical-information/file-downloads/>

If an upstream statement or permission is later found, update the
machine-readable case provenance and this policy before changing how files are
distributed.

## NASA UH-60A rotor figures (helicopter tests)

The helicopter and MBDyn tests use one full-size reference rotor,
`backend/tests/reference_rotor.py`. It is a simplified rotor, not a model of the
UH-60A: rectangular blade, linear twist, a generic linear polar. Only its
headline figures come from two NASA Technical Memoranda. Their NTRS records
read "Distribution Limits: Public" and "Copyright: Work of the US Gov. Public
Use Permitted."

- Cross, J., Brilla, J., Kufeld, R. and Balough, D., "The Modern Rotor
  Aerodynamic Limits Survey: A Report and Data Survey," NASA TM-4446, October
  1993. <https://ntrs.nasa.gov/citations/19940017017>. Used: 4 blades,
  diameter 53 ft 8 in, chord 1.73 ft, -18 deg equivalent linear twist, first
  airfoil section at 0.1304 r/R, design rotor speed 257.8 rpm, primary-mission
  gross weight 16 455 lb.
- Hamade, K. S. and Kufeld, R. M., "Modal Analysis of UH-60A Instrumented Rotor
  Blades," NASA TM-4239, November 1990.
  <https://ntrs.nasa.gov/citations/19910009739>. Used: blade weight 211.7 lb.

No measurement from either report is copied into the repository. The flap
hinge offset (4.66 % R) is not given by these reports: it is a generic
articulated-rotor value, labelled as such in the file.

The closed-form rotor head (`backend/nova/physics/helicopter.py`) cites its
textbook sources in the module: W. Johnson, *Rotorcraft Aeromechanics*,
Cambridge 2013; J. G. Leishman, *Principles of Helicopter Aerodynamics*, 2nd
ed., Cambridge 2006; G. D. Padfield, *Helicopter Flight Dynamics*, 2nd ed.,
Blackwell 2007; R. P. Coleman and A. M. Feingold, NACA Report 1351, 1958.
