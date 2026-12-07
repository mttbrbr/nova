"""Catalogue of the physical models the sections use, for the Library.

One entry per model: where it is used (section and project types), how mature it is and the public reference it follows
(the same reference the module's docstring cites). Maturity:
  ideal        an idealised reference (momentum theory), not a prediction of a real rotor;
  empirical    a fit of published measurements, valid inside the range of the data;
  preliminary  a physical model implemented from the literature, not yet checked against experiments in Nova;
  experimental a prototype: do not base engineering decisions on it.
"""

ALL = ['hawt', 'vawt', 'marine', 'propeller', 'drone']
AXIAL = ['hawt', 'marine', 'propeller', 'drone']

MODELS = [
    # Rotor
    dict(id='bemt', name='Blade element momentum', area='Rotor', maturity='preliminary', types=AXIAL,
         description='Blade elements with tabulated polars and momentum balance per annulus, solved for the inflow angle.',
         reference='Ning (2014); tip and hub losses after Glauert (1935)', module='physics/axial.py'),
    dict(id='azimuthal_bemt', name='Azimuthal blade element momentum', area='Rotor', maturity='preliminary', types=['hawt', 'marine'],
         description='The same blade elements at several blade positions, for inflow that varies around the disk (shear, wake).',
         reference='Hansen, Aerodynamics of Wind Turbines (2015)', module='physics/azimuthal.py'),
    dict(id='streamtube', name='Streamtube models (single, multiple, double multiple)', area='Rotor', maturity='preliminary', types=['vawt'],
         description='Momentum balance of the vertical-axis rotor by streamtubes, with one or two actuator disks each.',
         reference='Templin (1974); Strickland (1975); Paraschivoiu (1981)', module='physics/vawt.py'),
    dict(id='llt', name='Lifting line', area='Rotor', maturity='preliminary', types=['propeller', 'marine'],
         description='Vortex lifting line with helical trailing vortices; also designs the optimum circulation.',
         reference='Kerwin & Hadler, Principles of Naval Architecture: Propulsion (SNAME 2010); Wrench (1957); Coney (1989)',
         module='physics/lifting_line.py'),
    dict(id='lifting_surface', name='Lifting surface', area='Rotor', maturity='experimental', types=['propeller', 'marine'],
         description='Vortex lattice on the helicoidal mean surface of the blade, with the camber of each section.',
         reference='Kerwin & Lee (1978), Trans. SNAME 86', module='physics/lifting_surface.py'),
    dict(id='bseries', name='Wageningen B-series', area='Rotor', maturity='empirical', types=['marine'],
         description='Open-water K_T, K_Q of the B-screw series from regression polynomials; optimum pitch and speed.',
         reference='Oosterveld & van Oossanen (1975), International Shipbuilding Progress 22', module='physics/bseries.py'),
    dict(id='polars', name='Full-range section polars', area='Rotor', maturity='preliminary', types=ALL,
         description='Measured or computed polars extended to ±180° for stalled and reversed flow.',
         reference='Viterna–Corrigan post-stall model', module='physics/sections.py'),
    dict(id='corrections', name='Engineering corrections', area='Rotor', maturity='preliminary', types=ALL,
         description='Opt-in tip/hub loss, high induction, rotational augmentation, flow curvature and dynamic stall.',
         reference='Glauert (1935); Buhl (2005); Snel et al. (1994); Du & Selig (1998); Migliore et al. (1980); Gormont (1973)',
         module='physics/corrections.py'),
    dict(id='wake_interference', name='Upstream wake on the disk', area='Rotor', maturity='preliminary', types=['hawt', 'drone'],
         description='Velocity deficit of an upstream rotor or body, top-hat or Gaussian.',
         reference='Jensen (1983); Katic et al. (1986); Bastankhah & Porté-Agel (2014)', module='physics/wake.py'),
    # System
    dict(id='wind_field', name='Atmospheric inflow and IEC gusts', area='System', maturity='preliminary', types=['hawt', 'vawt'],
         description='Mean profile, shear and veer, 3-D turbulence and deterministic gusts of the turbine class.',
         reference='IEC 61400-1 ed. 3; Veers (1988)', module='physics/wind_field.py'),
    dict(id='hull', name='Hull interaction and self-propulsion', area='System', maturity='preliminary', types=['marine'],
         description='Wake fraction, thrust deduction and the propeller matched to the ship resistance.',
         reference='', module='physics/marine.py'),
    dict(id='drone_trim', name='Multirotor trim and endurance', area='System', maturity='preliminary', types=['drone'],
         description='Hover and forward flight with the rotor in edgewise flow, propulsion chain and battery.',
         reference='Leishman, Principles of Helicopter Aerodynamics (2006)', module='physics/drone.py'),
    dict(id='rotor_interference', name='Rotor-to-rotor interference', area='System', maturity='preliminary', types=['drone'],
         description='Skewed vortex-cylinder wake of each rotor acting on the others.',
         reference='Coleman, Feingold & Stempin (NACA ARR L5E10, 1945); Heyson & Katzoff (NACA Report 1319, 1957)', module='physics/vortex_wake.py'),
    # Power
    dict(id='costs', name='Turbine mass and cost', area='Power', maturity='empirical', types=['hawt'],
         description='Component masses and costs and the cost of energy of a land-based geared turbine.',
         reference='Fingersh, Hand & Laxson (2006), NREL/TP-500-40566', module='physics/costs.py'),
    dict(id='farm', name='Wind farm wakes', area='Power', maturity='preliminary', types=['hawt'],
         description='Top-hat wake model over a wind climate binned by direction and speed.',
         reference='Jensen (1983); Katic et al. (1986)', module='physics/farm.py'),
    # Structure
    dict(id='beam', name='Rotating 3-D beam and Campbell diagram', area='Structure', maturity='preliminary', types=ALL,
         description='Timoshenko beam with centrifugal stiffening; modes against the rotor speed.',
         reference='Geometrically linear Timoshenko beam, as in BeamDyn (OpenFAST)', module='physics/modal.py'),
    dict(id='coupled_modes', name='Rotor–tower modes', area='Structure', maturity='preliminary', types=['hawt'],
         description='Tower and blade modes coupled in multi-blade coordinates.',
         reference='Multi-blade coordinates after Bir (2008)', module='physics/coupled.py'),
    dict(id='strength', name='Blade strength and deflection', area='Structure', maturity='preliminary', types=ALL,
         description='Spanwise loads, bending moments, strains and tip deflection from the operating loads.',
         reference='', module='physics/strength.py'),
    dict(id='frame', name='Frame modes of the vehicle', area='Structure', maturity='preliminary', types=['drone'],
         description='Space-frame finite elements of the multirotor, free-free modes.',
         reference='Przemieniecki, Theory of Matrix Structural Analysis (1968)', module='physics/frame.py'),
    dict(id='fatigue', name='Fatigue and extreme loads', area='Structure', maturity='preliminary', types=['hawt'],
         description='Rainflow counting, damage-equivalent loads, Miner damage and extrapolation of extremes.',
         reference='ASTM E1049-85; IEC 61400-1 ed. 3', module='physics/fatigue.py'),
    # Dynamics
    dict(id='turbine_dynamics', name='Aeroelastic turbine dynamics', area='Dynamics', maturity='preliminary', types=['hawt'],
         description='Time-domain rotor–tower model with the controller in the loop.',
         reference='', module='physics/dynamics.py'),
    dict(id='control_design', name='Linear models and LQR/LQG', area='Dynamics', maturity='preliminary', types=['hawt'],
         description='Linearised turbine about an operating point and optimal controller synthesis.',
         reference='', module='physics/control_design.py'),
    dict(id='wake_field', name='Propeller in the ship wake', area='Dynamics', maturity='preliminary', types=['marine'],
         description='Blade and shaft loads around the revolution in a non-uniform wake, cavitation margin.',
         reference='', module='physics/marine.py'),
    dict(id='drone_flight', name='Multirotor flight dynamics and control', area='Dynamics', maturity='preliminary', types=['drone'],
         description='6-DOF rigid body with motor lag and a cascaded flight controller.',
         reference='', module='physics/drone_dynamics.py'),
    # Acoustics
    dict(id='bpm', name='Airfoil self-noise (BPM)', area='Acoustics', maturity='empirical', types=['hawt', 'propeller', 'drone'],
         description='Broadband noise of the blade segments from the semi-empirical Brooks–Pope–Marcolini model.',
         reference='Brooks, Pope & Marcolini (1989), NASA RP-1218', module='physics/broadband.py'),
    dict(id='gutin', name='Tonal noise from steady loading', area='Acoustics', maturity='preliminary', types=['propeller', 'drone'],
         description='Harmonics of the blade-passing frequency from thrust and torque.',
         reference='Gutin (1936), NACA TM 1195 (1948)', module='physics/noise.py'),
    dict(id='urn', name='Underwater radiated noise', area='Acoustics', maturity='empirical', types=['marine'],
         description='Source level spectrum in decidecade bands with cavitation, propagation and absorption.',
         reference='Brown (1977); Thorp (1967); ICES CRR 209 (Mitson 1995)', module='physics/underwater_noise.py'),
]

MATURITY = {
    'ideal': 'Idealised reference, not a prediction of a real rotor.',
    'empirical': 'Fit of published measurements, valid inside the range of the data.',
    'preliminary': 'Physical model from the literature, not yet checked against experiments in Nova.',
    'experimental': 'Prototype: do not base engineering decisions on it.',
}


def catalogue(solvers):
    """The section models plus the native propeller solvers (``solvers``: the computational methods list)."""
    known = {m['id'] for m in MODELS}
    fidelity = {'ideal_reference': 'ideal', 'experimental': 'experimental'}
    extra = [dict(id=s['id'], name=s['name'], area='Rotor', maturity=fidelity.get(s.get('fidelity'), 'preliminary'),
                  types=['propeller', 'drone'], description=s.get('description', ''), reference='',
                  warnings=s.get('warnings', []), configurable=s.get('role') == 'analysis', module='')
             for s in solvers if s['id'] not in known]
    return {'models': [dict(m, warnings=[], configurable=m['id'] in ('bemt', 'llt')) for m in MODELS] + extra,
            'maturity': MATURITY}
