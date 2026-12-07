"""Reference full-size main rotor for the helicopter tests: a simplified rotor of a 7.5 t utility helicopter.

It is not a model of a real aircraft. The headline figures are those published for the UH-60A main rotor in public
NASA reports (Work of the US Government, public use permitted):

- Cross, Brilla, Kufeld, Balough, "The Modern Rotor Aerodynamic Limits Survey: A Report and Data Survey",
  NASA TM-4446, 1993, "Rotors" and "Airframe" tables: 4 blades, diameter 53 ft 8 in, chord 1.73 ft,
  -18 deg equivalent linear twist, first airfoil section at 0.1304 r/R, design rotor speed 257.8 rpm,
  primary-mission gross weight 16 455 lb. https://ntrs.nasa.gov/citations/19940017017
- Hamade, Kufeld, "Modal Analysis of UH-60A Instrumented Rotor Blades", NASA TM-4239, 1990: blade weight
  211.7 lb; the blade starts at 9.3 % radius, the flap and lead-lag hinges lie inside it.
  https://ntrs.nasa.gov/citations/19910009739

Simplified here: rectangular blade (no 20 deg swept tip), linear twist, the closed form's linear polar (not the SC1095
sections). The flap hinge offset is not given in those reports: 4.66 % R is a generic articulated-rotor value
(typically 3-6 %, Johnson, Rotorcraft Aeromechanics, 2013), not the UH-60A figure.
"""
import numpy as np

FT = 0.3048
LB = 0.45359237

R = round(53.667 / 2 * FT, 3)          # 8.179 m
CHORD_M = round(1.73 * FT, 3)          # 0.527 m
ROOT = 0.13                            # aerodynamic blade from 0.1304 r/R
TWIST_DEG = -18.0
RPM = 257.8
BLADE_KG = round(211.7 * LB, 1)        # 96.0 kg
MASS_KG = round(16455 * LB)            # 7464 kg
FLAP_HINGE_PCT = 4.66                  # generic, see above


def reference_rotor(blades=4):
    r = np.linspace(ROOT * R, R, 20)
    return {'radius_m': R, 'blades': blades,
            'stations': [{'radius_m': float(x), 'chord_m': CHORD_M, 'twist_deg': TWIST_DEG * (x / R - 0.75)} for x in r]}
