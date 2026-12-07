"""Drone sections API: the drone configuration of a project version, its performance, flight, noise and Gazebo world."""
from nova.application import drone as service
from nova.transport.section_api import section_router


def _on_blade(action, **options):
    return lambda stored, request, config: action(config, request.canonical, request.airfoil,
                                                  **{k: getattr(request, k) for k in options})


router = section_router('drone', 'drone', service, service.DroneServiceError, lambda s: True,
                        {'performance': _on_blade(service.performance), 'acoustics': _on_blade(service.acoustics),
                         'flight': _on_blade(service.flight, compare=True), 'workflow': _on_blade(service.workflow),
                         'gazebo': _on_blade(service.gazebo_world), 'rotor_head': _on_blade(service.rotor_head),
                         'rotor_head_mbdyn': _on_blade(service.rotor_head_mbdyn), 'battery_study': _on_blade(service.battery_study),
                         'flight_preview': _on_blade(service.flight_preview), 'flight_design': _on_blade(service.flight_design)},
                        '', transient=('workflow', 'gazebo', 'flight_preview', 'flight_design'),
                        apply=lambda stored, config, settings, spec: service.apply_optimum(config, settings, spec))
