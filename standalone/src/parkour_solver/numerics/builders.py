from parkour_solver.numerics import prepare
from parkour_solver.scene.route import initial_guess


def numerical_problem(route, plan, coefficients, parent=None):
    """The numerical request for a scheduled plan of a footprint-derived route.

    find_route sends it and the creation-time relaxation screen solves it
    (reachability/service.py), so a child's screen and its repair loop's request
    for the same rows are one Clarabel solve (numerics/disk.py caches by content).
    """
    from parkour_solver import native_core
    native = native_core.from_environment()
    if native is not None:
        return native.numerical_problem(route, plan, coefficients, parent)
    problem = dict(coefficients, version=1, ticks=plan['ticks'],
                   position=[route['initial']['position'][0], route['initial']['position'][2]],
                   velocity=[route['initial']['velocity'][0], route['initial']['velocity'][2]],
                   yaw=initial_guess(route, plan, parent), threshold=route.get('physicsThreshold', .005), walls=plan['walls'],
                   contacts=plan.get('contacts', []),
                   objective=dict(route.get('guideObjective', route['objective']), tick=plan['ticks']))
    if 'ladderTicks' in plan:
        problem['ladderTicks'] = plan['ladderTicks']
    if parent is None and route.get('warmYaw'):
        # The parent answer's facings, kept apart from `yaw`.
        problem['warmYaw'] = route['warmYaw'][:plan['ticks']]
    return prepare(problem)
