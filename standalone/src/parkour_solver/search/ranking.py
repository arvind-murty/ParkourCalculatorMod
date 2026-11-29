import math

from parkour_solver.schema import integer, number


def candidate_rank(best, objective):
    ticks = integer(best['plan']['ticks'], 'total ticks', 1, 100000)
    value = number(best['candidate']['objective'], 'candidate objective')
    return ticks, -value if objective['sense'] == 'MAX' else value


def objective_seed(problem):
    objective = problem['objective']
    target = math.radians(objective['customYaw'])+math.pi/2 if objective.get('customYaw') is not None else (
        0 if objective['axis'] == 'X' else math.pi / 2)
    if problem['objective']['sense'] == 'MIN':
        target += math.pi
    seed = []
    for yaw, base in zip(problem['yaw'], problem['base']):
        difference = target - base - math.radians(yaw)
        turn = math.degrees(math.atan2(math.sin(difference), math.cos(difference)))
        offset = max(-10, min(10, turn))
        seed.append(yaw + (offset if abs(offset) > 1e-3 else 5))
    return seed
