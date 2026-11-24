import copy

from parkour_solver.physics.vertical import vertical_move, vertical_step, vertical_carry


def ceiling_options(solids, members=None, *, clearance=None):
    """Merged undersides of the member solids (all by default), clipped by every solid."""
    from parkour_solver.schema import SOLVER_MARGIN
    from parkour_solver.spatial.surfaces import scene_geometry
    return scene_geometry(dict(solids=list(solids))).contact_options(
        1, -1, clearance=SOLVER_MARGIN if clearance is None else clearance,
        members=range(len(solids)) if members is None else members)


def ceiling_contact(option, tick):
    from parkour_solver.movement.contact_combinations import contact_event
    return contact_event(option, 'Y', 1, tick, 'ceiling')


def ceiling_opportunities(solids, horizon):
    from parkour_solver import native_core
    native = native_core.from_environment()
    if native is not None:
        yield from native.ceiling_opportunities(list(solids), horizon)
        return
    options = ceiling_options(solids)
    for tick in range(horizon):
        for option in options:
            yield dict(ceiling_contact(option, tick), blockId='+'.join(sorted('solid:' + str(i) for i in option.members)))


def ceiling_sequence(schedule, option, *, start=0):
    from parkour_solver import native_core
    native = native_core.from_environment()
    if native is not None:
        return native.ceiling_sequence(schedule, option, start=start)
    n = schedule['ticks']
    config = copy.deepcopy(schedule['trace']['vertical'])
    config['contacts'] = [c for c in config['contacts'] if c['direction'] > 0 or c.get('step') or c.get('case')]
    selected = []
    y, vy, ground = schedule['trace']['position'][0], schedule['trace']['velocity'][0], schedule['trace']['onGround'][0]
    plane = option.plane
    for tick in range(n):
        move = vertical_move(config, tick, vy, schedule['ladderTicks'][tick])
        if tick >= start and move > 0 and y <= plane < y + move:
            existing = next((c for c in config['contacts'] if c['state'] == tick + 1), None)
            if existing is not None and (existing['plane'] != plane or existing['direction'] != 1):
                return []
            if existing is None:
                config['contacts'].append({'state': tick + 1, 'plane': plane, 'direction': 1})
            selected.append(ceiling_contact(option, tick))
        y, move, ground, errors = vertical_step(config, tick, y, vy, schedule['ladderTicks'][tick], ground, 0)
        if errors:
            return []
        vy = vertical_carry(move, schedule['ladderTicks'][tick + 1], schedule['trace']['hit'][tick])
    return selected

