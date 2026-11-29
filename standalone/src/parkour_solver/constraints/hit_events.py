from parkour_solver.schema import integer, number
from parkour_solver.movement.contact_combinations import bounding_region, finite_rows


def validate_hits(route):
    hits = route.setdefault('hitEvents', [])
    if not isinstance(hits, list):
        raise ValueError('hitEvents must be a list')
    if hits:
        raise NotImplementedError('a route with wall hits is not supported (deprecated; see '
                                  'docs/design/ROUTE_EVENT_EVALUATION.md)')
    ceilings = route.setdefault('ceilingEvents', [])
    if not isinstance(ceilings, list) or any(not isinstance(contact, dict) for contact in ceilings):
        raise ValueError('ceilingEvents must be a list of objects')
    for contact in ceilings:
        leg = integer(contact.get('leg'), 'ceiling leg', 0, len(route['airtimes']) - 1)
        integer(contact.get('offset'), 'ceiling input offset', 0, route['airtimes'][leg] - 2)
        boxes, regions = contact.get('boxes'), contact.get('regions')
        if not isinstance(boxes, list) or not boxes or not isinstance(regions, list) or not regions:
            raise ValueError('A ceiling needs its member boxes and regions')
        for box in boxes:
            if not isinstance(box, list) or len(box) != 6 or contact.get('plane') != box[1] - float_height():
                raise ValueError('Ceiling plane must match the actual underside')
            for value in box:
                number(value, 'ceiling box')
            if any(box[i] >= box[i + 3] for i in range(3)):
                raise ValueError('Invalid ceiling box')
        for region in regions:
            if not isinstance(region, list) or len(region) != 4:
                raise ValueError('A ceiling region must be a finite tangent rectangle')
            for value in region:
                number(value, 'ceiling region')
        if not route.get('sharedMovement'):
            raise ValueError('Selected ceilings require shared movement compilation')


def compile_hits(route, events):
    scene_contacts, rows = [], []
    for contact in route.get('ceilingEvents', []):
        if contact['leg'] >= len(events) or events[contact['leg']]['landing'] is None:
            continue
        tick = events[contact['leg']]['jump'] + contact['offset']
        scene_contacts.append({'state': tick + 1, 'axis': 1, 'plane': contact['plane'], 'direction': 1,
                               'boxes': contact['boxes'], 'regions': contact['regions']})
        rows.extend(finite_rows(1, bounding_region(contact['regions']), t1=tick))
        for choice in contact.get('avoidBefore', []):
            rows.append(dict(choice, t1=events[contact['leg']]['jump'] + choice['t1']))
    return scene_contacts, rows


def float_height():
    from parkour_solver.physics.vertical import f32
    return f32(1.8)
