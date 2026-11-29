from parkour_solver.schema import SOLVER_MARGIN


ORDER = {'Y': 0, 'X': 1, 'Z': 2}
COUNT_KINDS = ('horizontal', 'vertical', 'total')


def consecutive(first, second):
    return ORDER[first['axis']] > ORDER[second['axis']]


def phase_states(tick, phase, axis):
    """State coordinates of an ordinary Y/X/Z collision sweep."""
    if axis == 'X':
        return [tick] if phase == 'Y' else [tick, tick+1] if phase == 'X' else [tick+1]
    if axis == 'Z':
        return [tick, tick+1] if phase == 'Z' else [tick]
    return [tick, tick+1] if phase == 'Y' else [tick+1]


def passage_kind(chain):
    count = blockage_counts(chain)['horizontal']
    return 'cross_neo' if count == 1 else 'wide_neo' if count == 2 else 'vertical_passage' if count == 0 else 'long_neo'


def blockage_counts(chain):
    horizontal = sum(a['axis'] != 'Y' and b['axis'] != 'Y' for a, b in zip(chain, chain[1:]))
    return {'horizontal': horizontal, 'vertical': len(chain) - 1 - horizontal, 'total': len(chain) - 1}


def block_key(passage):
    return ('block', passage['blockId']) if 'blockId' in passage else ('solid', passage.get('solidIndex'))


def blockage_usage(passages):
    usage = {}
    for passage in passages:
        counts = usage.setdefault(block_key(passage), dict.fromkeys(COUNT_KINDS, 0))
        for key, value in blockage_counts(passage['faces']).items():
            counts[key] += value
    return usage


def gate_timeline(passages, events):
    timeline = []
    for passage in passages:
        if 'phaseSpans' in passage:
            phases = ('Y', 'X', 'Z')
            for i, (first, second, at) in enumerate(zip(passage['faces'], passage['faces'][1:], passage['switchPhases'])):
                if 'phaseReferences' in passage:
                    reference = passage['phaseReferences'][i]
                    at = 3*(events[reference['leg']]['jump']+reference['offset'])+reference['phase']
                previous = max(0, at-1)
                axes = lambda face: ('X', 'Z') if face['axis'] == 'XZ' else (face['axis'],)
                timeline.append(dict(blockId=passage['blockId'], leg=passage['leg'],
                    firstState=max(s for a in axes(first) for s in phase_states(previous//3, phases[previous%3], a)),
                    secondState=min(s for a in axes(second) for s in phase_states(at//3, phases[at%3], a)),
                    phase=at, type=first['axis']+'->'+second['axis'],
                    kind='vertical' if 'Y' in (first['axis'], second['axis']) else 'horizontal'))
            continue
        if passage['leg'] >= len(events):
            continue
        event = events[passage['leg']]
        if event['landing'] is None:
            continue
        for first, second, offset in zip(passage['faces'], passage['faces'][1:], passage['gates']):
            state = event['jump'] + offset
            timeline.append({'blockId': passage.get('blockId', 'solid:' + str(passage.get('solidIndex'))),
                             'solidIndex': passage.get('solidIndex'), 'leg': passage['leg'],
                             'firstState': state, 'secondState': state + int(consecutive(first, second)),
                             'type': first['axis'] + '->' + second['axis'],
                             'kind': 'vertical' if 'Y' in (first['axis'], second['axis']) else 'horizontal'})
    return sorted(timeline, key=lambda gate: (gate['firstState'], gate['secondState'], gate['blockId'], gate['leg']))


def validate_passages(route):
    # Source-era route files may carry these fields. They no longer restrict avoidance.
    route.pop('passageCaps', None)
    passages = route.setdefault('passages', [])
    if not isinstance(passages, list):
        raise ValueError('Passages must be a list')
    if passages:
        raise NotImplementedError('a route with passages is not supported (deprecated; see '
                                  'docs/design/ROUTE_EVENT_EVALUATION.md)')


def face_clearance(route, leg, offset, face):
    for hit in route.get('contactEvents', []):
        if hit['leg'] == leg and hit['offset'] + 1 == offset and hit['axis'] == face['axis'] \
                and hit['plane'] == face['plane'] and hit['direction'] == -face['direction']:
            return 0.
    return SOLVER_MARGIN
