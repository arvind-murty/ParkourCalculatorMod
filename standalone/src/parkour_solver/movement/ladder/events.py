from parkour_solver.movement.units import movement_program, compile_units, profile_program, overlay_program


def validate_ladder_events(route):
    entries = route.setdefault('ladderEvents', [])
    if not isinstance(entries, list):
        raise ValueError('ladderEvents must be a list')
    if entries:
        raise NotImplementedError('a route with ladder events is not supported (deprecated; see '
                                  'docs/design/ROUTE_EVENT_EVALUATION.md)')
    route['movementUnits'] = []
    for leg, ticks in enumerate(route['airtimes']):
        profiles = route.get('verticalProfiles', [])
        profile = profiles[leg] if leg < len(profiles) else {}
        templates = profile.get('generatedUnits', profile.get('movementUnits'))
        if templates is None and (profile.get('caseEvents') or profile.get('contactEvents')):
            templates = profile_program(profile)
        if profile.get('composition') == 'movement_program':
            units = templates
        else:
            units = movement_program(ticks, [])
            if templates is not None:
                compile_units(ticks, templates)
                units = overlay_program(units, [u for u in templates if not u['type'].startswith('ladder_')])
        compiled = compile_units(ticks, units)
        for unit in units:
            for field, mask in [('jumpInputs', 'jump'), ('groundedInputs', 'grounded'), ('sneakInputs', 'sneak')]:
                if field in unit and mask in profile:
                    expected_inputs = [t for t in range(unit['start'], unit['end']) if profile[mask][t]]
                    if unit[field] != expected_inputs:
                        raise ValueError('Movement unit controls disagree with scalar profile')
        if compiled['ladderTicks'] != [False] * (ticks + 1):
            raise ValueError('Movement units disagree with ladder occupancy')
        route['movementUnits'].append(units)
