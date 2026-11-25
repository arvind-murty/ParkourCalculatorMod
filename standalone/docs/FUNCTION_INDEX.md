# Production function index

Generated from the current installed-source tree by `python -m tools.docs_index`.
Line numbers are a snapshot; symbol names are the stable lookup keys. Private helpers remain private.

## bridge/compiler.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `open_compiler` | [10](../src/parkour_solver/bridge/compiler.py#L10) | function |
| `coefficient_request` | [19](../src/parkour_solver/bridge/compiler.py#L19) | function |
| `JavaCompiler` | [30](../src/parkour_solver/bridge/compiler.py#L30) | class |
| `JavaCompiler.__init__` | [34](../src/parkour_solver/bridge/compiler.py#L34) | function |
| `JavaCompiler._start` | [42](../src/parkour_solver/bridge/compiler.py#L42) | function |
| `JavaCompiler._errors` | [49](../src/parkour_solver/bridge/compiler.py#L49) | function |
| `JavaCompiler.compile` | [57](../src/parkour_solver/bridge/compiler.py#L57) | function |
| `JavaCompiler.provenance` | [60](../src/parkour_solver/bridge/compiler.py#L60) | function |
| `JavaCompiler.derive_footprints` | [63](../src/parkour_solver/bridge/compiler.py#L63) | function |
| `JavaCompiler.derive_standing_footprints` | [66](../src/parkour_solver/bridge/compiler.py#L66) | function |
| `JavaCompiler.check_scene` | [69](../src/parkour_solver/bridge/compiler.py#L69) | function |
| `JavaCompiler._exchange` | [75](../src/parkour_solver/bridge/compiler.py#L75) | function |
| `JavaCompiler.close` | [105](../src/parkour_solver/bridge/compiler.py#L105) | function |
| `JavaCompiler.__enter__` | [117](../src/parkour_solver/bridge/compiler.py#L117) | function |
| `JavaCompiler.__exit__` | [120](../src/parkour_solver/bridge/compiler.py#L120) | function |

## bridge/counting.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `CountingCompiler` | [6](../src/parkour_solver/bridge/counting.py#L6) | class |
| `CountingCompiler.__init__` | [7](../src/parkour_solver/bridge/counting.py#L7) | function |
| `CountingCompiler.__getattr__` | [12](../src/parkour_solver/bridge/counting.py#L12) | function |
| `CountingCompiler.summary` | [28](../src/parkour_solver/bridge/counting.py#L28) | function |

## bridge/python_compiler.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `PythonCompiler` | [18](../src/parkour_solver/bridge/python_compiler.py#L18) | class |
| `PythonCompiler.__init__` | [22](../src/parkour_solver/bridge/python_compiler.py#L22) | function |
| `PythonCompiler.compile` | [26](../src/parkour_solver/bridge/python_compiler.py#L26) | function |
| `PythonCompiler.derive_footprints` | [29](../src/parkour_solver/bridge/python_compiler.py#L29) | function |
| `PythonCompiler.derive_standing_footprints` | [32](../src/parkour_solver/bridge/python_compiler.py#L32) | function |
| `PythonCompiler.check_scene` | [35](../src/parkour_solver/bridge/python_compiler.py#L35) | function |
| `PythonCompiler._exchange` | [41](../src/parkour_solver/bridge/python_compiler.py#L41) | function |
| `PythonCompiler.provenance` | [61](../src/parkour_solver/bridge/python_compiler.py#L61) | function |
| `PythonCompiler.close` | [65](../src/parkour_solver/bridge/python_compiler.py#L65) | function |
| `PythonCompiler.__enter__` | [68](../src/parkour_solver/bridge/python_compiler.py#L68) | function |
| `PythonCompiler.__exit__` | [71](../src/parkour_solver/bridge/python_compiler.py#L71) | function |

## canonical.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `digest` | [11](../src/parkour_solver/canonical.py#L11) | function |

## cli/numerical.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `read_json` | [17](../src/parkour_solver/cli/numerical.py#L17) | function |
| `write_json` | [24](../src/parkour_solver/cli/numerical.py#L24) | function |
| `main` | [39](../src/parkour_solver/cli/numerical.py#L39) | function |

## cli/solve.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `main` | [18](../src/parkour_solver/cli/solve.py#L18) | function |

## constraints/avoidance.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `consecutive` | [11](../src/parkour_solver/constraints/avoidance.py#L11) | function |
| `phase_states` | [15](../src/parkour_solver/constraints/avoidance.py#L15) | function |
| `outside` | [24](../src/parkour_solver/constraints/avoidance.py#L24) | function |
| `passage_kind` | [28](../src/parkour_solver/constraints/avoidance.py#L28) | function |
| `blockage_counts` | [33](../src/parkour_solver/constraints/avoidance.py#L33) | function |
| `block_key` | [38](../src/parkour_solver/constraints/avoidance.py#L38) | function |
| `blockage_usage` | [42](../src/parkour_solver/constraints/avoidance.py#L42) | function |
| `gate_timeline` | [51](../src/parkour_solver/constraints/avoidance.py#L51) | function |
| `intervals` | [83](../src/parkour_solver/constraints/avoidance.py#L83) | function |
| `validate_passages` | [97](../src/parkour_solver/constraints/avoidance.py#L97) | function |
| `face_clearance` | [124](../src/parkour_solver/constraints/avoidance.py#L124) | function |
| `compile_passages` | [137](../src/parkour_solver/constraints/avoidance.py#L137) | function |
| `passage_y_valid` | [160](../src/parkour_solver/constraints/avoidance.py#L160) | function |

## constraints/contacts.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `exposed_tops` | [9](../src/parkour_solver/constraints/contacts.py#L9) | function |
| `floor_checks` | [18](../src/parkour_solver/constraints/contacts.py#L18) | function |
| `walk_off_faces` | [63](../src/parkour_solver/constraints/contacts.py#L63) | function |
| `contact_conflicts` | [162](../src/parkour_solver/constraints/contacts.py#L162) | function |
| `avoid_contact_rows` | [173](../src/parkour_solver/constraints/contacts.py#L173) | function |

## constraints/encounters.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `canonical_rows` | [20](../src/parkour_solver/constraints/encounters.py#L20) | function |
| `rows_entailed` | [31](../src/parkour_solver/constraints/encounters.py#L31) | function |
| `landing_segments` | [46](../src/parkour_solver/constraints/encounters.py#L46) | function |
| `settled_through` | [57](../src/parkour_solver/constraints/encounters.py#L57) | function |
| `region` | [67](../src/parkour_solver/constraints/encounters.py#L67) | function |
| `same` | [71](../src/parkour_solver/constraints/encounters.py#L71) | function |
| `satisfied` | [79](../src/parkour_solver/constraints/encounters.py#L79) | function |
| `reaches` | [84](../src/parkour_solver/constraints/encounters.py#L84) | function |
| `side_dict` | [89](../src/parkour_solver/constraints/encounters.py#L89) | function |
| `vertical_side` | [99](../src/parkour_solver/constraints/encounters.py#L99) | function |
| `support_region` | [106](../src/parkour_solver/constraints/encounters.py#L106) | function |
| `prepare_encounter` | [121](../src/parkour_solver/constraints/encounters.py#L121) | function |
| `json_key` | [226](../src/parkour_solver/constraints/encounters.py#L226) | function |
| `_continuation` | [230](../src/parkour_solver/constraints/encounters.py#L230) | function |
| `describe` | [249](../src/parkour_solver/constraints/encounters.py#L249) | function |
| `encounter_option` | [282](../src/parkour_solver/constraints/encounters.py#L282) | function |

## constraints/hit_events.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `validate_hits` | [9](../src/parkour_solver/constraints/hit_events.py#L9) | function |
| `compile_hits` | [64](../src/parkour_solver/constraints/hit_events.py#L64) | function |
| `wall_hit_options` | [108](../src/parkour_solver/constraints/hit_events.py#L108) | function |
| `float_height` | [143](../src/parkour_solver/constraints/hit_events.py#L143) | function |
| `hit_seed` | [148](../src/parkour_solver/constraints/hit_events.py#L148) | function |

## constraints/variants.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `check_generation` | [20](../src/parkour_solver/constraints/variants.py#L20) | function |
| `ConstraintVariants` | [30](../src/parkour_solver/constraints/variants.py#L30) | class |
| `ConstraintVariants.for_plan` | [32](../src/parkour_solver/constraints/variants.py#L32) | function |
| `ConstraintVariants.__init__` | [60](../src/parkour_solver/constraints/variants.py#L60) | function |
| `ConstraintVariants.conflict_driven` | [146](../src/parkour_solver/constraints/variants.py#L146) | function |
| `ConstraintVariants.obstacle_key` | [149](../src/parkour_solver/constraints/variants.py#L149) | function |
| `ConstraintVariants.with_obstacles` | [157](../src/parkour_solver/constraints/variants.py#L157) | function |
| `ConstraintVariants.metric` | [161](../src/parkour_solver/constraints/variants.py#L161) | function |
| `ConstraintVariants.coordinate` | [165](../src/parkour_solver/constraints/variants.py#L165) | function |
| `ConstraintVariants.check` | [170](../src/parkour_solver/constraints/variants.py#L170) | function |
| `ConstraintVariants.face_row` | [173](../src/parkour_solver/constraints/variants.py#L173) | function |
| `ConstraintVariants.effective_key` | [178](../src/parkour_solver/constraints/variants.py#L178) | function |
| `ConstraintVariants.analyze` | [190](../src/parkour_solver/constraints/variants.py#L190) | function |
| `ConstraintVariants.excluded` | [208](../src/parkour_solver/constraints/variants.py#L208) | function |
| `ConstraintVariants.prepare_item` | [215](../src/parkour_solver/constraints/variants.py#L215) | function |
| `ConstraintVariants.option` | [237](../src/parkour_solver/constraints/variants.py#L237) | function |
| `ConstraintVariants.__iter__` | [247](../src/parkour_solver/constraints/variants.py#L247) | function |
| `ConstraintVariants.__next__` | [250](../src/parkour_solver/constraints/variants.py#L250) | function |
| `ConstraintVariants.choose_item` | [258](../src/parkour_solver/constraints/variants.py#L258) | function |
| `ConstraintVariants.branch_choice` | [286](../src/parkour_solver/constraints/variants.py#L286) | function |
| `ConstraintVariants._next_variant` | [304](../src/parkour_solver/constraints/variants.py#L304) | function |

## io/capture.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `cell` | [15](../src/parkour_solver/io/capture.py#L15) | function |
| `attach_capture` | [19](../src/parkour_solver/io/capture.py#L19) | function |

## io/checkpoint_store.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `StoredValue` | [21](../src/parkour_solver/io/checkpoint_store.py#L21) | class |
| `StoredValue.__init__` | [22](../src/parkour_solver/io/checkpoint_store.py#L22) | function |
| `_json` | [26](../src/parkour_solver/io/checkpoint_store.py#L26) | function |
| `_atomic_json` | [30](../src/parkour_solver/io/checkpoint_store.py#L30) | function |
| `CheckpointStore` | [37](../src/parkour_solver/io/checkpoint_store.py#L37) | class |
| `CheckpointStore.__init__` | [45](../src/parkour_solver/io/checkpoint_store.py#L45) | function |
| `CheckpointStore.__enter__` | [72](../src/parkour_solver/io/checkpoint_store.py#L72) | function |
| `CheckpointStore.__exit__` | [75](../src/parkour_solver/io/checkpoint_store.py#L75) | function |
| `CheckpointStore.close` | [78](../src/parkour_solver/io/checkpoint_store.py#L78) | function |
| `CheckpointStore.save` | [84](../src/parkour_solver/io/checkpoint_store.py#L84) | function |
| `CheckpointStore.archive` | [89](../src/parkour_solver/io/checkpoint_store.py#L89) | function |
| `CheckpointStore.publish` | [195](../src/parkour_solver/io/checkpoint_store.py#L195) | function |
| `CheckpointStore.patch` | [205](../src/parkour_solver/io/checkpoint_store.py#L205) | function |
| `CheckpointStore.compact` | [222](../src/parkour_solver/io/checkpoint_store.py#L222) | function |
| `read_report` | [260](../src/parkour_solver/io/checkpoint_store.py#L260) | function |
| `main` | [320](../src/parkour_solver/io/checkpoint_store.py#L320) | function |

## io/provenance.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `source_hashes` | [6](../src/parkour_solver/io/provenance.py#L6) | function |
| `source_revision` | [12](../src/parkour_solver/io/provenance.py#L12) | function |

## io/reports.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `save` | [6](../src/parkour_solver/io/reports.py#L6) | function |

## io/search_checkpoint.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_NativeState` | [16](../src/parkour_solver/io/search_checkpoint.py#L16) | class |
| `_NativeState.__init__` | [18](../src/parkour_solver/io/search_checkpoint.py#L18) | function |
| `_NativeState.checkpoint_encode` | [21](../src/parkour_solver/io/search_checkpoint.py#L21) | function |
| `SearchCheckpoint` | [25](../src/parkour_solver/io/search_checkpoint.py#L25) | class |
| `SearchCheckpoint.__init__` | [26](../src/parkour_solver/io/search_checkpoint.py#L26) | function |
| `SearchCheckpoint.native_saver` | [36](../src/parkour_solver/io/search_checkpoint.py#L36) | function |
| `SearchCheckpoint.native_final` | [47](../src/parkour_solver/io/search_checkpoint.py#L47) | function |
| `SearchCheckpoint.sync` | [51](../src/parkour_solver/io/search_checkpoint.py#L51) | function |
| `SearchCheckpoint.state` | [56](../src/parkour_solver/io/search_checkpoint.py#L56) | function |
| `SearchCheckpoint.freeze` | [80](../src/parkour_solver/io/search_checkpoint.py#L80) | function |
| `SearchCheckpoint.__call__` | [86](../src/parkour_solver/io/search_checkpoint.py#L86) | function |
| `SearchCheckpoint.begin_repair` | [111](../src/parkour_solver/io/search_checkpoint.py#L111) | function |
| `SearchCheckpoint.repair_progress` | [114](../src/parkour_solver/io/search_checkpoint.py#L114) | function |
| `SearchCheckpoint.finish` | [137](../src/parkour_solver/io/search_checkpoint.py#L137) | function |

## movement/cases.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `outside_row` | [16](../src/parkour_solver/movement/cases.py#L16) | function |
| `tangent_rows` | [22](../src/parkour_solver/movement/cases.py#L22) | function |
| `_faces` | [28](../src/parkour_solver/movement/cases.py#L28) | function |
| `_height` | [33](../src/parkour_solver/movement/cases.py#L33) | function |
| `exposed_side` | [39](../src/parkour_solver/movement/cases.py#L39) | function |
| `convex_corner` | [48](../src/parkour_solver/movement/cases.py#L48) | function |
| `top_choices` | [57](../src/parkour_solver/movement/cases.py#L57) | function |
| `ceiling_clearances` | [70](../src/parkour_solver/movement/cases.py#L70) | function |
| `side_run` | [101](../src/parkour_solver/movement/cases.py#L101) | function |
| `corner_rows` | [117](../src/parkour_solver/movement/cases.py#L117) | function |
| `corner_ledges` | [129](../src/parkour_solver/movement/cases.py#L129) | function |
| `case_profile` | [142](../src/parkour_solver/movement/cases.py#L142) | function |
| `entry_possible` | [175](../src/parkour_solver/movement/cases.py#L175) | function |

## movement/ceiling_generation.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `grind_options` | [8](../src/parkour_solver/movement/ceiling_generation.py#L8) | function |
| `CeilingGenerator` | [45](../src/parkour_solver/movement/ceiling_generation.py#L45) | class |
| `CeilingGenerator.generate` | [46](../src/parkour_solver/movement/ceiling_generation.py#L46) | function |
| `open_ceiling_choices` | [49](../src/parkour_solver/movement/ceiling_generation.py#L49) | function |

## movement/ceiling_profiles.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `ceiling_options` | [6](../src/parkour_solver/movement/ceiling_profiles.py#L6) | function |
| `ceiling_contact` | [15](../src/parkour_solver/movement/ceiling_profiles.py#L15) | function |
| `ceiling_opportunities` | [20](../src/parkour_solver/movement/ceiling_profiles.py#L20) | function |
| `ceiling_sequence` | [32](../src/parkour_solver/movement/ceiling_profiles.py#L32) | function |

## movement/contact_combinations.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `merge_contacts` | [11](../src/parkour_solver/movement/contact_combinations.py#L11) | function |
| `validate_contact_events` | [29](../src/parkour_solver/movement/contact_combinations.py#L29) | function |
| `expanded_face` | [85](../src/parkour_solver/movement/contact_combinations.py#L85) | function |
| `scene_contact_options` | [92](../src/parkour_solver/movement/contact_combinations.py#L92) | function |
| `top_faces` | [100](../src/parkour_solver/movement/contact_combinations.py#L100) | function |
| `solid_owners` | [105](../src/parkour_solver/movement/contact_combinations.py#L105) | function |
| `face_name` | [113](../src/parkour_solver/movement/contact_combinations.py#L113) | function |
| `face_owners` | [119](../src/parkour_solver/movement/contact_combinations.py#L119) | function |
| `contact_event` | [131](../src/parkour_solver/movement/contact_combinations.py#L131) | function |
| `region_choices` | [137](../src/parkour_solver/movement/contact_combinations.py#L137) | function |
| `reachable_option` | [147](../src/parkour_solver/movement/contact_combinations.py#L147) | function |
| `bounding_region` | [158](../src/parkour_solver/movement/contact_combinations.py#L158) | function |
| `wall_heights` | [162](../src/parkour_solver/movement/contact_combinations.py#L162) | function |
| `region_offset` | [167](../src/parkour_solver/movement/contact_combinations.py#L167) | function |
| `finite_rows` | [172](../src/parkour_solver/movement/contact_combinations.py#L172) | function |
| `compile_contact_events` | [178](../src/parkour_solver/movement/contact_combinations.py#L178) | function |
| `contact_combinations` | [208](../src/parkour_solver/movement/contact_combinations.py#L208) | function |

## movement/contact_profiles.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `contact_profile` | [9](../src/parkour_solver/movement/contact_profiles.py#L9) | function |
| `contact_opportunities` | [58](../src/parkour_solver/movement/contact_profiles.py#L58) | function |
| `generate_contact_profiles` | [79](../src/parkour_solver/movement/contact_profiles.py#L79) | function |

## movement/contacts.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `contact_signature` | [14](../src/parkour_solver/movement/contacts.py#L14) | function |
| `interleave_families` | [20](../src/parkour_solver/movement/contacts.py#L20) | function |
| `contact_variants` | [36](../src/parkour_solver/movement/contacts.py#L36) | function |
| `mixed_schedule_pool` | [124](../src/parkour_solver/movement/contacts.py#L124) | function |
| `program_seed` | [179](../src/parkour_solver/movement/contacts.py#L179) | function |

## movement/generation.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `register_movement_type` | [10](../src/parkour_solver/movement/generation.py#L10) | function |
| `_native` | [25](../src/parkour_solver/movement/generation.py#L25) | function |
| `_unit_context` | [31](../src/parkour_solver/movement/generation.py#L31) | function |
| `_shares_geometry` | [35](../src/parkour_solver/movement/generation.py#L35) | function |
| `generate_choices` | [41](../src/parkour_solver/movement/generation.py#L41) | function |
| `propose_choices` | [61](../src/parkour_solver/movement/generation.py#L61) | function |
| `assess_proposal` | [86](../src/parkour_solver/movement/generation.py#L86) | function |
| `_unit` | [97](../src/parkour_solver/movement/generation.py#L97) | function |
| `NormalGenerator` | [105](../src/parkour_solver/movement/generation.py#L105) | class |
| `NormalGenerator.sneak_inputs` | [106](../src/parkour_solver/movement/generation.py#L106) | function |
| `NormalGenerator.generate` | [109](../src/parkour_solver/movement/generation.py#L109) | function |
| `LadderFallGenerator` | [120](../src/parkour_solver/movement/generation.py#L120) | class |
| `LadderFallGenerator.sneak_inputs` | [121](../src/parkour_solver/movement/generation.py#L121) | function |
| `LadderFallGenerator.generate` | [124](../src/parkour_solver/movement/generation.py#L124) | function |
| `LadderClimbGenerator` | [138](../src/parkour_solver/movement/generation.py#L138) | class |
| `LadderClimbGenerator.sneak_inputs` | [139](../src/parkour_solver/movement/generation.py#L139) | function |
| `LadderClimbGenerator._choice` | [142](../src/parkour_solver/movement/generation.py#L142) | function |
| `LadderClimbGenerator.generate` | [164](../src/parkour_solver/movement/generation.py#L164) | function |
| `generate_unit_programs` | [194](../src/parkour_solver/movement/generation.py#L194) | function |
| `materialize_generated_units` | [223](../src/parkour_solver/movement/generation.py#L223) | function |
| `sneak_domain` | [238](../src/parkour_solver/movement/generation.py#L238) | function |

## movement/ladder/ceiling.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_unit_at` | [7](../src/parkour_solver/movement/ladder/ceiling.py#L7) | function |
| `own_ceiling_contacts` | [11](../src/parkour_solver/movement/ladder/ceiling.py#L11) | function |
| `own_schedule_ceilings` | [48](../src/parkour_solver/movement/ladder/ceiling.py#L48) | function |
| `predict_ceiling_sequences` | [66](../src/parkour_solver/movement/ladder/ceiling.py#L66) | function |

## movement/ladder/contacts.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `climb_contacts` | [12](../src/parkour_solver/movement/ladder/contacts.py#L12) | function |
| `with_contacts` | [32](../src/parkour_solver/movement/ladder/contacts.py#L32) | function |
| `mixed_ladder_schedules` | [78](../src/parkour_solver/movement/ladder/contacts.py#L78) | function |

## movement/ladder/episodes.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `compose_ladder_episodes` | [11](../src/parkour_solver/movement/ladder/episodes.py#L11) | function |

## movement/ladder/events.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `validate_ladder_events` | [6](../src/parkour_solver/movement/ladder/events.py#L6) | function |
| `compile_ladder_events` | [57](../src/parkour_solver/movement/ladder/events.py#L57) | function |

## movement/ladder/generation.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `ladder_choices` | [9](../src/parkour_solver/movement/ladder/generation.py#L9) | function |
| `ladder_event_choice` | [98](../src/parkour_solver/movement/ladder/generation.py#L98) | function |

## movement/ladder/schedules.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `climb_variants` | [13](../src/parkour_solver/movement/ladder/schedules.py#L13) | function |
| `sneak_patterns` | [32](../src/parkour_solver/movement/ladder/schedules.py#L32) | function |
| `prepare_ladder_request` | [68](../src/parkour_solver/movement/ladder/schedules.py#L68) | function |
| `_round_robin` | [150](../src/parkour_solver/movement/ladder/schedules.py#L150) | function |
| `_context_skeletons` | [162](../src/parkour_solver/movement/ladder/schedules.py#L162) | function |
| `_mask_work` | [174](../src/parkour_solver/movement/ladder/schedules.py#L174) | function |
| `generate_ladder_schedules` | [244](../src/parkour_solver/movement/ladder/schedules.py#L244) | function |

## movement/ladder/settings.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `ladder_settings` | [6](../src/parkour_solver/movement/ladder/settings.py#L6) | function |

## movement/ladder/transfers.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `episode_from_event` | [13](../src/parkour_solver/movement/ladder/transfers.py#L13) | function |
| `open_program` | [33](../src/parkour_solver/movement/ladder/transfers.py#L33) | function |
| `recompose` | [46](../src/parkour_solver/movement/ladder/transfers.py#L46) | function |
| `append_ladder_programs` | [59](../src/parkour_solver/movement/ladder/transfers.py#L59) | function |
| `finish_programs` | [154](../src/parkour_solver/movement/ladder/transfers.py#L154) | function |
| `iter_chain_programs` | [189](../src/parkour_solver/movement/ladder/transfers.py#L189) | function |
| `chain_programs` | [263](../src/parkour_solver/movement/ladder/transfers.py#L263) | function |
| `transfer_programs` | [270](../src/parkour_solver/movement/ladder/transfers.py#L270) | function |

## movement/normal.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `replay` | [8](../src/parkour_solver/movement/normal.py#L8) | function |
| `approaches` | [24](../src/parkour_solver/movement/normal.py#L24) | function |
| `first_descent` | [33](../src/parkour_solver/movement/normal.py#L33) | function |
| `choice_approaches` | [47](../src/parkour_solver/movement/normal.py#L47) | function |
| `event_choice` | [54](../src/parkour_solver/movement/normal.py#L54) | function |
| `named_choice` | [66](../src/parkour_solver/movement/normal.py#L66) | function |
| `feet_allowed` | [77](../src/parkour_solver/movement/normal.py#L77) | function |
| `normal_choices` | [83](../src/parkour_solver/movement/normal.py#L83) | function |

## movement/profiles.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `ordinary_jump_profile` | [5](../src/parkour_solver/movement/profiles.py#L5) | function |
| `_flight_profile` | [9](../src/parkour_solver/movement/profiles.py#L9) | function |

## movement/program.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `scalar_initial` | [12](../src/parkour_solver/movement/program.py#L12) | function |
| `empty_program` | [22](../src/parkour_solver/movement/program.py#L22) | function |
| `boundary_state` | [37](../src/parkour_solver/movement/program.py#L37) | function |
| `profile_from_trace` | [47](../src/parkour_solver/movement/program.py#L47) | function |
| `_profile` | [54](../src/parkour_solver/movement/program.py#L54) | function |
| `movement_choice` | [70](../src/parkour_solver/movement/program.py#L70) | function |
| `_contacts` | [87](../src/parkour_solver/movement/program.py#L87) | function |
| `_shift_event` | [92](../src/parkour_solver/movement/program.py#L92) | function |
| `_events` | [109](../src/parkour_solver/movement/program.py#L109) | function |
| `append_choice` | [135](../src/parkour_solver/movement/program.py#L135) | function |
| `_extend` | [169](../src/parkour_solver/movement/program.py#L169) | function |
| `_rebuild` | [221](../src/parkour_solver/movement/program.py#L221) | function |
| `truncate_program` | [289](../src/parkour_solver/movement/program.py#L289) | function |
| `_canonical` | [350](../src/parkour_solver/movement/program.py#L350) | function |
| `_chain` | [354](../src/parkour_solver/movement/program.py#L354) | function |
| `prefix_chain` | [390](../src/parkour_solver/movement/program.py#L390) | function |
| `_remember` | [401](../src/parkour_solver/movement/program.py#L401) | function |
| `program_physics_key` | [408](../src/parkour_solver/movement/program.py#L408) | function |
| `program_search_key` | [419](../src/parkour_solver/movement/program.py#L419) | function |
| `compile_program` | [428](../src/parkour_solver/movement/program.py#L428) | function |

## movement/settings.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `movement_settings` | [6](../src/parkour_solver/movement/settings.py#L6) | function |

## movement/stepping.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `box_for` | [8](../src/parkour_solver/movement/stepping.py#L8) | function |
| `SteppingGenerator` | [12](../src/parkour_solver/movement/stepping.py#L12) | class |
| `SteppingGenerator.generate` | [13](../src/parkour_solver/movement/stepping.py#L13) | function |
| `_sequence_allowed` | [16](../src/parkour_solver/movement/stepping.py#L16) | function |
| `_fresh` | [27](../src/parkour_solver/movement/stepping.py#L27) | function |
| `_satisfies` | [37](../src/parkour_solver/movement/stepping.py#L37) | function |
| `side_variants` | [42](../src/parkour_solver/movement/stepping.py#L42) | function |
| `open_stepping_choices` | [66](../src/parkour_solver/movement/stepping.py#L66) | function |
| `_open_flight_cases` | [157](../src/parkour_solver/movement/stepping.py#L157) | function |

## movement/units.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_native` | [10](../src/parkour_solver/movement/units.py#L10) | function |
| `movement_unit` | [16](../src/parkour_solver/movement/units.py#L16) | function |
| `ladder_units` | [24](../src/parkour_solver/movement/units.py#L24) | function |
| `movement_program` | [61](../src/parkour_solver/movement/units.py#L61) | function |
| `compile_units` | [115](../src/parkour_solver/movement/units.py#L115) | function |
| `shifted_unit` | [144](../src/parkour_solver/movement/units.py#L144) | function |
| `profile_program` | [158](../src/parkour_solver/movement/units.py#L158) | function |
| `overlay_program` | [183](../src/parkour_solver/movement/units.py#L183) | function |
| `exit_matches` | [214](../src/parkour_solver/movement/units.py#L214) | function |

## movement/vertical_profiles.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_flags` | [7](../src/parkour_solver/movement/vertical_profiles.py#L7) | function |
| `trace_ladder_schedule` | [15](../src/parkour_solver/movement/vertical_profiles.py#L15) | function |

## native_core.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `load` | [11](../src/parkour_solver/native_core.py#L11) | function |
| `from_environment` | [20](../src/parkour_solver/native_core.py#L20) | function |

## numerics/builders.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `waypoint_seed` | [7](../src/parkour_solver/numerics/builders.py#L7) | function |
| `ladder_waypoints` | [24](../src/parkour_solver/numerics/builders.py#L24) | function |
| `numerical_problem` | [76](../src/parkour_solver/numerics/builders.py#L76) | function |

## numerics/constraints.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `reduce_walls` | [4](../src/parkour_solver/numerics/constraints.py#L4) | function |

## numerics/continuation.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `Incumbent` | [10](../src/parkour_solver/numerics/continuation.py#L10) | class |
| `Incumbent.__init__` | [11](../src/parkour_solver/numerics/continuation.py#L11) | function |
| `Incumbent.consider` | [16](../src/parkour_solver/numerics/continuation.py#L16) | function |
| `Incumbent.pattern` | [29](../src/parkour_solver/numerics/continuation.py#L29) | function |
| `run` | [35](../src/parkour_solver/numerics/continuation.py#L35) | function |

## numerics/disk.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_native` | [40](../src/parkour_solver/numerics/disk.py#L40) | function |
| `spec` | [49](../src/parkour_solver/numerics/disk.py#L49) | function |
| `clear_decided` | [78](../src/parkour_solver/numerics/disk.py#L78) | function |
| `stats` | [83](../src/parkour_solver/numerics/disk.py#L83) | function |
| `solve` | [91](../src/parkour_solver/numerics/disk.py#L91) | function |
| `decide` | [112](../src/parkour_solver/numerics/disk.py#L112) | function |
| `screen` | [126](../src/parkour_solver/numerics/disk.py#L126) | function |
| `deficits` | [139](../src/parkour_solver/numerics/disk.py#L139) | function |
| `ipopt_seed` | [146](../src/parkour_solver/numerics/disk.py#L146) | function |
| `alarm_ticks` | [161](../src/parkour_solver/numerics/disk.py#L161) | function |
| `RelaxedDispatch` | [172](../src/parkour_solver/numerics/disk.py#L172) | class |
| `RelaxedDispatch.__init__` | [188](../src/parkour_solver/numerics/disk.py#L188) | function |
| `RelaxedDispatch.solve` | [194](../src/parkour_solver/numerics/disk.py#L194) | function |
| `RelaxedDispatch.confirmed` | [197](../src/parkour_solver/numerics/disk.py#L197) | function |
| `RelaxedDispatch.full_strength` | [200](../src/parkour_solver/numerics/disk.py#L200) | function |
| `RelaxedDispatch._dispatch` | [203](../src/parkour_solver/numerics/disk.py#L203) | function |
| `RelaxedDispatch.confirm` | [247](../src/parkour_solver/numerics/disk.py#L247) | function |
| `RelaxedDispatch._frame_end` | [287](../src/parkour_solver/numerics/disk.py#L287) | function |
| `_full_strength` | [305](../src/parkour_solver/numerics/disk.py#L305) | function |
| `_result` | [344](../src/parkour_solver/numerics/disk.py#L344) | function |
| `_attempt` | [360](../src/parkour_solver/numerics/disk.py#L360) | function |
| `_build` | [369](../src/parkour_solver/numerics/disk.py#L369) | function |
| `_run` | [475](../src/parkour_solver/numerics/disk.py#L475) | function |
| `_cost` | [495](../src/parkour_solver/numerics/disk.py#L495) | function |

## numerics/model.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_native` | [7](../src/parkour_solver/numerics/model.py#L7) | function |
| `prepare` | [13](../src/parkour_solver/numerics/model.py#L13) | function |
| `fingerprint` | [204](../src/parkour_solver/numerics/model.py#L204) | function |

## numerics/post_alarm.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_Stop` | [31](../src/parkour_solver/numerics/post_alarm.py#L31) | class |
| `_Node` | [35](../src/parkour_solver/numerics/post_alarm.py#L35) | class |
| `_Node.__init__` | [37](../src/parkour_solver/numerics/post_alarm.py#L37) | function |
| `_Node.step` | [57](../src/parkour_solver/numerics/post_alarm.py#L57) | function |
| `_Pipeline` | [75](../src/parkour_solver/numerics/post_alarm.py#L75) | class |
| `_Pipeline.__init__` | [76](../src/parkour_solver/numerics/post_alarm.py#L76) | function |
| `_Pipeline.check` | [89](../src/parkour_solver/numerics/post_alarm.py#L89) | function |
| `_Pipeline.decide` | [95](../src/parkour_solver/numerics/post_alarm.py#L95) | function |
| `_Pipeline.better` | [104](../src/parkour_solver/numerics/post_alarm.py#L104) | function |
| `_Pipeline.accept` | [107](../src/parkour_solver/numerics/post_alarm.py#L107) | function |
| `_Pipeline.push` | [115](../src/parkour_solver/numerics/post_alarm.py#L115) | function |
| `_Pipeline.quadrant` | [152](../src/parkour_solver/numerics/post_alarm.py#L152) | function |
| `_Pipeline.probes` | [173](../src/parkour_solver/numerics/post_alarm.py#L173) | function |
| `_Pipeline.race` | [189](../src/parkour_solver/numerics/post_alarm.py#L189) | function |
| `_Pipeline.answer` | [229](../src/parkour_solver/numerics/post_alarm.py#L229) | function |
| `run` | [265](../src/parkour_solver/numerics/post_alarm.py#L265) | function |
| `facings` | [292](../src/parkour_solver/numerics/post_alarm.py#L292) | function |
| `sector_cuts` | [297](../src/parkour_solver/numerics/post_alarm.py#L297) | function |
| `sector_children` | [303](../src/parkour_solver/numerics/post_alarm.py#L303) | function |

## numerics/solver.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_command` | [19](../src/parkour_solver/numerics/solver.py#L19) | function |
| `solve` | [27](../src/parkour_solver/numerics/solver.py#L27) | function |

## numerics/worker.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `send` | [22](../src/parkour_solver/numerics/worker.py#L22) | function |
| `forward` | [27](../src/parkour_solver/numerics/worker.py#L27) | function |
| `Monitor` | [58](../src/parkour_solver/numerics/worker.py#L58) | class |
| `Monitor.__init__` | [59](../src/parkour_solver/numerics/worker.py#L59) | function |
| `Monitor.get_n_in` | [70](../src/parkour_solver/numerics/worker.py#L70) | function |
| `Monitor.get_n_out` | [73](../src/parkour_solver/numerics/worker.py#L73) | function |
| `Monitor.get_name_in` | [76](../src/parkour_solver/numerics/worker.py#L76) | function |
| `Monitor.get_name_out` | [79](../src/parkour_solver/numerics/worker.py#L79) | function |
| `Monitor.get_sparsity_in` | [82](../src/parkour_solver/numerics/worker.py#L82) | function |
| `Monitor.record` | [90](../src/parkour_solver/numerics/worker.py#L90) | function |
| `Monitor.eval` | [107](../src/parkour_solver/numerics/worker.py#L107) | function |
| `fixed_phase` | [114](../src/parkour_solver/numerics/worker.py#L114) | function |
| `phase` | [246](../src/parkour_solver/numerics/worker.py#L246) | function |
| `main` | [297](../src/parkour_solver/numerics/worker.py#L297) | function |

## observability/turns.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `record` | [10](../src/parkour_solver/observability/turns.py#L10) | function |
| `replay` | [32](../src/parkour_solver/observability/turns.py#L32) | function |
| `summary` | [42](../src/parkour_solver/observability/turns.py#L42) | function |

## physics/angles.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `wrap` | [5](../src/parkour_solver/physics/angles.py#L5) | function |

## physics/coefficients.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_flags` | [13](../src/parkour_solver/physics/coefficients.py#L13) | function |
| `_schedule` | [21](../src/parkour_solver/physics/coefficients.py#L21) | function |
| `_policy` | [32](../src/parkour_solver/physics/coefficients.py#L32) | function |
| `shared` | [40](../src/parkour_solver/physics/coefficients.py#L40) | function |
| `legacy_forward_bits` | [104](../src/parkour_solver/physics/coefficients.py#L104) | function |
| `legacy` | [109](../src/parkour_solver/physics/coefficients.py#L109) | function |
| `compile_request` | [129](../src/parkour_solver/physics/coefficients.py#L129) | function |

## physics/vertical.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `f32` | [5](../src/parkour_solver/physics/vertical.py#L5) | function |
| `clamp` | [17](../src/parkour_solver/physics/vertical.py#L17) | function |
| `branch` | [21](../src/parkour_solver/physics/vertical.py#L21) | function |
| `vertical_move` | [25](../src/parkour_solver/physics/vertical.py#L25) | function |
| `vertical_carry` | [37](../src/parkour_solver/physics/vertical.py#L37) | function |
| `vertical_step` | [43](../src/parkour_solver/physics/vertical.py#L43) | function |

## reachability/intervals.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `travel_radii` | [6](../src/parkour_solver/reachability/intervals.py#L6) | function |
| `motion_bound` | [15](../src/parkour_solver/reachability/intervals.py#L15) | function |
| `reachable_envelopes` | [28](../src/parkour_solver/reachability/intervals.py#L28) | function |
| `interaction_reachability` | [142](../src/parkour_solver/reachability/intervals.py#L142) | function |
| `interaction_reachability_many` | [202](../src/parkour_solver/reachability/intervals.py#L202) | function |

## reachability/screen.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `condition_envelopes` | [6](../src/parkour_solver/reachability/screen.py#L6) | function |

## reachability/service.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `interaction_context_key` | [11](../src/parkour_solver/reachability/service.py#L11) | function |
| `analysis_key` | [26](../src/parkour_solver/reachability/service.py#L26) | function |
| `query_interaction` | [32](../src/parkour_solver/reachability/service.py#L32) | function |
| `block_interaction` | [74](../src/parkour_solver/reachability/service.py#L74) | function |
| `interaction_allowed` | [79](../src/parkour_solver/reachability/service.py#L79) | function |
| `bounds_allowed` | [83](../src/parkour_solver/reachability/service.py#L83) | function |
| `behind_decision` | [91](../src/parkour_solver/reachability/service.py#L91) | function |
| `entry_backward` | [118](../src/parkour_solver/reachability/service.py#L118) | function |
| `walk_off_allowed` | [132](../src/parkour_solver/reachability/service.py#L132) | function |
| `candidate_faces` | [140](../src/parkour_solver/reachability/service.py#L140) | function |
| `candidate_option` | [152](../src/parkour_solver/reachability/service.py#L152) | function |
| `face_table` | [160](../src/parkour_solver/reachability/service.py#L160) | function |
| `walk_off_tick` | [228](../src/parkour_solver/reachability/service.py#L228) | function |
| `landing_boxes` | [238](../src/parkour_solver/reachability/service.py#L238) | function |
| `InteractionGate` | [247](../src/parkour_solver/reachability/service.py#L247) | class |
| `InteractionGate.__init__` | [253](../src/parkour_solver/reachability/service.py#L253) | function |
| `InteractionGate.reachable_faces` | [276](../src/parkour_solver/reachability/service.py#L276) | function |
| `InteractionGate._cached` | [291](../src/parkour_solver/reachability/service.py#L291) | function |
| `InteractionGate.prepare` | [304](../src/parkour_solver/reachability/service.py#L304) | function |
| `InteractionGate._prepared` | [316](../src/parkour_solver/reachability/service.py#L316) | function |
| `InteractionGate.analyze_model` | [342](../src/parkour_solver/reachability/service.py#L342) | function |
| `InteractionGate.analyze` | [373](../src/parkour_solver/reachability/service.py#L373) | function |
| `InteractionGate._analysis` | [378](../src/parkour_solver/reachability/service.py#L378) | function |
| `InteractionGate.condition` | [400](../src/parkour_solver/reachability/service.py#L400) | function |
| `InteractionGate.envelopes` | [408](../src/parkour_solver/reachability/service.py#L408) | function |
| `InteractionGate.sequence` | [412](../src/parkour_solver/reachability/service.py#L412) | function |
| `InteractionGate._sequenced` | [424](../src/parkour_solver/reachability/service.py#L424) | function |
| `InteractionGate.check_program` | [443](../src/parkour_solver/reachability/service.py#L443) | function |
| `InteractionGate.relaxation` | [492](../src/parkour_solver/reachability/service.py#L492) | function |
| `InteractionGate.approach` | [510](../src/parkour_solver/reachability/service.py#L510) | function |
| `InteractionGate.query` | [545](../src/parkour_solver/reachability/service.py#L545) | function |
| `InteractionGate.query_many` | [548](../src/parkour_solver/reachability/service.py#L548) | function |
| `InteractionGate.walk_off` | [579](../src/parkour_solver/reachability/service.py#L579) | function |
| `InteractionGate.required` | [595](../src/parkour_solver/reachability/service.py#L595) | function |
| `InteractionGate.context` | [622](../src/parkour_solver/reachability/service.py#L622) | function |
| `InteractionGate.summary` | [625](../src/parkour_solver/reachability/service.py#L625) | function |

## reachability/viability.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `prefix_viability` | [8](../src/parkour_solver/reachability/viability.py#L8) | function |

## scene/geometry.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `thin` | [17](../src/parkour_solver/scene/geometry.py#L17) | function |
| `box_bounds` | [22](../src/parkour_solver/scene/geometry.py#L22) | function |
| `normalize_geometry` | [32](../src/parkour_solver/scene/geometry.py#L32) | function |
| `_ordered` | [99](../src/parkour_solver/scene/geometry.py#L99) | function |
| `_unordered` | [104](../src/parkour_solver/scene/geometry.py#L104) | function |
| `_first` | [108](../src/parkour_solver/scene/geometry.py#L108) | function |
| `support_center_interval` | [126](../src/parkour_solver/scene/geometry.py#L126) | function |
| `route_footprints` | [142](../src/parkour_solver/scene/geometry.py#L142) | function |
| `expanded_box` | [157](../src/parkour_solver/scene/geometry.py#L157) | function |

## scene/ladders.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_native` | [6](../src/parkour_solver/scene/ladders.py#L6) | function |
| `ladder_columns` | [12](../src/parkour_solver/scene/ladders.py#L12) | function |
| `_rectangular_regions` | [38](../src/parkour_solver/scene/ladders.py#L38) | function |
| `ladder_regions` | [62](../src/parkour_solver/scene/ladders.py#L62) | function |
| `region_rectangles` | [91](../src/parkour_solver/scene/ladders.py#L91) | function |
| `region_contains` | [99](../src/parkour_solver/scene/ladders.py#L99) | function |
| `region_axis` | [107](../src/parkour_solver/scene/ladders.py#L107) | function |
| `climb_walls` | [115](../src/parkour_solver/scene/ladders.py#L115) | function |
| `movement_contexts` | [138](../src/parkour_solver/scene/ladders.py#L138) | function |
| `entry_channels` | [149](../src/parkour_solver/scene/ladders.py#L149) | function |
| `outside_row` | [167](../src/parkour_solver/scene/ladders.py#L167) | function |
| `schedule_constraints` | [175](../src/parkour_solver/scene/ladders.py#L175) | function |
| `exit_faces` | [234](../src/parkour_solver/scene/ladders.py#L234) | function |

## scene/normalize.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `prepare_scene` | [9](../src/parkour_solver/scene/normalize.py#L9) | function |

## scene/objectives.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `objective_spec` | [4](../src/parkour_solver/scene/objectives.py#L4) | function |

## scene/route.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_native` | [12](../src/parkour_solver/scene/route.py#L12) | function |
| `prepare_route` | [18](../src/parkour_solver/scene/route.py#L18) | function |
| `supports` | [155](../src/parkour_solver/scene/route.py#L155) | function |
| `center_bounds` | [166](../src/parkour_solver/scene/route.py#L166) | function |
| `row_tick` | [180](../src/parkour_solver/scene/route.py#L180) | function |
| `schedule` | [184](../src/parkour_solver/scene/route.py#L184) | function |
| `initial_guess` | [352](../src/parkour_solver/scene/route.py#L352) | function |
| `derive_footprints` | [381](../src/parkour_solver/scene/route.py#L381) | function |

## scene/static_collision.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_number` | [20](../src/parkour_solver/scene/static_collision.py#L20) | function |
| `_box` | [26](../src/parkour_solver/scene/static_collision.py#L26) | function |
| `_cell` | [35](../src/parkour_solver/scene/static_collision.py#L35) | function |
| `_contains` | [44](../src/parkour_solver/scene/static_collision.py#L44) | function |
| `_offset` | [49](../src/parkour_solver/scene/static_collision.py#L49) | function |
| `_sweep` | [53](../src/parkour_solver/scene/static_collision.py#L53) | function |
| `_center` | [58](../src/parkour_solver/scene/static_collision.py#L58) | function |
| `_clip` | [62](../src/parkour_solver/scene/static_collision.py#L62) | function |
| `_edge_step` | [82](../src/parkour_solver/scene/static_collision.py#L82) | function |
| `Motion` | [88](../src/parkour_solver/scene/static_collision.py#L88) | class |
| `Motion.__init__` | [92](../src/parkour_solver/scene/static_collision.py#L92) | function |
| `StaticScene` | [99](../src/parkour_solver/scene/static_collision.py#L99) | class |
| `StaticScene.__init__` | [102](../src/parkour_solver/scene/static_collision.py#L102) | function |
| `StaticScene.ladder` | [130](../src/parkour_solver/scene/static_collision.py#L130) | function |
| `StaticScene.collisions` | [133](../src/parkour_solver/scene/static_collision.py#L133) | function |
| `StaticScene.start_box` | [139](../src/parkour_solver/scene/static_collision.py#L139) | function |
| `StaticScene.move` | [148](../src/parkour_solver/scene/static_collision.py#L148) | function |
| `_vector` | [200](../src/parkour_solver/scene/static_collision.py#L200) | function |
| `_member` | [209](../src/parkour_solver/scene/static_collision.py#L209) | function |
| `_same_face` | [219](../src/parkour_solver/scene/static_collision.py#L219) | function |
| `_matches_face` | [235](../src/parkour_solver/scene/static_collision.py#L235) | function |
| `_contact_mismatch` | [245](../src/parkour_solver/scene/static_collision.py#L245) | function |
| `check_scene` | [282](../src/parkour_solver/scene/static_collision.py#L282) | function |

## schema.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `number` | [12](../src/parkour_solver/schema.py#L12) | function |
| `integer` | [18](../src/parkour_solver/schema.py#L18) | function |

## search/anchors/adapter.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `AnchorAdapter` | [11](../src/parkour_solver/search/anchors/adapter.py#L11) | class |
| `AnchorAdapter.__init__` | [12](../src/parkour_solver/search/anchors/adapter.py#L12) | function |
| `AnchorAdapter.initial_cursor` | [19](../src/parkour_solver/search/anchors/adapter.py#L19) | function |
| `AnchorAdapter.group_end` | [28](../src/parkour_solver/search/anchors/adapter.py#L28) | function |
| `AnchorAdapter.next_goals` | [32](../src/parkour_solver/search/anchors/adapter.py#L32) | function |
| `AnchorAdapter.for_goal` | [56](../src/parkour_solver/search/anchors/adapter.py#L56) | function |
| `AnchorAdapter.for_node` | [70](../src/parkour_solver/search/anchors/adapter.py#L70) | function |
| `AnchorAdapter.decision_point` | [76](../src/parkour_solver/search/anchors/adapter.py#L76) | function |
| `AnchorAdapter.program_objective` | [92](../src/parkour_solver/search/anchors/adapter.py#L92) | function |
| `AnchorAdapter.advance` | [97](../src/parkour_solver/search/anchors/adapter.py#L97) | function |
| `AnchorAdapter.context` | [104](../src/parkour_solver/search/anchors/adapter.py#L104) | function |
| `AnchorAdapter.program_allowed` | [113](../src/parkour_solver/search/anchors/adapter.py#L113) | function |
| `AnchorAdapter.candidate` | [120](../src/parkour_solver/search/anchors/adapter.py#L120) | function |
| `AnchorAdapter.summary` | [132](../src/parkour_solver/search/anchors/adapter.py#L132) | function |

## search/anchors/policy.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `settings` | [15](../src/parkour_solver/search/anchors/policy.py#L15) | function |
| `semantic_settings` | [54](../src/parkour_solver/search/anchors/policy.py#L54) | function |
| `owner` | [59](../src/parkour_solver/search/anchors/policy.py#L59) | function |
| `box_owners` | [64](../src/parkour_solver/search/anchors/policy.py#L64) | function |
| `face_namer` | [68](../src/parkour_solver/search/anchors/policy.py#L68) | function |
| `support_face` | [95](../src/parkour_solver/search/anchors/policy.py#L95) | function |
| `terminal_face` | [103](../src/parkour_solver/search/anchors/policy.py#L103) | function |
| `visits` | [108](../src/parkour_solver/search/anchors/policy.py#L108) | function |
| `launch` | [135](../src/parkour_solver/search/anchors/policy.py#L135) | function |
| `feet_touches` | [144](../src/parkour_solver/search/anchors/policy.py#L144) | function |
| `visit_state` | [157](../src/parkour_solver/search/anchors/policy.py#L157) | function |
| `audit` | [184](../src/parkour_solver/search/anchors/policy.py#L184) | function |
| `next_anchor` | [205](../src/parkour_solver/search/anchors/policy.py#L205) | function |
| `advantageous_targets` | [215](../src/parkour_solver/search/anchors/policy.py#L215) | function |
| `advantageous_candidates` | [241](../src/parkour_solver/search/anchors/policy.py#L241) | function |
| `same_face_fit` | [344](../src/parkour_solver/search/anchors/policy.py#L344) | function |
| `encounter_groups` | [361](../src/parkour_solver/search/anchors/policy.py#L361) | function |
| `local_counts` | [415](../src/parkour_solver/search/anchors/policy.py#L415) | function |
| `priority` | [420](../src/parkour_solver/search/anchors/policy.py#L420) | function |
| `within_caps` | [424](../src/parkour_solver/search/anchors/policy.py#L424) | function |
| `transfer_structure` | [438](../src/parkour_solver/search/anchors/policy.py#L438) | function |

## search/application.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `task_settings` | [16](../src/parkour_solver/search/application.py#L16) | function |
| `run` | [23](../src/parkour_solver/search/application.py#L23) | function |

## search/bounds/flight.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `state_covers` | [21](../src/parkour_solver/search/bounds/flight.py#L21) | function |
| `transfer_bound` | [32](../src/parkour_solver/search/bounds/flight.py#L32) | function |
| `transfer_bounds` | [87](../src/parkour_solver/search/bounds/flight.py#L87) | function |

## search/bounds/remaining.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `cover_distance` | [9](../src/parkour_solver/search/bounds/remaining.py#L9) | function |
| `_vertical_remaining` | [14](../src/parkour_solver/search/bounds/remaining.py#L14) | function |
| `remaining_bound` | [46](../src/parkour_solver/search/bounds/remaining.py#L46) | function |

## search/comparison.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `comparison_label` | [10](../src/parkour_solver/search/comparison.py#L10) | function |
| `priority_key` | [37](../src/parkour_solver/search/comparison.py#L37) | function |
| `_count_protections` | [43](../src/parkour_solver/search/comparison.py#L43) | function |
| `compare_candidates` | [52](../src/parkour_solver/search/comparison.py#L52) | function |

## search/deferrals.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `remember_peer` | [11](../src/parkour_solver/search/deferrals.py#L11) | function |
| `assess` | [20](../src/parkour_solver/search/deferrals.py#L20) | function |

## search/dfs.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `side_outcome` | [26](../src/parkour_solver/search/dfs.py#L26) | function |
| `candidate_key` | [33](../src/parkour_solver/search/dfs.py#L33) | function |
| `commit_arrival` | [38](../src/parkour_solver/search/dfs.py#L38) | function |
| `search_goals` | [63](../src/parkour_solver/search/dfs.py#L63) | function |

## search/domain.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `InitialJumpDomain` | [1](../src/parkour_solver/search/domain.py#L1) | class |
| `InitialJumpDomain.__init__` | [3](../src/parkour_solver/search/domain.py#L3) | function |
| `InitialJumpDomain.__call__` | [10](../src/parkour_solver/search/domain.py#L10) | function |

## search/engine.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `ScopedWork` | [17](../src/parkour_solver/search/engine.py#L17) | class |
| `ScopedWork.__init__` | [18](../src/parkour_solver/search/engine.py#L18) | function |
| `ScopedWork.deadline` | [23](../src/parkour_solver/search/engine.py#L23) | function |
| `ScopedWork.termination` | [27](../src/parkour_solver/search/engine.py#L27) | function |
| `ScopedWork.check` | [30](../src/parkour_solver/search/engine.py#L30) | function |
| `ScopedWork.proposal` | [34](../src/parkour_solver/search/engine.py#L34) | function |
| `ScopedWork.before_solve` | [38](../src/parkour_solver/search/engine.py#L38) | function |
| `ScopedWork.accepted` | [43](../src/parkour_solver/search/engine.py#L43) | function |
| `segment_solids` | [47](../src/parkour_solver/search/engine.py#L47) | function |
| `evaluate_program` | [61](../src/parkour_solver/search/engine.py#L61) | function |
| `solve_services` | [194](../src/parkour_solver/search/engine.py#L194) | function |
| `numerical_counts` | [231](../src/parkour_solver/search/engine.py#L231) | function |
| `find_checkpoint_route` | [253](../src/parkour_solver/search/engine.py#L253) | function |

## search/events/adapter.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `EventReference` | [17](../src/parkour_solver/search/events/adapter.py#L17) | class |
| `EventReference.to_dict` | [22](../src/parkour_solver/search/events/adapter.py#L22) | function |
| `EventGuideAdapter` | [26](../src/parkour_solver/search/events/adapter.py#L26) | class |
| `EventGuideAdapter.__init__` | [29](../src/parkour_solver/search/events/adapter.py#L29) | function |
| `EventGuideAdapter.initial_cursor` | [43](../src/parkour_solver/search/events/adapter.py#L43) | function |
| `EventGuideAdapter.next_goals` | [46](../src/parkour_solver/search/events/adapter.py#L46) | function |
| `EventGuideAdapter.for_goal` | [105](../src/parkour_solver/search/events/adapter.py#L105) | function |
| `EventGuideAdapter.advance` | [123](../src/parkour_solver/search/events/adapter.py#L123) | function |
| `EventGuideAdapter.program_allowed` | [126](../src/parkour_solver/search/events/adapter.py#L126) | function |
| `EventGuideAdapter.scoped` | [129](../src/parkour_solver/search/events/adapter.py#L129) | function |
| `EventGuideAdapter.bind_program` | [133](../src/parkour_solver/search/events/adapter.py#L133) | function |
| `EventGuideAdapter.candidate` | [137](../src/parkour_solver/search/events/adapter.py#L137) | function |
| `EventGuideAdapter.summary` | [164](../src/parkour_solver/search/events/adapter.py#L164) | function |

## search/events/engine.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `discovery_settings` | [24](../src/parkour_solver/search/events/engine.py#L24) | function |
| `search_event_routes` | [37](../src/parkour_solver/search/events/engine.py#L37) | function |

## search/feasibility.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `policy_spec` | [10](../src/parkour_solver/search/feasibility.py#L10) | function |
| `node_identity` | [28](../src/parkour_solver/search/feasibility.py#L28) | function |
| `outcome` | [35](../src/parkour_solver/search/feasibility.py#L35) | function |
| `meaningful_choice` | [64](../src/parkour_solver/search/feasibility.py#L64) | function |
| `solve_due` | [71](../src/parkour_solver/search/feasibility.py#L71) | function |

## search/frontier.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `take_first` | [17](../src/parkour_solver/search/frontier.py#L17) | function |
| `restore_alternatives` | [23](../src/parkour_solver/search/frontier.py#L23) | function |
| `persistent_programs` | [70](../src/parkour_solver/search/frontier.py#L70) | function |

## search/goals.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `goal_spec` | [7](../src/parkour_solver/search/goals.py#L7) | function |
| `goal_key` | [19](../src/parkour_solver/search/goals.py#L19) | function |
| `landing_satisfied` | [24](../src/parkour_solver/search/goals.py#L24) | function |
| `_landing_prefixes` | [29](../src/parkour_solver/search/goals.py#L29) | function |

## search/identity.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `motion_record` | [8](../src/parkour_solver/search/identity.py#L8) | function |
| `processing_key` | [17](../src/parkour_solver/search/identity.py#L17) | function |
| `solve_scope` | [21](../src/parkour_solver/search/identity.py#L21) | function |
| `solve_identity` | [47](../src/parkour_solver/search/identity.py#L47) | function |
| `scoped_geometry` | [55](../src/parkour_solver/search/identity.py#L55) | function |
| `validation_prefix` | [60](../src/parkour_solver/search/identity.py#L60) | function |

## search/movement.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `iter_movement_programs` | [1](../src/parkour_solver/search/movement.py#L1) | function |
| `screen_program` | [13](../src/parkour_solver/search/movement.py#L13) | function |

## search/ordered_route.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `search_allocations` | [15](../src/parkour_solver/search/ordered_route.py#L15) | function |
| `find_route` | [130](../src/parkour_solver/search/ordered_route.py#L130) | function |

## search/ranking.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `candidate_rank` | [7](../src/parkour_solver/search/ranking.py#L7) | function |
| `objective_seed` | [13](../src/parkour_solver/search/ranking.py#L13) | function |
| `passage_seed` | [28](../src/parkour_solver/search/ranking.py#L28) | function |

## search/repair.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `usable` | [23](../src/parkour_solver/search/repair.py#L23) | function |
| `node_alternatives` | [29](../src/parkour_solver/search/repair.py#L29) | function |
| `alarmed` | [50](../src/parkour_solver/search/repair.py#L50) | function |
| `branch_meta` | [61](../src/parkour_solver/search/repair.py#L61) | function |
| `solve_contact_branches` | [66](../src/parkour_solver/search/repair.py#L66) | function |

## search/repair_state.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_rows` | [8](../src/parkour_solver/search/repair_state.py#L8) | function |
| `context` | [13](../src/parkour_solver/search/repair_state.py#L13) | function |
| `compatible` | [21](../src/parkour_solver/search/repair_state.py#L21) | function |
| `branch_key` | [52](../src/parkour_solver/search/repair_state.py#L52) | function |

## spatial/anchor_guides.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `nearest` | [9](../src/parkour_solver/spatial/anchor_guides.py#L9) | function |
| `landing_cover` | [16](../src/parkour_solver/spatial/anchor_guides.py#L16) | function |
| `terminal_point` | [23](../src/parkour_solver/spatial/anchor_guides.py#L23) | function |
| `unit` | [40](../src/parkour_solver/spatial/anchor_guides.py#L40) | function |
| `leg_class` | [49](../src/parkour_solver/spatial/anchor_guides.py#L49) | function |
| `build_guides` | [62](../src/parkour_solver/spatial/anchor_guides.py#L62) | function |
| `classify` | [96](../src/parkour_solver/spatial/anchor_guides.py#L96) | function |
| `decision_objective` | [108](../src/parkour_solver/spatial/anchor_guides.py#L108) | function |
| `onward_objective` | [129](../src/parkour_solver/spatial/anchor_guides.py#L129) | function |

## spatial/cells.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `dimension` | [9](../src/parkour_solver/spatial/cells.py#L9) | function |
| `contains` | [13](../src/parkour_solver/spatial/cells.py#L13) | function |
| `intersection` | [17](../src/parkour_solver/spatial/cells.py#L17) | function |
| `subtract_open` | [22](../src/parkour_solver/spatial/cells.py#L22) | function |
| `merge_boxes` | [44](../src/parkour_solver/spatial/cells.py#L44) | function |
| `union_subtract` | [70](../src/parkour_solver/spatial/cells.py#L70) | function |
| `Cell` | [82](../src/parkour_solver/spatial/cells.py#L82) | class |
| `Portal` | [89](../src/parkour_solver/spatial/cells.py#L89) | class |
| `ContactPatch` | [97](../src/parkour_solver/spatial/cells.py#L97) | class |
| `Decomposition` | [108](../src/parkour_solver/spatial/cells.py#L108) | class |
| `Decomposition.to_dict` | [117](../src/parkour_solver/spatial/cells.py#L117) | function |
| `cell_portals` | [121](../src/parkour_solver/spatial/cells.py#L121) | function |
| `contact_patches` | [133](../src/parkour_solver/spatial/cells.py#L133) | function |
| `refine_support_cells` | [149](../src/parkour_solver/spatial/cells.py#L149) | function |
| `decompose` | [187](../src/parkour_solver/spatial/cells.py#L187) | function |
| `box_segment_interval` | [249](../src/parkour_solver/spatial/cells.py#L249) | function |

## spatial/checkpoints.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `horizontal_segments` | [5](../src/parkour_solver/spatial/checkpoints.py#L5) | function |
| `direction_objective` | [20](../src/parkour_solver/spatial/checkpoints.py#L20) | function |
| `retain_prefix` | [25](../src/parkour_solver/spatial/checkpoints.py#L25) | function |

## spatial/event_routes.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_json` | [23](../src/parkour_solver/spatial/event_routes.py#L23) | function |
| `SurfaceGroup` | [28](../src/parkour_solver/spatial/event_routes.py#L28) | class |
| `surface_groups` | [37](../src/parkour_solver/spatial/event_routes.py#L37) | function |
| `RouteDomain` | [77](../src/parkour_solver/spatial/event_routes.py#L77) | class |
| `RouteDomain.id` | [86](../src/parkour_solver/spatial/event_routes.py#L86) | function |
| `RouteDomain.to_dict` | [89](../src/parkour_solver/spatial/event_routes.py#L89) | function |
| `RouteDomain.from_dict` | [93](../src/parkour_solver/spatial/event_routes.py#L93) | function |
| `build_route_domain` | [103](../src/parkour_solver/spatial/event_routes.py#L103) | function |
| `support_episodes` | [143](../src/parkour_solver/spatial/event_routes.py#L143) | function |
| `build_event_graph` | [180](../src/parkour_solver/spatial/event_routes.py#L180) | function |
| `initial_cursor` | [209](../src/parkour_solver/spatial/event_routes.py#L209) | function |
| `next_goals` | [227](../src/parkour_solver/spatial/event_routes.py#L227) | function |
| `semantic_prefix` | [291](../src/parkour_solver/spatial/event_routes.py#L291) | function |
| `advance_cursor` | [304](../src/parkour_solver/spatial/event_routes.py#L304) | function |
| `observed_route` | [316](../src/parkour_solver/spatial/event_routes.py#L316) | function |

## spatial/guides.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `conditioned_anchor` | [11](../src/parkour_solver/spatial/guides.py#L11) | function |
| `task_reference` | [18](../src/parkour_solver/spatial/guides.py#L18) | function |
| `segment_in_cover` | [25](../src/parkour_solver/spatial/guides.py#L25) | function |
| `guide_for` | [35](../src/parkour_solver/spatial/guides.py#L35) | function |
| `outgoing_objective` | [109](../src/parkour_solver/spatial/guides.py#L109) | function |

## spatial/regions.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `geometry_key` | [19](../src/parkour_solver/spatial/regions.py#L19) | function |
| `canonical_cover` | [25](../src/parkour_solver/spatial/regions.py#L25) | function |
| `SupportComponent` | [59](../src/parkour_solver/spatial/regions.py#L59) | class |
| `_native` | [69](../src/parkour_solver/spatial/regions.py#L69) | function |
| `_rows` | [75](../src/parkour_solver/spatial/regions.py#L75) | function |
| `support_components` | [83](../src/parkour_solver/spatial/regions.py#L83) | function |
| `RouteRegion` | [117](../src/parkour_solver/spatial/regions.py#L117) | class |
| `RouteTransition` | [129](../src/parkour_solver/spatial/regions.py#L129) | class |
| `RouteGraph` | [143](../src/parkour_solver/spatial/regions.py#L143) | class |
| `RouteGraph.to_dict` | [154](../src/parkour_solver/spatial/regions.py#L154) | function |
| `build_geometry_graph` | [157](../src/parkour_solver/spatial/regions.py#L157) | function |
| `_incidence_graph` | [182](../src/parkour_solver/spatial/regions.py#L182) | function |

## spatial/surfaces.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_embed` | [23](../src/parkour_solver/spatial/surfaces.py#L23) | function |
| `_project` | [27](../src/parkour_solver/spatial/surfaces.py#L27) | function |
| `_cover` | [31](../src/parkour_solver/spatial/surfaces.py#L31) | function |
| `_overlap` | [35](../src/parkour_solver/spatial/surfaces.py#L35) | function |
| `_adjacent` | [42](../src/parkour_solver/spatial/surfaces.py#L42) | function |
| `_check` | [49](../src/parkour_solver/spatial/surfaces.py#L49) | function |
| `_components` | [54](../src/parkour_solver/spatial/surfaces.py#L54) | function |
| `Cluster` | [79](../src/parkour_solver/spatial/surfaces.py#L79) | class |
| `Side` | [87](../src/parkour_solver/spatial/surfaces.py#L87) | class |
| `Side.key` | [93](../src/parkour_solver/spatial/surfaces.py#L93) | function |
| `nested` | [97](../src/parkour_solver/spatial/surfaces.py#L97) | function |
| `intersects` | [104](../src/parkour_solver/spatial/surfaces.py#L104) | function |
| `_native` | [108](../src/parkour_solver/spatial/surfaces.py#L108) | function |
| `free_rectangles` | [114](../src/parkour_solver/spatial/surfaces.py#L114) | function |
| `SceneGeometry` | [144](../src/parkour_solver/spatial/surfaces.py#L144) | class |
| `SceneGeometry.__init__` | [147](../src/parkour_solver/spatial/surfaces.py#L147) | function |
| `SceneGeometry.near` | [161](../src/parkour_solver/spatial/surfaces.py#L161) | function |
| `SceneGeometry._cells` | [172](../src/parkour_solver/spatial/surfaces.py#L172) | function |
| `SceneGeometry.clusters` | [177](../src/parkour_solver/spatial/surfaces.py#L177) | function |
| `SceneGeometry.cluster` | [180](../src/parkour_solver/spatial/surfaces.py#L180) | function |
| `SceneGeometry.touching` | [183](../src/parkour_solver/spatial/surfaces.py#L183) | function |
| `SceneGeometry._cluster_map` | [191](../src/parkour_solver/spatial/surfaces.py#L191) | function |
| `SceneGeometry.active` | [217](../src/parkour_solver/spatial/surfaces.py#L217) | function |
| `SceneGeometry.sides` | [220](../src/parkour_solver/spatial/surfaces.py#L220) | function |
| `SceneGeometry.contact_options` | [243](../src/parkour_solver/spatial/surfaces.py#L243) | function |
| `ContactOption` | [289](../src/parkour_solver/spatial/surfaces.py#L289) | class |
| `_maximal_rectangles` | [297](../src/parkour_solver/spatial/surfaces.py#L297) | function |
| `_erode` | [323](../src/parkour_solver/spatial/surfaces.py#L323) | function |
| `_scene_geometry` | [330](../src/parkour_solver/spatial/surfaces.py#L330) | function |
| `scene_geometry` | [334](../src/parkour_solver/spatial/surfaces.py#L334) | function |

## validation/numerical.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `_native` | [8](../src/parkour_solver/validation/numerical.py#L8) | function |
| `validate` | [14](../src/parkour_solver/validation/numerical.py#L14) | function |
| `validate_controls` | [30](../src/parkour_solver/validation/numerical.py#L30) | function |
| `_replay` | [55](../src/parkour_solver/validation/numerical.py#L55) | function |

## validation/scene.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `check_geometry` | [5](../src/parkour_solver/validation/scene.py#L5) | function |

## validation/vertical.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `validate_vertical_schedule` | [6](../src/parkour_solver/validation/vertical.py#L6) | function |

## validation/witness.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `replay_witness` | [10](../src/parkour_solver/validation/witness.py#L10) | function |
| `witnesses` | [52](../src/parkour_solver/validation/witness.py#L52) | function |
| `full_witness` | [62](../src/parkour_solver/validation/witness.py#L62) | function |

## work.py

| Symbol | Line | Kind |
| --- | ---: | --- |
| `work_only` | [15](../src/parkour_solver/work.py#L15) | function |
| `SearchWork` | [39](../src/parkour_solver/work.py#L39) | class |
| `SearchWork.__init__` | [40](../src/parkour_solver/work.py#L40) | function |
| `SearchWork.check` | [53](../src/parkour_solver/work.py#L53) | function |
| `SearchWork.program` | [61](../src/parkour_solver/work.py#L61) | function |
| `SearchWork.proposal` | [72](../src/parkour_solver/work.py#L72) | function |
| `SearchWork.before_solve` | [77](../src/parkour_solver/work.py#L77) | function |
| `SearchWork.accepted` | [81](../src/parkour_solver/work.py#L81) | function |
| `SearchWork.summary` | [86](../src/parkour_solver/work.py#L86) | function |
