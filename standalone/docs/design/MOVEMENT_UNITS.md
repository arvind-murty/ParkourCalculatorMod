# Movement units and airborne composition

Movement units are the typed input intervals a program is built from: `normal`, `stepping`, `ceiling`, `ladder_climb` and `ladder_fall`. The open choice contract and shared queue are in [generic composition](GENERIC_COMPOSITION.md); units hand off at their actual event state, including airborne and unsupported grounded states. Ladders are outside the anchor search (M6 in the [deferred-work register](../DEFERRED_WORK.md)): their movement code and movement-level tests exist, and the search refuses ladder scenes.

## Implemented interface

`movement/units` registers `normal`, `stepping`, `ceiling`, `ladder_climb` and `ladder_fall`. A unit has an input interval `[start,end)`, a type and its relevant relative anchors: region, occupied-state interval, hit inputs, Sneak inputs, planned climb-hit window and omitted endpoint hits. `compile_units` materializes occupied states and input masks. `validate_ladder_events` builds and checks the route's program, and ladder constraint compilation consumes its occupied-state mask. These units are part of the orchestrator/compiler contract, rather than display labels.

`MovementType` is shared by units, case events, generator settings, the frontier and reachability. Its codec preserves
the wire names and rejects unknown names. `ladder_ceiling` is an owned effect using the same unit record, and is
excluded from the generator registry. Default generator order remains `ceiling`, `stepping`, `normal`,
`ladder_climb`, `ladder_fall`; ordered sets retain lexical name order.

A move carries its units (`MovementChoice::units` and its profile's `generated_units`). `append_choice` checks a move without ladders against its own inputs (`validate_units`) and does not keep its units: `profile_units` derives a whole program's from its profile, with neighbouring normal ticks as one unit. Only a program with ladder events stores its units, which the ladder rebuild reads. The global key/ground/contact history still goes through the existing shared movement compiler. Types do not replace its physics.

Within one region, the exact allowed phase grammar is:

| Sequence | Permitted exits |
| --- | --- |
| `ladder_fall` | side, bottom |
| `ladder_climb` | top, side, bottom |
| `ladder_fall -> ladder_climb` | top, side, bottom |
| `ladder_climb -> ladder_fall` | side, bottom |
| `ladder_fall -> ladder_climb -> ladder_fall` | side, bottom |

There is at most one climbing unit. Its zero, one or two omitted endpoint hits remain internal to that unit. An end stop omits the final hit whose produced state would still be inside the region. It does not omit merely the exit-producing input. The exit-producing input belongs to the final climb unit when its planned hit window reaches that last eligible hit, including an end-stop variant. Actual Y replay, not this ownership label, determines its movement and carry.

An entering input can belong to climbing immediately. Its caps still depend on actual pre-input occupancy; an input starting outside is not capped early. Its wall hit establishes climbing carry only if its resulting state is inside. No falling unit or extra tick is inserted to establish that carry. Other selected horizontal contacts count too: an extra wall hit cannot secretly create a second climbing interval after falling.

Falling retains arbitrary interspersed Sneak/no-Sneak masks. Existing endpoint-stop Sneak and first-clamped-input Sneak alternatives remain available. The former is climbing-owned, the latter a clamp/Sneak alternative. Neither adds an external falling phase.

`exit_matches` checks feet Y against the region's half-open interval `[minY,maxY)`: side is inside the interval, top is at/above maxY, bottom is strictly below minY. A bottom exit does not invent an X/Z departure requirement while Y is outside; ordinary finite-wall/body collision checks remain active. If Y later intersects the region again, the normal exit-corridor constraints apply.

## Open prefixes and repeated extension

`generate_ladder_schedules` accepts `finishAtExit: true`. Its terminal state is the actual airborne exit, its scalar target floor is absent, and its Y/VY/contact history remains available. Explicit early/final landings are rejected for this terminal mode. The existing landed mode still requires a genuine descending floor clip.

`compose_ladder_episodes(source_y, None, episodes, ...)` composes an airborne prefix. A numeric target height instead requests a completed landing. The composer replays all episodes and normal gaps from the original Y/VY/ground/jump state. It retains the complete Sneak/contact history, validates phase grammar and exit height, and generates one coherent timeline. A direct transfer can share the previous exit-producing input with the next entry, without adding a fictitious free tick or dropping its pre-input occupancy.

`append_ladder_programs` appends another region to any accumulated prefix. It proposes front/side entry channels and timing/phase/Sneak alternatives, retimes them after the previous exit, and recomposes the entire prefix. The previous episode's departure corridor can face the new region. It never requires the prefix to land on the previous wall or the final goal before considering another ladder.

`iter_chain_programs` maintains a queue ordered by committed elapsed inputs. Each prefix can finish on the real target support or append any unused region. There is no two-region structural limit. `maxInteractions` is configurable through the total 200-input model horizon; its default is 12.

Each ladder route recompiles and solves all prior facings, incoming momentum, contacts and connecting movement from the original route initial state; no intermediate X/Z endpoint is frozen.

## Work limits and unresolved coverage

The bounded search is not an optimality/infeasibility proof. Entry/skeleton/mask/ranking/solver caps, numerical unknowns and dropped queue entries remain reported. Defaults for airborne expansion are 16 extension programs, 64 expanded prefixes and 256 queued prefixes. Configure them using `maxTransferPrograms`, `maxTransferPrefixes` and `maxTransferQueuedPrefixes`. Generation retains entry/exit/climbing diversity before filling remaining slots.

Initial transfer windows sample distinct exit states, rather than allowing multiple carried-VY variants at one state to consume all four default windows. Other VY/Sneak/stop alternatives can still be dropped by those work caps. Automatic appended entries use the configured entry horizon and remaining flight duration, report clipping and unresolved times, and do not claim to have proved their earliest feasible entry. The whole flight remains bounded to 200 inputs.

Same-region re-entry and changing the chosen climb-wall orientation inside a region remain deferred. Rectangle regions are sufficient for the requested scope. Route-specific rarity/pruning rules, globally exhaustive schedule dominance and a global time-optimality proof remain later work. Automatic mixed contacts expand initial open episodes, every appended approach/ladder and final air interval; see [MIXED_MOVEMENT_CONTACTS.md](../../research/contact-combinations/MIXED_MOVEMENT_CONTACTS.md). These alternatives remain bounded, rather than exhaustive. Stepping is a registered movement type ([stepping cases](STEPPING_CASES.md)); water is deferred.

Ladder evidence (contracts, accepted candidates and their measurements) is in [contact combinations](../../research/contact-combinations/README.md).

## Common generation interface

`generate_choices` (`movement/generation`) dispatches candidate generation by movement type. Each choice supplies a typed input interval plus its relative inputs, occupancy/contact requirements and duration. Normal support choices carry the existing jump/run-off vertical profiles and source/target-height conditions. Ladder choices carry occupied-state intervals, contiguous climbing contacts, planned hit windows and omitted endpoint hits. Sneak domains are supplied by the owning type. The composer chooses the five permitted per-region sequences before scalar simulation; it no longer identifies new unit choices after replaying a whole hit mask.

Generated ladder units are retained through schedule materialization, episode retiming and common compilation. Their semantic masks are checked against the selected timeline so stale or altered metadata cannot hide a restart of climbing. Water is deferred.
