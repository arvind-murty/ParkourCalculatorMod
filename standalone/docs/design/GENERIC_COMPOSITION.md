# Generic movement programs

Normal, stepping, ceiling and ladder climb/fall choices share one open-program contract, with any number of stepping events per support leg.

## Boundary and composition

A choice consumes the actual scalar Y/VY, ground state and incoming collision state. It supplies relative input units, jump/Sneak controls, ladder membership, finite contacts, named vertical events and positional constraints. Its result is the event's own state: a step, ceiling hit, ladder exit or floor contact. A following landing is optional.

`empty_program`, `boundary_state` and `append_choice` (`program.hpp`) own the common boundary and append operation. Appending retimes the choice's controls, contacts, cases and anchors once. Earlier positions and velocities remain unchanged, except for the terminal carry resolved by the next unit's ladder membership. Without ladder membership or ladder events, the scalar replay is Markov in Y, VY and ground state, so the child takes its new ticks from the choice's own trace, which must start at the parent's boundary state (the transfer table simulates each move once; appending never simulates), and copies the parent's contacts, cases and rows, which a built program never changes. Of its last tick's simulation it keeps only the Y movement and whether it hit a wall (`Program::last_tick`), which `boundary_state` continues from. At the boundary only the parent's last state can change, and only through ladder membership: `velocity[cut]` (the carry) and `ladderTicks[cut]`. A child's contact events start at state `cut+1` and never merge with the parent's. Ladder appends still replay the whole accumulated scalar history from the original start; making them incremental is deferred.

Every key is over the whole program from tick 0. A program's physics key (`program_physics_key`, the key of solver caches and the solve identity) is a sha256 chain over its states. State `t` owns its position, velocity, ground and ladder flags, the jump and Sneak input ending at it, and the vertical contacts, contact events (offset+1), case events (input+1), position constraints (latest tick, without names or parts, sorted; a move's rectangle rows among them) acting at it; anything past the last state counts at the last state. The physics key hashes the chain's end with the program's remaining profile fields, terminal support, threshold and ladder events. Its identity (`program_key`) is a digest of three parts, shared, variant and repair (each row's part, below). Its sibling key (`sibling_key` in `search/node`) is another hash: every tick's ground, ladder, jump and Sneak flags, the face it lands on and the exact height it ends at. So the variants and repairs of one move are siblings, and so are programs that launched from other faces or heights, and their children that add the same inputs and land in the same place ([sibling groups](../ANCHOR_SEARCH_EXECUTION_REFERENCE.md#sibling-groups)). The same pass over the states keeps three more chains for the parts, each row with its owner (the drop rule reads it): the shared chain is the physics record with only the rows that have no part, the variant and repair chains hold each state's rows of that part and pass over states without any. The shared part adds every other field of the program and its profile, walked from their saved field list (`describe_movement`, `describe(Profile)`), so a new field is in the key unless the key names it as left out: the last tick's values and a ladder program's unit list (they follow from the keyed fields), the warm yaw, the repair state, `parentTicks` (a reference to the parent), the chain's own anchor and the search notes. The repair part adds the corner turns. The repair state is never keyed: the search scopes every repair state to its own solve, so `append_choice` never gives a child one (an unscoped state would be copied, which nothing produces; if one ever is, the key must include it). A child never rewrites its parent's states before the last, so `append_choice` stores the parent's four chains over them as `prefixChain` (`ChainAnchor`: the tick and the physics, shared, variant and repair hashes) and the child hashes only its own states; the keys are the same as hashed from tick 0. `prefix_chain` memoizes that value per parent (`Program::children_chain`, computed by its first child), so siblings share one computation. The programs the backward search only checks its lists with are appended without it (`keyed` false): nobody asks for their keys, and hashing was half the time they took. The one builder that adds rows at earlier states (`retain_prefix`) keeps `prefixChain` when every row it adds ends after that point (in the program's own last move) and otherwise drops it and folds from scratch; it always drops the copied `children_chain`, since its content differs from its source's. Each row also says which part of the program it belongs to (`ConstraintRow::part`): variant for the rows generation writes for a choice (a rectangle, a way off a face, an entry edge, a corner), repair for the rows a solved node keeps (`retain_prefix`; a row already in the program keeps its own), none (shared, the part a move's variants and repairs have in common) for every other row; every generated move has at least one variant row. The part is not physics: row comparison, the physics key and the solve's plan leave it out. Each hash is over the previous raw digest, the tick and the state's typed fields as bytes (`KeyBytes` in `key_bytes.hpp`), seeded with `sha256("pkc-program-v2")`. Every horizontal position, velocity and facing is optimized jointly from the original numerical state.

The scalar replay supports continuing through explicit intermediate landings. Planned intermediate floor contacts are retained instead of being mistaken for unplanned early floors. Blip-up's grounded-but-unsupported result can feed any eligible generator; a jump/run-off tail is no longer baked into its case.

When an input both enters a ladder and hits a wall, post-input membership refreshes climbing carry immediately. The composer resolves that boundary and derives phase ownership from the existing ladder grammar. It keeps coincident stepping/ceiling effects in the typed program. Caps still depend on actual pre-input membership, so the entry-producing input is not clamped early. The existing climb/fall, Sneak and omitted endpoint-hit rules remain authoritative.

Ladder interaction constraints have a local context range. A later interaction with the same region does not force the earlier visit to have been outside it. Complete programs retain each selected episode's finite walls and exit constraints.

## Generators and queue

The registered generators accept open-program mode (`MovementType` enabled in `movementSearch.types`):

| Type | Open result |
| --- | --- |
| normal | A selected floor contact, or a requested air interval |
| stepping | Normal step, slab boost, blip, blip-up or either corner event, ending on its named input |
| ceiling | Ordinary ceiling impact or grind, ending at the impact/cancel input |
| ladder_climb | A generated region interaction containing climbing and its allowed local phases |
| ladder_fall | A generated falling-only region interaction |

Normal air leading to an event can be included in a choice. The same existing Y simulator computes its duration. Ladder generators reuse the current schedule generator and mixed-contact helpers. `ladder_ceiling` is an effect within `ladder_climb`, including its optional endpoint stops, rather than a separate route type. Its next input must remain within `ladder_climb`. Shared finite `ContactRole::ceiling` (`role: "ceiling"`) contacts still enforce the actual clip; the effect label never causes a climbing refresh or velocity reset. `movement/ladder/ceiling` owns prediction/ownership and the generic composer normalizes entry-producing contacts and retimes the effects. See [MOVEMENT_UNITS.md](MOVEMENT_UNITS.md) and the [saved examples](../../research/ladder-climbing-ceiling/README.md).

`Frontier` (`search/frontier`) extends open prefixes using the enabled movement types. New registered types participate without adding type-pair dispatch. The queue orders elapsed inputs first. Completed numerical solutions are compared by ticks and then objective. Candidate evaluation uses the existing shared movement compiler, IPOPT, scalar validation and shared finite-scene checker.

`compile_program` requires a grounded goal result for complete numerical acceptance. Prefix screening explicitly requests an open contract. The existing interval screen is used when contacts are fixed; it is skipped when extra wall-hit branches could reset velocity and invalidate a fixed-contact rejection. No optimizer endpoint is used as a new fixed start.

## Entry point

The anchor search drives composition through `search/frontier`.

A program has no length limit; one move lasts at most `kMaxMoveInputs` = 200 ticks ([`program.hpp`](../../native/cpp/include/pkc/program.hpp)). `movementSearch` accepts `maxEntryInputs` (14, ladders only) and `types` (all registered types by default). They impose no one-event or fixed type-order restriction. Incomplete numerical attempts do not establish global time or objective optimality.

## Evidence and current limits

The focused standalone gate passed 53 tests in 14.680 seconds. It includes 13 generic-composition tests, existing movement generation/units, stepping cases, floor checks and combined step/wall/ladder contracts. All 51 numerical tests passed in 24.099 seconds. No mod Java test suite or game replay suite was run for this work.

New complete numerical/shared-scene witnesses include:

- Cold geometry discovery of grind, normal air and blip in five inputs, with no intermediate landing. The CLI smoke completed in about 3.9 seconds.
- Grind, blip, three ground inputs, another ceiling hit and landing in 12 inputs. The test prescribes the event choices; it does not claim cold optimal discovery.
- Two airborne ladder interactions followed by a blip, with no intermediate ground contact, in 28 inputs.
- Five airborne ladder interactions followed by the real final landing in 58 inputs. This adapts the existing episode contract through the generic composer and solves X/Z again from the original state; it is not a new cold five-region discovery.

Pure tests cover five repeated stepping units, generic registration without queue changes, elapsed-time ordering, exact state continuity, immediate entry-hit climbing carry, cap/deadline/cancellation reporting and preserved prior state.

Search efficiency remains unfinished. A separate cold one-ladder smoke with reduced schedule limits returned unknown after its 18-second budget before producing a complete numerical proposal. The existing type/schedule mechanisms and prescribed mixed chains have numerical acceptance; exhaustive cold discovery is not claimed. Route pruning, schedule dominance, caching/resumable enumeration and water remain later work.
