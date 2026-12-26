# Nomenclature for chassis, drawbars and joints

## Algorithm numbers and chassis letters (user, 2026-12-17)

Controllers, presets and builds are named by a number or a letter, not by a description. A name that tries to say what is free and what is
controlled does not hold: "variable length and pitch drawbar" describes both A2 (with cables) and A3 (with a brace bar), so it names neither.
The full description of each lives in `design.xml` (`control_algorithms`, `chassis_types`); the name is only the key.

| Algorithm | Controller class, preset | Chassis | Short description (see design.xml for the full one) | Implemented |
|---|---|---|---|---|
| A1 | `A1Controller`, preset `A1` (was `FixedDrawbarController`) | A1 (`[drawbar] chassis = "A1"`, was `"A"` / `mode = "fixed"`) | fixed-yaw, fixed-length drawbars, passive ball joint, skid steering | yes |
| A2 | `A2Controller`, preset `A2` (was `VariableDrawbarController`) | A2 (`chassis = "A2"`, was `"B"` / `mode = "variable"`) | controlled drawbar length and yaw, ball joint positioned by four cables | yes |
| A3 | `A3Controller`, preset `A3` | A3 (was `"C"`) | controlled length, yaw and pitch (brace bar), roll freedom, rigid joint, no cables | first pass 2026-12-24: model and A2's yaw/length laws with the brace held level; untested in MuJoCo, chassis = A2 physics (placeholder) |
| A5 | `A5Controller`, preset `A5` | A5 | pitch controlled at both ends (DB1RP, DB2FP), yaw measured (DB1RY, DB2FY), centre joint free roll | first pass 2026-12-26, untested in MuJoCo (fixed 1.60 m bar PLACEHOLDER, braces held level, yaw passive); A2 judged infeasible (fixed pitch forces chassis pitch), A3 needs a second pitch control |
| A4 | `A4Controller`, preset `A4` | A4 | A2's bars, tubes and cables on a hanging chassis: 500 mm wide 4080 frame, 16x8-7 wheels, axles on 100 mm ascenders above the frame | yes, geometry is PLACEHOLDER until drawn in FreeCAD; large-wheel ascender chassis kept as a trial, not used (2026-12-26) |

Chassis and algorithm share a name (user, 2026-12-22): chassis A4 is the one algorithm A4 is tuned for, because the tuning constants depend on the
chassis physics. The chassis physics (size, wheels, masses, cable anchors) is in `configs/chassis/<id>.toml`, merged between `common.toml` and
the controller file `configs/<id>.toml` (which names the chassis and holds the tuning). The old letters A, B, C are still accepted and mapped
to A1, A2, A3. A link in `configs/ui.toml` keeps the algorithm and chassis consistent in the Parameters window.

Set by the user on 2026-12-10. Names describe physical position in the train, not the role (leader or follower), so they stay the same after a lead swap and in reverse.

## Chassis

| Name | Meaning |
|---|---|
| c1, c2 | The front and rear chassis of an adjacent pair. Use these when discussing only two adjacent chassis. |
| cNM | Chassis N of an M chassis chain. c13 is chassis 1 of a 3 chassis chain; c12 is chassis 1 of a 2 chassis train. |

## Drawbars

| Name | Meaning |
|---|---|
| c1fdb | Front drawbar of c1. For the front chassis this has nothing to connect to, so it is not discussed. |
| c1rdb | Rear drawbar of c1 ("chassis 1 rear db"). |
| c2fdb | Front drawbar of c2. |

The hitch between an adjacent pair is c1rdb plus c2fdb. The same names apply to any pair along the train: for chassis N and N+1 read c1 as N and c2 as N+1.

## Joint suffixes

| Letter | Joint |
|---|---|
| y | yaw |
| o | roll (r is already used for "rear") |
| p | pitch |

Examples (mine, because your message ended at "ie"): c1rdby is the yaw joint of c1's rear drawbar; c1rdbp its pitch joint; c2fdby the yaw joint of c2's front drawbar; c2fdbo its roll freedom. Telescoping length has no letter yet; I suggest "l" (c1rdbl), your call.

## Other parts

| Name | Meaning |
|---|---|
| bb | Brace bar, the variable-length pitch brace in hitch concept B. c1bb is the brace on c1's rear drawbar. |
| cc | Control cable (hitch concept A, the four-cable design). With a position suffix: cctl, cctr, ccbl, ccbr. My reading of "cctl, ..re, ..bl, ..be" is top-left, top-right, bottom-left, bottom-right (the second and fourth looked like "tr" and "br" with the letters swapped). To confirm. |

## Mapping to the earlier wording in the hitch concept B doc

- leader's rear bar = c1rdb
- follower's front bar = c2fdb
- follower's yaw pivot = c2fdby; its roll freedom = c2fdbo
- leader's yaw pivot = c1rdby; the pitch joint on the leader's bar = c1rdbp
- brace = c1bb
