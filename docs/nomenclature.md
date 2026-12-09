# Nomenclature for chassis, drawbars and joints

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
