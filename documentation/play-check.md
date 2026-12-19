# N6b planning check

## Before changing the short-game planner

The original four seed-0 Full flights made 423 camera readings. None put
a target within the 500 m footprint. All 12 agent flights ended with zero
confirmed targets. In Search in the dark, the marginal sweep price rose
from 0.000253 to 0.013189 nats/s at decision four. The highest remaining
cell value was 2.90155. Charging 220 seconds at that rate consumed the
entire value before travel and discount. The legacy planner also had no
input for remaining moves.

Check all four scenes, all three agents, same 12 decisions, 65 kg, shared
tape, preferences, precision and habit. Compare the old and new tracks
by actual footprint coverage, genuine reports, final true and false
confirmations, exposure and reserve. Keep the original action sequences
to reproduce the baseline. These are regression fixtures, not held-out data.

Expected behavior to check before looking at the new results

- Every scored route ends with a return within the remaining decision
  budget plus the free automatic return. No search can be credited beyond it.
- Revisit the fourth decision at the original state. A real search route
  should still have positive value when it fits. Removing a turn or
  sufficient fuel can make that route impossible.
- Full should get the camera over a target in at least one scene, with
  final confirmations reported separately. Report any shortfall in
  reserve or increase in exposure. Do not tune rewards to win a fixture.

## Matched decision

Replay the original Full opening of Sweep, SE, Sweep in Search in the
dark. Nine moves remain. In the original planner, all 1,537 plans had
zero estimated continuation value. At that same state, the revised
planner scored 319 complete routes. Full's best score before sampling
included sweeps at K7 and J13 and a return with an estimated 7.89 kg
left. The route was worth 3.79 in the model's units, compared with 0.11
for returning immediately. This is a check from the old decision state.
The revised flight starting from takeover takes a different route.

With one move left, going north and then sweeping is excluded. With two
moves left, that sequence fits. With 64 kg already consumed, only the
emergency return remains. See `python/tests/test_play_planner.py`.

## Paired flights

Each row pools four missions containing five targets in total. Columns
count camera readings within 500 m, genuine positive reports, real
target cells confirmed and seconds in threat zones. Repeated readings of
one target count separately. Each pair runs from original to revised.

| Pilot | In range | Genuine reports | Confirmed | Exposure (s) |
| --- | ---: | ---: | ---: | ---: |
| Full | 0 → 7 | 0 → 7 | 0 → 2 | 0 → 0 |
| Goal-only | 2 → 7 | 1 → 6 | 0 → 2 | 67.1 → 0 |
| CE | 2 → 7 | 1 → 5 | 0 → 2 | 67.1 → 0 |

All 24 flights kept the reserve. None falsely confirmed a cell. The
lowest revised fuel remaining was 6.90 kg for Full in The way home.
The first revision proposed direct approaches and gave Full 84.6 seconds
of exposure in The landmark detour. Adding routes around known threats
brought that to zero with the same threat penalty. Screening straight
segments between cell centers cannot guarantee safety during actual turns.

Full confirmed J14 in Crosswind crossing and J13 in Search in the dark.
In The landmark detour one genuine positive left K15 at 74.92%. In The
way home no camera reading covered the target. The saved example in
the browser check shows another distinction in Search in the dark. The
player got one genuine positive and finished at 69.94% in K14. Revised
Full got four genuine positives and finished at 99.98% in J13.

Run `node web/compare_play.cjs` to reproduce the [paired flight data](results/play_comparison.csv)
using [original moves](results/play_original.json) and the current export.
The changes to fuel accounting, the deadline and route generation were
tested together. These results cannot separate their individual effects
or establish a general advantage for Full. The learning weights, prior,
sensor draws and confirmation threshold were unchanged. This check
covers Play only. The historical comparisons and teaching flights retain
their original planners and results.
