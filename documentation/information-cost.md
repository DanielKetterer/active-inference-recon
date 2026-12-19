# Is one orbit worth a move?

Open **Information cost** in the Flight lab, or use `#cost`. Both examples
use the recorded Full flight in **Search in the dark**. Both pilots learn
from observations. Only Full gives a route extra credit for how much the
readings could teach it. The useful question is what else the pilot could
have done with that move.

## Turn 2 at K8

There are 11 moves left. Either way, the aircraft expects to sweep L13
and J13. Fly northeast now and there's time to go north after J13 and
sweep J15. Circle first and the last sweep is at J14 instead. The Orbit
route predicts 9.50 kg at home, 0.55 kg less than northeast. Both clear
the 6.5 kg reserve.

The camera stays off during Orbit. Most of the extra information is in
the *later searches*. Even a string of negative reports can help rule out
locations. Full values resolving those doubts directly.

| Orbit minus northeast, representative routes | Nats |
| --- | ---: |
| Mission value after costs | +0.043 |
| Giving up the planned northeast move | −0.100 |
| Navigation learning | +0.047 |
| Camera learning | +0.184 |
| Extra delay discount on camera learning | −0.029 |
| Net advantage with Full’s reward | +0.145 |

Moving the slider from 28% to 29% changes the most likely move from
northeast to Orbit. The calculation keeps Full's prior, beliefs and 460
candidate routes fixed. For each weight w from 0 to 1 in steps of 0.01,
Python computes G = G_goal + w × (G_full − G_goal), **including** the
difference in delay discounts. It uses the original plan weights
proportional to exp(log prior − 64 G) and sums over all routes by first
move. The previous plan gets a log prior bonus of 6.4 for continuing
northeast, equivalent to 0.100 nats. Each strip shows the most probable
route starting with that move at both endpoints. The crossover is local
to this decision and this approximate shortlist.

With no bonus, northeast leads at 96.73%. With only navigation learning,
west leads at 43.54%. With only discounted camera learning, Orbit leads at
92.31%. With both, Orbit leads at 55.42% and west gets 44.46%. Full sampled
west. Goal-only here is a rescoring of Full's exact decision, separate
from the recorded Goal-only flight.

## What happened after replanning?

The replay keeps Full in control after forcing just the named move.
Every flight runs the original approach and all decisions before the fork.
The ordinary draw is consumed even on the forced move. The next prior
comes from the highest-weight route beginning with the move actually flown.
The same sensor and gust inputs are available at the same ticks. Different
paths change what the camera sees and when it looks.

| Turn 2 first move | Fuel for move | Next move | Sweeps after replanning | J13 final belief | Fuel home |
| --- | ---: | --- | --- | ---: | ---: |
| Northeast | 1.30 kg | West | L13, K13, J13 | 97.38% | 8.71 kg |
| Orbit | 1.78 kg | Northeast | L13, J13, J14 | 99.62% | 10.02 kg |
| West, recorded | 2.88 kg | Northeast | L13, J13, J14 | 99.98% | 9.50 kg |

The orbit used more fuel on the first move. The northeast flight turned
west immediately afterward and ended up burning more overall. It brought
K14 to 94.40%, just below the 95% threshold. All three confirmed only J13.
The difference includes the changed path, observations and subsequent
choices. It cannot tell us how much the better wind estimate alone helped.

In 12 additional pairs, the aircraft saw different sensor noise after
turn 2 began. Orbit landed with more fuel in all 12 pairs. It confirmed
more targets in one, the same number in nine and fewer in two. On draw 3,
Orbit had one genuine positive and ended at 67.25% in J13. Northeast
had four and confirmed it. Draw 10 reversed the outcome. These are
sensitivity checks in one fixed world with fixed policy draws. They
do not measure a general advantage for either pilot.

## Turn 11 at J13

Return is automatic after two more moves. Sweep now and the forecast
fits J13 and J14. Circle first and just J13 fits. The Orbit route gains
0.008 nats of navigation information but sacrifices 1.201 nats of camera
information before discount. Both rules favor Sweep across the slider.
On the recorded flight, J13 reached 97.63% after the first sweep and
99.98% after the second. On the forced flight, Orbit finished in K13.
Full then went east, used its last move and came home without another
sweep or a confirmation. All five example routes returned above reserve
with zero threat exposure and no false confirmations.

## Reproduce

From `python/`, use `OPENBLAS_NUM_THREADS=1 python -m demos.play_decisions`
to regenerate only `web/play-data/decisions.json` and `sensitivity.json`.
The matched repeats use NumPy seeds 1 through 12 to replace the ten normal
and two uniform sensor draws per tick strictly after tick 3331. Gust
inputs, hidden layout, approach and policy seed stay fixed. The readings
can affect steering. Sweep labels refer to the estimated starting cell,
while camera coverage follows the actual path.

The ordinary build, `python -m demos.demo_n6`, needs only the checked-in
data. Run `python -m pytest -q tests/test_play_decisions.py` there. From
the project root run `node web/check_play.cjs` for independent browser-model
replay of all five branches and `python web/check_replay.py` for controls
and layout. No original pilot, historical archive or saved game changes.
