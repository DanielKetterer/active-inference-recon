// The page's words. Numbers are {{field path|format}} and are filled in from
// the scene's own file. `claims` are the facts the words rely on; the check
// (web/check_replay.py) fails if a re-recording makes any of them untrue.
// A moment whose event did not happen lands on its pre-registered fallback
// frame, and its label must say what that frame shows.
const SCENES = {
  scene1: {
    name: 'A fix before going in',
    title: 'It leaves the jammed zone to get a fix, then goes in',
    text: [
      'Both aircraft launch inside jammed airspace, with hot search cells far to the north. The full agent turns the other way and flies out into GPS cover. In the second it crosses the edge, its position spread falls from {{runs.full.mission.belief.sigma[96]|f0}} m to {{runs.full.mission.belief.sigma[97]|f0}} m. The best-guess agent gives learning no value, so it flies north on dead reckoning.',
      'By the time each was well on its way north, the full agent was off by {{scene.report.full_err_north|f0}} m and the best-guess agent by {{scene.report.ce_err_north|f0}} m. That accuracy was not cheap. The full agent also searched while it had GPS, and got north at {{scene.report.full_t_north|clock}} instead of {{scene.report.ce_t_north|clock}}, with {{scene.report.full_fuel_north|f0}} kg of fuel left instead of {{scene.report.ce_fuel_north|f0}} kg.',
      'This scene was planned as an orbit at the edge of the zone. The agent did not orbit. It got its fix by leaving, and kept it tight while it swept.'],
    moments: [['step_out', 'Full agent crosses into GPS'], ['calibrated', 'Full agent heads north'], ['ce_commits', 'Best-guess agent is already north']],
    claims: [['scene.event', true], ['scene.report.orbit_outside', false], ['scene.report.sweep_outside', true], ['scene.report.ce_stepped_out', false]]
  },
  scene2: {
    name: 'The landmark detour',
    title: 'The landmark detour did not happen',
    text: [
      'A threat zone sits inside the jammed zone, with a landmark off to one side. We predicted that the full agent would detour to the landmark, to be sure of its position before passing the threat. It had done so in several runs of an earlier version of the planner. In this flight it never chose the landmark.',
      'It searched in and out of the zone instead, picking up GPS each time it came back out. Its position spread never went above {{runs.full.mission.belief.sigma[1740]|f0}} m, against a threat zone kilometres across, so there was little for a landmark to improve.',
      'Neither aircraft entered the threat zone. The full agent came within {{scene.report.min_edge.full|f0}} m of its edge and the best-guess agent within {{scene.report.min_edge.ce|f0}} m.'],
    moments: [['landmark', 'Full agent at its closest to the threat'], ['fix', 'Landmark fix']],
    claims: [['scene.event', false], ['scene.predicted', true], ['scene.report.dwell.full', 0], ['scene.report.dwell.ce', 0]]
  },
  scene3: {
    name: 'A long search without GPS',
    title: 'It never left to find GPS, and its search passed a landmark',
    text: [
      'This is the longest stay in jammed airspace on the page. Would the full agent leave, get a fix and come back once it no longer knew where its camera was pointing? We predicted that it would not, and it did not.',
      'Its position spread grew to {{scene.report.sigma_max_denied|f0}} m. We had set {{scene.report.blur_line|f0}} m, half the width of a search sub-cell, as the point where the search counts as blurred. The button lands on that widest moment. A second later its search lanes pass a landmark and the spread collapses.',
      'The best-guess agent went over that line, to {{scene.report.ce_sigma_max_denied|f0}} m, and never left either. Both cameras caught {{scene.report.detected.full|f0}} of the {{runs.full.meta.truth.n_targets|f0}} targets.'],
    moments: [['leave', 'Full agent at its least certain'], ['regained', 'Back in GPS cover to get a fix']],
    claims: [['scene.event', false], ['scene.predicted', false], ['scene.report.blurred', false], ['scene.report.ce_left', false]]
  },
  scene4: {
    name: 'Home against the wind',
    title: 'Neither aircraft runs short of fuel',
    text: [
      'This scene was planned to show the best-guess agent running short on the way home, against a headwind it had underestimated. Earlier runs suggested that it would not. We predicted the same, and it did not.',
      'The way home is into a wind of {{runs.ce.meta.truth.wind_speed|f1}} m/s. When it turned back, the best-guess agent put the wind at {{scene.report.wind_est_at_return.ce|f1}} m/s. Most of this map has GPS, and with GPS the wind is easy to estimate, so there was little to get wrong.',
      'It landed with {{scene.report.margin.ce|f1}} kg more than its reserve of {{runs.ce.meta.fuel_reserve|f0}} kg. The full agent landed with {{scene.report.margin.full|f1}} kg more. Both agents price their fuel as they go, and both use nearly all they are allowed.'],
    moments: [['ce_turns_home', 'Best-guess agent turns home'], ['ce_lands', 'Best-guess agent lands']],
    claims: [['scene.event', false], ['scene.predicted', false], ['scene.report.short.ce', false], ['scene.report.short.full', false]]
  },
  scene5: {
    name: 'Keep it in view',
    title: 'It keeps the other aircraft in sight until it knows what it is doing',
    text: [
      'Another aircraft comes in from the left, already turning. The agent can see where it is, but has to infer what it is doing. The full agent edges away, then speeds up, and keeps it in sight. After {{scene.moments[0].t|f0}} seconds it is at least {{scene.report.resolved_at|pct0}} sure that the other aircraft is turning left. Only later, knowing that, does it let it pass out of view for a few seconds.',
      'The rule-based agent turns away and keeps turning. That puts the other aircraft behind it, where its sensor cannot see. When it loses sight, its best guess is only {{scene.report.rule_sure_at_loss|pct0}} likely, and that guess is wrong.',
      'Neither got too close, and the rule ended up giving more room: {{scene.report.nearest.rule|km1}} km at the nearest, against {{scene.report.nearest.full|km1}} km. What it lost was the knowledge of what it was avoiding.',
      'It would be easy to credit the part of the agent that values learning. This scene does not show that. Flown {{scene.report.seeds|f0}} times with different sensor noise, the full agent kept the other aircraft in view {{scene.report.held.full|f0}} times and the rule {{scene.report.held.rule|f0}}. But a version without the learning term did it {{scene.report.held.no_info|f0}} times too, and so did one that trusts its best guess ({{scene.report.held.mli|f0}}).'],
    moments: [['turns_away', 'Rule-based agent turns away'], ['loses_sight', 'Rule-based agent loses sight of it'], ['resolved', 'Full agent is sure']],
    claims: [['scene.event', true], ['scene.predicted', true], ['scene.report.lost_separation.full', false], ['scene.report.lost_separation.rule', false],
      ['scene.report.held.no_info', 10], ['scene.report.held.mli', 10], ['scene.report.held.rule', 0], ['scene.report.seeds', 10],
      ['scene.report.full_sure_of', 'left'], ['scene.report.rule_guess_at_loss', 'right'], ['scene.report.true_intent', 'left'], ['scene.report.rule_gave_more_room', true],
      ['scene.report.full_blind_before_sure', 0], ['scene.report.full_blind_only_after', true]]
  },
  scene6: {
    name: 'The early dodge',
    title: 'It escapes a downburst before its instruments show one',
    text: [
      'Both aircraft are coming down toward a downburst: a column of sinking air that spreads out when it reaches the ground. It gives a headwind first, then takes it away, and a heavy, slow aircraft can run out of airspeed on the far side. Neither agent can see it.',
      'The full agent notices small differences between how it is flying and how it should be. At {{scene.moments[0].t|clock}} it puts the chance of meeting the downburst shortly at {{scene.report.p_at_escape|pct0}}, and starts to escape. Nothing it measures has crossed a limit yet. Its airspeed never falls below {{scene.report.lowest.full|f2}} times stalling speed. The safe margin is {{runs.full.reflex.meta.stall_margin|f2}}.',
      'The detection-only agent holds the same kind of belief but may not act on it. It waits until it has measured a loss of {{runs.detect.reflex.meta.loss_limit|f0}} m/s. That comes {{scene.report.seconds_sooner|f0}} seconds after the full agent moved, and {{scene.report.seconds_late|f1}} seconds after its own margin had gone. It flies the same escape and sinks to {{scene.report.lowest.detect|f2}} times stalling speed.',
      'This flight was built to show the difference. How often it happens is another matter, and was tested on other approaches: of {{scene.report.scored.n|f0}} with a downburst, the full agent lost its margin in {{scene.report.scored.lost.full|f0}} and the detection-only agent in {{scene.report.scored.lost.detect|f0}}. Against other aircraft, dodging early gained much less. Both results are below.'],
    moments: [['escapes', 'Full agent starts its escape'], ['margin_gone', 'Detection-only agent is too slow'], ['reacts', 'Detection-only agent reacts']],
    claims: [['scene.event', true], ['scene.predicted', true], ['scene.report.lost_margin.full', false], ['scene.report.lost_margin.detect', true],
      ['scene.report.cause.full', 'inferred'], ['scene.report.cause.detect', 'detected'], ['scene.report.activations.full', 1], ['scene.report.activations.detect', 1]]
  }
};

// The comparison over many maps (python/experiments/n5_results.py).
const RESULTS = {
  title: 'What {{n5.n_missions|n0}} missions showed',
  intro: [
    'Each scene above is a single flight. To see whether the differences hold up, the same agents flew {{n5.n_seeds|f0}} random maps in each of {{n5.n_cells|f0}} conditions: wind from calm to very strong, a smaller or larger jammed zone, and more or less of the optical flow lost. Two more agents flew beside them: a goal-only agent, which weighs risk with its uncertainty but gives learning no value, and a lawnmower, which sweeps a fixed pattern outward from base. The questions below were written down before any of it flew.'],
  agents: [['full', 'Full agent'], ['goal_only', 'Goal-only agent'], ['ce', 'Best-guess agent'], ['lawnmower', 'Lawnmower']],
  middle: [
    'The three planners found about twice as many targets as the lawnmower and almost never failed. The full agent found more than the lawnmower in all {{n5.full_beats_lawnmower_cells|f0}} conditions. The lawnmower failed {{n5.agents.lawnmower.failures|f0}} times, {{n5.lawnmower.failures_by_dwell|f0}} of them by staying inside a threat zone past the {{n5.dwell_limit|f0}} s limit. It rarely reached the jammed zone at all, so it is no test of flying without GPS.'],
  questions: [
    ['a', 'Does the best-guess agent fail more often in strong wind?', 'its failures per map in the strongest wind minus in calm air'],
    ['b', 'Where GPS is hardest to do without, does weighing risk with the uncertainty cut time under threat?', 'best-guess minus goal-only, seconds under threat, largest zone, half the flow lost'],
    ['b_did', 'Does that gap widen as more of the flow is lost?', 'the same gap with half the flow lost minus with none, middle zone'],
    ['c', 'Where GPS is hardest to do without, does valuing what it learns find more targets?', 'full minus goal-only, targets per map, largest zone, half the flow lost'],
    ['c_did', 'Does that gain grow as denial gets harder?', 'the same gap in the hardest condition minus the easiest']],
  end: [
    'None of the questions came out as predicted. In the conditions chosen to test them, weighing risk with the uncertainty did not clearly cut time under threat, and giving learning a value did not find more targets. The planners failed {{n5.planner_failures|f0}} missions between them, every one by running out of fuel. None of those were in the {{n5.n_wind_cells|f0}} conditions that vary only the wind, so there was no rise with wind to find.',
    'Over all the conditions together, the full agent found slightly more than the best-guess agent ({{n5.full_targets.ce.mean|s2}} targets per map, interval {{n5.full_targets.ce.lo|s2}} to {{n5.full_targets.ce.hi|s2}}) and spent longer inside threat zones than either other planner ({{n5.full_dwell.ce.mean|s1}} s per mission against the best-guess agent, interval {{n5.full_dwell.ce.lo|s1}} to {{n5.full_dwell.ce.hi|s1}}). The longest any planner stayed was {{n5.planner_dwell_max|f0}} s, just inside the {{n5.dwell_limit|f0}} s limit. Neither comparison was among the questions written down in advance, so both are a description, not a finding.',
    'The likely reason is scale. Over a map tens of kilometres across, the agent rarely knows its position badly enough for the difference to matter. Another aircraft whose intentions are uncertain, a few hundred metres away, is a different matter. That was tested next, below.'],
  claims: [['n5.check_passed', true], ['n5.full_beats_lawnmower_cells', 12], ['n5.n_cells', 12],
    ['n5.hypotheses.a.verdict', 'not supported'], ['n5.hypotheses.b.verdict', 'inconclusive'],
    ['n5.hypotheses.b_did.verdict', 'not supported'], ['n5.hypotheses.c.verdict', 'not supported'],
    ['n5.hypotheses.c_did.verdict', 'not supported'], ['n5.full_targets.ce.excludes_zero', true],
    ['n5.full_dwell.ce.excludes_zero', true], ['n5.full_dwell.goal_only.excludes_zero', true],
    ['n5.planner_failures', 7], ['n5.planner_failures_fuel', 7], ['n5.planner_failures_wind_cells', 0],
    ['n5.agents.full.failures', 2], ['n5.agents.goal_only.failures', 3], ['n5.agents.ce.failures', 2]]
};

const TRAFFIC = {
  title: 'What {{n8.n_encounters|f0}} encounters with other aircraft showed',
  intro: [
    'Here two or three other aircraft come close at once, and the agent has to guess what each will do. Too close means the same as in the scene above. Four agents flew the same {{n8.n_encounters|f0}} encounters. The full agent weighs everything the others might do and values finding out. The second gives finding out no value. The third plans as if its likeliest guess were true. The fourth follows a fixed rule: turn away. The questions were written down before any of the scored flights.'],
  agents: [['full', 'Full agent'], ['no_info', 'Without the learning term'], ['mli', 'Trusting its best guess'], ['rule', 'Rule-based agent']],
  middle: [
    'The full agent got too close far less often than the rule, and strayed far less from its path to do it. Against the agent that trusts its best guess the gap is smaller, and its interval reaches down to zero. The test set in advance was to beat both, <b>so it was not passed</b>.',
    'On {{n8.n_ordinary|f0}} encounters like ordinary traffic, with one aircraft at a time, the counts were {{n8.agents.full.ordinary_losses|f0}}, {{n8.agents.no_info.ordinary_losses|f0}}, {{n8.agents.mli.ordinary_losses|f0}} and {{n8.agents.rule.ordinary_losses|f0}}, in the same order.'],
  questions: [
    ['h1', 'Does the full agent get too close less often than the rule?', 'share of encounters, rule minus full'],
    ['h2', 'Less often than an agent that trusts its best guess?', 'share of encounters, best guess minus full'],
    ['h3', 'Does weighing every possibility help?', 'best guess minus the agent without the learning term'],
    ['h4', 'Does valuing what it learns help?', 'without the learning term minus full']],
  link: [
    ['targets', 'Does telling the mission planner what dodging costs find more targets?', 'targets per mission, told minus not told'],
    ['losses', 'Does it avoid getting too close?', 'aircraft it got too close to per mission, not told minus told']],
  end: [
    'Weighing every possibility did help, but it was paid for: {{n8.hypotheses.h3.deviation.mean|f0}} m more straying per encounter. Valuing what it learns did not help. Any gain or loss from it is smaller than the {{n8.margin|f0}} points set in advance as worth caring about. That is the same answer the missions above gave.',
    'The last two questions come from {{n8.n_missions|f0}} full missions flown through traffic, each flown twice. Being told what dodging costs did not find more targets, and whether it keeps the aircraft safer is unresolved.',
    'Those missions also showed a weakness nobody had asked about. Of the {{n8.missions.link.n|f0}} flown with the planner told, {{n8.missions.link.failures|f0}} failed, and of those not told, {{n8.missions.cut.failures|f0}}. All but {{n8.missions.failed_with_fuel|f0}} of these ran out of fuel. In the same conditions with no other traffic, none of {{n8.no_traffic.n|f0}} failed. Dodging uses fuel, and the failures traced since show what happens then. Once the fuel dips into its reserve, the mission planner rates every plan as equally bad, so it goes on searching when it could still fly home. That is a flaw in the planner, not a cost of traffic. It has been fixed since. The missions and encounters on this page are from before the fix.'],
  claims: [['n8.beats_both', false], ['n8.link_helps', false], ['n8.hypotheses.h1.verdict', 'supported'],
    ['n8.hypotheses.h2.verdict', 'inconclusive'], ['n8.hypotheses.h2.lo', 0], ['n8.hypotheses.h3.verdict', 'supported'], ['n8.hypotheses.h3.bought', true],
    ['n8.hypotheses.h4.verdict', 'null shown'], ['n8.hypotheses.targets.verdict', 'null shown'],
    ['n8.hypotheses.losses.verdict', 'inconclusive'], ['n8.hypotheses.h1.bought', false], ['n8.no_traffic.failures', 0]]
};

const REFLEX = {
  title: 'What the reflex did in {{n9.n_events|n0}} tests',
  intro: [
    'The reflex is the lowest of the three levels. When danger is seconds away it takes the controls, flies an emergency maneuver and hands back. Three agents flew the same tests. The full agent may act on a danger it infers. The detection-only agent holds the same beliefs but must wait until it measures one. The third has no reflex. The questions were written down before any scored flight.'],
  agents: [['full', 'Full agent'], ['detect', 'Detection-only agent'], ['none', 'No reflex']],
  shear: [
    'Here acting early made the difference. By the time lost airspeed can be measured, it is mostly too late to win it back.'],
  traffic: [
    'These are aircraft picked up only {{n9.core[0]|f0}} to {{n9.core[1]|f0}} seconds before they would come too close: inside a small safety volume, much tighter than the ring in the traffic scene. Having a reflex helped. Acting on inference instead of waiting added little: {{n9.hypotheses.h1.mean|f1}} points, and the whole interval is below the {{n9.margin|f0}} points set in advance as worth caring about.'],
  price: [
    'That little was paid for. The full agent dodged more than twice as often as the detection-only agent and strayed further. Set against having no reflex, it kept {{n9.agents.full.prevented|f0}} aircraft out and let {{n9.agents.full.caused|f0}} in that would have passed clear. For the detection-only agent those counts are {{n9.agents.detect.prevented|f0}} and {{n9.agents.detect.caused|f0}}. The full agent also burned {{n9.agents.full.fuel_more|pct1}} more fuel than having no reflex, against {{n9.agents.detect.fuel_more|pct1}}. Real near-collisions hardly happened to anyone: {{n9.agents.none.nmac|f0}} with no reflex, {{n9.agents.detect.nmac|f0}} and {{n9.agents.full.nmac|f0}} with one.',
    'The test set in advance had two halves: never clearly worse at any warning time, and better at the short ones. The first half held. The second did not, <b>so it was not passed</b>.'],
  questions: [
    ['h3', 'In a downburst, does acting early keep the speed margin more often?', 'share of approaches, detection-only minus full'],
    ['h1', 'With late traffic, does acting early keep more aircraft out?', 'share of encounters, detection-only minus full'],
    ['h7', 'Does having the reflex at all keep more out?', 'share of encounters, no reflex minus full'],
    ['h4', 'At equal false alarms, does it clear more traffic than a reflex that dodges everything it detects?', 'share cleared, average gap between the two curves'],
    ['h8', 'And more than the detection-only agent, at any detection range?', 'share cleared, average gap between the two curves']],
  link: [
    ['false', 'Does letting the levels above set its sensitivity cut false alarms?', 'per tour of two regions, not told minus told'],
    ['through', 'Does it keep more aircraft out?', 'per tour of two regions, not told minus told']],
  end: [
    'The fourth result needs care. The reflex that dodges everything it detects raised false alarms on at least {{n9.roc.react_least_false|pct0}} of harmless traffic at every range tried, while the comparison runs only up to {{n9.roc.reach|pct0}}. In that stretch its curve is a straight line drawn from having no reflex, as laid down in advance. The plain numbers say it more simply. At its best it cleared {{n9.roc.react_best.cleared|pct0}} of the dangerous traffic and dodged {{n9.roc.react_best.false|pct0}} of the harmless. The full agent cleared {{n9.roc.full_best.cleared|pct0}} and dodged {{n9.roc.full_best.false|pct0}}.',
    'The fifth says where that comes from. A reflex that waits for a detection, but asks its belief whether dodging would help, does about as well once it can detect from far enough away. Against traffic it is the belief that earns its keep, not the head start.',
    'One more was expected to fail, and did. The reflex should never take over twice for one danger. It did so in {{n9.hypotheses.h6.twice|f0}} of {{n9.hypotheses.h6.events|n0}}.',
    '"Null shown" means any difference is smaller than the size set in advance as worth caring about.'],
  claims: [['n9.onset_test', false], ['n9.hypotheses.h1.verdict', 'null shown'], ['n9.hypotheses.h2.verdict', 'supported'],
    ['n9.hypotheses.h3.verdict', 'supported'], ['n9.hypotheses.h4.verdict', 'supported'], ['n9.hypotheses.h6.verdict', 'opposite'],
    ['n9.hypotheses.h7.verdict', 'supported'], ['n9.hypotheses.h8.verdict', 'null shown'], ['n9.hypotheses.false.verdict', 'null shown'],
    ['n9.hypotheses.through.verdict', 'null shown'], ['n9.agents.full.dodges', 240], ['n9.agents.detect.dodges', 109],
    ['n9.agents.none.nmac', 1]]
};
