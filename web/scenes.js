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
  later1: {
    name: 'Keep it in view',
    title: 'Keeping another aircraft in view is not built yet',
    text: ['The next scene will show an intruder whose intentions are unknown, and an agent that keeps it in its field of view until it can tell what the intruder is doing. It needs the tactical level, which tracks other traffic. That level has not been written, so there is nothing to play here.']
  },
  later2: {
    name: 'The early dodge',
    title: 'Dodging a hazard before seeing it is not built yet',
    text: ['The last scene will show a reflex that starts an emergency manoeuvre on a predicted hazard, before any sensor has detected it. The aircraft physics it needs is built and tested. The reflex itself has not been written, so there is nothing to play here.']
  }
};
