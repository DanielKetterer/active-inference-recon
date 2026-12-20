/* N4: the planner's primitive-path integrator, a line-for-line port of
 * mission/guidance.py's plan_path loop and Primitive.command. The Python
 * version is the reference; tests require the two to agree to 1e-9.
 *
 * kinds: 0..7 goto (Transit), 8 sweep, 9 orbit, 10..12 goto.
 */
#include <math.h>

#define SWEEP 8
#define ORBIT 9

static double wrap(double a) {
    double r = fmod(M_PI - a, 2.0 * M_PI);
    if (r < 0) r += 2.0 * M_PI;
    return M_PI - r;
}

static double hold(double psi, double want, double cap) {
    double b = 1.5 * wrap(want - psi);
    return b > cap ? cap : (b < -cap ? -cap : b);
}

static int pip(double px, double py, const double *v, int n) {
    int inside = 0;
    double x1 = v[2 * (n - 1)], y1 = v[2 * (n - 1) + 1];
    for (int i = 0; i < n; i++) {
        double x2 = v[2 * i], y2 = v[2 * i + 1];
        if ((y1 > py) != (y2 > py))
            if (px < x1 + (py - y1) * (x2 - x1) / (y2 - y1)) inside = !inside;
        x1 = x2; y1 = y2;
    }
    return inside;
}

/* jam: concatenated vertices; jam_n: vertex count per zone; jam_bb: 4 per zone */
static int jammed(double x, double y, const double *jam, const int *jam_n,
                  const double *jam_bb, int nz) {
    const double *v = jam;
    for (int z = 0; z < nz; z++) {
        const double *bb = jam_bb + 4 * z;
        if (x >= bb[0] && x <= bb[1] && y >= bb[2] && y <= bb[3] && pip(x, y, v, jam_n[z]))
            return 1;
        v += 2 * jam_n[z];
    }
    return 0;
}

static int near_lm(double x, double y, const double *lm, int nl, double r2) {
    for (int i = 0; i < nl; i++) {
        double dx = lm[2 * i] - x, dy = lm[2 * i + 1] - y;
        if (dx * dx + dy * dy <= r2) return 1;
    }
    return 0;
}

/* prm: 0 dt, 1 tau_phi, 2 wx, 3 wy, 4 V, 5 b_hat, 6 blk_T, 7 r_gps, 8 r_gv,
 *      9 r_flow, 10 r_lmk, 11 lrange, 12 fcap, 13 tmax, 14 arrive, 15 goto_bank,
 *      16 orbit_bank, 17 g0,
 *      fuel model: 18 rho, 19 S, 20 cdp, 21 k_ind, 22 p_avail, 23 eta, 24 bsfc, 25 mass0,
 *      26 max heading change per planner step,
 *      27 orbit-lock escape distance (ruling al: two turn radii at goto_bank),
 *      28 turn radius at goto_bank (ruling al)
 * st: x, y, psi, phi, fuel
 * tgt: target x, y (goto / sweep approach)
 * lanes: 3 x (lx, d, y_end)
 * out_blocks: max_blocks x 8; out_xy: (max_steps+1) x 2
 * out_end: x, y, psi, phi, fuel, duration
 * returns number of blocks, or -1 on overflow */
int plan_path(int kind, const double *prm, const double *st, const double *tgt,
              const double *lanes, const double *jam, const int *jam_n,
              const double *jam_bb, int nz, const double *lm, int nl,
              double *out_blocks, int max_blocks, double *out_xy, int max_steps,
              double *out_end, int *out_nsteps) {
    double dt = prm[0], a_phi = 1.0 - exp(-dt / prm[1]);
    double wx = prm[2], wy = prm[3], V = prm[4], b_hat = prm[5], blk_T = prm[6];
    double r_gps = prm[7], r_gv = prm[8], r_flow = prm[9], r_lmk = prm[10];
    double lr2 = prm[11] * prm[11], fcap = prm[12], tmax = prm[13];
    double arrive = prm[14], goto_bank = prm[15], orbit_bank = prm[16], g0 = prm[17];
    double rho = prm[18], S = prm[19], cdp = prm[20], k_ind = prm[21];
    double p_avail = prm[22], eta = prm[23], bsfc = prm[24], mass0 = prm[25];
    double tcap = prm[26], bturn = 0.0, esc = prm[27], Rg = prm[28];
    int extend = 0, pursue = 0;
    double x = st[0], y = st[1], psi = st[2], phi = st[3], fuel = st[4];
    double turned = 0.0, prev_psi = psi;
    int lane = -1;
    double bt = 0, bc = 0, bs = 0, bg = 0, bv = 0, bf = 0, bl = 0, t = 0;
    int nb = 0, ns = 0;
    out_xy[0] = x; out_xy[1] = y;
    while (t < tmax) {
        /* ---- command (Primitive.command) */
        double phi_c = 0.0;
        int done = 0;
        if (kind == ORBIT) {
            turned += fabs(wrap(psi - prev_psi));
            prev_psi = psi;
            phi_c = orbit_bank;
            done = turned >= 2.0 * M_PI;
        } else {
            int lanes_phase = (kind == SWEEP && lane >= 0);
            if (!lanes_phase) {
                if (hypot(tgt[0] - x, tgt[1] - y) < arrive) {
                    if (kind == SWEEP) { lane = 0; lanes_phase = 1; }
                    else done = 1;
                } else {
                    /* ruling al (Primitive.command, line for line) */
                    double dist = hypot(tgt[0] - x, tgt[1] - y);
                    int level = 0;
                    turned += wrap(psi - prev_psi);   /* signed */
                    prev_psi = psi;
                    if (extend) {
                        if (dist <= esc) level = 1;
                        else { extend = 0; pursue = 1; turned = 0.0; }
                    } else if (!pursue) {
                        double sn = sin(psi), cs = cos(psi);
                        if (hypot(tgt[0] - (x - Rg * sn), tgt[1] - (y + Rg * cs)) < Rg ||
                            hypot(tgt[0] - (x + Rg * sn), tgt[1] - (y - Rg * cs)) < Rg) {
                            extend = 1; level = 1;
                        } else { pursue = 1; turned = 0.0; }
                    } else if (fabs(turned) >= 2.0 * M_PI) {
                        extend = 1; pursue = 0; level = 1;
                    }
                    phi_c = level ? 0.0 : hold(psi, atan2(tgt[1] - y, tgt[0] - x), goto_bank);
                }
            }
            if (lanes_phase && !done) {
                double lx = lanes[3 * lane], d = lanes[3 * lane + 1], ye = lanes[3 * lane + 2];
                if (d * (y - ye) > 0) {
                    lane++;
                    if (lane == 3) { done = 1; }
                    else { lx = lanes[3 * lane]; d = lanes[3 * lane + 1]; ye = lanes[3 * lane + 2]; }
                }
                if (!done) {
                    double want = d * M_PI / 2 + d * atan((x - lx) / 500.0);
                    phi_c = hold(psi, want, orbit_bank);
                }
            }
        }
        if (done) break;
        /* ---- one 3-DOF step on the mean */
        double m = mass0 - fuel;
        double q = 0.5 * rho * V * V;
        double cl = m * g0 / (cos(phi) * q * S);
        double preq = q * S * V * (cdp + k_ind * cl * cl);
        if (preq > p_avail) preq = p_avail;
        double ff = preq / eta * bsfc;
        double psi_dot = g0 * tan(phi) / V;
        x += (V * cos(psi) + wx) * dt;
        y += (V * sin(psi) + wy) * dt;
        psi = wrap(psi + psi_dot * dt);
        bturn += fabs(psi_dot * dt);
        phi += (phi_c - phi) * a_phi;
        fuel += ff * dt;
        t += dt;
        ns++;
        if (ns > max_steps) return -1;
        out_xy[2 * ns] = x; out_xy[2 * ns + 1] = y;
        /* ---- measurements this step would bring */
        double pm = psi + b_hat;
        bt += dt; bc += cos(pm); bs += sin(pm);
        if (!jammed(x, y, jam, jam_n, jam_bb, nz)) { bg += r_gps; bv += r_gv; }
        if (fabs(phi) <= fcap) bf += r_flow;
        if (near_lm(x, y, lm, nl, lr2)) bl += r_lmk;
        if (bt >= blk_T - 1e-9 || bturn >= tcap - 1e-12) {
            if (nb >= max_blocks) return -1;
            double *o = out_blocks + 8 * nb++;
            o[0] = bt; o[1] = atan2(bs, bc); o[2] = bg; o[3] = bv; o[4] = bf; o[5] = bl;
            o[6] = x; o[7] = y;
            bt = bc = bs = bg = bv = bf = bl = bturn = 0;
        }
    }
    if (bt > 1e-9) {
        if (nb >= max_blocks) return -1;
        double *o = out_blocks + 8 * nb++;
        o[0] = bt; o[1] = atan2(bs, bc); o[2] = bg; o[3] = bv; o[4] = bf; o[5] = bl;
        o[6] = x; o[7] = y;
    }
    out_end[0] = x; out_end[1] = y; out_end[2] = psi; out_end[3] = phi;
    out_end[4] = fuel; out_end[5] = t;
    *out_nsteps = ns;
    return nb;
}
