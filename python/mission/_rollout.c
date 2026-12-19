/* N5: the covariance rollout of mission/rollout.py in C, one plan node at a
   time instead of numpy batches of small matrices. Line for line the same
   equations: predict (nav_ekf.predict), then for each measurement kind a
   Joseph-form update with R / n, the mean never updated. State
   [x, y, w'x, w'y, b, k, g'x, g'y]. Parameter vector pr:
   0 sigma_V, 1 sigma_psi, 2 q_wind, 3 q_bias, 4 q_scale, 5 sigma_gust,
   6 T_gust, 7 gps_pos, 8 gps_vel, 9 flow_rel, 10 landmark. */
#include <math.h>
#include <string.h>

#define N 8

static void mm(int n, int k, int m, const double *A, const double *B, double *C)
{   /* C (n x m) = A (n x k) B (k x m) */
    for (int i = 0; i < n; i++)
        for (int j = 0; j < m; j++) {
            double s = 0.0;
            for (int l = 0; l < k; l++) s += A[i * k + l] * B[l * m + j];
            C[i * m + j] = s;
        }
}

static void mmT(int n, int k, int m, const double *A, const double *B, double *C)
{   /* C (n x m) = A (n x k) B^T, B (m x k) */
    for (int i = 0; i < n; i++)
        for (int j = 0; j < m; j++) {
            double s = 0.0;
            for (int l = 0; l < k; l++) s += A[i * k + l] * B[j * k + l];
            C[i * m + j] = s;
        }
}

static void sym(double *P)
{
    for (int i = 0; i < N; i++)
        for (int j = i + 1; j < N; j++) {
            double v = 0.5 * (P[i * N + j] + P[j * N + i]);
            P[i * N + j] = P[j * N + i] = v;
        }
}

static double logdet4(const double *A)
{   /* log |det| by LU with partial pivoting (as numpy slogdet) */
    double a[16];
    memcpy(a, A, sizeof a);
    double ld = 0.0;
    for (int c = 0; c < 4; c++) {
        int p = c;
        for (int r = c + 1; r < 4; r++) if (fabs(a[r * 4 + c]) > fabs(a[p * 4 + c])) p = r;
        if (p != c) for (int j = 0; j < 4; j++) { double t = a[c * 4 + j]; a[c * 4 + j] = a[p * 4 + j]; a[p * 4 + j] = t; }
        double d = a[c * 4 + c];
        ld += log(fabs(d));
        for (int r = c + 1; r < 4; r++) {
            double f = a[r * 4 + c] / d;
            for (int j = c; j < 4; j++) a[r * 4 + j] -= f * a[c * 4 + j];
        }
    }
    return ld;
}

static void cal(const double *P, const double *R0, double *out)
{
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            out[i * 4 + j] = P[(i + 2) * N + (j + 2)] + (R0 ? R0[i * 4 + j] : 0.0);
}

static void predict(double *m, double *P, double V, double psi, double dt, double n_in,
                    const double *pr)
{
    double b = m[4], k = m[5];
    double Vh = V / (1.0 + k);
    double u[2] = {cos(psi), sin(psi)}, up[2] = {-sin(psi), cos(psi)};
    double cb = cos(-b), sb = sin(-b);
    double Rb[4] = {cb, -sb, sb, cb};
    double cB = cos(b), sB = sin(b);
    double dR[4] = {-sB, cB, -cB, -sB};          /* d R(-b) / d b */
    double vg[2] = {Vh * u[0] + m[2] + m[6], Vh * u[1] + m[3] + m[7]};
    double a = exp(-dt / pr[6]);
    m[0] += dt * (Rb[0] * vg[0] + Rb[1] * vg[1]);
    m[1] += dt * (Rb[2] * vg[0] + Rb[3] * vg[1]);
    m[6] *= a; m[7] *= a;
    double F[N * N];
    memset(F, 0, sizeof F);
    for (int i = 0; i < N; i++) F[i * N + i] = 1.0;
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) {
            F[i * N + 2 + j] = dt * Rb[i * 2 + j];
            F[i * N + 6 + j] = dt * Rb[i * 2 + j];
        }
    for (int i = 0; i < 2; i++) {
        F[i * N + 4] = dt * (dR[i * 2] * vg[0] + dR[i * 2 + 1] * vg[1]);
        F[i * N + 5] = -(dt * V / ((1.0 + k) * (1.0 + k))) * (Rb[i * 2] * u[0] + Rb[i * 2 + 1] * u[1]);
    }
    F[6 * N + 6] = a; F[7 * N + 7] = a;
    double Gc[4] = {u[0] / (1.0 + k), Vh * up[0], u[1] / (1.0 + k), Vh * up[1]};
    double G[4];
    mm(2, 2, 2, Rb, Gc, G);
    for (int i = 0; i < 4; i++) G[i] *= dt;
    double nin = n_in > 1.0 ? n_in : 1.0;
    double qv = pr[0] * pr[0] / nin, qp = pr[1] * pr[1] / nin;
    double Q[N * N];
    memset(Q, 0, sizeof Q);
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++)
            Q[i * N + j] = G[i * 2] * qv * G[j * 2] + G[i * 2 + 1] * qp * G[j * 2 + 1];
    Q[2 * N + 2] = Q[3 * N + 3] = pr[2] * dt;
    Q[4 * N + 4] = pr[3] * dt;
    Q[5 * N + 5] = pr[4] * dt;
    Q[6 * N + 6] = Q[7 * N + 7] = pr[5] * pr[5] * (1 - a * a);
    double FP[N * N], P2[N * N];
    mm(N, N, N, F, P, FP);
    mmT(N, N, N, FP, F, P2);
    for (int i = 0; i < N * N; i++) P[i] = P2[i] + Q[i];
    sym(P);
}

/* H (2 x 8) and R (2 x 2) for a kind: 0 gps_pos, 1 gps_vel, 2 flow, 3 landmark */
static void H_R(int kind, const double *m, double V, double psi, const double *pr,
                double *H, double *R)
{
    memset(H, 0, 2 * N * sizeof(double));
    double k = m[5];
    if (kind == 0 || kind == 3) {
        H[0 * N + 0] = 1.0; H[1 * N + 1] = 1.0;
        double s2 = kind == 0 ? pr[7] * pr[7] : pr[10] * pr[10];
        R[0] = s2; R[1] = 0.0; R[2] = 0.0; R[3] = s2;
        return;
    }
    double Vh = V / (1.0 + k);
    double u[2] = {cos(psi), sin(psi)}, up[2] = {-sin(psi), cos(psi)};
    double gV = pr[0] * pr[0], gP = pr[1] * pr[1];
    double Gin[4];
    if (kind == 1) {
        double b = m[4];
        double cb = cos(-b), sb = sin(-b);
        double Rb[4] = {cb, -sb, sb, cb};
        double cB = cos(b), sB = sin(b);
        double dR[4] = {-sB, cB, -cB, -sB};
        double vg[2] = {Vh * u[0] + m[2] + m[6], Vh * u[1] + m[3] + m[7]};
        for (int i = 0; i < 2; i++) {
            for (int j = 0; j < 2; j++) { H[i * N + 2 + j] = Rb[i * 2 + j]; H[i * N + 6 + j] = Rb[i * 2 + j]; }
            H[i * N + 4] = dR[i * 2] * vg[0] + dR[i * 2 + 1] * vg[1];
            H[i * N + 5] = -(V / ((1.0 + k) * (1.0 + k))) * (Rb[i * 2] * u[0] + Rb[i * 2 + 1] * u[1]);
        }
        double Gc[4] = {u[0] / (1.0 + k), Vh * up[0], u[1] / (1.0 + k), Vh * up[1]};
        mm(2, 2, 2, Rb, Gc, Gin);
        double base = pr[8] * pr[8];
        for (int i = 0; i < 2; i++)
            for (int j = 0; j < 2; j++)
                R[i * 2 + j] = (i == j ? base : 0.0) + Gin[i * 2] * gV * Gin[j * 2] + Gin[i * 2 + 1] * gP * Gin[j * 2 + 1];
        return;
    }
    /* flow */
    double cp = cos(-psi), sp = sin(-psi);
    double Rp[4] = {cp, -sp, sp, cp};
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) { H[i * N + 2 + j] = Rp[i * 2 + j]; H[i * N + 6 + j] = Rp[i * 2 + j]; }
    H[0 * N + 5] = -V / ((1.0 + k) * (1.0 + k));
    double c = cos(psi), s = sin(psi);
    double dRp[4] = {-s, c, -c, -s};
    double wg[2] = {m[2] + m[6], m[3] + m[7]};
    double col1[2] = {dRp[0] * wg[0] + dRp[1] * wg[1], dRp[2] * wg[0] + dRp[3] * wg[1]};
    Gin[0] = 1.0 / (1.0 + k); Gin[1] = col1[0];
    Gin[2] = 0.0;             Gin[3] = col1[1];
    double fr = (pr[9] * Vh) * (pr[9] * Vh);
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++)
            R[i * 2 + j] = (i == j ? fr : 0.0) + Gin[i * 2] * gV * Gin[j * 2] + Gin[i * 2 + 1] * gP * Gin[j * 2 + 1];
}

static void update(const double *m, double *P, int kind, double V, double psi, double n,
                   const double *pr)
{
    if (n <= 0.0) return;
    double H[2 * N], R[4];
    H_R(kind, m, V, psi, pr, H, R);
    for (int i = 0; i < 4; i++) R[i] /= n;
    double HP[2 * N], S[4];
    mm(2, N, N, H, P, HP);
    mmT(2, N, 2, HP, H, S);
    for (int i = 0; i < 4; i++) S[i] += R[i];
    double det = S[0] * S[3] - S[1] * S[2];
    double Si[4] = {S[3] / det, -S[1] / det, -S[2] / det, S[0] / det};
    /* K = (S^-1 H P)^T, (8 x 2) */
    double SiHP[2 * N], K[N * 2];
    mm(2, 2, N, Si, HP, SiHP);
    for (int i = 0; i < N; i++) { K[i * 2] = SiHP[i]; K[i * 2 + 1] = SiHP[N + i]; }
    double IKH[N * N];
    mm(N, 2, N, K, H, IKH);
    for (int i = 0; i < N * N; i++) IKH[i] = -IKH[i];
    for (int i = 0; i < N; i++) IKH[i * N + i] += 1.0;
    double A[N * N], P2[N * N], KR[N * 2], KRK[N * N];
    mm(N, N, N, IKH, P, A);
    mmT(N, N, N, A, IKH, P2);
    mm(N, 2, 2, K, R, KR);
    mmT(N, 2, N, KR, K, KRK);
    for (int i = 0; i < N * N; i++) P[i] = P2[i] + KRK[i];
    sym(P);
}

/* blocks (B, T, 8): [dt, psi, n_gps_pos, n_gps_vel, n_flow, n_landmark, ...] */
void rollout(int B, int T, const double *m0, const double *P0, const double *blocks,
             const double *Vm, const double *pr, double sps, const double *R0,
             double *P_end, double *m_end, double *P_xy, double *ig_net, double *ig_step)
{
    double cbuf[16];
    for (int bi = 0; bi < B; bi++) {
        double m[N], P[N * N];
        memcpy(m, m0 + bi * N, sizeof m);
        memcpy(P, P0 + bi * N * N, sizeof P);
        double V = Vm[bi];
        cal(P, R0, cbuf);
        double ld_start = logdet4(cbuf);
        double ig = 0.0;
        int j = 0;
        for (; j < T; j++) {
            const double *bl = blocks + ((size_t)bi * T + j) * 8;
            double dt = bl[0], psi = bl[1];
            if (!(dt > 0.0)) break;
            predict(m, P, V, psi, dt, dt * sps, pr);
            cal(P, NULL, cbuf);
            double ld0 = logdet4(cbuf);
            for (int kind = 0; kind < 4; kind++) update(m, P, kind, V, psi, bl[2 + kind], pr);
            cal(P, NULL, cbuf);
            ig += 0.5 * (ld0 - logdet4(cbuf));
            double *px = P_xy + ((size_t)bi * T + j) * 4;
            px[0] = P[0]; px[1] = P[1]; px[2] = P[N]; px[3] = P[N + 1];
        }
        for (; j < T; j++) {
            double *px = P_xy + ((size_t)bi * T + j) * 4;
            px[0] = P[0]; px[1] = P[1]; px[2] = P[N]; px[3] = P[N + 1];
        }
        cal(P, R0, cbuf);
        ig_net[bi] = 0.5 * (ld_start - logdet4(cbuf));
        ig_step[bi] = ig;
        memcpy(P_end + bi * N * N, P, sizeof P);
        memcpy(m_end + bi * N, m, sizeof m);
    }
}
