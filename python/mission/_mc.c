/* N5: mc_terms in C (mission/search_terms.py). Same estimator, same Sobol
   draws: for each state group g and draw m, the report sequence is
   O_t = [U_mt < L_gt]; the log-likelihood under group s is
       ll_s = sum_t ln(1 - L_st) + sum_{t: O_t = 1} (ln L_st - ln(1 - L_st)),
   a fixed baseline plus the few detections (Pfa = 0.02), so a draw costs
   S x (#detections) instead of S x T. Draws with 0 or 1 detections (most
   of them) take one of only T + 1 patterns, whose normalisers logZ are
   computed once per cell. Then
       IG    += w_g mean_m (ll_g - logZ),  logZ = logsumexp_s (ll_s + ln w_s)
       cross += w_g mean_m [1 - P(absent | O) >= thr]. */
#include <math.h>
#include <stdlib.h>

void mc_terms(int S, int T, int M, const double *w, const double *L, int ag, double q_abs,
              const double *U, double thr, int already, double *ig_out, double *cross_out)
{
    double *base = malloc(S * sizeof(double));
    double *dlt = malloc((size_t)S * T * sizeof(double));
    double *logw = malloc(S * sizeof(double));
    double *ll = malloc(S * sizeof(double));
    int *det = malloc(T * sizeof(int));
    double lqa = log(q_abs > 1e-300 ? q_abs : 1e-300);
    for (int s = 0; s < S; s++) {
        double b = 0.0;
        for (int t = 0; t < T; t++) {
            double l = L[s * T + t];
            double l1 = log1p(-l);
            b += l1;
            dlt[s * T + t] = log(l) - l1;
        }
        base[s] = b;
        logw[s] = log(w[s] > 1e-300 ? w[s] : 1e-300);
    }
    /* logZ for the empty pattern and for each single detection t */
    double *lz1 = malloc((T + 1) * sizeof(double));
    for (int t = -1; t < T; t++) {
        double mx = -INFINITY;
        for (int s = 0; s < S; s++) {
            double a = base[s] + (t >= 0 ? dlt[s * T + t] : 0.0) + logw[s];
            ll[s] = a;
            if (a > mx) mx = a;
        }
        double z = 0.0;
        for (int s = 0; s < S; s++) z += exp(ll[s] - mx);
        lz1[t + 1] = mx + log(z);
    }
    double ig = 0.0, cross = 0.0;
    for (int g = 0; g < S; g++) {
        if (w[g] <= 0.0) continue;
        double sig = 0.0, scr = 0.0;
        const double *Lg = L + g * T;
        for (int m = 0; m < M; m++) {
            const double *u = U + (size_t)m * T;
            int nd = 0;
            for (int t = 0; t < T; t++) if (u[t] < Lg[t]) det[nd++] = t;
            if (nd <= 1) {
                int t1 = nd ? det[0] : -1;
                double lzp = lz1[t1 + 1];
                double llg = base[g] + (nd ? dlt[g * T + t1] : 0.0);
                sig += llg - lzp;
                if (!already) {
                    double lla = base[ag] + (nd ? dlt[ag * T + t1] : 0.0);
                    double pa = exp(lqa + lla - lzp);
                    if (1.0 - pa >= thr) scr += 1.0;
                }
                continue;
            }
            double mx = -INFINITY;
            for (int s = 0; s < S; s++) {
                double v = base[s];
                const double *ds = dlt + s * T;
                for (int k = 0; k < nd; k++) v += ds[det[k]];
                ll[s] = v;
                double a = v + logw[s];
                if (a > mx) mx = a;
            }
            double z = 0.0;
            for (int s = 0; s < S; s++) z += exp(ll[s] + logw[s] - mx);
            double logZ = mx + log(z);
            sig += ll[g] - logZ;
            if (!already) {
                double pa = exp(lqa + ll[ag] - logZ);
                if (1.0 - pa >= thr) scr += 1.0;
            }
        }
        ig += w[g] * sig / M;
        cross += w[g] * scr / M;
    }
    *ig_out = ig > 0.0 ? ig : 0.0;
    *cross_out = cross;
    free(base); free(dlt); free(logw); free(ll); free(det); free(lz1);
}
