"""How many seeds N8's comparison needs, and how H5.9's statistics behave when
the outcome is rare (hypotheses.md, "N8. Statistics"). Pure statistics: no
simulator is imported and no mission is flown.

One seed gives a paired difference d = (baseline lost) - (full lost), in
{-1, 0, 1}. With the baseline losing at rate p0, full at p1, and a share
`both` of full's losses shared with the baseline, the two discordant rates are
    b = P(d = +1) = p0 - both * p1        c = P(d = -1) = (1 - both) * p1
The interval is H5.9's: the percentile bootstrap of the mean difference. A
resample of n paired differences is a multinomial draw, so it is drawn directly.

    python tools/n8_power.py            # about a minute
"""
import numpy as np

N_SIM, N_BOOT = 4000, 2000
SEEDS = (50, 100, 200, 400)
rng = np.random.default_rng(0)


def discordant(p0, p1, both=0.5):
    return p0 - both * p1, (1 - both) * p1


def intervals(b, c, n):
    """Point estimates and 95% percentile-bootstrap intervals, N_SIM studies."""
    k = rng.multinomial(n, [b, c, 1 - b - c], size=N_SIM)
    u, inv = np.unique(k, axis=0, return_inverse=True)       # equal counts share a bootstrap
    lo, hi = np.empty(len(u)), np.empty(len(u))
    for i, row in enumerate(u):
        r = rng.multinomial(n, row / n, size=N_BOOT)
        lo[i], hi[i] = np.percentile((r[:, 0] - r[:, 1]) / n, [2.5, 97.5])
    inv = inv.ravel()
    return (k[:, 0] - k[:, 1]) / n, lo[inv], hi[inv], (k[:, :2].sum(1) == 0)


def main():
    print("Power: share of studies whose interval excludes 0 (baseline worse)")
    print("  baseline -> full loss rate   " + "".join(f"n={n:<7d}" for n in SEEDS))
    for p0, p1 in ((0.05, 0.02), (0.10, 0.05), (0.20, 0.10), (0.20, 0.15), (0.40, 0.30)):
        row = []
        for n in SEEDS:
            _, lo, _, _ = intervals(*discordant(p0, p1), n)
            row.append((lo > 0).mean())
        print(f"  {p0:4.0%} -> {p1:4.0%}                 " + "".join(f"{v:<9.2f}" for v in row))

    print("\nNo true difference: false 'supported' rate (one side, nominal 0.025), and share")
    print("of studies with no discordant seed, where the interval is [0, 0]")
    for p in (0.02, 0.05, 0.10, 0.20):
        b, c = discordant(p, p)
        out = []
        for n in SEEDS:
            _, lo, _, empty = intervals(b, c, n)
            out.append(f"{(lo > 0).mean():.3f}/{empty.mean():.2f}")
        print(f"  loss rate {p:4.0%}   " + "   ".join(f"n={n}: {v}" for n, v in zip(SEEDS, out)))

    print("\nNull shown: share of studies whose interval lies inside +/- margin when the true")
    print("difference is 0")
    for m in (0.05, 0.10):
        for p in (0.05, 0.10, 0.20):
            b, c = discordant(p, p)
            row = []
            for n in SEEDS:
                _, lo, hi, empty = intervals(b, c, n)
                # an empty study is judged by the exact bound on the discordant rate
                bound = 1 - 0.025 ** (1 / n)
                row.append(np.where(empty, bound < m, (lo > -m) & (hi < m)).mean())
            print(f"  margin {m:4.0%}, loss rate {p:4.0%}   "
                  + "".join(f"n={n}: {v:<7.2f}" for n, v in zip(SEEDS, row)))
    print("\nLargest discordant rate still compatible with seeing none (exact 95%, two-sided):")
    print("  " + "   ".join(f"n={n}: {1 - 0.025 ** (1 / n):.1%}" for n in SEEDS))


if __name__ == "__main__":
    main()
