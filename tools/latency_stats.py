#!/usr/bin/env python3
"""Statistics for repeated timing trials (E-stop, command, lost-link latency).

Same method as the 2025 85 % REII report: n >= 30 trials, one-sided one-sample t-test
against the requirement limit (H0: mean >= limit), plot of every trial.

Input: a CSV with one trial per row and a column of times in ms (default column
'delay_ms'), e.g. typed in while reading the oscilloscope cursors:

    trial,delay_ms,note
    1,14.2,
    2,15.0,

    python latency_stats.py estop_trials.csv --limit 1500 --alpha 0.005 --title "E-stop -> SPWM idle"
    python latency_stats.py cmd_trials.csv --limit 50 --title "Dashboard magnet click -> J3.6"

Writes <name>_stats.json, <name>_stats.md and <name>.png next to the CSV.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics as st
import sys
from pathlib import Path


def _betacf(a: float, b: float, x: float) -> float:
    """Continued fraction for the regularised incomplete beta (Numerical Recipes, Lentz)."""
    tiny, qab, qap, qam = 1e-300, a + b, a + 1.0, a - 1.0
    c, d = 1.0, 1.0 - qab * x / qap
    d = 1.0 / (d if abs(d) > tiny else tiny)
    h = d
    for m in range(1, 300):
        m2 = 2 * m
        aa = m * (b - m) * x / ((qam + m2) * (a + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / c
        c = c if abs(c) > tiny else tiny
        h *= d * c
        aa = -(a + m) * (qab + m) * x / ((a + m2) * (qap + m2))
        d = 1.0 + aa * d
        d = 1.0 / (d if abs(d) > tiny else tiny)
        c = 1.0 + aa / c
        c = c if abs(c) > tiny else tiny
        delta = d * c
        h *= delta
        if abs(delta - 1.0) < 1e-14:
            break
    return h


def betainc(a: float, b: float, x: float) -> float:
    if x <= 0:
        return 0.0
    if x >= 1:
        return 1.0
    lbt = math.lgamma(a + b) - math.lgamma(a) - math.lgamma(b) + a * math.log(x) + b * math.log(1 - x)
    if x < (a + 1) / (a + b + 2):
        return math.exp(lbt) * _betacf(a, b, x) / a
    return 1.0 - math.exp(lbt) * _betacf(b, a, 1 - x) / b


def t_cdf(t: float, df: int) -> float:
    x = df / (df + t * t)
    p = 0.5 * betainc(df / 2, 0.5, x)
    return p if t < 0 else 1 - p


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", type=Path)
    ap.add_argument("--column", default="delay_ms")
    ap.add_argument("--limit", type=float, required=True, help="requirement limit in ms (mean must be below it)")
    ap.add_argument("--alpha", type=float, default=0.05, help="significance level (0.005 for safety functions)")
    ap.add_argument("--title", default=None)
    a = ap.parse_args()

    vals = []
    with a.csv.open(newline="", encoding="utf-8") as fh:
        for r in csv.DictReader(fh):
            v = (r.get(a.column) or "").strip()
            if v:
                vals.append(float(v))
    n = len(vals)
    if n < 2:
        raise SystemExit("need at least 2 trials")
    mean, sd = st.mean(vals), st.stdev(vals)
    t = (mean - a.limit) / (sd / math.sqrt(n)) if sd > 0 else float("-inf")
    p = t_cdf(t, n - 1) if sd > 0 else 0.0
    res = {
        "file": a.csv.name, "title": a.title or a.csv.stem, "n": n, "mean_ms": round(mean, 3),
        "stdev_ms": round(sd, 3), "min_ms": min(vals), "max_ms": max(vals),
        "limit_ms": a.limit, "all_below_limit": max(vals) < a.limit,
        "t": round(t, 3), "df": n - 1, "p_one_sided": p, "alpha": a.alpha,
        "h0_rejected_mean_below_limit": p < a.alpha,
        "confidence_pct": round(100 * (1 - a.alpha), 2),
        "enough_trials": n >= 30,
    }
    stem = a.csv.with_suffix("")
    Path(f"{stem}_stats.json").write_text(json.dumps(res, indent=2), encoding="utf-8")
    md = (f"## {res['title']}\n\n"
          f"| n | mean | s | min | max | limit | t | p (one-sided) | result |\n|---|---|---|---|---|---|---|---|---|\n"
          f"| {n} | {mean:.2f} ms | {sd:.2f} ms | {min(vals):.2f} ms | {max(vals):.2f} ms | {a.limit:g} ms | "
          f"{t:.2f} | {p:.3g} | {'mean < limit with ' + str(res['confidence_pct']) + ' % confidence' if res['h0_rejected_mean_below_limit'] else 'NOT shown'} |\n\n"
          f"t = (x̄ − μ0) / (s / √n), μ0 = limit, df = n − 1. "
          f"{'' if res['enough_trials'] else 'Fewer than 30 trials: add more before using this in the report. '}"
          f"{'Every trial was below the limit.' if res['all_below_limit'] else 'At least one trial exceeded the limit - report it.'}\n")
    Path(f"{stem}_stats.md").write_text(md, encoding="utf-8")
    print(md)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(1, 2, figsize=(10, 3.6), gridspec_kw={"width_ratios": [2, 1]})
        ax[0].plot(range(1, n + 1), vals, "o", color="#3b6ea8")
        ax[0].axhline(mean, color="grey", ls=":", label=f"mean {mean:.1f} ms")
        ax[0].axhline(a.limit, color="red", ls="--", label=f"limit {a.limit:g} ms")
        ax[0].set(xlabel="trial", ylabel="ms", title=res["title"])
        ax[0].legend()
        ax[1].hist(vals, bins=min(12, max(4, n // 3)), color="#3b6ea8")
        ax[1].set(xlabel="ms", ylabel="trials")
        fig.tight_layout()
        fig.savefig(f"{stem}.png", dpi=130)
        print(f"wrote {stem}.png")
    except ImportError:
        print("matplotlib not installed - plot skipped")
    print(f"wrote {stem}_stats.json, {stem}_stats.md")
    return 0


if __name__ == "__main__":
    sys.exit(main())
