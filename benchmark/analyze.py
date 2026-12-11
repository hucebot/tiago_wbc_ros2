#!/usr/bin/env python3
"""Analyse bench_qp.py results: source-built vs pip OpenSoT.

    python3 analyze.py results/            -> results/summary.{json,md}, results/fig_*.png

Statistics
----------
* Steady state = every tick except the first WARM ticks of each scenario (the
  first ticks hold solver/back-end initialisation and are reported separately
  as "cold start").
* Per (build, back-end, scenario, phase): pooled-tick median / mean / p95 / p99 / max
  plus the median of each run (run-to-run spread).
* pip/source ratio of medians with a 95 % hierarchical bootstrap CI: resample
  runs (with replacement), then ticks within the chosen runs. Ticks inside a run
  are autocorrelated, so resampling runs is what makes the CI honest.
* Equivalence: same initial state + same targets -> the joint trajectories of
  both builds should agree to ~numerical precision.
"""

import glob
import json
import os
import sys
from collections import defaultdict

import numpy as np

WARM = 10
PHASES = ("model", "refs", "stack", "solve", "integ", "total")
SCEN = ("hold", "reach", "circle", "self_collision", "obstacle", "base_drive")
LABELS = ("source", "pip")
COL = {"source": "#257de0", "pip": "#f47230"}  # categorical slots 1, 2
RNG = np.random.default_rng(0)


def load(resdir):
    runs = []
    for f in sorted(glob.glob(os.path.join(resdir, "*.npz"))):
        if os.path.basename(f).startswith("smoke"):
            continue
        d = np.load(f)
        meta = json.loads(str(d["meta"]))
        scen = {}
        for sc in SCEN:
            if f"{sc}/ns_total" not in d:
                continue
            n, fails, t_load, t_build = d[f"{sc}/scalars"]
            scen[sc] = dict(
                ns={p: d[f"{sc}/ns_{p}"].astype(float) / 1e3 for p in PHASES},  # -> us
                q=d[f"{sc}/q"],
                err_l=d[f"{sc}/err_l"],
                err_r=d[f"{sc}/err_r"],
                min_dist=d[f"{sc}/min_dist"],
                witness=d[f"{sc}/witness_ns"].astype(float) / 1e3,
                fails=int(fails),
                t_load=float(t_load),
                t_build=float(t_build),
            )
        runs.append(dict(meta=meta, scen=scen, file=os.path.basename(f)))
    return runs


def key(r):
    m = r["meta"]
    return (m["label"], m["backend"], bool(m["paced"]))


def stats(x):
    return dict(
        median=float(np.median(x)),
        mean=float(np.mean(x)),
        std=float(np.std(x)),
        p95=float(np.percentile(x, 95)),
        p99=float(np.percentile(x, 99)),
        max=float(np.max(x)),
        n=int(x.size),
    )


def boot_ratio(runs_a, runs_b, n_boot=1000, sub=600):
    """95 % CI of median(b)/median(a); runs_* = list of per-run tick arrays."""
    out = np.empty(n_boot)
    for i in range(n_boot):
        meds = []
        for runs in (runs_a, runs_b):
            pick = RNG.integers(0, len(runs), len(runs))
            ticks = np.concatenate([RNG.choice(runs[j], size=min(sub, runs[j].size)) for j in pick])
            meds.append(np.median(ticks))
        out[i] = meds[1] / meds[0]
    return float(np.percentile(out, 2.5)), float(np.percentile(out, 97.5))


def perm_test(a, b, n_perm=20000):
    """Two-sided permutation test on per-run medians (runs are the independent unit).

    Returns (p_value, cohen_d, hodges_lehmann_shift_pct): HL shift = median of all
    pairwise differences b_i - a_j, as % of median(a).
    """
    a, b = np.asarray(a, float), np.asarray(b, float)
    if a.size < 2 or b.size < 2:
        return float("nan"), float("nan"), float(100 * (np.median(b) - np.median(a)) / np.median(a))
    obs = abs(np.mean(b) - np.mean(a))
    pool = np.concatenate([a, b])
    cnt = 0
    for _ in range(n_perm):
        RNG.shuffle(pool)
        cnt += abs(pool[a.size :].mean() - pool[: a.size].mean()) >= obs - 1e-12
    sp = np.sqrt(
        ((a.size - 1) * a.var(ddof=1) + (b.size - 1) * b.var(ddof=1)) / (a.size + b.size - 2)
    )
    hl = np.median(np.subtract.outer(b, a))
    return (
        (cnt + 1) / (n_perm + 1),
        float((b.mean() - a.mean()) / sp) if sp > 0 else float("inf"),
        float(100 * hl / np.median(a)),
    )


def ticks(run, sc, phase):
    return run["scen"][sc]["ns"][phase][WARM:]


def analyse(runs):
    groups = defaultdict(list)
    for r in runs:
        groups[key(r)].append(r)
    backends = sorted({k[1] for k in groups}, key=lambda b: (b != "qpOASES", b))

    S = dict(stats={}, ratio={}, cold={}, equivalence={}, quality={}, meta={}, fails={})
    for (lab, be, paced), rs in groups.items():
        g = f"{lab}|{be}|{'paced' if paced else 'free'}"
        S["meta"][g] = dict(
            runs=len(rs),
            versions=rs[0]["meta"]["versions"],
            t_import=[r["meta"]["t_import"] for r in rs],
            urdf_md5=rs[0]["meta"]["urdf_md5"],
            cpu=rs[0]["meta"]["cpu_affinity"],
        )
        S["stats"][g] = {}
        S["fails"][g] = {
            sc: sum(r["scen"][sc]["fails"] for r in rs) for sc in SCEN if sc in rs[0]["scen"]
        }
        for sc in list(SCEN) + ["ALL"]:
            scs = SCEN if sc == "ALL" else (sc,)
            S["stats"][g][sc] = {}
            for p in PHASES + ("witness",):
                if p == "witness":
                    per_run = [
                        np.concatenate([r["scen"][s]["witness"][WARM:] for s in scs]) for r in rs
                    ]
                else:
                    per_run = [np.concatenate([ticks(r, s, p) for s in scs]) for r in rs]
                st = stats(np.concatenate(per_run))
                st["run_medians"] = [float(np.median(x)) for x in per_run]
                S["stats"][g][sc][p] = st
        # cold start: first tick of each scenario + construction
        S["cold"][g] = dict(
            first_solve_us=stats(
                np.array([r["scen"][s]["ns"]["solve"][0] for r in rs for s in SCEN])
            ),
            first_total_us=stats(
                np.array([r["scen"][s]["ns"]["total"][0] for r in rs for s in SCEN])
            ),
            model_load_ms=stats(np.array([r["scen"][s]["t_load"] * 1e3 for r in rs for s in SCEN])),
            stack_build_ms=stats(
                np.array([r["scen"][s]["t_build"] * 1e3 for r in rs for s in SCEN])
            ),
            import_ms=stats(np.array([r["meta"]["t_import"] * 1e3 for r in rs])),
        )

    # pip / source ratios
    for be in backends:
        for paced in (False, True):
            a, b = groups.get(("source", be, paced)), groups.get(("pip", be, paced))
            if not a or not b:
                continue
            gk = f"{be}|{'paced' if paced else 'free'}"
            S["ratio"][gk] = {}
            for sc in list(SCEN) + ["ALL"]:
                scs = SCEN if sc == "ALL" else (sc,)
                S["ratio"][gk][sc] = {}
                for p in PHASES:
                    ra = [np.concatenate([ticks(r, s, p) for s in scs]) for r in a]
                    rb = [np.concatenate([ticks(r, s, p) for s in scs]) for r in b]
                    med = float(np.median(np.concatenate(rb)) / np.median(np.concatenate(ra)))
                    lo, hi = boot_ratio(ra, rb, n_boot=400 if sc == "ALL" else 300)
                    pv, d, hl = perm_test(
                        [np.median(x) for x in ra],
                        [np.median(x) for x in rb],
                        n_perm=20000 if sc == "ALL" else 4000,
                    )
                    S["ratio"][gk][sc][p] = dict(
                        ratio=med,
                        ci95=[lo, hi],
                        p_perm=pv,
                        cohen_d=d,
                        hl_shift_pct=hl,
                        n_runs=[len(ra), len(rb)],
                    )

            # equivalence: rep-0 trajectories
            ra0 = min(a, key=lambda r: r["meta"]["rep"])
            rb0 = min(b, key=lambda r: r["meta"]["rep"])
            S["equivalence"][gk] = {}
            for sc in SCEN:
                qa, qb = ra0["scen"][sc]["q"], rb0["scen"][sc]["q"]
                S["equivalence"][gk][sc] = dict(
                    max_abs_dq=float(np.max(np.abs(qa - qb))),
                    final_abs_dq=float(np.max(np.abs(qa[-1] - qb[-1]))),
                )
            S["quality"][gk] = {
                lab: {
                    sc: dict(
                        final_err_l=float(rr["scen"][sc]["err_l"][-1]),
                        final_err_r=float(rr["scen"][sc]["err_r"][-1]),
                        min_dist=float(np.nanmin(rr["scen"][sc]["min_dist"])),
                    )
                    for sc in SCEN
                }
                for lab, rr in (("source", ra0), ("pip", rb0))
            }
    S["backends"] = backends
    return S, groups


# ----------------------------------------------------------------------------
def figures(S, groups, outdir):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update(
        {
            "font.size": 10,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.grid": True,
            "grid.color": "#e6e6e6",
            "grid.linewidth": 0.8,
            "axes.edgecolor": "#999999",
            "axes.labelcolor": "#444444",
            "xtick.color": "#666666",
            "ytick.color": "#666666",
            "axes.axisbelow": True,
        }
    )
    st = S["stats"]

    # 1. phase breakdown (qpOASES, all scenarios)
    fig, ax = plt.subplots(figsize=(8, 2.6))
    shades = {"model": 0.35, "refs": 0.5, "stack": 0.75, "solve": 1.0, "integ": 0.25}
    for i, lab in enumerate(LABELS):
        g = f"{lab}|qpOASES|free"
        if g not in st:
            continue
        left = 0
        for p in ("model", "refs", "stack", "solve", "integ"):
            w = st[g]["ALL"][p]["median"]
            ax.barh(
                i,
                w,
                left=left,
                color=COL[lab],
                alpha=shades[p],
                edgecolor="white",
                linewidth=2,
                height=0.6,
            )
            if w > 60:
                ax.text(
                    left + w / 2,
                    i,
                    f"{p}\n{w:.0f}",
                    ha="center",
                    va="center",
                    fontsize=8,
                    color="#191919",
                )
            left += w
        ax.text(
            left + 15, i, f"{st[g]['ALL']['total']['median']:.0f} µs total", va="center", fontsize=9
        )
    ax.set_yticks([0, 1], LABELS)
    ax.set_xlabel("median time per control tick [µs]  (qpOASES, all scenarios)")
    ax.grid(axis="y", visible=False)
    ax.set_xlim(
        0, max(st[f"{lab}|qpOASES|free"]["ALL"]["total"]["median"] for lab in LABELS) * 1.25
    )
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_phase_breakdown.png"), dpi=150)
    plt.close(fig)

    # 2. ECDF of solve and stack.update (qpOASES)
    fig, axes = plt.subplots(1, 3, figsize=(12, 3.4))
    for ax, p in zip(axes, ("solve", "stack", "total"), strict=False):
        for lab in LABELS:
            rs = groups.get((lab, "qpOASES", False), [])
            x = np.sort(np.concatenate([ticks(r, s, p) for r in rs for s in SCEN]))
            ax.plot(x, np.linspace(0, 1, x.size), color=COL[lab], lw=2, label=lab)
        ax.set_xlabel(f"{p} time [µs]")
        ax.set_title(
            {"solve": "solver.solve()", "stack": "stack.update()", "total": "full tick"}[p],
            fontsize=10,
        )
        hi = np.percentile(x, 99.5)
        ax.set_xlim(0, hi * 1.1)
    axes[0].set_ylabel("fraction of ticks")
    axes[0].legend(frameon=False, loc="lower right")
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_ecdf.png"), dpi=150)
    plt.close(fig)

    # 3. back-ends: median solve, grouped
    bes = [b for b in S["backends"] if all(f"{lab}|{b}|free" in st for lab in LABELS)]
    fig, ax = plt.subplots(figsize=(8, 3.4))
    x = np.arange(len(bes))
    for j, lab in enumerate(LABELS):
        vals = [st[f"{lab}|{b}|free"]["ALL"]["solve"]["median"] for b in bes]
        bars = ax.bar(x + (j - 0.5) * 0.38, vals, width=0.36, color=COL[lab], label=lab)
        for bb, v in zip(bars, vals, strict=False):
            ax.text(
                bb.get_x() + bb.get_width() / 2,
                v * 1.08,
                f"{v:,.0f}",
                ha="center",
                va="bottom",
                fontsize=9,
                color="#333333",
            )
    for i, b in enumerate(bes):
        r = S["ratio"][f"{b}|free"]["ALL"]["solve"]
        ax.text(i, 60, f"pip/source {r['ratio']:.3f}", ha="center", fontsize=9, color="#444444")
    ax.set_xticks(x, bes)
    ax.set_ylabel("median solve per tick [µs]")
    ax.set_yscale("log")
    ax.set_ylim(40, 40000)
    ax.set_yticks([100, 300, 1000, 3000, 10000], ["100", "300", "1,000", "3,000", "10,000"])
    ax.axhline(10000, color="#999999", lw=1, ls="--")
    ax.text(len(bes) - 0.5, 11500, "10 ms tick budget", ha="right", fontsize=9, color="#666666")
    ax.legend(frameon=False, loc="upper left")
    ax.grid(axis="x", visible=False)
    ax.set_title(
        "proxQP: did not finish (source build) · qpSWIFT: stack init fails in both builds",
        fontsize=9,
        color="#666666",
    )
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_backends.png"), dpi=150)
    plt.close(fig)

    # 3b. every run's median, in execution order (drift + run-to-run spread)
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.2), sharex=True)
    for ax, p in zip(axes, ("solve", "total"), strict=False):
        for lab in LABELS:
            rs = sorted(groups.get((lab, "qpOASES", False), []), key=lambda r: r["meta"]["rep"])
            reps = [r["meta"]["rep"] for r in rs]
            meds = [np.median(np.concatenate([ticks(r, s, p) for s in SCEN])) for r in rs]
            ax.plot(reps, meds, "o", color=COL[lab], ms=7, mec="white", mew=1.5, label=lab)
            ax.axhline(np.median(meds), color=COL[lab], lw=1, alpha=0.6)
        ax.set_title(
            {"solve": "solver.solve(), median per run", "total": "full tick, median per run"}[p],
            fontsize=10,
        )
        ax.set_xlabel("run (images alternate order every run)")
        ax.set_ylabel("µs")
    axes[0].legend(frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_runs.png"), dpi=150)
    plt.close(fig)

    # 4. time series, reach scenario
    fig, ax = plt.subplots(figsize=(10, 3))
    for lab in LABELS:
        rs = groups.get((lab, "qpOASES", False), [])
        if rs:
            r0 = min(rs, key=lambda r: r["meta"]["rep"])
            y = r0["scen"]["reach"]["ns"]["solve"]
            ax.plot(np.arange(y.size) * 0.01, y, color=COL[lab], lw=1, label=lab, alpha=0.9)
    ax.set_xlabel("time [s]  (reach: new target every 1.5 s)")
    ax.set_ylabel("solve [µs]")
    ax.legend(frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "fig_reach_timeseries.png"), dpi=150)
    plt.close(fig)


def fmt_md(S):
    st, L = S["stats"], []
    L.append("## Steady-state tick timing, qpOASES (production back-end), median µs [p99]\n")
    rq = S["ratio"].get("qpOASES|free", {})
    n = rq["ALL"]["total"]["n_runs"]
    L.append(f"runs: source {n[0]}, pip {n[1]}; p = permutation test on per-run medians\n")
    L.append("| scenario | phase | source | pip | pip/source (95% CI) | p | Cohen d |")
    L.append("|---|---|---:|---:|---|---:|---:|")
    for sc in list(SCEN) + ["ALL"]:
        for p in ("stack", "solve", "total"):
            a, b = st["source|qpOASES|free"][sc][p], st["pip|qpOASES|free"][sc][p]
            r = rq[sc][p]
            L.append(
                f"| {sc} | {p} | {a['median']:.0f} [{a['p99']:.0f}] | {b['median']:.0f} [{b['p99']:.0f}] | "
                f"{r['ratio']:.3f} ({r['ci95'][0]:.3f}–{r['ci95'][1]:.3f}) | {r['p_perm']:.1e} | {r['cohen_d']:.1f} |"
            )
    L.append("\n## Back-ends, all scenarios, median µs\n")
    L.append(
        "| back-end | solve src | solve pip | ratio | tick src | tick pip | ratio | fails src/pip |"
    )
    L.append("|---|---:|---:|---|---:|---:|---|---|")
    for be in S["backends"]:
        gs, gp = f"source|{be}|free", f"pip|{be}|free"
        if gs not in st or gp not in st:
            continue
        r = S["ratio"][f"{be}|free"]["ALL"]
        fs, fp = sum(S["fails"][gs].values()), sum(S["fails"][gp].values())
        L.append(
            f"| {be} | {st[gs]['ALL']['solve']['median']:.0f} | {st[gp]['ALL']['solve']['median']:.0f} | "
            f"{r['solve']['ratio']:.3f} | {st[gs]['ALL']['total']['median']:.0f} | "
            f"{st[gp]['ALL']['total']['median']:.0f} | {r['total']['ratio']:.3f} | {fs}/{fp} |"
        )
    if "qpOASES|paced" in S["ratio"]:
        L.append("\n## Paced at 100 Hz (like the node), qpOASES, all scenarios, median µs\n")
        for p in ("stack", "solve", "total"):
            a, b = st["source|qpOASES|paced"]["ALL"][p], st["pip|qpOASES|paced"]["ALL"][p]
            L.append(
                f"- {p}: source {a['median']:.0f}, pip {b['median']:.0f} "
                f"(ratio {S['ratio']['qpOASES|paced']['ALL'][p]['ratio']:.3f})"
            )
    L.append("\n## Cold start (qpOASES)\n")
    for lab in LABELS:
        c = S["cold"][f"{lab}|qpOASES|free"]
        L.append(
            f"- {lab}: import {c['import_ms']['median']:.0f} ms, model load {c['model_load_ms']['median']:.1f} ms, "
            f"stack+solver build {c['stack_build_ms']['median']:.1f} ms, first solve {c['first_solve_us']['median']:.0f} µs"
        )
    L.append("\n## Equivalence (max |q_pip − q_src| over the trajectory)\n")
    for gk, d in S["equivalence"].items():
        L.append(f"- {gk}: " + ", ".join(f"{sc} {v['max_abs_dq']:.1e}" for sc, v in d.items()))
    return "\n".join(L)


def main():
    resdir = (
        sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), "results")
    )
    runs = load(resdir)
    if not runs:
        sys.exit(f"no results in {resdir}")
    S, groups = analyse(runs)
    with open(os.path.join(resdir, "summary.json"), "w") as f:
        json.dump(S, f, indent=1)
    md = fmt_md(S)
    with open(os.path.join(resdir, "summary.md"), "w") as f:
        f.write(md + "\n")
    print(md)

    # compact per-tick data for an interactive report
    export = {}
    for (lab, be, paced), rs in groups.items():
        if be != "qpOASES":
            continue
        g = f"{lab}|{'paced' if paced else 'free'}"
        export[g] = {}
        for p in ("solve", "stack", "total"):
            x = np.concatenate([ticks(r, s, p) for r in rs for s in SCEN])
            export[g][f"q_{p}"] = np.percentile(x, np.linspace(0, 100, 201)).round(1).tolist()
        r0 = min(rs, key=lambda r: r["meta"]["rep"])
        export[g]["reach_solve"] = r0["scen"]["reach"]["ns"]["solve"].round(1).tolist()
        export[g]["reach_stack"] = r0["scen"]["reach"]["ns"]["stack"].round(1).tolist()
    with open(os.path.join(resdir, "report_data.json"), "w") as f:
        json.dump(export, f)

    try:
        figures(S, groups, resdir)
    except ImportError as e:
        print(f"(no figures: {e})")


if __name__ == "__main__":
    main()
