#!/usr/bin/env python3
"""Assemble results/report.html from the template + analyze.py output.

    python3 benchmark/build_report.py      (stdlib only; runs on the host)
"""

import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
RES = os.path.join(HERE, "results")


def main():
    S = json.load(open(os.path.join(RES, "summary.json")))
    D = json.load(open(os.path.join(RES, "report_data.json")))
    X = json.load(open(os.path.join(HERE, "report_text.json")))
    # keep only what the page reads (summary.json also holds every back-end)
    keep = {k: v for k, v in S["stats"].items() if k.endswith("|qpOASES|free")}
    s_small = dict(
        stats=keep,
        ratio={"qpOASES|free": S["ratio"]["qpOASES|free"]},
        equivalence={"qpOASES|free": S["equivalence"]["qpOASES|free"]},
    )
    bes = []
    for be in S["backends"]:
        gs, gp = f"source|{be}|free", f"pip|{be}|free"
        if gs not in S["stats"] or gp not in S["stats"]:
            continue
        r = S["ratio"][f"{be}|free"]["ALL"]
        a, b = S["stats"][gs]["ALL"], S["stats"][gp]["ALL"]
        bes.append(
            dict(
                backend=be,
                runs=[S["meta"][gs]["runs"], S["meta"][gp]["runs"]],
                solve=[a["solve"]["median"], b["solve"]["median"]],
                tick=[a["total"]["median"], b["total"]["median"]],
                p99_tick=[a["total"]["p99"], b["total"]["p99"]],
                solve_ratio=r["solve"]["ratio"],
                solve_ci=r["solve"]["ci95"],
                tick_ratio=r["total"]["ratio"],
                tick_ci=r["total"]["ci95"],
                fails=[sum(S["fails"][gs].values()), sum(S["fails"][gp].values())],
            )
        )
    s_small["backends_summary"] = bes
    for g in keep.values():
        for sc in g.values():
            for p in sc.values():
                p.pop("run_medians", None)
    html = open(os.path.join(HERE, "report_template.html")).read()
    html = (
        html.replace("/*SUMMARY*/null", json.dumps(s_small, separators=(",", ":")))
        .replace("/*TICKS*/null", json.dumps(D, separators=(",", ":")))
        .replace("/*EXTRA*/null", json.dumps(X, separators=(",", ":")))
    )
    out = os.path.join(RES, "report.html")
    open(out, "w").write(html)
    print(out, f"{len(html) / 1024:.0f} KB")


if __name__ == "__main__":
    main()
