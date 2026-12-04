#!/usr/bin/env python3
"""Score breakdown and weight-sensitivity analysis (README §12.1–12.2).

Reads the per-run score terms from results/raw/*.json; no runs are repeated.

  python3 scripts/score_analysis.py [results/raw]

Breakdown: for the default pipeline (scaling_*), the mean of every score term over
the seeds and the points it costs (positive terms: 100·w·(1 − term); penalties:
100·w·term).

Sensitivity: every one of the 12 weights is multiplied by 0.8 and by 1.2 in turn
(24 variants). For each algorithm comparison on small and medium, the score of
every variant is recomputed from the stored terms, and the script reports how
often the best method and the full ranking change.
"""
import collections
import glob
import json
import os
import statistics as st
import sys

POS = dict(population_survival=.30, resource_security=.20, mission_success=.18,
           economic_growth=.12, scientific_progress=.10, territorial_expansion=.10)
NEG = dict(mission_failures=.10, transport_cost=.08, risk=.08, waste=.05,
           energy=.04, computational_cost=.03)
GROUPS = {
    "scheduler": ["sched_alns", "sched_greedy", "sched_ga", "sched_sa"],
    "allocation": ["alloc_mcf", "alloc_greedy"],
    "routing": ["scaling", "routing_bidir", "routing_dijkstra"],
    "re-planning": ["replan_incremental", "replan_full"],
    "pruning": ["pruning_on", "pruning_off"],
    "ablation": ["ablation_full_hybrid", "ablation_no_regret", "ablation_no_alns",
                 "ablation_no_ls", "ablation_no_repair"],
}


def load(raw):
    runs = collections.defaultdict(list)
    for f in glob.glob(os.path.join(raw, "*.json")):
        name = os.path.basename(f)[:-5]
        if name.startswith("bench"):
            continue
        d = json.load(open(f))
        s = d.get("score", d)
        if "terms" in s:
            runs[name.rsplit("_s", 1)[0]].append(s["terms"])
    return runs


def mean_terms(rows):
    return {k: st.mean(r[k] for r in rows) for k in rows[0]}


def score(t, pos, neg):
    return 100 * (sum(pos[k] * t[k] for k in pos) - sum(neg[k] * t[k] for k in neg))


def variants():
    for k in list(POS) + list(NEG):
        for f in (0.8, 1.2):
            pos, neg = dict(POS), dict(NEG)
            (pos if k in pos else neg)[k] *= f
            yield f"{k}×{f}", pos, neg


def main():
    raw = sys.argv[1] if len(sys.argv) > 1 else "results/raw"
    runs = load(raw)

    print("== Points lost per term (default pipeline, mean over seeds)")
    sizes = [z for z in ("small", "medium", "large", "extreme") if runs.get("scaling_" + z)]
    print(f"{'term':24}" + "".join(f"{z:>10}" for z in sizes))
    ts = {z: mean_terms(runs["scaling_" + z]) for z in sizes}
    for k in POS:
        print(f"{k:24}" + "".join(f"{-100 * POS[k] * (1 - ts[z][k]):10.2f}" for z in sizes))
    for k in NEG:
        print(f"{k:24}" + "".join(f"{-100 * NEG[k] * ts[z][k]:10.2f}" for z in sizes))
    print(f"{'score':24}" + "".join(f"{score(ts[z], POS, NEG):10.2f}" for z in sizes))

    print("\n== Weight sensitivity (24 variants: each weight ×0.8 and ×1.2)")
    for g, methods in GROUPS.items():
        for z in ("small", "medium"):
            T = {m: mean_terms(runs[f"{m}_{z}"]) for m in methods if runs.get(f"{m}_{z}")}
            if len(T) < 2:
                continue
            base = sorted(T, key=lambda m: -score(T[m], POS, NEG))
            win = order = 0
            flips = []
            for name, pos, neg in variants():
                r = sorted(T, key=lambda m: -score(T[m], pos, neg))
                win += r[0] != base[0]
                order += r != base
                if r[0] != base[0]:
                    flips.append(name)
            gap = score(T[base[0]], POS, NEG) - score(T[base[1]], POS, NEG)
            print(f"{g:12} {z:7} best={base[0]:22} lead={gap:5.2f}  "
                  f"best changes {win:2}/24  ranking changes {order:2}/24  {' '.join(flips)}")

    print("\n== Absolute score range over the 24 variants (default pipeline)")
    for z in sizes:
        v = [score(ts[z], p, n) for _, p, n in variants()]
        print(f"{z:8} {min(v):6.2f} – {max(v):6.2f}  (base {score(ts[z], POS, NEG):.2f})")


if __name__ == "__main__":
    main()
