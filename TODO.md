# TODO

The implementation, experiments and report are complete. This file lists the ideas that were tried
and rejected, and the extensions left open. The reasons and measurements are in README §16.

## Done

- [x] Full experiment run (small, medium, large, extreme × 3 seeds), figures and results tables
      (`scripts/run_experiments.py`, `scripts/plot_results.py`, `scripts/fill_readme.py`).
- [x] Score breakdown and weight-sensitivity analysis (README §12, `scripts/score_analysis.py`).
- [x] Landmark repair restricted to the affected region when a new colony connects (in-place
      decrease-only repair, `AltIndex::repairEdge`).
- [x] Refuelling along the best route before the exact fuel-label search (extreme: on-time missions
      23.4k → 62.9k).

## Tried and rejected

- Exact empty-leg costs through cached one-to-many reverse trees per mission origin: one reverse
  search out to the farthest of K candidate ships settles more nodes than K point-to-point searches
  (large: 65.4 → 64.1).
- Multi-threaded route prefetch (8 worker threads): 13× more insertions per cycle on extreme, but
  the same score (63.61 vs 63.69) with more time and 250 MB more memory. The planner stays
  single-threaded, which also keeps runs deterministic.

## Open extensions

- [ ] Bidirectional ALT (symmetric potentials), so ALT wins on wormhole-heavy graphs as well.
- [ ] A multi-commodity flow with shared fleet capacity, instead of solving each resource in turn.
- [ ] Ships carrying several cargoes at once (pickup-and-delivery with capacity).
- [ ] A transport-cost and energy baseline built from the same route profiles as the plans, so
      those score terms stay informative on large instances (README §16).
- [ ] Calibrating the ALNS work model per machine (would trade away run-to-run determinism).
