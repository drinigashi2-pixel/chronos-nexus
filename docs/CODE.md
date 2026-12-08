# Code documentation

Reference documentation for every source file of Chronos Nexus: what each file, class, function and
non-obvious line does. The design, algorithms, proofs and results are in the [README](../README.md);
the input and output file formats are in [FORMAT.md](FORMAT.md).

Each file section starts with the file's purpose, followed by its documented declarations in source
order. Every entry shows the line number (in the current source file), the code it documents and the
explanation.

## Module map

| module | header | implementation | role (README section) |
|---|---|---|---|
| common | [`common.hpp`](#includechronoscommonhpp) | — | constants, RNG, timers, memory probes, counters, `FlatIndex`, spatial grid |
| graph | [`graph.hpp`](#includechronosgraphhpp) | [`graph.cpp`](#srcgraphcpp) | dynamic galaxy graph and world state (§7) |
| model | [`model.hpp`](#includechronosmodelhpp) | — | planets, ships, missions, events, facilities (§3) |
| io | [`io.hpp`](#includechronosiohpp) | [`io.cpp`](#srciocpp) | dataset loading and output writing (FORMAT.md) |
| routing | [`routing.hpp`](#includechronosroutinghpp) | [`routing.cpp`](#srcroutingcpp) | Dijkstra, bidirectional, ALT A*, fuel labels, Pareto, route cache (§8.1) |
| flow | [`flow.hpp`](#includechronosflowhpp) | [`flow.cpp`](#srcflowcpp) | min-cost-flow resource allocation (§8.2) |
| scheduler | [`scheduler.hpp`](#includechronosschedulerhpp) | [`scheduler.cpp`](#srcschedulercpp) | regret insertion, ALNS, local search, GA, SA, B&B (§8.3) |
| infra | [`infra.hpp`](#includechronosinfrahpp) | [`infra.cpp`](#srcinfracpp) | infrastructure knapsack DP / B&B / greedy (§8.4) |
| predict | [`predict.hpp`](#includechronospredicthpp) | [`predict.cpp`](#srcpredictcpp) | shortage prediction (§8.5) |
| replan | [`replan.hpp`](#includechronosreplanhpp) | [`replan.cpp`](#srcreplancpp) | dependency-guided incremental re-planning (§8.6) |
| meta | [`meta.hpp`](#includechronosmetahpp) | [`meta.cpp`](#srcmetacpp) | meta-optimization layer (§8.7) |
| score | [`score.hpp`](#includechronosscorehpp) | [`score.cpp`](#srcscorecpp) | civilization score (§12) |
| sim | [`sim.hpp`](#includechronossimhpp) | [`sim.cpp`](#srcsimcpp) | simulation loop and per-cycle pipeline (§6) |
| main | — | [`main.cpp`](#srcmaincpp) | command-line entry point (§18) |

## Headers (interfaces)

### `include/chronos/common.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | common.hpp - shared constants, deterministic RNG, timers, memory probes, global search counters and a 2-D spatial grid. All helpers are O(1) except SpatialGrid2D (build O(n), kNearest ~O(k + cells)). |
| 27 | `constexpr double WORK_UNITS_PER_MS = 1500.0;` | Deterministic work model: search states (settled nodes, labels, evaluations, ...) processed per millisecond on a typical core. Optimisation stages are bounded by work = ms * this constant, so two runs with the same seed take identical decisions; the wall clock is only a guard. |
| 31 | `constexpr std::array<double, NUM_RESOURCES> RESOURCE_IMPORTANCE = {…` | Importance weight per resource (Food..Construction). Used in penalties and the score. |
| 32 | `constexpr std::array<int, NUM_RESOURCES> CRITICALITY_ORDER = {4, 1,…` | Criticality order used by the sequential min-cost-flow allocation. |
| 33 | `inline bool isCriticalResource(int r) { return r == 0 \|\| r == 1 \|\| …` | Resources whose shortage kills population (Food, Water, Medicine). |
| 39 | `inline int resourceFromString(const std::string& s) {` | Accepts a resource name (case-insensitive prefix match) or a numeric index; -1 if unknown. |
| 58 | `constexpr uint32_t CAP_CARGO = 1u, CAP_MEDICAL = 2u, CAP_ARMORED = …` | Ship capability bits. |
| 60 | `class Rng {` | RNG xoshiro256** seeded by splitmix64: deterministic across platforms. |
| 84 | `double uniform() { return (next() >> 11) * (1.0 / 9007199254740992.…` | [0,1) |
| 87 | `double normal() {` | Box-Muller, one value per call (deterministic) |
| 105 | `class Timer {` | Timing |
| 117 | `struct Deadline {` | Absolute wall-clock deadline used for time boxes. |
| 135 | `inline double peakMemoryMB() {` | High-water resident set size of the process in MB (getrusage), 0 if unsupported. |
| 139 | `return ru.ru_maxrss / (1024.0 * 1024.0);` | bytes on macOS |
| 143 | `return ru.ru_maxrss / 1024.0;` | kilobytes on Linux |
| 148 | `inline double currentMemoryMB() {` | Current resident set size in MB (/proc/self/statm on Linux, else the peak). |
| 157 | `struct Counters {` | Counters Global search-effort counters (single-threaded program). |
| 158 | `uint64_t nodesExplored = 0;` | vertices settled by any graph search |
| 159 | `uint64_t statesExplored = 0;` | all search states (nodes, labels, B&B nodes, insertion states) |
| 160 | `uint64_t candidatesEvaluated = 0;` | (mission,ship,position), infra options, flow arcs evaluated |
| 161 | `double naiveStates = 0;` | baseline effort (measured on samples or counted analytically) |
| 165 | `uint64_t routingSettled = 0;` | part of nodesExplored spent on route queries |
| 166 | `double sampleActual = 0, sampleNaive = 0;` | sampled plain-Dijkstra comparison |
| 169 | `uint64_t insertionEvals = 0;` | (mission, ship, position) insertion evaluations |
| 170 | `double replanNaive = 0;` | analytic cost of a full re-solve per event (insertion evaluations) |
| 172 | `uint64_t refuelAlongRoute = 0;` | fuel legs solved by refuelling along the best route |
| 173 | `uint64_t fuelSearches = 0, fuelSearchesFound = 0, fuelSearchesCappe…` | diagnostics |
| 181 | `class FlatIndex {` | FlatIndex Open-addressing hash index uint64 key -> int32 value (linear probing, backward-shift deletion, power-of-two table kept at most 50% full). Replaces std::unordered_map on the memo lookups that run tens of millions of times per run: one cache line per probe instead of a node allocation per entry. Keys must not equal EMPTY (all ones). |
| 187 | `int32_t find(uint64_t k) const {` | returns the stored value or -1 |
| 196 | `void put(uint64_t k, int32_t v) {` | inserts or overwrites |
| 204 | `int32_t erase(uint64_t k) {` | removes k; returns its value or -1 |
| 211 | `size_t j = i;` | backward-shift deletion keeps every probe chain unbroken without tombstones |
| 216 | `bool inRange = i <= j ? (h > i && h <= j) : (h > i \|\| h <= j);` | move keys_[j] into the hole at i unless its home h lies cyclically in (i, j] |
| 228 | `if (keys_.size() > 1024) {` | shrink: drop the big table instead of re-filling it |
| 267 | `inline uint64_t hashCombine(uint64_t h, uint64_t v) {` | Utilities |
| 273 | `inline double normalCdf(double z) { return 0.5 * std::erfc(-z / std…` | Standard normal CDF. |
| 284 | `inline std::string fmtDouble(double v, int prec = 4) {` | Finite-safe number formatting for CSV/JSON (non-finite values become -1). |
| 291 | `class SpatialGrid2D {` | Spatial grid Uniform 2-D bucket grid over (x,y). Build O(n); kNearest expands rings of cells until k items are found and the ring lower bound exceeds the k-th distance. |
| 324 | `template <class F>` | ids of up to k nearest items accepted by filter (filter(id) -> bool); sorted by distance. |
| 335 | `std::vector<int> start_;` | nx*ny+1 offsets |
| 336 | `std::vector<int> ids_;` | ids grouped by cell |
| 352 | `if (std::max(std::abs(gx - cx), std::abs(gy - cy)) != r) continue;` | ring only |
| 365 | `double ringLb = r * cell_;` | anything outside ring r is at least this far |

### `include/chronos/graph.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | graph.hpp - dynamic weighted directed galaxy graph + the World state. Layout: CSR forward and reverse adjacency holding edge ids; per-edge attributes are structure-of-arrays (float32) and mutable in O(1). New edges go to a linked overflow buffer (O(1) insert) and are merged into the CSR when the buffer exceeds a threshold (O(V+E) rebuild, amortised). Every mutation bumps a version counter and is appended to a change log. Space: O(V + E). |
| 26 | `void build(int numNodes, const std::vector<EdgeAttr>& edges);` | Build from scratch. O(V + E). |
| 30 | `NodeId addNode();` | O(1) amortised |
| 31 | `EdgeId addEdge(const EdgeAttr& a);` | O(1) (overflow buffer) |
| 32 | `void compact();` | merge overflow into CSR, O(V + E) |
| 35 | `template <class F>` | Iterate outgoing edges: f(EdgeId e, NodeId head). O(deg). |
| 40 | `template <class F>` | Iterate incoming edges: f(EdgeId e, NodeId tail). O(deg). |
| 47 | `NodeId from(EdgeId e) const { return from_[e]; }` | Attribute access, O(1). |
| 63 | `void setAvailable(EdgeId e, bool on);` | Mutations, O(1) each; logged with a new version. |
| 86 | `struct World {` | Complete mutable state of the civilization. Planet index == graph node id. |
| 94 | `std::unordered_map<int64_t, std::vector<EdgeId>> routeEdges;` | route id -> directed edges |
| 95 | `std::vector<double> frozenUntil;` | planet*R -> supply frozen until (hours) |
| 96 | `std::vector<double> extraDemand;` | planet*R -> pending construction demand (units) |
| 97 | `double budget = 0;` | construction budget |
| 98 | `int days = 14;` | simulated days |
| 99 | `double now = 0;` | hours |
| 107 | `bool isRefuelNode(NodeId v) const;` | stations, or planets holding fuel stock |
| 108 | `NodeId addPlanet(const Planet& p);` | also adds the graph vertex |
| 109 | `int addMission(Mission m);` | assigns ext id when <= 0; returns index |
| 110 | `void finalizeIndexes();` | (re)size per-planet arrays |

### `include/chronos/model.hpp`

model.hpp - domain entities: planets, spacecraft, missions (+ plans), infrastructure options and dynamic events. Plain data, O(1) helpers.

| line | code | explanation |
|---|---|---|
| 18 | `std::array<double, NUM_RESOURCES> production{};` | units per day |
| 19 | `std::array<double, NUM_RESOURCES> consumption{};` | units per day |
| 20 | `std::array<double, NUM_RESOURCES> capacity{};` | storage limit |
| 21 | `std::array<double, NUM_RESOURCES> stock{};` | current stock |
| 22 | `double tech = 1, defense = 1, strategic = 1;` | strategic importance > 0 |
| 24 | `bool discovered = false;` | created by a NewColony event |
| 25 | `std::array<int, NUM_RESOURCES> shortageDays{};` | consecutive days in shortage (critical resources) |
| 31 | `NodeId location = 0;` | location once available (after current commitments) |
| 33 | `double availableAt = 0;` | hours |
| 34 | `double reliability = 0.99, opCost = 1;` | opCost per travel hour |
| 37 | `double distanceTraveled = 0, fuelUsed = 0;` | statistics |
| 43 | `struct MissionPlan {` | Planned execution of one mission (output of the scheduler). |
| 49 | `std::vector<EdgeId> emptyPath, loadedPath;` | directed edges |
| 51 | `uint32_t version = 0;` | bumped on every re-plan (dependency index staleness) |
| 60 | `double release = 0, deadline = 0;` | hours |
| 61 | `int priority = 1;` | 1..5 |
| 62 | `double importance = 0.5;` | 0..1 |
| 66 | `int64_t parent = -1;` | chunk parent ext id (-1 none) |
| 67 | `int flowKey = -1;` | allocator shipment id that generated it (-1 none) |
| 69 | `std::vector<EdgeId> fixedPath;` | Pareto-selected loaded path (emergency missions) |
| 70 | `int executedBy = -1;` | execution results |
| 87 | `int level = 1;` | options of one (planet,type) group are mutually exclusive |
| 90 | `std::array<double, NUM_RESOURCES> resourceImpact{};` | production delta per day |
| 92 | `bool built = false, started = false;` | runtime |
| 99 | `RouteRestore` | internal follow-up of timed route closures (not in input files) |
| 103 | `struct Event {` | Generic event record; meaning of a..d depends on type (see docs/FORMAT.md). |
| 106 | `int64_t target = -1;` | external id of route / ship / planet (-1 = none/global) |
| 109 | `int index = -1;` | order in the input file |
| 112 | `inline const char* missionStatusName(MissionStatus s) {` | inline name tables (header-only so no extra translation unit is needed) |

### `include/chronos/io.hpp`

io.hpp - tolerant CSV dataset loader and small file helpers. Loading is O(total rows) time and O(V + E + rows) space.

| line | code | explanation |
|---|---|---|
| 18 | `std::vector<std::string> splitCsvLine(const std::string& line);` | Splits one CSV line (supports double-quoted fields). O(len). |
| 20 | `class CsvReader {` | Header-aware CSV reader. Unknown/extra columns are ignored; missing columns fall back to defaults supplied by the caller. |
| 23 | `bool next();` | advance to next non-empty data row |
| 24 | `int column(const std::string& name) const;` | -1 if absent (case-insensitive) |
| 26 | `double num(int col, double def) const;` | non-numeric/missing -> def |
| 36 | `bool loadDataset(const std::string& dir, World& world, LoadReport& …` | Loads planets/routes/spacecraft/missions/infrastructure/events/config CSVs from dir. Returns false only if no planets could be loaded. |

### `include/chronos/routing.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | routing.hpp - multi-objective route planning. * Dijkstra (baseline)                 O((V+E) log V) time, O(V) space * Bidirectional Dijkstra (baseline)   same worst case, ~sqrt fewer settles on geometric graphs * A* with ALT landmarks               same worst case; typically 5-50x fewer settles tables: O(L * V) floats per cost profile, built with 2L full Dijkstras * Fuel-constrained label search over (node, fuel bucket) with dominance: O(B (V+E) log(BV)), B = fuel buckets * Bounded epsilon-dominance Pareto labels (time, risk): O(Lmax (V+E) log(Lmax V)) * Route cache keyed (src,dst,profile,capacity class) + inverted index edge -> cached keys for O(#affected) targeted invalidation. Edge cost for profile p: c(e) = w1*dist + w2*fuel + w3*(mean + k*sigma) + w4*(risk + relPenalty*(-ln rel)), sigma = (max - min)/4. Unavailable edges (or capacity below the request) cost INF. |
| 13 | `constexpr int NUM_PROFILES = 5;` | 4 mission profiles + 1 internal pure-travel-time profile (used for deadline lower bounds). |
| 20 | `double edgeCost(const DynamicGraph& g, EdgeId e, int profile);` | INF when unavailable |
| 27 | `double risk = 0;` | 1 - prod(1 - risk_e) |
| 28 | `double reliability = 1;` | prod(rel_e) |
| 29 | `double bottleneck = INF;` | min edge capacity |
| 30 | `std::vector<NodeId> refuelNodes;` | fuel-constrained paths only |
| 31 | `double fuelAtArrival = -1;` | fuel-constrained paths only |
| 33 | `void fillPathMetrics(const DynamicGraph& g, Path& p, int profile);` | O(\|path\|) |
| 37 | `class SearchWorkspace {` | Reusable search buffers with O(1) reset via generation stamps. |
| 61 | `class AltIndex {` | ALT (A*, Landmarks, Triangle inequality) tables, one per cost profile, built lazily. Admissibility under dynamic costs: a per-profile slack = sum over edges of max(0, cost_at_build - cost_now) is subtracted from the bound (provably admissible); edges unavailable at build time that become usable, and new edges, make the table stale (bound 0 = Dijkstra) until rebuilt. Rebuild is requested after K decreases or staleness. |
| 74 | `class Bound {` | Per-query bound evaluator: the target rows are fetched once, so each node costs one pass over its own two rows. Same value as lowerBound(profile, v, t). |
| 88 | `void onEdgeChange(EdgeId e, const std::array<double, NUM_PROFILES>&…` | With g given, an edge that was unusable at build time and becomes usable is repaired in place (see repairEdge) instead of making the table stale. |
| 90 | `void onEdgeAdded();` | new edge: all tables stale |
| 91 | `void onEdgeAdded(const DynamicGraph& g, EdgeId e);` | New edge (or new node + edges): repair every built table in place. The tables stay feasible potentials of the build-time costs (fwd[v] <= fwd[u] + c_B(u,v), rev[u] <= c_B(u,v) + rev[v]), which is all the ALT bound needs; a decrease-only Dijkstra per landmark and direction touches only the nodes whose landmark distance actually drops. Rows for new nodes are appended. |
| 102 | `std::vector<float> fwd, rev;` | [v * L + l]: d(L_l, v) and d(v, L_l) |
| 108 | `std::unordered_map<EdgeId, std::pair<double, double>> changed;` | edge -> (cost at build, deficit) |
| 114 | `class RouteCache {` | Route memo keyed (src,dst,profile,capacity class) with inverted edge index. |
| 126 | `int invalidateEdge(EdgeId e);` | returns #entries removed |
| 127 | `template <class F>` | Drops every entry for which drop(key, path) is true; returns #entries removed. |
| 151 | `FlatIndex index_;` | key -> slot in paths_ (flat open addressing); freed slots are recycled |
| 170 | `void setNaiveSampling(int every) { sampleEvery_ = every; }` | 0 = off |
| 171 | `void setBoundsEnabled(bool on) { boundsOn_ = on; }` | ALT tables are also used for lower bounds when paths are computed by another algorithm. |
| 175 | `static int capClass(double minCap);` | Capacity class: smallest power of two >= minCap (class 0 = no capacity filter). |
| 178 | `const Path& route(NodeId s, NodeId t, int profile, double minCap = 0);` | Best path under `profile` using edges with capacity >= capOfClass(capClass(minCap)). Cached. The returned reference stays valid until the next non-const Router call. |
| 179 | `Path compute(NodeId s, NodeId t, int profile, double minCap = 0, do…` | Uncached dispatch to the configured algorithm; `bound` prunes paths costing more. |
| 184 | `double lowerBound(NodeId s, NodeId t, int profile);` | Admissible lower bound on the profile cost s->t (0 if ALT unavailable). |
| 185 | `int fullDijkstra(NodeId s, int profile, bool reverse, std::vector<d…` | Full single-source distances (forward or reverse graph); returns #settled. |
| 187 | `Path routeFuel(NodeId s, NodeId t, int profile, double fuelCap, dou…` | Fuel-constrained label search: start with fuelStart (<= fuelCap); refuel to fuelCap at nodes with refuel[v] != 0 (cost refuelPenalty each). Labels (node, fuel bucket) with dominance (cost <=, fuel >=) and duplicate-state elimination. |
| 191 | `std::vector<Path> paretoPaths(NodeId s, NodeId t, double minCap = 0…` | Bounded epsilon-dominance Pareto front on (time mean + 2 sigma, -ln reliability + risk). |
| 194 | `void nearestSources(NodeId t, int profile, int k, int settleLimit, …` | Reverse bounded Dijkstra from t: up to k nodes v (v != t) with isSource(v), cheapest first, stopping after settleLimit settles. out = (source, cost source->t). If paths != nullptr the shortest path source->t of each result is read off the search tree (no extra searches). |
| 198 | `std::array<double, NUM_PROFILES> edgeCosts(EdgeId e) const;` | Dynamic updates. Call edgeCosts(e) BEFORE mutating, then onEdgeChanged(e, old) after. |
| 199 | `int onEdgeChanged(EdgeId e, const std::array<double, NUM_PROFILES>&…` | returns #cache entries dropped |
| 202 | `int invalidateForCheaperEdge(EdgeId e);` | After edge e became cheaper (or was added): drop only the cached paths that e could improve. A cached s->t path of cost C stays optimal unless LB(s,from e) + c(e) + LB(to e,t) < C, with ALT lower bounds; profiles without a usable table are dropped wholesale. Returns #dropped. |
| 203 | `void maintain();` | rebuild ALT tables that requested it (if allowed); called at cycle boundaries |
| 208 | `double cost(EdgeId e, int p) {` | Per-profile edge cost arrays (lazily filled, appended for new edges, updated on change). |
| 222 | `std::vector<double> fuelMin_;` | fuel-label search buffers (reused across calls; O(1) reset by stamp) |
| 222 | `std::vector<double> fuelMin_;` | [v*B + b]: min settled cost over buckets >= b |
| 223 | `std::vector<uint32_t> fuelStamp_;` | per node |
| 224 | `std::vector<double> hMemo_;` | per node heuristic memo for the current query |
| 226 | `std::vector<uint32_t> hClosed_;` | fuel search: nodes settled by the bounded reverse sweep |
| 232 | `EdgeId edge;` | -1 for a refuel step |
| 235 | `std::vector<std::vector<int>> paretoPerm_;` | Pareto search: node -> permanent labels |

### `include/chronos/flow.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | flow.hpp - resource allocation by minimum-cost flow on a REDUCED transportation network. MinCostFlow: primal-dual successive shortest paths with Johnson potentials. Each phase: binary-heap Dijkstra on reduced costs (O((V+E) log V)), potential update, then a Dinic-style blocking flow on zero-reduced-cost arcs (augments all shortest paths of that length). Integer costs/capacities. Phases <= #distinct path lengths. Warm start: flow and potentials are kept; capacity changes cancel flow by path decomposition and potentials are repaired with SPFA on reduced costs + negative-cycle cancelling (near-linear when few arcs are violated; O(V E) worst case per cycle). ResourceAllocator: per resource (criticality order) builds S -> [F fleet bottleneck] -> surplus i -> deficit j -> T,  plus shortage arcs S -> j (cost = shortage penalty). Each deficit connects to its K cheapest surplus sources found by ONE reverse bounded Dijkstra per deficit planet shared by all resources (Cargo profile; paths read off the search tree). Network size O(D*K + S). |
| 24 | `int addArc(int u, int v, Cap cap, Cost cost);` | forward arc id (even); residual twin = id ^ 1 |
| 28 | `Result solve(int s, int t, Cap maxFlow, const Deadline& dl);` | Augment from s to t until maxFlow or t unreachable (warm-startable). |
| 29 | `Cap pushAlong(const std::vector<int>& arcs, Cap amount);` | Push `amount` along a given list of forward arcs (no optimality guarantee). |
| 30 | `void setCapacity(int arc, Cap cap, int s, int t);` | Change capacity; reducing below current flow cancels flow through the arc. |
| 31 | `Cap cancelThrough(int arc, Cap amount, int s, int t);` | Cancel up to `amount` units of s-t flow passing through `arc`. Returns cancelled amount. |
| 32 | `int restorePotentials(const Deadline* dl = nullptr);` | Recompute feasible potentials (SPFA on reduced costs); cancels negative cycles if present. Returns #cycles cancelled, or -1 if the deadline expired (potentials stay dirty). |
| 40 | `bool checkConservation(int s, int t) const;` | capacity and conservation constraints |
| 62 | `double deadline = INF;` | hours: latest useful arrival |
| 64 | `std::vector<EdgeId> path;` | Cargo-profile route used to price the arc |
| 65 | `int arc = -1;` | transport arc in that resource's network |
| 66 | `bool active = true;` | false once cancelled by repair |
| 73 | `int K = 12;` | candidate sources per deficit |
| 74 | `int settleLimit = 3000;` | reverse search budget per deficit |
| 75 | `double horizonDays = 7;` | look-ahead for deficits |
| 76 | `double coverDays = 10;` | batching: deliver this many days of need at once |
| 77 | `double reserveDays = 3;` | stock kept by suppliers |
| 78 | `double minShipment = 10;` | smaller flows are dropped |
| 79 | `double refShipCap = 500;` | amortisation of trip cost per unit |
| 80 | `double fleetCapacity = 1e18;` | units the fleet can move per cycle (all resources) |
| 81 | `double penaltyScale = 40;` | shortage penalty per unit (times importance*strategic*pop weight) |
| 82 | `int maxShipments = 1000000000;` | trip budget: at most this many shipments per cycle |
| 95 | `AllocationStats allocate(const AllocConfig& cfg, double now, const …` | incoming/outgoing: planet*R units already scheduled to arrive / leave. |
| 98 | `std::vector<int> cancelled, added;` | shipment ids |
| 102 | `RepairResult repair(const std::vector<EdgeId>& changedEdges, const …` | Warm-start repair after events: arcs using changed edges are re-priced or closed, changed planets get updated supply/demand; then re-augment. |
| 106 | `const std::vector<double>& shortage() const { return shortage_; }` | planet*R unmet planned demand |
| 107 | `const std::vector<double>& waste() const { return waste_; }` | planet*R projected overflow |
| 109 | `double totalObjective() const;` | transport + shortage penalty of the current plan (all resources) |
| 114 | `int kind = 0;` | 0 supply, 1 transport, 2 shortage, 3 demand, 4 fleet |
| 116 | `std::vector<int> shipments;` | active shipments materialised from this arc |
| 117 | `std::vector<EdgeId> path;` | priced route (read off the reverse search tree) |
| 119 | `double shipped = 0, dropped = 0;` | units turned into shipments / dropped by the trip cap |
| 124 | `std::vector<int> nodeOf;` | planet -> network node (-1) |
| 125 | `std::vector<int> supplyArc, supplyArc2, demandArc, shortArc;` | per planet (-1) |
| 126 | `std::vector<int> transport;` | transport arc ids |
| 127 | `std::vector<ArcInfo> info;` | per forward arc index (arc/2) |
| 128 | `std::vector<double> penalty;` | per planet unit penalty |
| 138 | `int boundCapacities(int r);` | lazy routing of flow-carrying arcs + bottleneck tightening |
| 154 | `std::unordered_map<EdgeId, std::vector<std::pair<int, int>>> arcByE…` | edge -> (resource, arc) |
| 155 | `std::array<std::vector<double>, NUM_RESOURCES> supply_, demand_, ov…` | per planet |
| 156 | `struct SourceCand {` | Candidate sources per deficit planet, shared by all resources: ONE reverse search per deficit planet collects up to K suppliers of every resource it lacks (with their paths). |

### `include/chronos/scheduler.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | scheduler.hpp - mission scheduling: which ship, departure time, route, delay/priority. Model: each ship executes an ordered sequence of missions; a mission is an empty leg (ship location -> origin), load, loaded leg (origin -> destination), unload. Cargo of one mission at a time (missions larger than a ship are chunked upstream). Main solver: ALNS with simulated-annealing acceptance. construction: regret-2 insertion (lazy max-heap of regrets) destroy: random \| worst-cost \| Shaw-related \| deadline-urgent \| dependency-guided repair: greedy \| regret-2 \| regret-3 (beam-limited insertion positions) adaptive roulette-wheel operator weights (segment-based scores) polish: relocate, swap, 2-opt* (tail exchange) Per-iteration cost: O(q * K * P * L) evaluations (q removed, K candidate ships, P beam positions, L sequence length); each evaluation reuses cached routes. Baselines: greedy-only, plain GA (permutation + decoder), SA-only, exact B&B (<= ~12 missions). |
| 13 | `SchedMethod schedMethodFromString(const std::string& s);` | Auto if unknown |
| 16 | `int kNearest = 12;` | candidate ships per mission |
| 17 | `int beam = 2;` | insertion positions around the deadline rank (+ append) |
| 18 | `double maxLateH = 72;` | ALT deadline pruning allowance |
| 19 | `bool usePruning = true;` | K-nearest + LB + dominance pruning (false = all ship-mission pairs) |
| 20 | `bool appendOnly = false;` | very large instances: only try appending to a ship's sequence |
| 21 | `int regretBatch = 400;` | regret insertion processes missions in deadline-ordered batches (anytime) |
| 22 | `double wLate = 2.0;` | cost per hour late, times priority*importance |
| 23 | `double wChance = 4.0;` | chance-constraint violation cost per hour of missing slack |
| 24 | `double rejectFactor = 4.0;` | reject penalty = value * rejectFactor |
| 25 | `double zOnTime = 1.2816;` | P(on time) >= 0.9 for priority >= 4 |
| 27 | `double emptyLegFactor = 0.5;` | empty legs are cheaper than loaded legs |
| 28 | `double emptyLegPlanWeight = 3.0;` | Planning-only weight on the empty leg (the executed cost still uses emptyLegFactor). Empty repositioning costs fuel and ship-hours that the transport-cost and energy score terms count against a dedicated round trip; weighting it 3x when choosing ships/positions measurably shortens empty legs (tuned on 3 seeds x small/medium/large, mean +0.1 to +0.6 points). |
| 42 | `std::vector<EdgeId> emptyPath, loadedPath;` | filled only when details are requested |
| 43 | `std::vector<NodeId> refuels;` | refuel stops in travel order |
| 44 | `int refuelSplit = 0;` | refuels[0..split) belong to the empty leg |
| 54 | `std::vector<std::vector<int>> seq;` | per ship: global mission ids in execution order |
| 55 | `std::vector<int> shipOf;` | per mission: ship or -1 |
| 56 | `std::vector<double> shipCost;` | evaluated cost per ship |
| 57 | `double total = 0;` | sum shipCost + reject penalties of unassigned active missions |
| 80 | `void syncWithWorld();` | active set: missions with Pending/Assigned status that are schedulable now |
| 80 | `void syncWithWorld();` | O(M) |
| 81 | `void restrictShips(const std::vector<int>& ships);` | empty = all alive ships |
| 82 | `void activate(const std::vector<int>& missions);` | new missions become schedulable, O(k) |
| 83 | `void deactivate(const std::vector<int>& missions);` | cancelled missions leave the pool, O(k + active) |
| 84 | `void refreshShip(int s);` | re-evaluate one ship after an external change |
| 90 | `void buildCandidates(const std::vector<int>& missions);` | candidate generation (K-nearest ships by spatial grid, capability/capacity/fuel filters, ALT deadline lower bound pruning, ship dominance) |
| 91 | `Path refuelAlongRoute(NodeId a, NodeId b, int profile, double minCa…` | Fuel-constrained leg, first attempt: the best route a -> b with the tank filled at the current node whenever the next edge needs more fuel than is left (refuel nodes only). Feasible by construction or not found; the exact label search (Router::routeFuel) is the fallback. |
| 93 | `void beginCandidateEpoch(bool lazy);` | Candidate epochs. Eager (default): buildCandidates() is called for every mission that needs a list. Lazy: lists are built on first use in bestInsertion() within the epoch, so a cycle that can only insert a few thousand of 40k waiting missions does not route all 40k (extreme). |
| 99 | `void insertGreedy(const std::vector<int>& missions, const Deadline&…` | construction heuristics |
| 102 | `int64_t runALNS(int64_t iterations, const Deadline& dl, const std::…` | improvement scope != nullptr restricts destroy operators to that mission set (incremental re-planning). |
| 107 | `bool solveBranchAndBound(uint64_t nodeLimit, const Deadline& dl);` | true = proved optimal |
| 108 | `int repairInvalid(const Deadline& dl);` | remove hard-infeasible missions and re-insert |
| 110 | `std::vector<int> remove(const std::vector<int>& missions);` | modification (re-planning) |
| 110 | `std::vector<int> remove(const std::vector<int>& missions);` | returns the ones that were assigned |
| 113 | `double evaluateShip(int s, const std::vector<int>& seq, ShipEval* o…` | evaluation / output |
| 118 | `void extractPlans(const std::vector<int>* ships);` | write MissionPlan for ships (null = all) |
| 129 | `void setWorkCap(double states) {` | Deterministic work cap (search states counted from now on); 0 = unlimited. |
| 165 | `void setSequence(int s, const std::vector<int>& seq);` | pairs must preserve the assigned set |
| 172 | `std::vector<int> destroy(int op, int q, const std::vector<int>& pool);` | ALNS operators |
| 186 | `std::vector<uint32_t> candStamp_;` | epoch in which cand_[m] was last built |
| 195 | `std::vector<std::pair<int, std::vector<int>>> undoSeq_;` | undo log |
| 202 | `std::vector<double> dW_, rW_, dS_, rS_;` | ALNS adaptive weights |
| 205 | `FlatIndex fuelIndex_;` | fuel-leg memo: key -> slot in fuelPaths_ |
| 209 | `std::vector<int> unassignedLog_;` | missions unassigned since the last plan extraction |
| 210 | `double slots_ = 0, undoSlots_ = 0;` | sum over enabled ships of (len+1): naive insertion slots |
| 211 | `double scale_ = 1;` | galaxy extent (Shaw relatedness normalisation) |
| 213 | `bool snapOn_ = false;` | best-solution snapshots (copy-on-write per touched ship) |
| 218 | `std::vector<int> bnbOrder_, bnbShips_;` | B&B state |

### `include/chronos/infra.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | infra.hpp - budgeted infrastructure selection (multiple-choice knapsack, MCKP). Groups = (planet, facility type); options in a group (levels) are mutually exclusive. Value = marginal score gain pro-rated by max(0, H - buildTime)/H. prune:  remove non-positive / over-budget options and dominated options in a group (cost >=, value <=). O(n log n) DP:     exact over integer-scaled budget (<= 10^4 buckets). O(n * B) time, O(G * B) bytes Greedy: lazy greedy on incremental efficiency over each group's upper convex hull + best-single-item fix (>= OPT/2) + swap local search. O(n log n + LS) B&B:    DFS with fractional (LP) bound for small-instance certification. Exponential worst case. |
| 12 | `int id = -1;` | caller's identifier (option index) |
| 13 | `int group = 0;` | mutually exclusive group |
| 19 | `std::vector<int> chosen;` | indices into the item vector given to the solver (plan(): option indices) |
| 31 | `void setScoreReference(double prodValueStart, double techStart, dou…` | Score references (start-of-run production value and tech, run length in days). With them set, optionValue() also credits the economic-growth and scientific-progress score terms directly, converted into the planner's value units through the resource-security exchange rate. |
| 36 | `double optionValue(const FacilityOption& f, double horizonDays) const;` | Marginal value of building option f, horizon in days. |
| 37 | `InfraResult plan(const std::vector<int>& optionIds, double budget, …` | Select among optionIds (indices into world.facilities) under budget. |
| 39 | `static std::vector<InfraItem> prune(const std::vector<InfraItem>& i…` | Generic solvers (also exercised by the tests). |
| 45 | `void refreshScoreState();` | headroom of the capped growth terms + value-per-point rate |
| 48 | `double egHeadroom_ = 1, spHeadroom_ = 1;` | fraction of each capped term still attainable |
| 49 | `double valuePerPoint_ = 0;` | planner value units per score point |

### `include/chronos/predict.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | predict.hpp - proactive shortage / overflow prediction. For each (planet, resource): time-to-shortage = (stock - reserve) / net daily loss, time-to-overflow = (capacity - stock) / net daily gain. Entries live in a min-heap with version stamps (lazy deletion): rebuild O(P R log(P R)); update of one planet O(R log n); query of the k entries inside a horizon O(k log n). Delivery deadline = shortage time - lead time, lead = route time + z*sigma + margin. |
| 15 | `double need = 0;` | units to cover coverDays beyond the shortage point |
| 28 | `double timeToShortageH(NodeId p, int r) const;` | absolute hours (INF = never) |
| 30 | `std::vector<ShortagePrediction> upcoming(double now, double horizonH);` | All predicted shortages with time-to-shortage <= now + horizonH, earliest first. |

### `include/chronos/replan.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | replan.hpp - Dependency-Guided Incremental ALNS (our algorithm) and event handling. DependencyIndex: edge -> missions, ship -> missions, planet -> missions, with lazy version stamps (an entry is live iff the mission's plan version still matches). An event's invalid set is produced in O(\|index entries touched\|) instead of O(M * \|path\|). The invalid set (plus Shaw-related neighbours) seeds the ALNS destroy step; repair and a short time-boxed ALNS operate only inside that neighbourhood; every other assignment is left untouched. If the invalid set exceeds an escalation fraction (15%) of the active missions a wider ALNS over all missions is run. Mode Full re-solves everything per event. |
| 18 | `void indexMission(const World& w, int m);` | O(\|plan path\|) |
| 22 | `std::vector<int> missionsFromPlanet(const World& w, NodeId p, int r…` | resource -1 = any |
| 23 | `std::vector<int> invalidSet(const World& w, const Event& ev) const;` | Missions made invalid by an (already applied) event. |
| 28 | `using Ref = std::pair<int, uint32_t>;` | mission, plan version |
| 36 | `std::vector<int> bruteForceInvalidSet(const World& w, const Event& …` | Reference implementation used by the tests: scans every active mission. |
| 50 | `std::vector<int> materializeShipment(World& w, const Shipment& sh, …` | Creates missions (chunked to chunkCap) for a shipment; returns their indices. |
| 51 | `bool assignParetoPath(World& w, Router& r, int m, double z);` | Bounded epsilon-dominance Pareto route for an emergency / high-importance mission. |
| 64 | `std::vector<int> applyEvent(const Event& ev, double now, std::vecto…` | Mutates the world for the event. Missions created are returned; timed closures push RouteRestore follow-ups. changedPlanets/changedEdges feed the flow repair. |
| 66 | `ReplanRecord handle(const Event& ev, double now, std::vector<Event>…` | Apply + compute invalid set + repair (incremental or full). Hard deadline guards the work. |
| 73 | `void registerShipmentMissions(int shipmentId, const std::vector<int…` | Shipment id (current allocation) -> missions materialised from it. |

### `include/chronos/meta.hpp`

meta.hpp - meta-optimization layer: budget manager + rule-based algorithm selector. All decisions are O(1) given the feature vector.

| line | code | explanation |
|---|---|---|
| 13 | `double minSlackH = INF;` | smallest (deadline - now) among active missions |
| 16 | `double eventSeverity = 0;` | max severity of events handled this cycle |
| 17 | `double routeVariance = 0;` | mean (sigma/mean) of edge travel times |
| 35 | `class BudgetManager {` | Time split (plan): ~10% setup, 15% landmarks + flow, 60% scheduling, 15% slack for events and overruns; the last 5% of the wall-clock budget is never planned and is kept for writing outputs. |
| 37 | `BudgetManager(double totalMs, double memMB, double nominalMs = -1)` | totalMs: wall-clock budget still available; nominalMs: the configured budget (planning only) |
| 42 | `double reserveMs() const { return 0.05 * total_; }` | kept for writing the outputs |
| 43 | `Deadline hard() const { return Deadline::inMs(std::max(0.0, remaini…` | Deadline leaving the reserve untouched (used as the hard guard for optimisation). |
| 47 | `double cycleBudgetMs(int cyclesLeft) const;` | Share of what is left (minus reserve) for one of `cyclesLeft` remaining cycles (measured). |
| 48 | `double plannedCycleMs(int cycles) const { return 0.75 * nominal_ / …` | Deterministic plan: 75% of the budget (after 10% setup and 15% reserve) split evenly over the cycles. Decisions use this so that runs are reproducible; the measured clock is only a guard. |
| 59 | `Strategy choose(const Features& f, const BudgetManager& b, SchedMet…` | forced != Auto overrides the scheduling choice (experiments / ablations). |

### `include/chronos/score.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | score.hpp - civilization score. Every term is normalized to [0,1]. O(1). Score = 100*[0.30 PS + 0.20 RS + 0.18 MS + 0.12 EG + 0.10 SP + 0.10 TE] 100*[0.10 MF + 0.08 TC + 0.08 RK + 0.05 WS + 0.04 EN + 0.03 CC] PS PopulationSurvival   = surviving population / exposed population (initial + added). Population on planets in critical (Food/Water/Medicine) shortage longer than the grace period loses 2% per day (counted as lost). RS ResourceSecurity     = 1 - sum(importance * shortage unit-days) / sum(importance * demand unit-days) MS MissionSuccess       = sum(w * on-time delivered fraction) / sum(w), w = priority*importance, over missions that reached a terminal state or whose deadline passed. EG EconomicGrowth       = clamp((V_end - V_start) / (0.25 V_start)), V = importance-weighted production SP ScientificProgress   = clamp(delta(sum tech*strategic) / (0.10 * sum tech*strategic at start)) TE TerritorialExpansion = established colonies (alive, no critical shortage at end) / colonies MF MissionFailures      = sum(w over failed/expired) / sum(w) TC TransportCost        = clamp(actual transport cost / naive baseline cost); naive = dedicated round trip per delivered mission on the Balanced shortest path RK Risk                 = mean expected failure probability of executed missions WS Waste                = sum(importance * wasted units) / sum(importance * produced units) EN Energy               = clamp(fuel consumed / naive baseline fuel) CC ComputationalCost    = 0.5 * clamp(time / time budget) + 0.5 * clamp(peak memory / memory budget) |

### `include/chronos/sim.hpp`

| line | code | explanation |
|---|---|---|
| 1 | `#pragma once` | sim.hpp - per-cycle pipeline (one cycle = one day): apply due events -> predictor -> min-cost flow -> merge/chunk missions -> meta layer > scheduling (ALNS + ALT A*) -> infrastructure -> validate -> execute through the day (events trigger incremental re-planning at their time) -> advance planets. Writes the 10 required outputs + statistics JSON. |
| 16 | `int days = -1;` | -1: use dataset config (default 14) |
| 19 | `int allocForced = -1;` | -1 auto, else AllocMethod |
| 24 | `double loadMs = 0;` | time already spent loading (counted in the budget) |
| 28 | `double totalScore = 0, populationSurvivalRate = 0, resourcesDeliver…` | the 19 required statistics |
| 36 | `double naiveStates = 0;` | extras |
| 44 | `double naiveRoutingRatio = 0;` | sampled plain-Dijkstra settles / ALT settles |
| 47 | `double probeAltSettled = 0, probeBidirSettled = 0;` | meta-layer routing race (deterministic) |
| 115 | `double lastDayMs_ = 0;` | wall time of the previous simulated day (pace check)  // last day a mission's Pareto search failed |
| 123 | `std::vector<Event> queue_;` | pending events (input + follow-ups), sorted by time |
| 125 | `std::vector<CycleRecord> cycles_;` | records |
| 132 | `double popExposed_ = 0, shortageW_ = 0, demandW_ = 0, wasteW_ = 0, …` | accumulators |

## Implementation

### `src/graph.cpp`

graph.cpp - CSR dynamic graph and World helpers. build/compact: O(V + E); addNode/addEdge/attribute updates: O(1) amortised.

| line | code | explanation |
|---|---|---|
| 69 | `if (ovEdgeOut_.size() > std::max<size_t>(1024, from_.size() / 20)) …` | Merge threshold: overflow larger than max(1024, 5% of edges) triggers a CSR rebuild. |
| 130 | `int World::planetOf(int64_t ext) const {` | World |

### `src/io.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include "chronos/io.hpp"` | io.cpp - tolerant CSV loader. O(rows) time; duplicate edge detection uses a hash set (O(E) expected). Tolerates missing files, extra/missing columns, duplicate edges, zero or negative weights (clamped), unknown references (skipped and counted), empty mission lists. |
| 52 | `header_[0] = header_[0].substr(3);` | UTF-8 BOM |
| 88 | `constexpr double kMaxInput = 1e12;` | Magnitude guard: no physical quantity in a dataset comes near 1e12, while values such as 1e308 overflow to inf in the first sum or product (score NaN, unbounded allocations). Clamp instead of rejecting, so a huge-but-meaningful value keeps its sign and order. Subnormals (\|v\| < 1e-12) become 0. |
| 119 | `static void loadConfig(const std::string& dir, World& w, LoadReport…` | loaders |
| 211 | `if (w.routeEdges.count(rid)) rid = -(rowIdx + 1000000000LL);` | duplicate route id: synthesize |
| 387 | `w.budget = 0.1 * total;` | documented default when config.csv gives no budget |

### `src/routing.cpp`

routing.cpp - Dijkstra, bidirectional Dijkstra, ALT A*, fuel-constrained labels, bounded epsilon-dominance Pareto labels, route cache. See routing.hpp for complexities.

| line | code | explanation |
|---|---|---|
| 11 | `const CostProfile PROFILES[NUM_PROFILES] = {` | Weights chosen so each term has a comparable magnitude on generated data (dist ~10-100, fuel ~10-80, time ~5-60 h, risk 0-0.3): see README "Route cost". |
| 76 | `void SearchWorkspace::ensure(int n) {` | workspace |
| 95 | `void AltIndex::build(const DynamicGraph& g, int profile, SearchWork…` | ALT |
| 110 | `auto full = [&](NodeId s, bool reverse) {` | Dijkstra over forward or reverse adjacency; O((V+E) log V). |
| 136 | `full(0, false);` | Farthest-point selection: start from the node farthest from vertex 0. |
| 151 | `NodeId best = -1;` | next landmark: maximise distance to the chosen set (unreached components first) |
| 174 | `const size_t stride = T.n ? T.fwd.size() / T.n : 0;` | stride of stored rows is the L used at allocation time (T.fwd.size()/T.n) |
| 183 | `double h = (a - b) - (a + b) * 2.4e-7;` | float storage error guard: \|err\| <= 2^-24 (a+b); subtract 4x that |
| 242 | `if (std::isfinite(newCost[p])) {` | edge unusable at build time became usable |
| 244 | `T.changed[e] = {newCost[p], 0.0};` | adopt the current cost as its build cost and repair the potentials around it |
| 274 | `if (n > T.n) {` | rows for new nodes: +inf is a feasible potential until repaired below |
| 284 | `double fu = T.fwd[static_cast<size_t>(u) * stride + l];` | forward: d(L, .) may drop for nodes reachable from v |
| 293 | `if (d > T.fwd[static_cast<size_t>(x) * stride + l]) continue;` | stale entry |
| 298 | `float& fy = T.fwd[static_cast<size_t>(y) * stride + l];` | compare in storage precision: every accepted update strictly lowers the stored float, so the propagation terminates even where float rounding is coarse (\|d\| ~ 1e12) |
| 308 | `double rv = T.rev[static_cast<size_t>(v) * stride + l];` | reverse: d(., L) may drop for nodes that reach u |
| 317 | `if (d > T.rev[static_cast<size_t>(x) * stride + l]) continue;` | stale entry |
| 343 | `T.changed[e] = {INF, 0.0};` | unusable now: remember build cost INF so a later availability change triggers repair |
| 360 | `void RouteCache::insert(uint64_t key, const Path& p) {` | cache |
| 362 | `if (index_.size() >= max_) clear();` | simple full eviction keeps memory bounded |
| 388 | `slot = Path();` | release the edge vectors now |
| 411 | `Router::Router(const DynamicGraph& g) : g_(g) {}` | router |
| 427 | `if (algo_ != RouteAlgo::ALT && !boundsOn_) return;` | first build is lazy; rebuilds after decreases/staleness happen in maintain() (cycle boundary) |
| 468 | `Counters saved = counters();` | Measure what a plain Dijkstra would have explored on this exact query. |
| 486 | `if (alt_.stale(profile) && !std::isfinite(bound)) return bidirectio…` | a stale table gives no guidance until the next rebuild: bidirectional search is exact and faster |
| 595 | `NodeId u = g_.from(meet), v = g_.to(meet);` | forward part s -> from(meet), then meet edge, then backward part to(meet) -> t |
| 625 | `if (++fuelCur_ == 0) {` | stamp wrap-around: clear both stamp arrays |
| 633 | `auto h = [&](NodeId v) {` | h(v) is a pure function of (v, t, tables) during one query: memoise it per node |
| 663 | `ws_.set(v, nd, e);` | also reopens v if it was closed (inconsistent bound after slack) |
| 713 | `Path Router::routeFuel(NodeId s, NodeId t, int profile, double fuel…` | fuel-constrained labels |
| 718 | `const size_t maxLabels = 50000;` | Label budget per search. Every label counts against the scheduler's work cap, and on 100k-node galaxies an uncapped search averaged ~190k labels: a handful of fuel legs used up a whole cycle. A leg that needs more than 50k labels is reported infeasible for this ship, so the mission goes to another candidate (extreme: 23k -> 63k on-time missions; small/medium/large unchanged). |
| 719 | `if (fuelB_ != B \|\| fuelStamp_.size() < static_cast<size_t>(n)) {` | flat (node, bucket) table: fuelMin_[v*B+b] = min settled cost over buckets >= b of v, so the dominance test (some settled label with fuel bucket >= ours and cost <= ours) is one lookup |
| 743 | `if (algo_ == RouteAlgo::ALT \|\| boundsOn_) ensureAlt(profile);` | Goal direction: ALT bound on the profile cost. Refuel steps add a non-negative cost at the same node and the capacity/fuel filters only remove edges, so the bound stays admissible and consistent whenever the table is exact for the current costs (no slack). Otherwise h = 0. |
| 744 | `const bool useH = alt_.landmarkCount() >= 16 && alt_.built(profile)…` | ALT only with a dense landmark set: with 4-8 landmarks (large/extreme galaxies) its bound is far below the true distance and the label search wanders (extreme: ~86 % of fuel searches hit the label limit). The bounded exact sweep below is never weaker and its cost is a ball around t. |
| 747 | `double hCap = INF;` | Without a usable ALT table, one reverse Dijkstra from t on the current costs (capacity filter applied, fuel ignored) gives the exact fuel-free distance: a consistent bound that is never weaker than ALT. It costs O((V+E) log V) once, against label searches that otherwise grow to ~B times the reachable graph. It also proves early that t is unreachable. Bounded: the sweep stops at radius R = 2 d(s,t) + 4 refuel fees once s is settled. Nodes it settled get their exact distance, all others the radius at which it stopped (their true distance is at least that), i.e. h = min(d, R): still consistent, and the sweep covers a ball around t instead of the whole graph (100k-node galaxies). |
| 747 | `double hCap = INF;` | value for nodes the sweep did not settle (INF only after a complete sweep) |
| 772 | `if (g_.cap(e) < minCap \|\| g_.fuel(e) > fuelCap + 1e-9) return;` | never traversable |
| 786 | `if (complete && hClosed_[s] != cur) return Path();` | t unreachable from s even with unlimited fuel |
| 791 | `if (hClosed_[v] == cur) return hMemo_[v];` | exact (settled) |
| 792 | `return hCap;` | not settled: true distance >= the sweep radius (INF: cannot reach t) |
| 811 | `if (r[b] <= cost) break;` | lower buckets already hold something at least as good |
| 817 | `using LItem = std::pair<double, int>;` | (cost + h, label) |
| 838 | `settle(L.node, L.cost, L.fuel);` | duplicate-state elimination |
| 887 | `std::vector<Path> Router::paretoPaths(NodeId s, NodeId t, double mi…` | Pareto labels |
| 897 | `if (static_cast<int>(paretoPerm_.size()) < n) paretoPerm_.resize(n);` | node -> permanent labels, flat and reused across calls (only touched nodes are cleared) |
| 902 | `if (static_cast<int>(hStamp_.size()) < n) {` | Completion-time bound for pruning. Preferred: the ALT bound on mean travel time (cheap per node, memoised). Without a usable table: one reverse Dijkstra from t on the label time metric (mean + 2 sigma), which is exact and also marks nodes that cannot reach t at all. |
| 945 | `if (!useAlt) return INF;` | not reverse-reachable |
| 974 | `if (static_cast<int>(lst.size()) >= maxLabelsPerNode) {` | bounded label sets |
| 988 | `if (!std::isfinite(lb)) return;` | v cannot reach t |
| 992 | `for (int o : targetLabels)` | completion bound: time >= time + LB_time(v,t), risk >= current risk |
| 1041 | `if (paths) {` | follow the reverse-search tree: pred(x) is the edge x -> next towards t |
| 1078 | `if (increased) dropped += cache_.invalidateEdge(e);` | targeted invalidation |
| 1079 | `if (decreased) dropped += invalidateForCheaperEdge(e);` | cached paths it may improve |
| 1102 | `if (!std::isfinite(ce[p])) return false;` | e unusable for this profile: cannot help |
| 1103 | `if (!P.found) return true;` | "no path" may now be wrong |
| 1114 | `alt_.onEdgeAdded(g_, e);` | in-place landmark repair (no full rebuild needed) |

### `src/flow.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include "chronos/flow.hpp"` | flow.cpp - primal-dual min-cost flow and the reduced-network resource allocator. MinCostFlow::solve: O(phases * ((V+E) log V + blocking flow)); restorePotentials: SPFA on reduced costs. Allocation per resource: D reverse bounded searches + one warm-startable MCF solve. |
| 8 | `constexpr double COST_SCALE = 100.0;` | fixed-point scaling of per-unit costs |
| 21 | `void MinCostFlow::reset(int n) {` | ================================================================ MinCostFlow |
| 64 | `Cost rc = cost_[a] + pot_[u] - pot_[v];` | >= 0 by invariant |
| 65 | `if (rc < 0) rc = 0;` | defensive (never triggers with valid potentials) |
| 83 | `if (cost_[a] + pot_[v] - pot_[w] != 0) continue;` | admissible = zero reduced cost |
| 125 | `if (restorePotentials(&dl) < 0) {` | deadline hit while repairing potentials |
| 163 | `auto search = [&](int start, int goal, bool backward, std::vector<i…` | DFS from `start` following arcs selected by `ok`; returns arc list from start to goal. |
| 174 | `bool okArc = backward ? ((a & 1) && cap_[a] > 0) : (!(a & 1) && flo…` | backward: odd residual arcs u -> w with cap > 0 correspond to forward flow w -> u |
| 183 | `out.push_back(backward ? (pa ^ 1) : pa);` | store forward arcs |
| 225 | `int n = numNodes();` | SPFA on REDUCED costs from a virtual source (all distances 0): with the old potentials most arcs are still non-negative, so only the few violated arcs propagate (near-linear in practice). Any cycle in the predecessor graph is negative: cancel it and restart. On success pot += dist gives feasible potentials. Returns #cycles cancelled, or -1 if the deadline hit. |
| 264 | `if (head > static_cast<size_t>(4 * n) + 1024) {` | compact the queue |
| 330 | `ResourceAllocator::ResourceAllocator(World& w, Router& r) : w_(w), …` | ================================================================ allocator |
| 394 | `N.supplyArc[i] = newArc(N, N.F, node, overflow, 0.0, inf);` | overflow first (would be wasted) |
| 395 | `N.supplyArc2[i] = newArc(N, N.F, node, supply - overflow, 0.01, inf);` | regular surplus |
| 401 | `std::vector<std::pair<double, NodeId>> order;` | most important deficits first (anytime) |
| 413 | `if ((k & 63) == 0 && dl.expired()) break;` | remaining deficits get only shortage arcs this cycle |
| 417 | `cnt[r] = demand_[r][j] >= cfg_.minShipment ? 0 : cfg_.K;` | resources j does not need are "full" |
| 452 | `if (pre != cands_.end()) {` | shared multi-resource search (allocate) |
| 458 | `} else if (!inAllocate_) {` | planets that became deficits after the cycle plan (repair) |
| 460 | `}` | else: source discovery ran out of time for j -> only its shortage arc this cycle |
| 464 | `if (unit >= pen) continue;` | never cheaper than the shortage |
| 486 | `Net& N = net_[r];` | Arcs are created with their route bottleneck; this only fixes arcs of the same resource that jointly over-use a shared edge, or arcs whose route vanished. |
| 528 | `for (size_t j = 0; j < N.demandArc.size(); ++j) {` | anytime fallback: route every unmet unit through its shortage arc |
| 551 | `Net& N = net_[r];` | Diff the flow on each transport arc against what was already materialised, so that a re-optimisation after an event only cancels/creates the difference (stable plans). |
| 556 | `if (f < have - 0.5) {` | flow decreased: cancel shipments (latest first) until consistent |
| 593 | `std::vector<int> act;` | Each shipment needs at least one trip: keep the most urgent ones (earliest deadline, then highest shortage penalty per unit) and drop the rest; their deficits are re-planned next cycle. |
| 632 | `int P = w_.numPlanets();` | Baseline: deficits by decreasing penalty take from their cheapest sources. |
| 646 | `if (allocDl_.expired()) {` | out of time: the remaining deficits stay short this cycle |
| 726 | `for (int r = 0; r < NUM_RESOURCES; ++r) {` | Trip budget exhausted on a 100k-node galaxy: enforceTripBudget() would drop every shipment, so building and solving the networks only costs time (~12 s per cycle, ~20 % of the run). Planned shortage = the whole deficit; repair() has no network until the next cycle. Smaller galaxies keep solving: there the networks let event repairs create shipments (measured on large: skipping there cost ~0.5 points). |
| 743 | `precomputeSources(Deadline::inMs(0.5 * std::max(0.0, dl.remainingMs…` | at most half of the allocation time for source discovery, the rest for the flow solves |
| 811 | `for (EdgeId e : changedEdges) {` | 1) arcs whose priced route uses a changed edge: close them, re-route if possible |
| 825 | `if (stillOk && newCost <= oldCost * 1.05) continue;` | still valid and not notably worse |
| 843 | `for (NodeId p : changedPlanets) {` | 2) planets whose rates/stock/population changed: update supply / demand arcs |
| 865 | `if (d >= cfg_.minShipment && N.demandArc[p] < 0) {` | supplier turned into a deficit planet |
| 879 | `for (int r = 0; r < NUM_RESOURCES; ++r) {` | 3) warm-start re-augmentation and shipment diff |

### `src/scheduler.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include <cmath>` | scheduler.cpp - ALNS (+SA acceptance) mission scheduler, construction heuristics, local search, constraint validation and the GA / SA / B&B baselines. See scheduler.hpp for the complexity of each component. |
| 13 | `constexpr double EVALS_PER_MS = 400.0;` | deterministic work model: mission-evaluations per ms |
| 59 | `void Scheduler::ensureSizes() {` | bookkeeping |
| 163 | `for (size_t s = 0; s < w_.ships.size(); ++s) {` | drop missions that are no longer schedulable and missions on dead ships |
| 212 | `Scheduler::LegInfo Scheduler::leg(NodeId a, NodeId b, int profile, …` | evaluation |
| 229 | `Path none;` | Refuel along the best route: take the memoised route() path a -> b and walk it, filling the tank at the current node whenever the next edge needs more fuel than is left. O(\|path\|) after one cached query. Feasible by construction; it fails only if a needed stop is not a refuel node or an edge needs more than a full tank, and then the exact label search takes over. (Most galaxies have refuel stations almost everywhere, so this settles nearly every leg.) |
| 246 | `Path p = base;` | copy: route() references are short-lived |
| 248 | `p.cost += cfg_.refuelCost * static_cast<double>(p.refuelNodes.size());` | Router::routeFuel convention |
| 256 | `const Ship& S = w_.ships[s];` | Called when the direct leg needs more fuel than available and refuelling at `a` is impossible or insufficient. First: refuel along the best route (refuelAlongRoute); fallback: the exact fuel-constrained label search. Both results are memoised per (leg, profile, capacity class, start fuel in 1/16 tank, tank size). |
| 260 | `if (key == FlatIndex::EMPTY) key ^= 1;` | reserved sentinel |
| 263 | `double fq = fb / 16.0 * S.fuelCap;` | quantised down: conservative w.r.t. actual fuel |
| 281 | `fuel = p.fuelAtArrival;` | conservative: computed from the quantised (lower) start fuel |
| 306 | `auto runLeg = [&](NodeId a, NodeId b, int profile, double minCap, c…` | leg runner: direct route, refuel at the leg start if needed, else fuel-constrained labels |
| 321 | `if (a < static_cast<NodeId>(refuelMask_.size()) && refuelMask_[a] &…` | opportunistic top-up at refuel nodes when the tank is below half (keeps the fleet mobile) |
| 369 | `if (M.priority >= 4) {` | chance constraint P(on time) >= 0.9 via slack z*sigma |
| 391 | `std::vector<int> Scheduler::positionsFor(int m, int s) const {` | insertion primitives |
| 423 | `ensureCandidates(m);` | lazy mode: candidate list built when the mission is first tried this cycle |
| 426 | `counters().naiveStates += slots_;` | a naive scheduler evaluates every slot of every ship |
| 545 | `void Scheduler::startSnapshots() {` | snapshots of the best solution |
| 582 | `const std::vector<int>& Scheduler::candidates(int m) const {` | candidates |
| 604 | `if (!lazyCand_) gridValid_ = false;` | eager build: fresh grid, as before |
| 614 | `if (!gridValid_) {` | ship grid: built once per candidate epoch, shared by lazy single builds |
| 651 | `bool deadlineOk = lb <= M.deadline + cfg_.maxLateH;` | ALT deadline pruning |
| 652 | `bool fuelOk = Sh.fuelCap * 3.0 >= loadedFuel;` | > 3 refuel stops: prune |
| 655 | `if (kept.empty()) {` | keep the two most promising ones so nothing becomes impossible by pruning |
| 659 | `std::vector<char> dom(kept.size(), 0);` | ship dominance among idle ships at the same location |
| 686 | `void Scheduler::insertGreedy(const std::vector<int>& missions, cons…` | construction |
| 704 | `std::vector<double> best;` | per candidate ship: best delta |
| 714 | `std::stable_sort(pool.begin(), pool.end(),` | anytime: deadline-ordered batches so an interrupted construction still inserted the urgent ones |
| 728 | `std::unordered_map<int, std::vector<int>> byShip;` | ship -> pool indices listing it |
| 741 | `using HItem = std::tuple<double, int, uint32_t, int>;` | regret, priority, version, pool index |
| 763 | `if (!(e.top < rejectPenalty(m))) continue;` | inserting costs more than rejecting |
| 764 | `const auto& c = candidates(m);` | locate the best ship/position again (only the stored best ship needs exact position) |
| 778 | `auto it = byShip.find(bestShip);` | only missions that list this ship need an update |
| 799 | `double Scheduler::missionContribution(int m) {` | ALNS operators |
| 855 | `case 0: {` | random |
| 864 | `case 1: {` | worst cost (randomised, power 3) |
| 882 | `case 2: {` | Shaw / related |
| 889 | `case 3: {` | deadline-urgent: largest weighted lateness / smallest slack |
| 908 | `default: {` | dependency-guided: a ship's missions + missions that list that ship as a candidate |
| 929 | `std::vector<int> un;` | also give some currently rejected pool missions a chance |
| 952 | `double avgLen = static_cast<double>(active_.size()) / std::max(1, a…` | work per evaluation ~ len + 1 |
| 972 | `if (((it & 3) == 0 && dl.expired()) \|\| workExceeded(0.85)) break;` | 15% left for local search |
| 980 | `double prog = std::max(static_cast<double>(it) / static_cast<double…` | cooling follows the larger of iteration progress and work progress (work-capped runs) |
| 1023 | `for (int m : pool) {` | relocate |
| 1034 | `for (int m : pool) {` | swap between ships |
| 1056 | `for (int m : pool) {` | 2-opt*: exchange sequence tails between two ships |
| 1094 | `void Scheduler::solveGA(int generations, const Deadline& dl, std::v…` | baselines |
| 1138 | `int a = rng_.uniformInt(M), b = rng_.uniformInt(M);` | order crossover (OX) |
| 1184 | `if (rng_.uniform() < 0.7 \|\| sol_.shipOf[m] < 0) {` | relocate |
| 1190 | `if (rng_.uniform() < 0.1) {  }` | leave rejected |
| 1192 | `} else {` | swap with a random mission of a candidate ship |
| 1231 | `double cur = sol_.total - bnbSR_[k];` | cost of decided missions (ships + rejections) |
| 1239 | `if (cur + bnbSuffix_[k] >= bnbBest_ - 1e-9) return;` | bound |
| 1255 | `if (cur + c.delta + bnbSuffix_[k + 1] >= bnbBest_ - 1e-9) break;` | children sorted: rest is worse |
| 1270 | `bnbShips_.clear();` | ship set: every enabled ship for small fleets (exact over the whole problem); for large fleets the union of the missions' candidate ships (exact over that restricted set) |
| 1274 | `if (bnbShips_.size() <= 40) cfg_.usePruning = false;` | candidates = all capable ships |
| 1287 | `unassignAll();` | incumbent (upper bound): regret insertion + local search over the same candidates |
| 1293 | `bnbOrder_ = pool;` | order and per-mission lower bounds on the marginal contribution |
| 1303 | `double lb = rejectPenalty(m);` | Lower bound on the marginal contribution of m in ANY completion. The loaded leg may replace part of an empty leg of the successor (triangle inequality), so only the part of its cost that exceeds the discounted Cargo cost of the same trip is certain; travel time can be fully absorbed. |
| 1331 | `int Scheduler::repairInvalid(const Deadline& dl) {` | repair / validation / output |
| 1383 | `auto walk = [&](const std::vector<EdgeId>& path, NodeId start, size…` | fuel simulation along both legs with the planned refuel stops |
| 1441 | `auto invalidate = [&](int m) {` | unassigned missions lose their plan: all active ones on a full extraction, otherwise only the ones unassigned since the last extraction (O(changes) instead of O(active)) |

### `src/infra.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include "chronos/infra.hpp"` | infra.cpp - multiple-choice knapsack for construction decisions. prune O(n log n); DP O(n*B) time, O(G*B) bytes; greedy O(n log n) + LS O(passes*k*c); B&B exponential worst case with fractional bound, used for small instances / certification. |
| 30 | `double covered = std::min(imp, std::max(0.0, -net));` | closes an existing deficit: full value |
| 31 | `double surplus = imp - covered;` | extra production: export value only |
| 44 | `double dProd = RESOURCE_IMPORTANCE[E] * std::max(0.0, f.energyImpact);` | Direct score terms (score.cpp): both are measured on end-of-run rates, so an option counts in full once it completes before the end (Heff > 0), independent of when. EG = clamp(dProd / (0.25 prodStart)) * 12 points, prod = sum importance * production rate SP = clamp(dTech / (0.10 techStart)) * 10 points, tech = sum tech * strategic |
| 46 | `double dStrat = 0.01 * f.strategicValue;` | completion raises the planet's strategic weight |
| 60 | `double demandPerDay = 0, prodNow = 0, techNow = 0;` | exchange rate: resource security is worth 20 points over sum importance * demand unit-days, and the deficit terms above are importance-weighted unit-days, so one point is (weighted demand per day * days) / 20 value units |
| 70 | `for (const auto& f : w_.facilities) {` | committed but not yet completed |
| 94 | `if (it.value <= bestV) continue;` | dominated: costs at least as much, worth no more |
| 174 | `std::map<int, std::vector<int>> groups;` | upper convex hull per group (LP-dominance), starting from the empty choice (0,0) |
| 191 | `double pc = h.size() >= 2 ? items[h[h.size() - 2]].cost : 0.0;` | remove last hull point if it lies below the segment (prev -> i) |
| 206 | `std::vector<int> level(hulls.size(), 0);` | number of hull steps taken per group |
| 207 | `using HItem = std::pair<double, int>;` | incremental efficiency, group |
| 228 | `if (spent + dc > budget + 1e-9) continue;` | this upgrade does not fit: group frozen |
| 237 | `std::vector<int> chosenOf(hulls.size(), -1);` | item index chosen in each group |
| 240 | `int bestSingle = -1;` | best single item fix (guarantees >= OPT/2 together with the hull greedy) |
| 255 | `if (localSearch) {` | swap / fill local search over the most efficient unchosen options |
| 270 | `if (spent - curC + items[j].cost <= budget + 1e-9 && items[j].value…` | (a) replace the option in j's own group (or fill an empty group) |
| 278 | `for (size_t g = 0; g < chosenOf.size(); ++g) {` | (b) swap out one chosen option of another group |
| 324 | `auto bound = [&](size_t k, double cap, double val) {` | fractional knapsack bound over the remaining items (group constraints relaxed) |
| 398 | `for (auto& c : r.chosen) c = pruned[c].id;` | map to option indices |

### `src/predict.cpp`

predict.cpp - lazy min-heap of (planet, resource) shortage times. rebuild O(PR log PR); update(planet) O(R log n); upcoming O(k log n).

| line | code | explanation |
|---|---|---|
| 72 | `if (e.ver != ver_[e.key] \|\| e.t != shortAt_[e.key]) continue;` | stale (lazy deletion) |

### `src/replan.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include "chronos/replan.hpp"` | replan.cpp - event application and Dependency-Guided Incremental ALNS. Invalid-set lookup: O(index entries of the touched edges/ship/planet). Incremental repair: O(\|N\| * K * P * L) per ALNS iteration where N = invalid set + Shaw neighbours. |
| 9 | `void DependencyIndex::clear() {` | dependency index |
| 159 | `std::vector<int> materializeShipment(World& w, const Shipment& sh, …` | helpers |
| 202 | `if (fail > 1.5 * minFail + 1e-9) continue;` | safe enough |
| 211 | `Replanner::Replanner(World& w, Router& r, Scheduler& s, ResourceAll…` | replanner |
| 367 | `std::vector<std::pair<double, int>> near;` | nearest existing planets (brute force O(P), one event) |
| 399 | `for (int t : {static_cast<int>(FacilityType::Farm), static_cast<int…` | infrastructure options for the new colony (farm + energy plant, two levels each) |
| 472 | `std::vector<std::pair<int, int>> before;` | snapshot of current assignments (for the "unchanged" statistic) |
| 480 | `Deadline box = Deadline::inMs(3.0 * boxMs_).earlier(hard);` | guard; the work cap below decides |
| 482 | `std::vector<int> cancelled;` | flow repair (warm start) and reconciliation of proactive missions |
| 525 | `std::vector<int> all = sched_.activeMissions();` | baseline: discard everything and re-solve from scratch |
| 568 | `for (int m : lastRemoved_) {` | ships whose plans may have changed |

### `src/meta.cpp`

meta.cpp - rule-based algorithm selection and budget split. O(1) per decision.

| line | code | explanation |
|---|---|---|
| 14 | `while (L > 2 && 4.0 * 2.0 * L * static_cast<double>(V) * 4.0 / 1e6 …` | up to 4 profiles x (forward + reverse) x L x V floats must stay below 20% of the memory budget |
| 21 | `bool behind = b.cycleBudgetMs(f.cyclesLeft) < 0.5 * cyc;` | behind schedule by more than 2x (measured): switch to the cheap regime (guard only) |
| 22 | `s.allocBudgetMs = 0.20 * cyc;` | per-cycle split of the non-reserved time: 15/75 allocation, 60/75 scheduling |

### `src/score.cpp`

score.cpp - civilization score (definitions in score.hpp). O(1).

| line | code | explanation |
|---|---|---|

### `src/sim.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include "chronos/sim.hpp"` | sim.cpp - per-cycle pipeline, execution model with stochastic travel times and failures, accounting, and output writers. Per cycle: O(P R) planet updates + allocation + scheduling (budgeted) + O(events * replan). |
| 13 | `constexpr double GRACE_DAYS = 3.0;` | critical shortage tolerated before population loss |
| 41 | `double Simulator::chunkCapacity() const {` | helpers |
| 111 | `void Simulator::commitMission(int s, int m) {` | execution |
| 151 | `Planet& O = w_.planets[M.origin];` | load cargo (bounded by what the origin actually holds) |
| 192 | `if (!w_.missions[m].plan.valid) break;` | infeasible head: left for repair |
| 196 | `if (M.source == MissionSource::Proactive) {` | nothing to load at the origin: proactive missions are cancelled (the flow re-plans the deficit next cycle); input missions are delayed (unassigned, re-scheduled later) |
| 264 | `f.completeAt += HOURS_PER_DAY;` | waiting for construction materials |
| 331 | `f.failed = true;` | cargo lost with the ship |
| 378 | `void Simulator::planCycle(int day) {` | one planning cycle |
| 379 | `Timer cycleTimer;` | everything this cycle spends counts against its share (see the scheduler deadline) |
| 383 | `if (budget_.memoryPressure()) {` | memory guard: drop memo tables first |
| 388 | `pred_.rebuild(now);` | 1) prediction |
| 391 | `Features f = features();` | 2) meta layer (events were already repaired by the replanner when they happened, so the cycle-level decision does not use the urgent-event rule) |
| 396 | `router_.setAlgo(RouteAlgo::Bidirectional);` | memory pressure: drop landmark tables |
| 401 | `{` | landmark rebuilds (after K decreases / new edges) only when they cost < 10% of a cycle budget |
| 402 | `double work = (2.0 * router_.alt().landmarkCount() + 1) * (w_.graph…` | deterministic work model: (2L+1) full Dijkstras per profile at ~20k relaxations per ms |
| 411 | `AllocConfig ac;` | 3) resource allocation (reduced min-cost flow) -> proactive missions |
| 416 | `double fleet = 0;` | soft fleet throughput for this cycle: ships free within 48 h with at most one queued mission |
| 429 | `{` | trip budget: free ships, and what the scheduling budget can insert this cycle (deterministic throughput model: ~1 insertion per ms on graphs up to 20k nodes, ~0.25 beyond) minus the missions still waiting for a ship, so the pool cannot grow faster than it can be scheduled |
| 460 | `cr.shipments = 0;` | shipments actually materialised (after the trip budget) |
| 473 | `{` | 4) scheduling: the meta layer re-decides with the mission pool after allocation |
| 491 | `if (M.active() && M.release <= now && M.priority >= 5 && M.fixedPat…` | a mission whose Pareto search found nothing is retried every 3rd day, not every cycle (the search is the most expensive per-mission step on 100k-node galaxies) |
| 498 | `std::vector<int> need;` | candidate lists for unassigned missions (and any whose list is empty); assigned missions keep theirs, which bounds this step by the number of new missions instead of the whole pool |
| 501 | `bool lazy = strat_.sched == SchedMethod::GreedyPruneALNS \|\| strat_.…` | greedy regimes try missions one at a time in priority order and usually stop on the work cap: build their lists lazily. Regret insertion compares all missions, so it needs them all. |
| 505 | `for (int m : need) sched_.clearCandidates(m);` | stale lists must not survive into this cycle |
| 510 | `const Counters work0 = counters();` | for the CHRONOS_DIAG work breakdown below |
| 512 | `double share = budget_.cycleBudgetMs(f.cyclesLeft);` | guard: 2x the nominal budget, but never more than this cycle's fair share of what is left. The share must also pay for what this cycle already spent (prediction, allocation, Pareto paths, candidate lists) and for today's event repairs, which run after planning: on 100k-node galaxies those were ~40 % of a day and pushed tight runs past the time limit. |
| 526 | `double schedRoom = INF;` | only when the run is behind its pace (the previous day overspent its share): at normal budgets the work cap already bounds scheduling, and trimming it there costs quality (large: -1 point) |
| 531 | `sched_.setWorkCap(strat_.schedBudgetMs * WORK_UNITS_PER_MS);` | deterministic stage budget |
| 553 | `iters = sched_.runALNS(iters, sdl, nullptr, trace);` | and bounded by the work cap |
| 556 | `default:` | RegretALNS |
| 561 | `iters = sched_.runALNS(iters, sdl, nullptr, trace);` | and bounded by the work cap |
| 571 | `ValidationReport rep = sched_.validate();` | 5) validation + plan extraction + dependency index |
| 578 | `const Counters& c = counters();` | diagnostics: where this cycle's scheduling work went (stderr; off unless CHRONOS_DIAG is set) |
| 596 | `if (day == 0) {` | 6) infrastructure: initial plan on day 0 (60% of the budget, rest kept for event-triggered re-runs) |
| 600 | `if (day == 2 && w_.budget > 0.1 * initialBudget_) {` | growth round: on day 2 the event reserve is released down to 10% of the initial budget. Money left at the end of the horizon scores nothing, while every facility that completes before the end adds to the growth/science/security terms; day 2 still leaves time for the longest builds. |
| 609 | `Statistics Simulator::run() {` | main loop |
| 616 | `router_.setAlgo(cfg_.routing);` | setup |
| 629 | `{` | chunk input missions larger than the biggest capable ship (merged into the mission pool) |
| 654 | `router_.setBoundsEnabled(true);` | ALT lower bounds are used for pruning in every mode |
| 657 | `Rng prng(cfg_.seed ^ 0xA17ULL);` | meta-layer routing race on 32 seeded queries: deterministic work = settled nodes, with the per-node ALT overhead (2 table lookups per landmark) folded in |
| 679 | `if (budget_.remainingMs() < budget_.reserveMs()) break;` | hard guard: keep the incumbent, stop |
| 704 | `replan_.setTimeBoxMs(se.sched == SchedMethod::LocalRepair ? 0.5 * s…` | urgent event (severity >= 0.8 with a mission due within 12 h): local repair with a tight box |
| 774 | `default:` | pending / assigned / in flight at the end |
| 805 | `double ratio = C.samples > 0 && C.sampleActual > 0 ? C.sampleNaive …` | naive baseline = plain Dijkstra (measured on sampled queries) + all ship-mission slots for every insertion request (counted) + a full regret re-insertion per event (counted) |
| 826 | `double popNow = 0, techEnd = 0, prodEnd = 0;` | score inputs |
| 870 | `static std::string statsToJson(const Statistics& S) {` | outputs |
| 937 | `{` | 2) spacecraft assignments |
| 951 | `{` | 3) resource allocation plan |
| 962 | `{` | 4) mission schedule |
| 980 | `{` | 5) route selections |
| 1002 | `{` | 6) infrastructure decisions |
| 1013 | `{` | 7) predicted shortages |
| 1026 | `{` | 8) re-planning log |
| 1038 | `writeTextFile(joinPath(dir, "score.json"), scoreToJson(score_));` | 9) score, 10) statistics |
| 1040 | `{` | extras: per-cycle meta decisions and ALNS convergence |
| 1056 | `{` | 1) civilization plan (human-readable summary of every decision layer) |

### `src/main.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include <cstdio>` | main.cpp - CLI entry point: full simulation or algorithm micro-benchmarks. chronos --dataset <dir> --out <dir> --time-ms N --mem-mb N --seed N [options] chronos --dataset <dir> --out <dir> --bench routing\|flow\|gap\|infra [--bench-n N] |
| 77 | `std::string benchRouting(World& w, int n, uint64_t seed) {` | benchmarks |
| 164 | `int k = 6 + rng.uniformInt(5);` | 6..10 missions |
| 175 | `std::vector<std::pair<double, int>> sd;` | 3 ships closest to the first mission's origin that can carry its cargo type |

## Tools

### `tools/gen_galaxy.cpp`

| line | code | explanation |
|---|---|---|
| 1 | `#include <cstdio>` | gen_galaxy.cpp - deterministic dataset generator. gen_galaxy <small\|medium\|large\|extreme> <out_dir> [seed] Connectivity is guaranteed by a geometric spanning tree (each node linked both ways to the nearest previously placed node), then random extra edges to k-nearest neighbours (+2% wormholes). Events are sorted by time and contain all 12 event types. O(P log P + R) time. |
| 54 | `std::vector<GP> pl(P);` | planets |
| 96 | `std::vector<double> xs(P), ys(P);` | routes |
| 109 | `std::vector<int> order(P);` | spanning tree: random insertion order, connect to nearest placed node |
| 173 | `{` | spacecraft |
| 191 | `{` | missions |
| 226 | `double totalCost = 0;` | infrastructure |
| 267 | `{` | events (all 12 types, sorted) |
| 282 | `case 0:` | wormhole collapse |
| 286 | `case 1:` | route unavailable |
| 291 | `case 2:` | pirate blockade |
| 296 | `case 3:` | ship destroyed |
| 300 | `case 4:` | emergency medical |
| 306 | `case 5:` | production drop 60% |
| 311 | `case 6: {` | new colony near an existing planet |
| 320 | `case 7:` | population surge |
| 324 | `case 8:` | resource temporarily unavailable |
| 330 | `case 9: {` | new high-priority mission |
| 347 | `case 10:` | route more dangerous |
| 351 | `default:` | ship mechanical failure |

## Tests

### `tests/test_main.cpp`

test_main.cpp - runs every registered test (optionally only names containing argv[1]).

### `tests/test_routing.cpp`

test_routing.cpp - ALT A* / bidirectional == Dijkstra (also after dynamic edge changes), fuel-constrained labels, Pareto labels and targeted cache invalidation.

| line | code | explanation |
|---|---|---|
| 10 | `int compareAll(Router& r, const World& w, Rng& rng, int pairs) {` | Compare the three exact algorithms on random pairs for every profile. |
| 36 | `else w.graph.setRisk(e, static_cast<float>(w.graph.risk(e) * 0.2));` | decrease |
| 60 | `for (int p = 0; p < NUM_PROFILES; ++p) CHECK(!r.alt().stale(p));` | increases never make the stored landmark distances inadmissible: no rebuild needed |
| 70 | `for (int k = 0; k < 40; ++k) mutate(w, r, rng.uniformInt(w.graph.nu…` | decreases accumulate an admissible slack; restores of edges usable at build time keep tables valid |
| 73 | `EdgeAttr a = w.graph.attr(0);` | a brand-new edge is repaired in place: tables stay valid (no stale fallback, no rebuild) |
| 93 | `std::vector<EdgeId> closed;` | close some edges before the tables are built: reopening them used to make the tables stale |
| 110 | `NodeId v = w.graph.addNode();` | new colony: a node with short two-way links to three existing nodes (a shortcut hub) |
| 151 | `Path c = r.route(s, t, p);` | copy: possibly from the cache |
| 159 | `for (int k = 0; k < 30; ++k) mutate(w, r, rng.uniformInt(w.graph.nu…` | decreases |
| 164 | `for (int k = 0; k < 10; ++k) {` | new shortcut edges |
| 211 | `double fuel = cap;` | simulate the fuel tank along the path with the returned refuel stops |
| 248 | `std::vector<std::pair<double, double>> keys;` | keys used by the label search: time = sum(mean + 2 sigma), risk = sum(risk - ln rel) |
| 257 | `for (size_t i = 0; i < keys.size(); ++i)` | no member of the returned front is dominated by another member |
| 289 | `FlatIndex fi;` | FlatIndex (open addressing, backward-shift deletion) against std::unordered_map under random put/overwrite/erase/find, with many collisions (small key range) and table growth |
| 328 | `World w = testing::makeWorld(150, 600, 41, true);` | every leg the refuel-along-route shortcut returns must be drivable with the stated stops, use only refuel nodes, follow the best route, and cost it plus the refuel fees |

### `tests/test_flow.cpp`

test_flow.cpp - min-cost flow vs brute force / reference SSP, conservation, warm-start repair, allocator sanity.

| line | code | explanation |
|---|---|---|
| 32 | `int64_t bruteForce(const Transport& t) {` | exhaustive search over integer transport flows |
| 83 | `b.mcf.addArc(b.s, dn[j], tr.demand[j], tr.penalty[j]);` | shortage arc |
| 88 | `int64_t referenceMinCost(int n, const std::vector<std::array<int64_…` | reference: unit-augmenting successive shortest paths with Bellman-Ford (no potentials) |
| 136 | `CHECK(res.flow == demand);` | shortage arcs make every demand satisfiable |
| 173 | `int i = rng.uniformInt(t.S), j = rng.uniformInt(t.D);` | event: one transport arc loses capacity (route blocked / reduced) |
| 181 | `b.mcf.setCapacity(b.arc[i][j], t.cap[i][j] + 1, b.s, b.t);` | and a capacity increase back |
| 214 | `double reserve = P.consumption[res] * cfg.reserveDays;` | a supplier never ships more than its stock above the reserve |

### `tests/test_scheduler.cpp`

test_scheduler.cpp - validator on every solver output, B&B == exhaustive search, ALNS optimality gap vs exact B&B on <= 12 missions, hard constraints.

| line | code | explanation |
|---|---|---|
| 7 | `double exhaustive(Scheduler& s, const World& w, const std::vector<i…` | Exhaustive canonical enumeration (each mission inserted at any position of any ship, or rejected). |
| 19 | `rec(k + 1, cur);` | reject |
| 67 | `World w = metricWorld(seed, 8 + static_cast<int>(seed % 5), 3);` | 8..12 missions |
| 84 | `CHECK(alns + 1e-6 >= opt);` | B&B is exact on metric instances |
| 94 | `testing::addShips(w, 12, 5, 800, 120);` | small tanks: refuelling and fuel-constrained routes kick in |
| 119 | `double inc = s.total();` | incremental total equals a full recomputation |
| 126 | `w.missions[0].amount = 5000;` | bigger than every ship |
| 127 | `w.missions[1].requiredCaps \|= CAP_ARMORED;` | nobody has armour |

### `tests/test_infra.cpp`

test_infra.cpp - multiple-choice knapsack: DP == brute force == B&B, greedy within 2-approx, pruning keeps the optimum, planner integration.

| line | code | explanation |
|---|---|---|
| 88 | `CHECK(2.0 * gr.value + 1e-9 >= dp.value);` | hull greedy + best single item: >= OPT/2 |

### `tests/test_replan.cpp`

test_replan.cpp - dependency-index invalid set == brute force; after every event type the plan is valid and decisions outside the repaired neighbourhood are unchanged.

| line | code | explanation |
|---|---|---|
| 42 | `rp.setEscalation(1.0);` | keep repairs local so the "unchanged" property is observable |
| 59 | `for (auto& p : w.planets) p.stock[static_cast<int>(Resource::Medici…` | emergency sources |
| 141 | `Event g;` | also with a global (target -1) resource freeze |
| 163 | `for (int m : P.sched.activeMissions()) {` | stored plans of assigned missions only use available routes |
| 171 | `std::vector<int> touched = P.rp.lastRemoved();` | decisions outside the repaired neighbourhood are unchanged |

