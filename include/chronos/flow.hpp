#pragma once
#include <array>
#include <unordered_map>
#include <vector>

#include "chronos/routing.hpp"

namespace chronos {

class MinCostFlow {
 public:
  using Cap = int64_t;
  using Cost = int64_t;
  struct Result {
    Cap flow = 0;
    Cost cost = 0;
    int phases = 0;
    bool timedOut = false;
  };

  explicit MinCostFlow(int n = 0) { reset(n); }
  void reset(int n);
  int addNode();
  int addArc(int u, int v, Cap cap, Cost cost);
  int numNodes() const { return static_cast<int>(head_.size()); }
  int numArcs() const { return static_cast<int>(to_.size()) / 2; }

  Result solve(int s, int t, Cap maxFlow, const Deadline& dl);
  Cap pushAlong(const std::vector<int>& arcs, Cap amount);
  void setCapacity(int arc, Cap cap, int s, int t);
  Cap cancelThrough(int arc, Cap amount, int s, int t);
  int restorePotentials(const Deadline* dl = nullptr);

  Cap flow(int arc) const { return cap0_[arc] - cap_[arc]; }
  Cap capacity(int arc) const { return cap0_[arc]; }
  Cost cost(int arc) const { return cost_[arc]; }
  int from(int arc) const { return to_[arc ^ 1]; }
  int to(int arc) const { return to_[arc]; }
  Cost totalCost() const;
  bool checkConservation(int s, int t) const;
  int64_t settled() const { return settled_; }

 private:
  bool dijkstra(int s, int t);
  Cap blockingFlow(int s, int t, Cap limit);
  Cap dfs(int v, int t, Cap f);
  std::vector<int> head_, next_, to_;
  std::vector<Cap> cap_, cap0_;
  std::vector<Cost> cost_;
  std::vector<Cost> pot_, dist_;
  std::vector<int> level_, it_;
  bool dirty_ = false;
  int64_t settled_ = 0;
};

struct Shipment {
  int id = -1;
  NodeId from = 0, to = 0;
  int resource = 0;
  double amount = 0;
  double unitCost = 0;
  double deadline = INF;
  double pathTime = 0, pathSigma = 0;
  std::vector<EdgeId> path;
  int arc = -1;
  bool active = true;
};

enum class AllocMethod : uint8_t { MinCostFlow = 0, Greedy = 1 };

struct AllocConfig {
  AllocMethod method = AllocMethod::MinCostFlow;
  int K = 12;
  int settleLimit = 3000;
  double horizonDays = 7;
  double coverDays = 10;
  double reserveDays = 3;
  double minShipment = 10;
  double refShipCap = 500;
  double fleetCapacity = 1e18;
  double penaltyScale = 40;
  int maxShipments = 1000000000;
};

struct AllocationStats {
  double transportCost = 0, shortagePenalty = 0, shortageUnits = 0, wasteUnits = 0, plannedUnits = 0;
  int deficits = 0, supplies = 0, arcs = 0, phases = 0;
  double ms = 0;
  bool timedOut = false;
};

class ResourceAllocator {
 public:
  ResourceAllocator(World& w, Router& r);
  AllocationStats allocate(const AllocConfig& cfg, double now, const std::vector<double>& incoming,
                           const std::vector<double>& outgoing, const Deadline& dl);
  struct RepairResult {
    std::vector<int> cancelled, added;
    double ms = 0;
    int resourcesTouched = 0;
  };
  RepairResult repair(const std::vector<EdgeId>& changedEdges, const std::vector<NodeId>& changedPlanets,
                      double now, const Deadline& dl);

  const std::vector<Shipment>& shipments() const { return ship_; }
  const std::vector<double>& shortage() const { return shortage_; }
  const std::vector<double>& waste() const { return waste_; }
  const AllocConfig& config() const { return cfg_; }
  double totalObjective() const;
  size_t memoryBytes() const;

 private:
  struct ArcInfo {
    int kind = 0;
    NodeId i = -1, j = -1;
    std::vector<int> shipments;
    std::vector<EdgeId> path;
    double unitCost = 0, pathTime = 0, pathSigma = 0;
    double shipped = 0, dropped = 0;
  };
  struct Net {
    MinCostFlow mcf;
    int S = -1, T = -1, F = -1;
    std::vector<int> nodeOf;
    std::vector<int> supplyArc, supplyArc2, demandArc, shortArc;
    std::vector<int> transport;
    std::vector<ArcInfo> info;
    std::vector<double> penalty;
    bool built = false;
  };
  void balance(NodeId p, int r, double incoming, double outgoing, double& supply, double& demand,
               double& overflow) const;
  double unitPenalty(NodeId j, int r) const;
  double deadlineFor(NodeId j, int r, double now, double incomingUnits, double leadH) const;
  int newArc(Net& N, int u, int v, double cap, double cost, const ArcInfo& info);
  void addSupplyNode(int r, NodeId i, double supply, double overflow);
  void addDeficitNode(int r, NodeId j, double demand);
  int boundCapacities(int r);
  void solveResource(int r, const Deadline& dl, AllocationStats* st);
  void collectShipments(int r, double now, std::vector<int>* added, std::vector<int>* cancelled);
  void greedyAllocate(int r, double now);
  void refreshShortageWaste(int r);
  void enforceTripBudget();
  void dropShipment(Shipment& sh);

  World& w_;
  Router& router_;
  AllocConfig cfg_;
  std::array<Net, NUM_RESOURCES> net_;
  std::vector<Shipment> ship_;
  std::vector<double> shortage_, waste_;
  std::vector<double> lastIncoming_, lastOutgoing_;
  std::unordered_map<EdgeId, double> edgeUsed_;
  std::unordered_map<EdgeId, std::vector<std::pair<int, int>>> arcByEdge_;
  std::array<std::vector<double>, NUM_RESOURCES> supply_, demand_, overflow_;
  struct SourceCand {
    NodeId v;
    double cost;
    std::vector<EdgeId> path;
  };
  std::unordered_map<NodeId, std::vector<SourceCand>> cands_;
  void precomputeSources(const Deadline& dl);
  double fleetLeft_ = 0;
  double now_ = 0;
  bool inAllocate_ = false;
  Deadline allocDl_ = Deadline::never();
};

}
