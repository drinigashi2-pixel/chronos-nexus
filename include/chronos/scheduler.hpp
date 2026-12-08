#pragma once
#include <string>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "chronos/routing.hpp"

namespace chronos {

enum class SchedMethod : uint8_t { Auto = 0, Greedy, RegretALNS, LocalRepair, GreedyPruneALNS, GA, SA, BranchAndBound };
const char* schedMethodName(SchedMethod m);
SchedMethod schedMethodFromString(const std::string& s);

struct SchedulerConfig {
  int kNearest = 12;
  int beam = 2;
  double maxLateH = 72;
  bool usePruning = true;
  bool appendOnly = false;
  int regretBatch = 400;
  double wLate = 2.0;
  double wChance = 4.0;
  double rejectFactor = 4.0;
  double zOnTime = 1.2816;
  double loadH = 1, unloadH = 1, refuelH = 2, refuelCost = 20;
  double emptyLegFactor = 0.5;
  double emptyLegPlanWeight = 3.0;
  int gaPopulation = 24;
  int destroyMin = 2, destroyMax = 40;
  double destroyFrac = 0.15;
  int segment = 40;
  double reaction = 0.25;
};

struct MissionEval {
  int mission = -1;
  double start = 0, arriveOrigin = 0, depart = 0, arrive = 0, sigma = 0, pOnTime = 1;
  double cost = 0, travelCost = 0, latePen = 0, chancePen = 0, failPen = 0, failP = 0;
  bool feasible = true;
  int profile = 0;
  std::vector<EdgeId> emptyPath, loadedPath;
  std::vector<NodeId> refuels;
  int refuelSplit = 0;
  double dist = 0, fuel = 0, risk = 0, reliability = 1;
};
struct ShipEval {
  double cost = 0;
  bool feasible = true;
  std::vector<MissionEval> items;
};

struct Solution {
  std::vector<std::vector<int>> seq;
  std::vector<int> shipOf;
  std::vector<double> shipCost;
  double total = 0;
};

struct ValidationReport {
  int checked = 0, hardViolations = 0, lateMissions = 0;
  std::vector<std::string> messages;
  bool ok() const { return hardViolations == 0; }
};

struct ConvergencePoint {
  double ms;
  int64_t iter;
  double best, current;
};

class Scheduler {
 public:
  Scheduler(World& w, Router& r, const SchedulerConfig& cfg, uint64_t seed);
  SchedulerConfig& config() { return cfg_; }

  void setNow(double now) { now_ = now; }
  double now() const { return now_; }

  void syncWithWorld();
  void restrictShips(const std::vector<int>& ships);
  void activate(const std::vector<int>& missions);
  void deactivate(const std::vector<int>& missions);
  void refreshShip(int s);
  const std::vector<int>& activeMissions() const { return active_; }
  bool isActive(int m) const { return m >= 0 && m < static_cast<int>(isActive_.size()) && isActive_[m]; }
  std::vector<int> unassigned() const;
  bool shipEnabled(int s) const;

  void buildCandidates(const std::vector<int>& missions);
  Path refuelAlongRoute(NodeId a, NodeId b, int profile, double minCap, double fuelStart, double fuelCap);
  const std::vector<int>& candidates(int m) const;
  void beginCandidateEpoch(bool lazy);
  void ensureCandidates(int m);
  void clearCandidates(int m) {
    if (m >= 0 && m < static_cast<int>(cand_.size())) cand_[m].clear();
  }

  void insertGreedy(const std::vector<int>& missions, const Deadline& dl);
  void insertRegret(const std::vector<int>& missions, int k, const Deadline& dl);

  int64_t runALNS(int64_t iterations, const Deadline& dl, const std::vector<int>* scope,
                  std::vector<ConvergencePoint>* trace);
  int localSearch(const Deadline& dl, const std::vector<int>* scope);
  void solveGA(int generations, const Deadline& dl, std::vector<ConvergencePoint>* trace);
  void solveSA(int64_t iterations, const Deadline& dl, std::vector<ConvergencePoint>* trace);
  bool solveBranchAndBound(uint64_t nodeLimit, const Deadline& dl);
  int repairInvalid(const Deadline& dl);

  std::vector<int> remove(const std::vector<int>& missions);
  void unassignAll();

  double evaluateShip(int s, const std::vector<int>& seq, ShipEval* out);
  double rejectPenalty(int m) const;
  double total() const { return sol_.total; }
  double recomputeTotal();
  ValidationReport validate();
  void extractPlans(const std::vector<int>* ships);
  int profileFor(int m) const;
  std::vector<int> related(const std::vector<int>& seeds, int count, const std::vector<int>* scope);
  const Solution& solution() const { return sol_; }
  void restore(const Solution& s);
  int assignedCount() const;
  int64_t iterationsForBudget(double ms, size_t scope) const;
  void invalidateFuelCache() {
    fuelIndex_.clear();
    fuelPaths_.clear();
  }
  void setWorkCap(double states) {
    workCap_ = states;
    workStart_ = static_cast<double>(counters().statesExplored);
  }
  bool workExceeded(double frac = 1.0) const {
    return workCap_ > 0 && static_cast<double>(counters().statesExplored) - workStart_ > frac * workCap_;
  }
  double workProgress() const {
    return workCap_ > 0 ? (static_cast<double>(counters().statesExplored) - workStart_) / workCap_ : 0.0;
  }
  uint64_t evaluations() const { return evals_; }
  double slots() const { return slots_; }
  std::string lastOperatorStats() const;

 private:
  struct Ins {
    double delta = INF;
    int ship = -1, pos = -1;
  };
  struct LegInfo {
    bool found = false;
    double cost = 0, time = 0, var = 0, fuel = 0, rel = 1, risk = 0, dist = 0, bottleneck = INF;
  };
  void ensureSizes();
  bool capable(int s, int m) const;
  LegInfo leg(NodeId a, NodeId b, int profile, double minCap, std::vector<EdgeId>* edges);
  bool fuelLeg(int s, NodeId a, NodeId b, int profile, double minCap, double& fuel, LegInfo& li,
               std::vector<EdgeId>* edges, std::vector<NodeId>* refuels);
  std::vector<int> positionsFor(int m, int s) const;
  Ins bestInsertion(int m, std::vector<double>* perShipBest, bool appendOnly = false);
  double insertionDelta(int m, int s, int pos);
  void applyInsert(int m, int s, int pos);
  void applyRemove(int m);
  void touch(int s);
  void beginUndo();
  void rollback();
  void setSequence(int s, const std::vector<int>& seq);
  void recomputeSlots();
  double relatedness(int a, int b) const;
  void startSnapshots();
  void captureBest();
  void restoreBest();
  void stopSnapshots();
  std::vector<int> destroy(int op, int q, const std::vector<int>& pool);
  void repairOp(int op, std::vector<int>& removed);
  double missionContribution(int m);
  void bnbRecurse(size_t k);

  World& w_;
  Router& router_;
  SchedulerConfig cfg_;
  Rng rng_;
  double now_ = 0;
  Solution sol_;
  std::vector<int> active_;
  std::vector<char> isActive_;
  std::vector<std::vector<int>> cand_;
  std::vector<uint32_t> candStamp_;
  uint32_t candEpoch_ = 1;
  bool lazyCand_ = false;
  SpatialGrid2D grid_;
  bool gridValid_ = false;
  std::vector<int> candOne_;
  std::vector<char> shipMask_;
  bool restricted_ = false;
  uint64_t evals_ = 0;
  std::vector<std::pair<int, std::vector<int>>> undoSeq_;
  std::vector<std::pair<int, double>> undoCost_;
  std::vector<std::pair<int, int>> undoShipOf_;
  std::vector<uint32_t> touchStamp_;
  uint32_t stamp_ = 1;
  double undoTotal_ = 0;
  bool recording_ = false;
  std::vector<double> dW_, rW_, dS_, rS_;
  std::vector<int> dN_, rN_;
  std::vector<uint8_t> refuelMask_;
  FlatIndex fuelIndex_;
  std::vector<Path> fuelPaths_;
  std::vector<int> tmp_;
  double workCap_ = 0, workStart_ = 0;
  std::vector<int> unassignedLog_;
  double slots_ = 0, undoSlots_ = 0;
  double scale_ = 1;
  std::vector<char> poolFlag_;
  bool snapOn_ = false;
  double bestTotal_ = INF;
  std::unordered_map<int, std::pair<std::vector<int>, double>> snap_;
  std::vector<int> dirty_;
  std::vector<char> dirtyFlag_;
  std::vector<int> bnbOrder_, bnbShips_;
  std::vector<double> bnbMin_;
  std::vector<double> bnbSuffix_, bnbSR_;
  double bnbBest_ = INF;
  Solution bnbBestSol_;
  uint64_t bnbNodes_ = 0, bnbLimit_ = 0;
  Deadline bnbDl_;
  bool bnbAborted_ = false;
};

}
