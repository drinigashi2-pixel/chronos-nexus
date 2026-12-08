#pragma once
#include <vector>

#include "chronos/graph.hpp"

namespace chronos {

enum class InfraMethod : uint8_t { Auto = 0, DP, Greedy, BranchAndBound };
const char* infraMethodName(InfraMethod m);

struct InfraItem {
  int id = -1;
  int group = 0;
  double cost = 0;
  double value = 0;
};

struct InfraResult {
  std::vector<int> chosen;
  double value = 0, cost = 0;
  InfraMethod method = InfraMethod::Auto;
  int candidates = 0, afterPruning = 0;
  uint64_t nodes = 0;
  bool exact = false;
  double ms = 0;
};

class InfraPlanner {
 public:
  explicit InfraPlanner(World& w) : w_(w) {}
  void setScoreReference(double prodValueStart, double techStart, double days) {
    prodStart_ = prodValueStart;
    techStart_ = techStart;
    days_ = days;
  }
  double optionValue(const FacilityOption& f, double horizonDays) const;
  InfraResult plan(const std::vector<int>& optionIds, double budget, double horizonDays, InfraMethod m,
                   const Deadline& dl);
  static std::vector<InfraItem> prune(const std::vector<InfraItem>& items, double budget);
  static InfraResult solveDP(const std::vector<InfraItem>& items, double budget, int maxBuckets = 10000);
  static InfraResult solveGreedy(const std::vector<InfraItem>& items, double budget, bool localSearch = true);
  static InfraResult solveBnB(const std::vector<InfraItem>& items, double budget, uint64_t nodeLimit = 20000000);

 private:
  void refreshScoreState();
  World& w_;
  double prodStart_ = 0, techStart_ = 0, days_ = 0;
  double egHeadroom_ = 1, spHeadroom_ = 1;
  double valuePerPoint_ = 0;
};

}
