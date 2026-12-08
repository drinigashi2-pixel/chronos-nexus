#pragma once
#include <string>

namespace chronos {

struct ScoreInputs {
  double popExposed = 0, popSurvived = 0;
  double shortageWeighted = 0, demandWeighted = 0;
  double missionWeightTotal = 0, missionWeightOnTime = 0, missionWeightFailed = 0;
  double productionValueStart = 0, productionValueEnd = 0;
  double techStart = 0, techEnd = 0;
  int colonies = 0, coloniesEstablished = 0;
  double transportCost = 0, naiveTransportCost = 0;
  double riskSum = 0;
  int riskCount = 0;
  double wasteWeighted = 0, producedWeighted = 0;
  double fuelUsed = 0, naiveFuel = 0;
  double execMs = 0, budgetMs = 1, peakMB = 0, memBudgetMB = 1;
};

struct ScoreBreakdown {
  double populationSurvival = 0, resourceSecurity = 0, missionSuccess = 0, economicGrowth = 0,
         scientificProgress = 0, territorialExpansion = 0;
  double missionFailures = 0, transportCost = 0, risk = 0, waste = 0, energy = 0, computationalCost = 0;
  double positive = 0, negative = 0, total = 0;
};

ScoreBreakdown computeScore(const ScoreInputs& in);
std::string scoreToJson(const ScoreBreakdown& s);

}
