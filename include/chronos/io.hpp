#pragma once
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "chronos/graph.hpp"

namespace chronos {

struct LoadReport {
  int planets = 0, routeRows = 0, edges = 0, ships = 0, missions = 0, facilities = 0, events = 0;
  int duplicateEdges = 0, skippedRows = 0, unknownRefs = 0, missingFiles = 0;
  std::vector<std::string> warnings;
  double ms = 0;
};

std::vector<std::string> splitCsvLine(const std::string& line);

class CsvReader {
 public:
  bool open(const std::string& path);
  bool next();
  int column(const std::string& name) const;
  std::string str(int col, const std::string& def = "") const;
  double num(int col, double def) const;
  int64_t integer(int col, int64_t def) const;
  size_t rowNumber() const { return rowNo_; }

 private:
  std::vector<std::string> header_, row_;
  size_t rowNo_ = 0;
  std::unique_ptr<std::ifstream> in_;
};

bool loadDataset(const std::string& dir, World& world, LoadReport& report);

bool ensureDirectory(const std::string& dir);
bool writeTextFile(const std::string& path, const std::string& content);
std::string joinPath(const std::string& a, const std::string& b);

}
