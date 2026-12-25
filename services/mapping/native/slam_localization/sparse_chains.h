// SPDX-License-Identifier: MulanPSL-2.0
#pragma once
namespace mapping_slam {
// Referenced by main so the package's chain traversal is linked into this node.
const char *sparse_chain_policy();
}

#include <map>
#include <string>

namespace mapping_slam {
// Karto calls FindNearChains synchronously inside addScan. Only expose
// this node's saved map to that call, never to continued mapping.
struct SavedGraph {
  struct Sensor {
    int last_saved;
    unsigned grace = 0;
  };
  const void *graph = nullptr;
  std::map<std::string, Sensor> sensors;
};

class LocalizationScope {
 public:
  explicit LocalizationScope(SavedGraph &saved) : previous_(current) { current = &saved; }
  ~LocalizationScope() { current = previous_; }
  LocalizationScope(const LocalizationScope &) = delete;
  LocalizationScope &operator=(const LocalizationScope &) = delete;
  static inline thread_local SavedGraph *current = nullptr;

 private:
  SavedGraph *previous_;
};
}  // namespace mapping_slam
