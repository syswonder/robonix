// SPDX-License-Identifier: MulanPSL-2.0
#include "sparse_chains.h"
#include <karto_sdk/Mapper.h>
#include <algorithm>
#include <dlfcn.h>
#include <stdexcept>

namespace {
class NoopSolver : public karto::ScanSolver {
  IdPoseVector result_;
 public:
  void Configure(rclcpp::Node::SharedPtr) override {}
  void Compute() override {}
  const IdPoseVector &GetCorrections() const override { return result_; }
};
void check(bool ok, const char *why) {
  if (!ok) throw std::runtime_error(why);
}
}

int main() {
  using namespace karto;
  using Search = std::vector<LocalizedRangeScanVector> (*)(MapperGraph *, LocalizedRangeScan *);
  auto search = reinterpret_cast<Search>(dlsym(RTLD_DEFAULT,
      "_ZN5karto11MapperGraph14FindNearChainsEPNS_18LocalizedRangeScanE"));
  check(search != nullptr, "missing Karto lookup");
  NoopSolver solver;
  Mapper mapper;
  Dataset dataset;
  mapper.SetScanSolver(&solver);
  mapper.setParamDoLoopClosing(false);
  mapper.setParamUseScanBarycenter(false);
  mapper.setParamLinkScanMaximumDistance(1.5);
  const Name sensor("primary");
  auto *laser = LaserRangeFinder::CreateLaserRangeFinder(LaserRangeFinder_Custom, sensor);
  laser->SetMinimumRange(.1); laser->SetMaximumRange(10.); laser->SetRangeThreshold(5.);
  laser->SetMinimumAngle(-KT_PI); laser->SetMaximumAngle(KT_PI-KT_PI/180.);
  laser->SetAngularResolution(KT_PI/180.);
  dataset.Add(laser);
  auto append = [&](double x, bool first) {
    auto *scan = new LocalizedRangeScan(sensor, std::vector<double>(360, 2.));
    scan->SetOdometricPose(Pose2(x, 0., 0.));
    scan->SetCorrectedPose(Pose2(x, 0., 0.));
    if (first) check(mapper.Process(scan), "initial scan rejected");
    else {
      mapper.GetMapperSensorManager()->AddScan(scan);
      mapper.GetGraph()->AddVertex(scan);
    }
    dataset.Add(scan);
    return scan;
  };
  auto *anchor = append(1., true);
  const int count = std::max(2, mapper.getParamLoopMatchMinimumChainSize());
  for (int i = 1; i < count; ++i) append(1.8, false);
  auto *graph = mapper.GetGraph();
  mapping_slam::SavedGraph saved;
  saved.graph = graph;
  auto &state = saved.sensors[sensor.ToString()];
  state.last_saved = graph->GetVertices().at(sensor).rbegin()->first;
  auto *query = append(0., false);
  check(search(graph, query).empty(), "mapping should not recover");
  {
    mapping_slam::LocalizationScope scope(saved);
    auto chains = search(graph, query);
    check(chains.size() == 1 && chains.front().size() == size_t(count), "missing saved chain");
    check(chains.front().front() == anchor && state.grace == 6, "anchor or grace lost");
    for (auto *scan : chains.front()) check(scan != query, "self match");
    query->SetCorrectedPoseAndUpdate(Pose2(-.6, 0., 0.));
    check(search(graph, query).empty(), "support without normal-radius anchor");
  }
  query->SetCorrectedPoseAndUpdate(Pose2());
  check(search(graph, query).empty(), "localization scope leaked");
}
