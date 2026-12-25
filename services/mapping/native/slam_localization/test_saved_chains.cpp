// SPDX-License-Identifier: MulanPSL-2.0
// Synthetic saved maps only. No ROS initialization, publishers or robot data.
#include <karto_sdk/Mapper.h>
#include <dlfcn.h>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>

class NoopSolver : public karto::ScanSolver {
  IdPoseVector result_;
 public:
  void Configure(rclcpp::Node::SharedPtr) override {}
  void Compute() override {}
  const IdPoseVector &GetCorrections() const override { return result_; }
};
void require(bool ok, const char *message) { if (!ok) throw std::runtime_error(message); }
std::vector<karto::LocalizedRangeScanVector> chains_for(karto::MapperGraph *graph, karto::LocalizedRangeScan *scan) {
  // This method is private in the pinned SDK. Resolve the same exported ABI
  // used by the installed library rather than changing upstream headers.
  using Function = std::vector<karto::LocalizedRangeScanVector> (*)(karto::MapperGraph *, karto::LocalizedRangeScan *);
  static auto function = reinterpret_cast<Function>(dlsym(RTLD_DEFAULT,
      "_ZN5karto11MapperGraph14FindNearChainsEPNS_18LocalizedRangeScanE"));
  require(function != nullptr, "missing historical-chain ABI");
  return function(graph, scan);
}

int run(const std::vector<std::string> &args) {
  auto pid = fork(); if (pid < 0) throw std::runtime_error("fork failed");
  if (!pid) {
    std::vector<char *> argv;
    for (const auto &arg : args) argv.push_back(const_cast<char *>(arg.c_str()));
    argv.push_back(nullptr); execv(argv[0], argv.data()); _exit(127);
  }
  int status; if (waitpid(pid, &status, 0) != pid) throw std::runtime_error("wait failed");
  return WIFEXITED(status) ? WEXITSTATUS(status) : 128;
}
void fixture(const std::filesystem::path &root) {
  NoopSolver solver; karto::Mapper mapper; karto::Dataset dataset;
  mapper.SetScanSolver(&solver); mapper.setParamDoLoopClosing(false);
  std::vector<karto::LocalizedRangeScan *> scans_a;
  std::vector<karto::Vertex<karto::LocalizedRangeScan> *> vertices[2];
  for (int sensor = 0; sensor < 2; ++sensor) {
    auto name = karto::Name(sensor ? "secondary" : "primary");
    auto *laser = karto::LaserRangeFinder::CreateLaserRangeFinder(karto::LaserRangeFinder_Custom, name);
    laser->SetMinimumRange(.1); laser->SetMaximumRange(10.); laser->SetRangeThreshold(5.);
    laser->SetMinimumAngle(-karto::KT_PI); laser->SetMaximumAngle(karto::KT_PI-karto::KT_PI/180.);
    laser->SetAngularResolution(karto::KT_PI/180.); dataset.Add(laser);
    if (sensor) mapper.GetMapperSensorManager()->RegisterSensor(name);
    for (int i = 0; i < (sensor ? 20 : 40); ++i) {
      auto *scan = new karto::LocalizedRangeScan(name, std::vector<double>(360, 2.));
      karto::Pose2 pose(sensor ? 10. + .01*i : .01*(i-20), 0., 0.);
      scan->SetOdometricPose(pose); scan->SetCorrectedPose(pose);
      if (!sensor && !i) require(mapper.Process(scan), "first fixture scan rejected");
      else { mapper.GetMapperSensorManager()->AddScan(scan); mapper.GetGraph()->AddVertex(scan); }
      vertices[sensor].push_back(mapper.GetGraph()->GetVertices().at(scan->GetSensorName()).at(scan->GetStateId())); dataset.Add(scan);
      if (!sensor) scans_a.push_back(scan);
    }
  }
  auto link = [&](auto *a, auto *b) {
    auto *edge = new karto::Edge<karto::LocalizedRangeScan>(a, b);
    karto::Matrix3 covariance; covariance.SetToIdentity();
    edge->SetLabel(new karto::LinkInfo(a->GetObject()->GetCorrectedPose(), b->GetObject()->GetCorrectedPose(), covariance));
    mapper.GetGraph()->karto::Graph<karto::LocalizedRangeScan>::AddEdge(edge);
  };
  for (const auto &group : vertices) for (size_t i = 1; i < group.size(); ++i) link(group[i-1], group[i]);
  link(vertices[0].back(), vertices[1].front());
  mapper.SaveToFile((root/"dense.posegraph").string()); dataset.SaveToFile((root/"dense.data").string());
  for (int i = 0; i < 20; ++i) {
    scans_a[i]->SetRangeReadings(std::vector<double>(360, std::numeric_limits<double>::quiet_NaN()));
    scans_a[i]->SetCorrectedPoseAndUpdate(scans_a[i]->GetCorrectedPose());
  }
  mapper.SaveToFile((root/"prepared.posegraph").string()); dataset.SaveToFile((root/"prepared.data").string());
}
void inspect(const std::string &stem, bool sparse, bool fixed) {
  karto::Mapper mapper; karto::Dataset dataset;
  mapper.LoadFromFile(stem+".posegraph"); dataset.LoadFromFile(stem+".data");
  for (auto *laser : dataset.GetLasers()) karto::SensorManager::GetInstance()->RegisterSensor(dynamic_cast<karto::Sensor *>(laser));
  mapper.setParamLinkScanMaximumDistance(1.5);
  std::map<int,karto::Pose2> poses;
  for (auto *scan : mapper.GetAllProcessedScans()) poses.emplace(scan->GetUniqueId(), scan->GetCorrectedPose());
  auto query = std::make_unique<karto::LocalizedRangeScan>(karto::Name("primary"), std::vector<double>(360, 2.));
  // Seed graph traversal at an existing vertex; this detached probe is not
  // itself part of the chronological sequence. Appending below tests exclusion.
  query->SetStateId(sparse ? 20 : 0); query->SetOdometricPose(karto::Pose2()); query->SetCorrectedPose(karto::Pose2());
  auto chains = chains_for(mapper.GetGraph(), query.get());
  size_t entries = 0; std::set<int> unique;
  for (const auto &chain : chains) for (auto *scan : chain) {
    require(scan->GetSensorName() == query->GetSensorName(), "mixed sensor sequence");
    ++entries; unique.insert(scan->GetUniqueId());
  }
  require(unique.size() == (sparse ? 20u : 40u), "reference coverage changed");
  if (sparse && !fixed) {
    require(chains.size() > 1 && entries > unique.size(), "upstream sparse-ID regression was not reproduced");
  } else {
    require(chains.size() == 1 && entries == unique.size(), "historical sequence was split into overlapping chains");
  }
  // Per-sensor StateIds differ from global UniqueIds. The other laser stays dense.
  auto secondary = std::make_unique<karto::LocalizedRangeScan>(karto::Name("secondary"), std::vector<double>(360, 2.));
  secondary->SetStateId(0); secondary->SetCorrectedPose(karto::Pose2(10.,0.,0.));
  secondary->SetOdometricPose(karto::Pose2(10.,0.,0.));
  auto other = chains_for(mapper.GetGraph(), secondary.get());
  require(other.size() == 1 && other[0].size() == 20, "dense second sensor changed");
  for (auto *scan : other[0]) require(scan->GetSensorName() == secondary->GetSensorName(), "cross-sensor indexing");
  for (auto *scan : mapper.GetAllProcessedScans()) {
    const auto &before = poses.at(scan->GetUniqueId()); const auto &after = scan->GetCorrectedPose();
    require(before.GetX() == after.GetX() && before.GetY() == after.GetY() && before.GetHeading() == after.GetHeading(), "search changed retained poses");
  }
  // Once appended, this is the current chronological chain and must be excluded.
  auto *previous = mapper.GetGraph()->GetVertices().at(query->GetSensorName()).rbegin()->second;
  mapper.GetMapperSensorManager()->AddScan(query.get());
  auto *vertex = mapper.GetGraph()->AddVertex(query.get());
  auto *edge = new karto::Edge<karto::LocalizedRangeScan>(previous, vertex);
  karto::Matrix3 covariance; covariance.SetToIdentity();
  edge->SetLabel(new karto::LinkInfo(previous->GetObject()->GetCorrectedPose(), query->GetCorrectedPose(), covariance));
  mapper.GetGraph()->karto::Graph<karto::LocalizedRangeScan>::AddEdge(edge);
  auto current = chains_for(mapper.GetGraph(), query.get());
  if (sparse && !fixed) require(!current.empty(), "upstream current-chain regression was not reproduced");
  else require(current.empty(), "current localization chain was matched against itself");
  for (auto *endpoint : {previous, vertex}) {
    for (int i = int(endpoint->GetEdges().size())-1; i >= 0; --i) {
      if (endpoint->GetEdges()[i] == edge) endpoint->RemoveEdge(i);
    }
  }
  mapper.GetGraph()->RemoveEdge(mapper.GetGraph()->GetEdges().size()-1); delete edge;
  mapper.GetGraph()->RemoveVertex(query->GetSensorName(),query->GetStateId()); delete vertex;
  mapper.GetMapperSensorManager()->RemoveScan(query.get());
  std::cout << "PASS " << (sparse ? "sparse" : "dense") << " saved graph, entries=" << entries << " unique=" << unique.size() << '\n';
}
int main(int argc, char **argv) {
  try {
    if (argc == 5 && std::string(argv[1]) == "--inspect") {inspect(argv[2],std::string(argv[3])=="sparse",std::string(argv[4])=="fixed"); return 0;}
    if (argc != 4) return 2;
    std::filesystem::path root=argv[2]; std::filesystem::remove_all(root); std::filesystem::create_directories(root/"retired");
    fixture(root);
    require(run({argv[1],"--retire-empty",(root/"prepared").string(),(root/"retired").string()})==0,"retirement failed");
    require(run({argv[1],"--verify-pair",(root/"retired/posegraph").string()})==0,"retired archives disagree");
    require(run({argv[0],"--inspect",(root/"dense").string(),"dense",argv[3]})==0,"dense cold-load test failed");
    require(run({argv[0],"--inspect",(root/"retired/posegraph").string(),"sparse",argv[3]})==0,"sparse cold-load test failed");
    return 0;
  } catch (const karto::Exception &e) {std::cerr<<e.GetErrorMessage()<<'\n'; return 1;}
    catch (const std::exception &e) {std::cerr<<e.what()<<'\n'; return 1;}
}
