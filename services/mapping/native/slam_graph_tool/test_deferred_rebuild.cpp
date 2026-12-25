// SPDX-License-Identifier: LGPL-3.0-or-later
// Real Karto, no ROS init or robot messages. Corridor split/reconnect regression.
#include "scan_evidence.h"
#include <filesystem>
#include <iostream>
#include <queue>
#include <set>
#include <dlfcn.h>
#include <sys/wait.h>
#include <unistd.h>
extern "C" const char* slam_rebuild_matching_version();
class NoopSolver:public karto::ScanSolver{
 IdPoseVector corrections;
 public:void Configure(rclcpp::Node::SharedPtr)override{}void Compute()override{}
 const IdPoseVector& GetCorrections()const override{return corrections;}
};
static void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
static int call(const std::vector<std::string>& args){
 pid_t pid=fork();if(pid<0)throw std::runtime_error("fork failed");
 if(!pid){std::vector<char*> raw;for(auto& a:args)raw.push_back(const_cast<char*>(a.c_str()));raw.push_back(nullptr);execv(raw[0],raw.data());_exit(127);}
 int status;waitpid(pid,&status,0);return WIFEXITED(status)?WEXITSTATUS(status):128;
}
static std::vector<double> rays(double x){
 std::vector<double> result;
 for(int i=0;i<360;++i){double a=-karto::KT_PI+i*karto::KT_PI/180.,c=std::cos(a),s=std::sin(a),r=100.;
  if(c>1e-10)r=std::min(r,(8-x)/c);if(c< -1e-10)r=std::min(r,(-8-x)/c);
  if(s>1e-10)r=std::min(r,3/s);if(s< -1e-10)r=std::min(r,-3/s);
  result.push_back(r);
 }return result;
}
static karto::LocalizedRangeScan* scan(karto::LaserRangeFinder* laser,double x,double time){
 auto* s=new karto::LocalizedRangeScan(laser->GetName(),rays(x));s->SetTime(time);
 s->SetOdometricPose(karto::Pose2(x,0,0));s->SetCorrectedPose(karto::Pose2(x,0,0));return s;
}
static bool connected(karto::Mapper& mapper){
 std::set<int> all,seen;std::map<int,std::set<int>> adj;
 for(auto s:mapper.GetAllProcessedScans()){all.insert(s->GetUniqueId());check(rebuild::hasEvidence(s),"empty scan survived final cleanup");}
 for(auto e:mapper.GetGraph()->GetEdges()){int a=e->GetSource()->GetObject()->GetUniqueId(),b=e->GetTarget()->GetObject()->GetUniqueId();adj[a].insert(b);adj[b].insert(a);}
 std::queue<int> q;q.push(*all.begin());seen.insert(q.front());
 while(!q.empty()){int a=q.front();q.pop();for(int b:adj[a])if(seen.insert(b).second)q.push(b);}
 return seen==all;
}
int main(int argc,char** argv){
 if(argc!=3)return 2;
 try{
  check(std::string(slam_rebuild_matching_version())=="karto-2.6.10-regional-rebuild-v3","adapter ABI");
  const std::string tool=argv[1];std::filesystem::path root=argv[2];std::filesystem::remove_all(root);std::filesystem::create_directories(root/"prepared");
  auto original=(root/"original").string();
  {
   NoopSolver solver;karto::Mapper mapper;karto::Dataset data;mapper.SetScanSolver(&solver);
   auto* laser=karto::LaserRangeFinder::CreateLaserRangeFinder(karto::LaserRangeFinder_Custom,karto::Name(std::string("corridor")));
   laser->SetMinimumRange(.1);laser->SetMaximumRange(30);laser->SetRangeThreshold(20);
   laser->SetMinimumAngle(-karto::KT_PI);laser->SetMaximumAngle(karto::KT_PI-karto::KT_PI/180.);laser->SetAngularResolution(karto::KT_PI/180.);data.Add(laser);
   karto::Vertex<karto::LocalizedRangeScan>* previous=nullptr;
   for(double x:{-3.,-2.,0.,2.,3.}){
    auto s=scan(laser,x,0);karto::Vertex<karto::LocalizedRangeScan>* v;
    if(!previous){check(mapper.Process(s),"initial fixture scan");v=mapper.GetGraph()->GetVertices().at(laser->GetName()).begin()->second;}
    else{mapper.GetMapperSensorManager()->AddScan(s);v=mapper.GetGraph()->AddVertex(s);auto e=new karto::Edge<karto::LocalizedRangeScan>(previous,v);karto::Matrix3 cov;cov.SetToIdentity();e->SetLabel(new karto::LinkInfo(previous->GetObject()->GetCorrectedPose(),s->GetCorrectedPose(),cov));mapper.GetGraph()->karto::Graph<karto::LocalizedRangeScan>::AddEdge(e);}
    data.Add(s);previous=v;
   }
   mapper.SaveToFile(original+".posegraph");data.SaveToFile(original+".data");
  }
  check(call({tool,"--prepare",original,(root/"prepared").string(),"-.4","-.4",".4",".4",".05"})==0,"corridor preparation rejected");
  check(call({tool,"--verify-pair",(root/"prepared/posegraph").string()})==0,"prepared pair invalid");
  {
   NoopSolver solver;karto::Mapper mapper;karto::Dataset data;mapper.LoadFromFile((root/"prepared/posegraph.posegraph").string());data.LoadFromFile((root/"prepared/posegraph.data").string());
   auto laser=dynamic_cast<karto::LaserRangeFinder*>(data.GetLasers()[0]);karto::SensorManager::GetInstance()->RegisterSensor(laser);mapper.SetScanSolver(&solver);
   mapper.setParamUseScanBarycenter(false);mapper.setParamDoLoopClosing(false);mapper.setParamMinimumTimeInterval(0);mapper.setParamMinimumTravelDistance(.1);mapper.setParamLoopMatchMinimumChainSize(1);mapper.setParamLinkScanMaximumDistance(1.5);mapper.setParamLoopSearchMaximumDistance(2.5);
   auto graph=mapper.GetGraph();auto empty=mapper.GetMapperSensorManager()->GetScan(laser->GetName(),2);
   check(!rebuild::hasEvidence(empty),"middle scan was not cleared");
   check(mapper.GetAllProcessedScans().size()==5&&graph->GetEdges().size()==4,"preparation changed topology");
   // Empty scan is closest to (0,0), but must never be the initialization reference.
   check(rebuild::hasEvidence(graph->FindNearByScan(laser->GetName(),karto::Pose2())->GetObject()),"empty nearest reference selected");
   // An unlinked query near the far side must produce only effective loop
   // candidates, even when the empty middle node lies inside the loop radius.
   {
    auto query=scan(laser,2.,.5);query->SetStateId(999999);
    using FindLoop=karto::LocalizedRangeScanVector(*)(karto::MapperGraph*,karto::LocalizedRangeScan*,const karto::Name&,kt_int32u&);
    auto find=reinterpret_cast<FindLoop>(dlsym(RTLD_DEFAULT,"_ZN5karto11MapperGraph23FindPossibleLoopClosureEPNS_18LocalizedRangeScanERKNS_4NameERj"));
    check(find!=nullptr,"loop candidate adapter missing");kt_int32u cursor=0;
    auto chain=find(graph,query,laser->GetName(),cursor);
    check(chain.size()==2,"far-side loop candidates missing");
    for(auto candidate:chain)check(rebuild::hasEvidence(candidate),"empty node entered loop candidate chain");
    delete query;
   }
   // An empty node far outside the search radius must not stop traversal.
   auto oldpose=empty->GetCorrectedPose();empty->SetCorrectedPoseAndUpdate(karto::Pose2(1000,0,0));
   auto linked=graph->FindNearLinkedScans(mapper.GetMapperSensorManager()->GetScan(laser->GetName(),0),10);
   check(linked.size()==4,"empty node blocked traversal or entered candidates");empty->SetCorrectedPoseAndUpdate(oldpose);
   auto anchor=scan(laser,-3.,1);check(mapper.ProcessAgainstNodesNearBy(anchor,false),"retained-area initialization failed");data.Add(anchor);
   for(auto edge:graph->GetEdges()){
    if(edge->GetSource()->GetObject()==anchor||edge->GetTarget()->GetObject()==anchor)
     check(edge->GetSource()->GetObject()!=empty&&edge->GetTarget()->GetObject()!=empty,"new anchor linked to empty node");
   }
   auto* blank=new karto::LocalizedRangeScan(laser->GetName(),std::vector<double>(360,std::numeric_limits<double>::infinity()));
   check(!mapper.Process(blank),"blank live scan accepted");delete blank;
   for(int i=1;i<=12;++i){double x=-3.+.5*i;auto fresh=scan(laser,x,1+i);check(mapper.Process(fresh),"new corridor scan rejected");data.Add(fresh);
    check(std::abs(fresh->GetCorrectedPose().GetX()-x)<.3,"corridor tracking shifted");
    if(i==4){
     mapper.SaveToFile((root/"partial.posegraph").string());data.SaveToFile((root/"partial.data").string());std::filesystem::create_directories(root/"partial-clean");
     check(call({tool,"--retire-empty",(root/"partial").string(),(root/"partial-clean").string()})!=0,"unbridged corridor was finalized");
    }
   }
   // Every newly attached edge must have an effective observation at both ends.
   for(auto e:graph->GetEdges())if(e->GetSource()->GetObject()->GetUniqueId()>=5||e->GetTarget()->GetObject()->GetUniqueId()>=5)
    check(rebuild::hasEvidence(e->GetSource()->GetObject())&&rebuild::hasEvidence(e->GetTarget()->GetObject()),"new edge relies on empty scan");
   mapper.SaveToFile((root/"rescanned.posegraph").string());data.SaveToFile((root/"rescanned.data").string());
  }
  std::filesystem::create_directories(root/"final");
  check(call({tool,"--retire-empty",(root/"rescanned").string(),(root/"final").string()})==0,"rescanned corridor did not reconnect");
  check(call({tool,"--verify-pair",(root/"final/posegraph").string()})==0,"final pair invalid");
  {karto::Mapper mapper;karto::Dataset data;mapper.LoadFromFile((root/"final/posegraph.posegraph").string());data.LoadFromFile((root/"final/posegraph.data").string());karto::SensorManager::GetInstance()->RegisterSensor(dynamic_cast<karto::Sensor*>(data.GetLasers()[0]));check(connected(mapper),"final graph disconnected");}
  std::cout<<"PASS: split corridor prepared; empty references excluded; partial save rejected; real rescans reconnect final graph\n";
  return 0;
 }catch(const karto::Exception& e){std::cerr<<e.GetErrorMessage()<<'\n';return 1;}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
