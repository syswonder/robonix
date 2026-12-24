// SPDX-License-Identifier: MulanPSL-2.0
#include <karto_sdk/Mapper.h>
#include <filesystem>
#include <iostream>
#include <cmath>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>
#include <fstream>
class NoopSolver:public karto::ScanSolver{
 IdPoseVector corrections;
 public:void Configure(rclcpp::Node::SharedPtr)override{} void Compute()override{}
 const IdPoseVector& GetCorrections()const override{return corrections;}
};
int call(const std::vector<std::string>& args){
 pid_t pid=fork();if(pid<0)throw std::runtime_error("fork failed");
 if(pid==0){std::vector<char*> argv;for(auto&s:args)argv.push_back(const_cast<char*>(s.c_str()));argv.push_back(nullptr);execv(argv[0],argv.data());_exit(127);}
 int status;waitpid(pid,&status,0);return WIFEXITED(status)?WEXITSTATUS(status):128;
}
int main(int argc,char**argv){
 if(argc!=3)return 2;
 try{
  std::string tool=argv[1];std::filesystem::path root=argv[2];std::filesystem::remove_all(root);std::filesystem::create_directories(root/"edited");
  std::string source=(root/"original").string(),edited=(root/"edited/posegraph").string();
  {
   NoopSolver solver;karto::Mapper mapper;karto::Dataset dataset;mapper.SetScanSolver(&solver);
   auto* laser=karto::LaserRangeFinder::CreateLaserRangeFinder(karto::LaserRangeFinder_Custom,karto::Name(std::string("region-fixture")));
   laser->SetMinimumRange(.1);laser->SetMaximumRange(10.);laser->SetRangeThreshold(10.);
   laser->SetMinimumAngle(-karto::KT_PI);laser->SetMaximumAngle(karto::KT_PI-karto::KT_PI/180.);laser->SetAngularResolution(karto::KT_PI/180.);
   dataset.Add(laser);
   auto* scan=new karto::LocalizedRangeScan(laser->GetName(),std::vector<kt_double>(360,2.));
   scan->SetOdometricPose(karto::Pose2(0,0,0));scan->SetCorrectedPose(karto::Pose2(0,0,0));
   if(!mapper.Process(scan))throw std::runtime_error("fixture scan rejected");dataset.Add(scan);
   mapper.SaveToFile(source+".posegraph");dataset.SaveToFile(source+".data");
  }
  if(call({tool,source,(root/"edited").string(),"1.5","-.5","2.5",".5",".05"}))throw std::runtime_error("region edit failed");
  if(call({tool,"--verify-pair",edited}))throw std::runtime_error("edited archives disagree");
  {
   karto::Mapper mapper;mapper.LoadFromFile(edited+".posegraph");auto scans=mapper.GetAllProcessedScans();
   if(scans.size()!=1||scans[0]->GetUniqueId()!=0)throw std::runtime_error("node identity changed");
   auto ranges=scans[0]->GetRangeReadingsVector();
   if(!std::isnan(ranges[180])||ranges[0]!=2.)throw std::runtime_error("wrong ray mask");
  }
  std::filesystem::create_directories(root/"polygon");
  {std::ofstream f(root/"polygon.txt");f<<"1.5 -.5\n2.5 -.5\n1.5 .5\n";}
  if(call({tool,source,(root/"polygon").string(),"1.5","-.5","2.5",".5",".05","--polygon",(root/"polygon.txt").string()}))throw std::runtime_error("polygon region edit failed");
  if(call({tool,"--verify-pair",(root/"polygon/posegraph").string()}))throw std::runtime_error("polygon archives disagree");
  {karto::Mapper mapper;mapper.LoadFromFile((root/"polygon/posegraph.posegraph").string());auto scans=mapper.GetAllProcessedScans();if(scans.size()!=1||!std::isnan(scans[0]->GetRangeReadingsVector()[180])||scans[0]->GetRangeReadingsVector()[0]!=2.)throw std::runtime_error("wrong polygon mask");}
  // Regression: a correct preview must not hide an unedited Dataset archive.
  std::filesystem::copy_file(source+".data",edited+".data",std::filesystem::copy_options::overwrite_existing);
  if(call({tool,"--verify-pair",edited})==0)throw std::runtime_error("stale dataset was accepted");
  // Empty middle vertex, an existing bypass, and a threshold-only leaf.
  // Preserve IDs/poses and the real bypass; remove both global and local links.
  auto fixture=[&](const std::string& stem,bool bypass){
   NoopSolver solver;karto::Mapper mapper;karto::Dataset dataset;mapper.SetScanSolver(&solver);
   auto* laser=karto::LaserRangeFinder::CreateLaserRangeFinder(karto::LaserRangeFinder_Custom,karto::Name(std::string("retirement-fixture")));
   laser->SetMinimumRange(.1);laser->SetMaximumRange(10.);laser->SetRangeThreshold(5.);
   laser->SetMinimumAngle(-karto::KT_PI);laser->SetMaximumAngle(karto::KT_PI-karto::KT_PI/180.);laser->SetAngularResolution(karto::KT_PI/180.);
   dataset.Add(laser);
   std::vector<karto::Vertex<karto::LocalizedRangeScan>*> vertices;
   for(int i=0;i<4;++i){
    auto* scan=new karto::LocalizedRangeScan(laser->GetName(),std::vector<kt_double>(360,i==3?8.:2.));
    scan->SetOdometricPose(karto::Pose2((i-1)*5.,0,0));scan->SetCorrectedPose(karto::Pose2((i-1)*5.,0,0));
    if(i==0){if(!mapper.Process(scan))throw std::runtime_error("fixture rejected");vertices.push_back(mapper.GetGraph()->GetVertices().at(laser->GetName()).at(scan->GetStateId()));}
    else{mapper.GetMapperSensorManager()->AddScan(scan);vertices.push_back(mapper.GetGraph()->AddVertex(scan));}
    dataset.Add(scan);
   }
   auto link=[&](int a,int b){auto* edge=new karto::Edge<karto::LocalizedRangeScan>(vertices[a],vertices[b]);karto::Matrix3 cov;cov.SetToIdentity();edge->SetLabel(new karto::LinkInfo(vertices[a]->GetObject()->GetCorrectedPose(),vertices[b]->GetObject()->GetCorrectedPose(),cov));mapper.GetGraph()->karto::Graph<karto::LocalizedRangeScan>::AddEdge(edge);};
   link(0,1);link(1,2);link(2,3);if(bypass)link(0,2);
   mapper.SaveToFile(stem+".posegraph");dataset.SaveToFile(stem+".data");
  };
  fixture((root/"connected").string(),true);
  std::filesystem::create_directories(root/"retired");
  auto retired=(root/"retired/posegraph").string();
  if(call({tool,(root/"connected").string(),(root/"retired").string(),"-.5","-.5",".5",".5",".05"}))throw std::runtime_error("retirement failed");
  if(call({tool,"--verify-pair",retired}))throw std::runtime_error("retired pair invalid");
  {
   karto::Mapper mapper;karto::Dataset dataset;mapper.LoadFromFile(retired+".posegraph");dataset.LoadFromFile(retired+".data");
   auto scans=mapper.GetAllProcessedScans();
   if(scans.size()!=2||dataset.GetData().size()!=2||mapper.GetGraph()->GetEdges().size()!=1)throw std::runtime_error("retired objects survived");
   for(auto scan:scans){int id=scan->GetUniqueId();if((id!=0&&id!=2)||scan->GetCorrectedPose().GetX()!=(id-1)*5.)throw std::runtime_error("retained identity/pose changed");
    auto vertex=mapper.GetGraph()->GetVertices().at(scan->GetSensorName()).at(scan->GetStateId());
    if(vertex->GetEdges().size()!=1)throw std::runtime_error("dangling vertex edge");
   }
   NoopSolver solver;mapper.SetScanSolver(&solver);mapper.setParamDoLoopClosing(false);
   auto* laser=dynamic_cast<karto::LaserRangeFinder*>(dataset.GetLasers()[0]);
   karto::SensorManager::GetInstance()->RegisterSensor(laser);
   auto* fresh=new karto::LocalizedRangeScan(laser->GetName(),std::vector<kt_double>(360,2.));
   fresh->SetOdometricPose(karto::Pose2(-5,0,0));fresh->SetCorrectedPose(karto::Pose2(-5,0,0));
   if(!mapper.ProcessAgainstNodesNearBy(fresh,false))throw std::runtime_error("cannot initialize retired graph");
   // Continue from an accepted retained-area match, as the mapping workflow does.
   auto* next=new karto::LocalizedRangeScan(laser->GetName(),std::vector<kt_double>(360,2.));
   next->SetTime(1.);next->SetOdometricPose(karto::Pose2(-4.5,0,0));next->SetCorrectedPose(karto::Pose2(-4.5,0,0));
   if(!mapper.Process(next))throw std::runtime_error("cannot continue mapping after initialization");
   if(next->GetUniqueId()<=3)throw std::runtime_error("retired scan id was reused");
   dataset.Add(fresh);dataset.Add(next);
  }
  fixture((root/"disconnected").string(),false);
  std::filesystem::create_directories(root/"rejected");
  if(call({tool,(root/"disconnected").string(),(root/"rejected").string(),"-.5","-.5",".5",".5",".05"})==0)throw std::runtime_error("disconnected graph accepted");
  if(std::filesystem::exists(root/"rejected/posegraph.posegraph"))throw std::runtime_error("rejected graph saved");
  std::cout<<"PASS: masks persisted in both archives; stale dataset rejected\n";return 0;
 }catch(const karto::Exception&e){std::cerr<<e.GetErrorMessage()<<"\n";return 1;}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
}
