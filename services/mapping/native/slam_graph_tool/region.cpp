// SPDX-License-Identifier: MulanPSL-2.0
// Edit a private branch; retire empty scans from every serialized index.
#include <karto_sdk/Mapper.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <set>
#include <map>
#include <queue>
#include <stdexcept>
#include <sys/resource.h>
#include "region_geometry.h"

// Never invent constraints to conceal a disconnected retained graph.
static size_t componentCount(karto::Mapper& mapper, const std::set<int>& removed) {
 std::map<int,std::set<int>> adjacent;
 for(auto scan:mapper.GetAllProcessedScans())
  if(!removed.count(scan->GetUniqueId()))adjacent[scan->GetUniqueId()];
 for(auto edge:mapper.GetGraph()->GetEdges()){
  int a=edge->GetSource()->GetObject()->GetUniqueId(),b=edge->GetTarget()->GetObject()->GetUniqueId();
  if(!removed.count(a)&&!removed.count(b)){adjacent.at(a).insert(b);adjacent.at(b).insert(a);}
 }
 std::set<int> seen;size_t count=0;
 for(const auto& entry:adjacent){
  if(!seen.insert(entry.first).second)continue;
  ++count;std::queue<int> pending;pending.push(entry.first);
  while(!pending.empty()){int a=pending.front();pending.pop();for(int b:adjacent.at(a))if(seen.insert(b).second)pending.push(b);}
 }
 return count;
}
static void requireConnected(karto::Mapper& mapper, const std::set<int>& removed) {
 if(componentCount(mapper,removed)!=1)throw std::runtime_error("empty-node cleanup would disconnect retained observations; continue scanning across the selected region and overlap both retained sides before saving");
}
static size_t retireEmpty(karto::Mapper& mapper,karto::Dataset& dataset,const std::set<int>& removed){
 requireConnected(mapper,removed);
 auto graph=mapper.GetGraph();size_t edges=0;
 for(int i=int(graph->GetEdges().size())-1;i>=0;--i){
  auto edge=graph->GetEdges()[i];
  if(!removed.count(edge->GetSource()->GetObject()->GetUniqueId())&&!removed.count(edge->GetTarget()->GetObject()->GetUniqueId()))continue;
  for(auto vertex:{edge->GetSource(),edge->GetTarget()}){
   const auto& links=vertex->GetEdges();
   for(int j=int(links.size())-1;j>=0;--j)if(links[j]==edge)vertex->RemoveEdge(j);
  }
  graph->RemoveEdge(i);delete edge;++edges;
 }
 auto scans=mapper.GetAllProcessedScans();
 for(auto scan:scans)if(removed.count(scan->GetUniqueId())){
  auto vertex=graph->GetVertices().at(scan->GetSensorName()).at(scan->GetStateId());
  graph->RemoveVertex(scan->GetSensorName(),scan->GetStateId());delete vertex;
  mapper.GetMapperSensorManager()->RemoveScan(scan);
  // Dataset is independently deserialized and owns its own scan object.
  dataset.RemoveData(scan);
  delete scan;
 }
 return edges;
}
int main(int argc,char** argv) {
 const bool defer=argc>1&&std::string(argv[1])=="--prepare";
 if(defer){--argc;++argv;}
 const bool retire_only=argc==4&&std::string(argv[1])=="--retire-empty";
 const bool verify=argc==3&&std::string(argv[1])=="--verify-pair";
 if(argc!=8&&argc!=10&&!verify&&!retire_only){std::cerr<<"usage: slam_region_tool INPUT_STEM OUTPUT_DIR XMIN YMIN XMAX YMAX MARGIN [--polygon VERTICES_FILE] | --retire-empty INPUT_STEM OUTPUT_DIR\n";return 2;}
 try {
  rlimit stack;getrlimit(RLIMIT_STACK,&stack);stack.rlim_cur=std::max(stack.rlim_cur,rlim_t(40000000));setrlimit(RLIMIT_STACK,&stack);
  if(verify){
   std::string stem=argv[2];karto::Mapper mapper;karto::Dataset dataset;
   mapper.LoadFromFile(stem+".posegraph");dataset.LoadFromFile(stem+".data");
   std::set<karto::Name> registered;
   for(auto laser:dataset.GetLasers()){auto sensor=dynamic_cast<karto::Sensor*>(laser);if(registered.insert(sensor->GetName()).second)karto::SensorManager::GetInstance()->RegisterSensor(sensor);}
   std::set<int> scan_ids;
   for(auto scan:mapper.GetAllProcessedScans()){
    if(!scan_ids.insert(scan->GetUniqueId()).second)throw std::runtime_error("duplicate scan id");
    auto found=dataset.GetData().find(scan->GetUniqueId());
    if(found==dataset.GetData().end())throw std::runtime_error("saved scan missing from dataset");
    auto stored=dynamic_cast<karto::LocalizedRangeScan*>(found->second);
    if(!stored)throw std::runtime_error("invalid saved dataset scan");
    auto a=scan->GetRangeReadingsVector(),b=stored->GetRangeReadingsVector();
    if(a.size()!=b.size())throw std::runtime_error("saved scan lengths disagree");
    for(size_t i=0;i<a.size();++i)if(!(a[i]==b[i]||(std::isnan(a[i])&&std::isnan(b[i]))))throw std::runtime_error("saved scan representations disagree");
   }
   for(auto entry:dataset.GetData())if(dynamic_cast<karto::LocalizedRangeScan*>(entry.second)&&!scan_ids.count(entry.first))throw std::runtime_error("dataset contains a retired scan");
   std::set<karto::Edge<karto::LocalizedRangeScan>*> edges(mapper.GetGraph()->GetEdges().begin(),mapper.GetGraph()->GetEdges().end());
   std::set<int> vertex_ids;
   for(auto& sensor:mapper.GetGraph()->GetVertices())for(auto& entry:sensor.second){
    auto v=entry.second;
    if(!scan_ids.count(v->GetObject()->GetUniqueId()))throw std::runtime_error("graph contains a retired scan");
    vertex_ids.insert(v->GetObject()->GetUniqueId());
    for(auto e:v->GetEdges())if(!edges.count(e)||(e->GetSource()!=v&&e->GetTarget()!=v))throw std::runtime_error("dangling vertex edge");
   }
   if(vertex_ids!=scan_ids)throw std::runtime_error("graph and scan index disagree");
   for(auto e:edges){
    for(auto v:{e->GetSource(),e->GetTarget()}){
     if(!vertex_ids.count(v->GetObject()->GetUniqueId())||std::count(v->GetEdges().begin(),v->GetEdges().end(),e)!=1)throw std::runtime_error("inconsistent edge endpoints");
    }
   }
   std::cout<<"PASS: Mapper and Dataset range masks agree\n";return 0;
  }
  std::string stem=argv[retire_only?2:1],out=argv[retire_only?3:2];double x0=retire_only?0:std::stod(argv[3]),y0=retire_only?0:std::stod(argv[4]),x1=retire_only?1:std::stod(argv[5]),y1=retire_only?1:std::stod(argv[6]),margin=retire_only?0:std::stod(argv[7]);
  for(double v:{x0,y0,x1,y1,margin})if(!std::isfinite(v))throw std::runtime_error("region must be finite");
  if(x0>=x1||y0>=y1||margin<0||margin>1)throw std::runtime_error("invalid region or margin");
  std::vector<region_geometry::Point> polygon;
  if(argc==10){
   if(std::string(argv[8])!="--polygon")throw std::runtime_error("expected --polygon");
   std::ifstream file(argv[9]);if(!file)throw std::runtime_error("cannot read polygon");
   double x,y;while(file>>x){if(!(file>>y)||!std::isfinite(x)||!std::isfinite(y))throw std::runtime_error("invalid polygon vertex");polygon.push_back({x,y});if(polygon.size()>128)throw std::runtime_error("too many polygon vertices");}
   if(!file.eof()||polygon.size()<3)throw std::runtime_error("invalid polygon");
  }
  karto::Mapper mapper;karto::Dataset dataset;mapper.LoadFromFile(stem+".posegraph");dataset.LoadFromFile(stem+".data");
  std::set<karto::Name> registered;
  for(auto laser:dataset.GetLasers()){
   auto sensor=dynamic_cast<karto::Sensor*>(laser);if(!sensor)throw std::runtime_error("invalid laser metadata");
   if(registered.insert(sensor->GetName()).second)karto::SensorManager::GetInstance()->RegisterSensor(sensor);
  }
  auto intersects=[&](double ox,double oy,double ex,double ey){
   if(retire_only)return false;
   if(!polygon.empty())return region_geometry::hits(polygon,{ox,oy},{ex,ey},margin);
   double lo=0.,hi=1.;
   for(int axis=0;axis<2;++axis){double a=axis?oy:ox,b=axis?ey:ex,mn=(axis?y0:x0)-margin,mx=(axis?y1:x1)+margin,d=b-a;
    if(std::abs(d)<1e-12){if(a<mn||a>mx)return false;}
    else{double t0=(mn-a)/d,t1=(mx-a)/d;if(t0>t1)std::swap(t0,t1);lo=std::max(lo,t0);hi=std::min(hi,t1);if(lo>hi)return false;}
   }return true;
  };
  size_t masked=0,affected=0,empty=0,valid_before=0,valid_after=0;
  std::set<int> removed;
  std::ofstream changes(out+"/region-scans.jsonl");
  // Buffers can hold references to scans that become empty. The first mapping
  // scan must be re-anchored against verified retained observations on restart.
  for(auto name:mapper.GetMapperSensorManager()->GetSensorNames()){
   mapper.GetMapperSensorManager()->ClearRunningScans(name);mapper.GetMapperSensorManager()->ClearLastScan(name);
  }
  for(auto scan:mapper.GetAllProcessedScans()){
   auto ranges=scan->GetRangeReadingsVector();auto points=scan->GetPointReadings(false);auto origin=scan->GetSensorPose().GetPosition();auto laser=scan->GetLaserRangeFinder();size_t changed=0,valid=0;
   if(ranges.size()!=points.size())throw std::runtime_error("inconsistent scan cache");
   for(size_t i=0;i<ranges.size();++i){double r=ranges[i];if(!std::isfinite(r)||r<=laser->GetMinimumRange()||r>=laser->GetMaximumRange())continue;
    if(r<laser->GetRangeThreshold()-karto::KT_TOLERANCE)++valid_before;double ex=points[i].GetX(),ey=points[i].GetY();if(!std::isfinite(ex)||!std::isfinite(ey))throw std::runtime_error("nonfinite endpoint");
    if(r>laser->GetRangeThreshold()){double scale=laser->GetRangeThreshold()/r;ex=origin.GetX()+(ex-origin.GetX())*scale;ey=origin.GetY()+(ey-origin.GetY())*scale;}
    if(intersects(origin.GetX(),origin.GetY(),ex,ey)){ranges[i]=std::numeric_limits<double>::quiet_NaN();++changed;}else if(r<laser->GetRangeThreshold()-karto::KT_TOLERANCE)++valid;
   }
   if(changed){
    scan->SetRangeReadings(ranges);scan->SetCorrectedPoseAndUpdate(scan->GetCorrectedPose());
    // The two archives are loaded independently, so Dataset can own a second
    // scan object with the same ID. Edit BOTH serialized representations.
    auto found=dataset.GetData().find(scan->GetUniqueId());
    if(found==dataset.GetData().end())throw std::runtime_error("scan missing from dataset");
    auto stored=dynamic_cast<karto::LocalizedRangeScan*>(found->second);
    if(!stored)throw std::runtime_error("dataset entry is not a localized scan");
    if(stored!=scan){stored->SetRangeReadings(ranges);stored->SetCorrectedPoseAndUpdate(scan->GetCorrectedPose());}
    masked+=changed;++affected;
   }
   if(valid==0){++empty;removed.insert(scan->GetUniqueId());}valid_after+=valid;
   changes<<"{\"id\":"<<scan->GetUniqueId()<<",\"masked\":"<<changed<<",\"remaining_valid\":"<<valid<<"}\n";
  }
  if(masked==0&&!retire_only)throw std::runtime_error("region does not intersect any retained ray");
  if(valid_after<100)throw std::runtime_error("too little observation remains for localization");
  size_t retained_components=componentCount(mapper,removed);
  size_t removed_edges=0;
  if(defer)requireConnected(mapper,{});else removed_edges=retireEmpty(mapper,dataset,removed);
  mapper.SaveToFile(out+"/posegraph.posegraph");dataset.SaveToFile(out+"/posegraph.data");
  std::ofstream report(out+"/region-native.json");report<<std::setprecision(17)<<"{\"bounds\":["<<x0<<","<<y0<<","<<x1<<","<<y1<<"],\"margin_m\":"<<margin<<",\"masked_rays\":"<<masked<<",\"affected_scans\":"<<affected<<",\"empty_scans\":"<<empty<<",\"valid_before\":"<<valid_before<<",\"valid_after\":"<<valid_after<<",\"removed_scans\":"<<(defer?0:removed.size())<<",\"removed_edges\":"<<removed_edges<<",\"retained_components\":"<<retained_components<<",\"policy\":\""<<(defer?"defer_empty_scans_v3":"retire_empty_scans_v2")<<"\"}\n";
  if(!changes||!report)throw std::runtime_error("write failed");return 0;
 }catch(const karto::Exception&e){std::cerr<<e.GetErrorMessage()<<"\n";return 1;}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
}
