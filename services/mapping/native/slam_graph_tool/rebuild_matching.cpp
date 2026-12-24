// SPDX-License-Identifier: LGPL-3.0-or-later
// Karto 2.6.10 regional-rebuild adapter, scoped to the temporary mapping node.
// Candidate-chain logic adapted from upstream Mapper.cpp (Copyright 2010 SRI
// International, LGPL-3.0-or-later). Matching gates/solvers stay upstream.
#include "scan_evidence.h"
#include <dlfcn.h>
#include <algorithm>
#include <cstdio>
#include <list>
#include <limits>
#include <iterator>
#include <queue>
#include <set>
#include <stdexcept>
namespace {
template<class F> F next(const char* symbol){
 auto p=dlsym(RTLD_NEXT,symbol);if(!p)throw std::runtime_error(dlerror());return reinterpret_cast<F>(p);
}
using Vertex=karto::Vertex<karto::LocalizedRangeScan>;
thread_local karto::LocalizedRangeScan* initial_scan=nullptr;
thread_local karto::LocalizedRangeScan* initial_reference=nullptr;
thread_local bool first_initial_link=false;
struct InitialScope{
 karto::LocalizedRangeScan* saved_scan=initial_scan; karto::LocalizedRangeScan* saved_reference=initial_reference;
 InitialScope(karto::LocalizedRangeScan* scan,karto::LocalizedRangeScan* reference){initial_scan=scan;initial_reference=reference;}
 ~InitialScope(){initial_scan=saved_scan;initial_reference=saved_reference;}
};
struct LinkScope{
 bool saved=first_initial_link;
 explicit LinkScope(bool first){first_initial_link=first;}
 ~LinkScope(){first_initial_link=saved;}
};
// Empty vertices carry topology only: cross them without computing their
// barycenter or adding them to candidates. Effective vertices retain the
// upstream geometric traversal boundary; this is not a global anchor search.
std::vector<Vertex*> nearby(Vertex* start,const karto::Pose2& center,double distance,bool barycenter){
 std::queue<Vertex*> todo;std::set<Vertex*> seen;std::vector<Vertex*> result;
 if(start){todo.push(start);seen.insert(start);}
 while(!todo.empty()){
  auto v=todo.front();todo.pop();auto s=v->GetObject();bool valid=rebuild::hasEvidence(s);
  if(valid&&center.SquaredDistance(s->GetReferencePose(barycenter))>distance*distance-karto::KT_TOLERANCE)continue;
  if(valid)result.push_back(v);
  for(auto n:v->GetAdjacentVertices())if(n&&seen.insert(n).second)todo.push(n);
 }
 return result;
}
}
extern "C" const char* slam_rebuild_matching_version(){
 for(const auto name:{"_ZN5karto11MapperGraph14FindNearByScanENS_4NameENS_5Pose2E","_ZN5karto11MapperGraph14FindNearChainsEPNS_18LocalizedRangeScanE","_ZN5karto11MapperGraph8AddEdgesEPNS_18LocalizedRangeScanERKNS_7Matrix3E","_ZN5karto6Mapper7ProcessEPNS_18LocalizedRangeScanEPNS_7Matrix3E","_ZN5karto6Mapper25ProcessAgainstNodesNearByEPNS_18LocalizedRangeScanEbPNS_7Matrix3E"})next<void*>(name);
 return "karto-2.6.10-regional-rebuild-v3";
}
__attribute__((constructor)) static void announce(){std::fprintf(stderr,"[regional-rebuild] %s; empty scans are topology only\n",slam_rebuild_matching_version());}
namespace karto {
Vertex<LocalizedRangeScan>* MapperGraph::FindNearByScan(Name name,const Pose2 refPose){
 Vertex<LocalizedRangeScan>* closest=nullptr;double best=std::numeric_limits<double>::infinity();
 auto sensor=GetVertices().find(name);if(sensor==GetVertices().end())return nullptr;
 // Upstream nearest-node KD tree uses corrected robot positions, not barycenters.
 for(const auto& item:sensor->second){auto v=item.second;if(!v||!rebuild::hasEvidence(v->GetObject()))continue;
  double distance=refPose.SquaredDistance(v->GetObject()->GetCorrectedPose());
  if(distance<best){best=distance;closest=v;}
 }
 return closest;
}
LocalizedRangeScanVector MapperGraph::FindNearByScans(Name name,const Pose2 refPose,kt_double maxDistance){
 LocalizedRangeScanVector result;
 for(auto v:nearby(FindNearByScan(name,refPose),refPose,maxDistance,m_pMapper->getParamUseScanBarycenter()))result.push_back(v->GetObject());
 return result;
}
LocalizedRangeScanVector MapperGraph::FindNearLinkedScans(LocalizedRangeScan* scan,kt_double maxDistance){
 LocalizedRangeScanVector result;
 auto sensor=GetVertices().find(scan->GetSensorName());if(sensor==GetVertices().end())return result;
 auto item=sensor->second.find(scan->GetStateId());if(item==sensor->second.end())return result;
 for(auto v:nearby(item->second,scan->GetReferencePose(m_pMapper->getParamUseScanBarycenter()),maxDistance,m_pMapper->getParamUseScanBarycenter()))result.push_back(v->GetObject());
 return result;
}
std::vector<LocalizedRangeScanVector> MapperGraph::FindNearChains(LocalizedRangeScan* scan){
 std::vector<LocalizedRangeScanVector> result;std::set<LocalizedRangeScan*> processed;
 const auto center=scan->GetReferencePose(m_pMapper->getParamUseScanBarycenter());
 const double distance=m_pMapper->getParamLinkScanMaximumDistance();
 auto candidates=FindNearLinkedScans(scan,distance);
 // A corridor's far retained side can be spatially close yet reachable only
 // through distant old scans. Discover it independently of topology, then use
 // the unchanged chain-size, scan-match response and covariance gates.
 // Keep this out of FindNearLinkedScans: loop closure uses that function to
 // exclude already-linked chains, and must still see the unconnected side.
 std::set<LocalizedRangeScan*> known(candidates.begin(),candidates.end());
 for(const auto& sensor:GetVertices())for(const auto& item:sensor.second){
  auto candidate=item.second?item.second->GetObject():nullptr;
  if(candidate==scan||!rebuild::hasEvidence(candidate))continue;
  if(center.SquaredDistance(candidate->GetReferencePose(m_pMapper->getParamUseScanBarycenter()))<distance*distance+KT_TOLERANCE&&known.insert(candidate).second)candidates.push_back(candidate);
 }
 for(auto seed:candidates){
  if(seed==scan||!processed.insert(seed).second)continue;
  const auto& scans=GetVertices().at(seed->GetSensorName());
  auto at=scans.find(seed->GetStateId());if(at==scans.end())continue;
  bool valid=true;std::list<LocalizedRangeScan*> chain{seed};
  auto accept=[&](LocalizedRangeScan* candidate,bool front){
   if(candidate==scan)valid=false;
   if(!rebuild::hasEvidence(candidate))return true;
   if(center.SquaredDistance(candidate->GetReferencePose(m_pMapper->getParamUseScanBarycenter()))>=distance*distance+KT_TOLERANCE)return false;
   if(front)chain.push_front(candidate);else chain.push_back(candidate);
   processed.insert(candidate);return true;
  };
  for(auto it=at;it!=scans.begin();){--it;if(!accept(it->second?it->second->GetObject():nullptr,true))break;}
  for(auto it=std::next(at);it!=scans.end();++it)if(!accept(it->second?it->second->GetObject():nullptr,false))break;
  if(valid)result.emplace_back(chain.begin(),chain.end());
 }
 return result;
}
LocalizedRangeScanVector MapperGraph::FindPossibleLoopClosure(LocalizedRangeScan* scan,const Name& name,kt_int32u& start){
 LocalizedRangeScanVector chain;
 const auto center=scan->GetReferencePose(m_pMapper->getParamUseScanBarycenter());
 const double distance=m_pMapper->getParamLoopSearchMaximumDistance();
 const auto linked=FindNearLinkedScans(scan,distance);
 auto sensor=GetVertices().find(name);if(sensor==GetVertices().end())return chain;
 const auto& scans=sensor->second;
 auto it=scans.lower_bound(start);
 for(;it!=scans.end();++it){
  start=static_cast<kt_int32u>(it->first);auto candidate=it->second?it->second->GetObject():nullptr;
  if(!rebuild::hasEvidence(candidate))continue;
  if(center.SquaredDistance(candidate->GetReferencePose(m_pMapper->getParamUseScanBarycenter()))<distance*distance+KT_TOLERANCE){
   if(std::find(linked.begin(),linked.end(),candidate)!=linked.end())chain.clear();else chain.push_back(candidate);
  }else if(chain.size()>=m_pMapper->getParamLoopMatchMinimumChainSize())return chain;else chain.clear();
 }
 if(!scans.empty())start=static_cast<kt_int32u>(scans.rbegin()->first)+1;
 return chain;
}
void MapperGraph::AddEdges(LocalizedRangeScan* scan,const Matrix3& covariance){
 using F=void(*)(MapperGraph*,LocalizedRangeScan*,const Matrix3&);
 static auto original=next<F>("_ZN5karto11MapperGraph8AddEdgesEPNS_18LocalizedRangeScanERKNS_7Matrix3E");
 const bool initial=initial_scan==scan&&initial_reference;
 // Ensure a verified anchor even when the archive has sparse tail IDs and
 // upstream AddEdges returns early for a missing state_id - 1.
 if(initial)LinkScans(initial_reference,scan,scan->GetSensorPose(),covariance);
 LinkScope scope(initial);original(this,scan,covariance);
}
void MapperGraph::LinkScans(LocalizedRangeScan* from,LocalizedRangeScan* to,const Pose2& mean,const Matrix3& covariance){
 if(first_initial_link&&to==initial_scan){from=initial_reference;first_initial_link=false;}
 if(!rebuild::hasEvidence(from)||!rebuild::hasEvidence(to))return;
 using F=void(*)(MapperGraph*,LocalizedRangeScan*,LocalizedRangeScan*,const Pose2&,const Matrix3&);
 static auto original=next<F>("_ZN5karto11MapperGraph9LinkScansEPNS_18LocalizedRangeScanES2_RKNS_5Pose2ERKNS_7Matrix3E");
 original(this,from,to,mean,covariance);
}
kt_bool Mapper::Process(LocalizedRangeScan* scan,Matrix3* covariance){
 if(!rebuild::hasEvidence(scan))return false;
 using F=kt_bool(*)(Mapper*,LocalizedRangeScan*,Matrix3*);static auto original=next<F>("_ZN5karto6Mapper7ProcessEPNS_18LocalizedRangeScanEPNS_7Matrix3E");return original(this,scan,covariance);
}
kt_bool Mapper::ProcessAgainstNodesNearBy(LocalizedRangeScan* scan,kt_bool buffer,Matrix3* covariance){
 if(!rebuild::hasEvidence(scan)||!GetGraph())return false;
 auto closest=GetGraph()->FindNearByScan(scan->GetSensorName(),scan->GetOdometricPose());if(!closest)return false;
 InitialScope scope(scan,closest->GetObject());
 using F=kt_bool(*)(Mapper*,LocalizedRangeScan*,kt_bool,Matrix3*);static auto original=next<F>("_ZN5karto6Mapper25ProcessAgainstNodesNearByEPNS_18LocalizedRangeScanEbPNS_7Matrix3E");return original(this,scan,buffer,covariance);
}
}
