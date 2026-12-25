// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once
#include <karto_sdk/Mapper.h>
#include <cmath>
namespace rebuild {
inline bool hasEvidence(const karto::LocalizedRangeScan* scan) {
 if(!scan)return false;
 const auto* laser=scan->GetLaserRangeFinder();if(!laser)return false;
 const double* ranges=scan->GetRangeReadings();
 for(kt_int32u i=0;i<scan->GetNumberOfRangeReadings();++i){
  const double r=ranges[i];
  if(std::isfinite(r)&&r>laser->GetMinimumRange()&&r<laser->GetMaximumRange()&&r<laser->GetRangeThreshold()-karto::KT_TOLERANCE)return true;
 }
 return false;
}
}
