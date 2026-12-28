// SPDX-License-Identifier: MIT
#pragma once
#include "mathx.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>
namespace freshlamp {
using Stations=std::map<std::string,std::pair<V3,M3>>;
using Relative=std::map<std::string,V3>;
inline bool finite(V3 p){return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&norm(p)<1000.;}
inline bool project(const Relative &rel,const Stations &stations,V3 &point){
 std::vector<std::pair<V3,V3>> candidates;
 for(const auto &[serial,r]:rel){
  auto i=stations.find(serial);if(i==stations.end())continue;
  const auto p=i->second.first+i->second.second*r;
  if(!finite(p))return false;
  candidates.push_back({p,i->second.first});
 }
 if(candidates.size()<2)return false;
 bool baseline=false;
 for(size_t i=0;i<candidates.size();++i)for(size_t j=0;j<i;++j){
  if(norm(candidates[i].first-candidates[j].first)>.10)return false;
  baseline|=norm(candidates[i].second-candidates[j].second)>=.50;
 }
 if(!baseline)return false;
 point={};for(const auto &p:candidates)point+=p.first*(1./candidates.size());
 return finite(point);
}
inline bool away(V3 p,const Stations &stations){
 if(!finite(p)||stations.size()<3)return false;
 for(const auto &[serial,s]:stations){(void)serial;if(!(norm(p-s.first)>=.60))return false;}
 return true;
}
inline Relative encode(V3 p,const Stations &stations){
 Relative out;
 if(!away(p,stations))return out;
 for(const auto &[serial,s]:stations)out[serial]=T(s.second)*(p-s.first);
 return out;
}
inline bool same_geometry(const Stations &old,const Stations &now){
 if(old.size()!=now.size()||now.size()<3)return false;
 for(const auto &[name,p]:old){
  auto i=now.find(name);if(i==now.end())return false;
  if(!(norm(p.first-i->second.first)<=.005 && RotDeg(p.second*T(i->second.second))<=.25))return false;
 }
 return true;
}
}
