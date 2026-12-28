// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "mathx.h"
#include <map>
#include <string>
#include <array>
#include <cmath>
namespace lhchart {
using Stations=std::map<std::string,std::pair<V3,M3>>;
struct Move{M3 A;V3 b;double pos=0,deg=0,turn=0,shift=0;};
inline bool ro(const M3&r){
 auto a=r.col(0),b=r.col(1),c=r.col(2);
 return std::abs(norm(a)-1)<1e-5 && std::abs(norm(b)-1)<1e-5 &&
  std::abs(norm(c)-1)<1e-5 && std::abs(dot(a,b))<1e-5 && norm(cross(a,b)-c)<1e-5;
}
inline bool finite(V3 v){return std::isfinite(norm(v))&&norm(v)<100.;}
inline bool solve(const Stations& old,const Stations& next,Move &out){
 if(old.size()!=3||next.size()!=3)return false;
 std::array<V3,3> a{},b{};V3 ca{},cb{};Quat sum{0,0,0,0},base{};unsigned i=0;
 for(const auto &[name,p]:old){
  auto n=next.find(name);if(n==next.end()||!finite(p.first)||!finite(n->second.first)||!ro(p.second)||!ro(n->second.second))return false;
  auto q=ToQuat(n->second.second*T(p.second));if(!i)base=q;
  const double sign=q.w*base.w+q.x*base.x+q.y*base.y+q.z*base.z<0?-1.:1.;
  sum.w+=sign*q.w;sum.x+=sign*q.x;sum.y+=sign*q.y;sum.z+=sign*q.z;
  a[i]=p.first;b[i]=n->second.first;ca+=a[i]*(1./3.);cb+=b[i]*(1./3.);++i;
 }
 if(norm(cross(a[1]-a[0],a[2]-a[0]))<.25 || norm(cross(b[1]-b[0],b[2]-b[0]))<.25)return false;
 const M3 A=ToM3(sum);if(!ro(A))return false;
 const V3 d=cb-A*ca;Move m{A,d};m.turn=RotDeg(A);m.shift=norm(d);
 if(!(m.turn<=1.5&&m.shift<=.15))return false;
 for(const auto &[name,p]:old){
  const auto &n=next.at(name);
  m.pos=std::max(m.pos,norm(A*p.first+d-n.first));
  m.deg=std::max(m.deg,RotDeg(A*p.second*T(n.second)));
 }
 if(!(m.pos<=.001 && m.deg<=.02))return false;
 for(const auto &[name,p]:old)if(!(norm(next.at(name).first-p.first)<=.10))return false;
 out=m;return true;
}
inline bool same(const Stations&a,const Stations&b,double metres,double deg){
 if(a.size()!=b.size())return false;
 for(const auto &[s,p]:a){auto i=b.find(s);if(i==b.end()||!(norm(p.first-i->second.first)<=metres && RotDeg(p.second*T(i->second.second))<=deg))return false;}
 return true;
}
inline void transport(M3 &R,V3 &t,const Move&m){R=R*T(m.A);t=t-R*m.b;}
}
