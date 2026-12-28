// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "mathx.h"
#include <algorithm>
#include <cmath>
namespace lhmove {
// Raw Lighthouse -> SLAM; both snapshots rotate about one raw-space pivot.
// A short renewable lease means a blocked/stopped worker can never finish a
// correction without evidence. Getter is a pure function, shared by all readers.
struct Show { Quat q; V3 t; };
inline V3 point(Show s, V3 x) { return ToM3(s.q)*x+s.t; }
struct Curve {
 Show a{},b{}; V3 pivot{}; double secs=5, elapsed=0, stamp=0, deadline=0;
 static constexpr double lease=.10;
 void begin(Show from, Show to, V3 p, double wall) {
  a=from;b=to;pivot=p;stamp=wall;elapsed=0;deadline=wall+lease;
  const double angle=QuatDeg(a.q,b.q), d=norm(point(a,p)-point(b,p));
  // Peak derivative of cubic smoothstep is 1.5. Bound head at 3 cm/s,
  // rotation at 1.5 deg/s, and points within 1.5 m of pivot at 5 cm/s.
  secs=std::max({5.,1.5*d/.03,angle,1.5*(d+1.5*angle/kDeg)/.05});
 }
 double at(double wall) const {return std::min(secs,elapsed+std::max(0.,std::min(wall,deadline)-stamp));}
 void renew(double wall){elapsed=at(wall);stamp=wall;deadline=wall+lease;}
 Show sample(double wall) const {
  double u=at(wall)/secs; double s=u*u*(3.-2.*u);
  Quat q=Slerp(a.q,b.q,s); V3 start=point(a,pivot);
  return {q,start+(point(b,pivot)-start)*s-ToM3(q)*pivot};
 }
};
}
