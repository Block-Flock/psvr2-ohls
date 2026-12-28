// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "psvr2_lighthouse_local_proof.hpp"
#include <cstdint>

// Single worker only. Always solves raw room -> current headset SLAM, in metres.
// Identity is conditional on the first verified alignment; rays carry NO decoded serial.
namespace lhbias {
using lhproof::Pose;
class Estimator {
 struct Ray { V3 o,u; };
 struct Burst { double t,last; unsigned n; std::array<Ray,8> r; };
 struct History { std::array<Burst,8> b{}; int n=0; };
 std::array<History,3> hist{};
 std::array<V3,3> st{}; Pose anchor{},p{}; V3 pivot{};
 double cut=0, last=-1, tested=-1; bool active=false, dirty=false;
 static bool finite(V3 v){return std::isfinite(norm(v))&&norm(v)<1000;}
 static double angle(V3 a,V3 b){return kDeg*std::atan2(norm(cross(a,b)),dot(a,b));}
 static bool rotation(const M3& r){auto x=r.col(0),y=r.col(1),z=r.col(2);return finite(x)&&finite(y)&&finite(z)&&
  std::abs(norm(x)-1)<1e-5&&std::abs(norm(y)-1)<1e-5&&std::abs(dot(x,y))<1e-5&&norm(cross(x,y)-z)<1e-5;}
 Pose shift(Pose base,V3 w,V3 v)const{
  double a=norm(w),s=a>1e-12?std::sin(a*.5)/a:.5;
  M3 R=ToM3({std::cos(a*.5),w.x*s,w.y*s,w.z*s})*base.R;
  return {R,base.R*pivot+base.t+v-R*pivot};
 }
 static double error(Pose q,V3 station,const Burst& b){
  double e=0;for(unsigned k=0;k<b.n;k++){auto r=b.r[k];V3 v=q.R*station+q.t-r.o;
   if(norm(v)<.2)return 180;
   e=std::max(e,angle(v,r.u));}return e;
 }
public:
 // Reason for latest attempted fit; static literals for throttled caller diagnostics.
 std::uint64_t veto_epoch=0,rejected_fits=0; double held_before_deg=180,held_after_deg=180,applied_gain_deg=0;
 const char* last_rejected="none";
 std::array<int,3> groups()const{return {hist[0].n,hist[1].n,hist[2].n};}
 const char* reason="uninitialized";
 const Pose& target()const{return p;}
 bool ready()const{return active;}
 void clear(double t){++veto_epoch;hist={};if(!std::isfinite(t)||t<0){active=false;t=0;}cut=t;last=t;tested=t;dirty=false;reason="cleared";}
 void hold(double t,Pose displayed){ clear(t); if(!finite(displayed.t)||!rotation(displayed.R)||norm(displayed.R*pivot+displayed.t-(anchor.R*pivot+anchor.t))>.65001||RotDeg(displayed.R*T(anchor.R))>8.001){active=false;return;} p=displayed;}
 void begin(double t,Pose initial,V3 pivot_raw,const std::vector<V3>& stations){
  active=false;clear(t);if(!std::isfinite(t)||t<0||!finite(initial.t)||!rotation(initial.R)||!finite(pivot_raw)||stations.size()!=3)return;
  for(int s=0;s<3;s++){if(!finite(stations[s]))return;st[s]=stations[s];}
  if(norm(cross(st[1]-st[0],st[2]-st[0]))<.25)return;
  pivot=pivot_raw;anchor=p=initial;active=true;
 }
 void ray(double t,double first,V3 o,V3 u){
  if(!active)return;
  if(!std::isfinite(t)||!std::isfinite(first)||first>t||!finite(o)||!finite(u)||std::abs(norm(u)-1)>.001){
   clear(last);reason="invalid ray";return;}
  if(first<=cut)return;
  if(t<last){clear(last);reason="reordered capture";return;}last=t;
  int idx=-1;
  for(int s=0;s<3;s++){V3 v=anchor.R*st[s]+anchor.t-o;double d=norm(v);
   double ball=.65+2*std::sin(4/kDeg)*norm(st[s]-pivot);
   double cone=d<=ball?180:std::asin(ball/d)*kDeg+.35;
   if(angle(v,u)<=cone){if(idx!=-1){idx=-2;break;}idx=s;}}
  // Unknowns / ambiguous tracks cannot contribute proof; a busy room may conservatively stall.
  if(idx<0){clear(t);reason="ambiguous or unmatched ray";return;}
  if(angle(p.R*st[idx]+p.t-o,u)>3.){clear(t);reason="outside local basin";return;}
  auto& h=hist[idx]; if(!h.n||t-h.b[h.n-1].last>2.7){
   if(h.n==8){for(int i=1;i<8;i++)h.b[i-1]=h.b[i];--h.n;}
   h.b[h.n++]={t,t,0,{}};dirty=true;
  }
  auto& b=h.b[h.n-1];if(b.n==b.r.size()){clear(t);reason="burst overflow";return;}
  b.last=t;b.r[b.n++]={o,u};dirty=true;
 }
 bool update(double t){
  if(!active||!dirty||!std::isfinite(t)||t<last)return false;
  reason="waiting for complete separated bursts";
  // Hold newest burst open > merge interval before considering its rays a complete vote.
  int end[3];double oldestNew=1e99;
  for(int s=0;s<3;s++){const auto& h=hist[s];int n=h.n;
   if(n&&t-h.b[n-1].last<=2.7)--n;
   if(n<7||t-h.b[n-1].t>14||t-h.b[n-7].t>65)return false;
   end[s]=n;oldestNew=std::min(oldestNew,h.b[n-1].t);}
  if(oldestNew<=tested+2.7)return false;
  dirty=false;
  struct Verdict { Estimator* e; std::uint64_t was; ~Verdict(){if(e->rejected_fits!=was)e->last_rejected=e->reason;} } snapshot{this,rejected_fits};
  ++rejected_fits;tested=std::max({hist[0].b[end[0]-1].t,hist[1].b[end[1]-1].t,hist[2].b[end[2]-1].t});
  // For local continuous tracking require seven consecutive coherent beats, not just sightings.
  reason="rhythm or parallax";
  bool rhythm=false;
  for(int k=0;k<=100&&!rhythm;k++){double period=7.6+.02*k;bool ok=true;
   for(int s=0;s<3;s++){const auto* b=hist[s].b.data()+end[s]-7;
    for(int i=1;i<7;i++)if(std::abs((b[i].t-b[0].t)-i*period)>.7)ok=false;}rhythm=ok;}
  if(!rhythm)return false;
  double lastTrain=-1,firstHold=1e99;for(int s=0;s<3;s++){const auto* b=hist[s].b.data()+end[s]-7;
   lastTrain=std::max(lastTrain,b[3].last+2.7);firstHold=std::min(firstHold,b[4].t);}
  if(lastTrain>=firstHold){reason="overlapping train and proof";return false;}
  // A single bad emitter must not pull the room. At least two named rays must contradict
  // the incumbent coherently over independent beats, not just have noisy unsigned errors.
  reason="no multi-station drift";int independent=0;
  for(int s=0;s<3;s++){auto* b=hist[s].b.data()+end[s]-7;V3 avg{},d[7]{};
   for(int i=0;i<7;i++){for(unsigned k=0;k<b[i].n;k++){
    Ray r=b[i].r[k];V3 q=p.R*st[s]+p.t-r.o;double len=norm(q);
    if(!(len>.2))return false;
    d[i]+=cross(q*(1/len),r.u)*(kDeg/b[i].n);}avg+=d[i]*(1./7);}
   double scatter=0;for(V3 v:d)scatter+=dot(v-avg,v-avg);
   if(norm(avg)>3.75*std::max(.12,std::sqrt(scatter/12.))/std::sqrt(7.))independent++;
  }
  if(independent<2)return false;
  double H[6][6]={},g[6]={};
  for(int s=0;s<3;s++){auto* b=hist[s].b.data()+end[s]-7;bool par=false;
   for(int i=0;i<4;i++){
    for(int j=0;j<i;j++)if(norm(b[i].r[0].o-b[j].r[0].o)>.12&&angle(b[i].r[0].u,b[j].r[0].u)>2.)par=true;
    V3 arm=p.R*(st[s]-pivot);
    for(unsigned k=0;k<b[i].n;k++){Ray r=b[i].r[k];V3 v=p.R*st[s]+p.t-r.o;double d=norm(v);if(d<.2)return false;
     V3 u=v*(1/d),a=cross(u,std::abs(u.y)<.9?V3{0,1,0}:V3{1,0,0});a=a*(1/norm(a));
     double e=angle(u,r.u);if(e>3.){reason="out of local capture range";return false;}
     double weight=std::min(1.,.18/std::max(e,1e-7))/b[i].n;
     for(V3 ax:{a,cross(u,a)}){V3 l=cross(arm,ax);double row[6]={l.x/d,l.y/d,l.z/d,ax.x/d,ax.y/d,ax.z/d};
      for(int j=0;j<6;j++){g[j]+=weight*row[j]*dot(ax,r.u);for(int m=0;m<6;m++)H[j][m]+=weight*row[j]*row[m];}}
    }
   }if(!par)return false;
  }
  reason="weak geometry";
  for(int i=0;i<6;i++)for(int j=0;j<=i;j++){
   double a=H[i][j];for(int k=0;k<j;k++)a-=H[i][k]*H[j][k];
   if(i==j){if(!(a>1e-8))return false;H[i][j]=std::sqrt(a);}else H[i][j]=a/H[j][j];}
  for(int i=0;i<6;i++){double x[6]={},sq=0;for(int j=0;j<6;j++){double a=(i==j);
    for(int k=0;k<j;k++)a-=H[j][k]*x[k];
    x[j]=a/H[j][j];sq+=x[j]*x[j];}
   if(!(std::sqrt(sq)*.12/kDeg<(i<3?.4/kDeg:.025)))return false;}
  double x[6]={};for(int i=0;i<6;i++){double a=g[i];for(int j=0;j<i;j++)a-=H[i][j]*x[j];x[i]=a/H[i][i];}
  for(int i=5;i>=0;i--){double a=x[i];for(int j=i+1;j<6;j++)a-=H[j][i]*x[j];x[i]=a/H[i][i];}
  V3 w{x[0],x[1],x[2]},v{x[3],x[4],x[5]};Pose proposed=shift(p,w,v);
  reason="future burst veto";double gain=0, before_sum=0,after_sum=0;
  auto med=[](std::array<double,3> z){std::sort(z.begin(),z.end());return z[1];};
  std::array<double,9> pooled{};int improved=0;
  for(int s=0;s<3;s++){auto* b=hist[s].b.data()+end[s]-7;
   for(int i=0;i<4;i++)if(error(proposed,st[s],b[i])>.40){reason="training burst contradiction";return false;}
   std::array<double,3> old{},cur{};
   for(int i=0;i<3;i++){old[i]=error(p,st[s],b[4+i]);cur[i]=error(proposed,st[s],b[4+i]);pooled[3*s+i]=cur[i];}
   double before=med(old),after=med(cur);
   if(after>.11||after>before+.012)return false;
   if(before-after>.025)++improved;
   gain+=before-after;before_sum+=before;after_sum+=after;}
  std::sort(pooled.begin(),pooled.end());
  if(pooled.back()>.30)return false; // nearest-rank p90 with nine votes is the maximum
  held_before_deg=before_sum/3;held_after_deg=after_sum/3;
  if(gain/3<.025||improved<2){reason="deadband";return false;}
  double scale=std::min({.35,.012/std::max(1e-12,norm(v)),.25/kDeg/std::max(1e-12,norm(w))});
  Pose q=shift(p,w*scale,v*scale);
  if(norm(q.R*pivot+q.t-(anchor.R*pivot+anchor.t))>.65||RotDeg(q.R*T(anchor.R))>8.){reason="anchor envelope";return false;}
  double adv=0;for(int s=0;s<3;s++){const auto* b=hist[s].b.data()+end[s]-7;std::array<double,3> old{},cur{};for(int i=0;i<3;i++){
   old[i]=error(p,st[s],b[4+i]);cur[i]=error(q,st[s],b[4+i]);if(!std::isfinite(cur[i])||cur[i]>old[i]+.05)return false;}
   double d=med(old)-med(cur);if(d<-.005){reason="partial-step veto";return false;}adv+=d;}
  applied_gain_deg=adv/3;if(applied_gain_deg<=0){reason="partial-step deadband";return false;}
  --rejected_fits;p=q;reason="new bias target";return true;
 }
};
}
