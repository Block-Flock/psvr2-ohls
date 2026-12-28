// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "mathx.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// Forward validation of an already fitted, FROZEN, local transform; never trains a fit.
// All methods run on one worker, in camera capture order. Math: raw LH -> current SLAM.
namespace lhproof {
struct Pose { M3 R; V3 t; };
struct Score { bool pass=false; double old_deg=180,new_deg=180,p90=180; int bursts=0; };
class Window {
    static constexpr int N=96;
    static constexpr double max_d=.65, max_a=8, angular_slack=.35, merge=2.7;
    struct O {int s;double time,old_e,new_e;V3 origin,u;};
    std::array<O,N> obs{};
    std::array<V3,3> st{},a{},b{};
    std::array<double,4> tail{};
    double cut=0,last=0; V3 piv{}; Pose cand{};
    int n=0,id=-1; bool good=false;
    static bool vec(V3 v){return std::isfinite(norm(v)) && norm(v)<10000;}
    static bool rot(const M3&r){
        auto x=r.col(0),y=r.col(1),z=r.col(2);
        return vec(x)&&vec(y)&&vec(z)&&std::abs(norm(x)-1)<1e-5&&std::abs(norm(y)-1)<1e-5&&
            std::abs(dot(x,y))<1e-5&&norm(cross(x,y)-z)<1e-5;
    }
    static double ang(V3 x,V3 y){return kDeg*std::atan2(norm(cross(x,y)),dot(x,y));}
    // Numerical local observability, not a bound on systematics. Unweighted independent burst rows.
    bool rank_ok()const{
        double h[6][6]={};std::array<bool,3> parallax{};
        for(int i=0;i<n;i++){auto o=obs[i]; if(o.s<0||o.new_e>.30)continue;
            for(int j=0;j<i;j++)if(obs[j].s==o.s&&obs[j].new_e<=.30&&
                norm(o.origin-obs[j].origin)>.12 && ang(o.u,obs[j].u)>2.)parallax[o.s]=true;
            auto q=b[o.s]-o.origin;double range=norm(q);V3 u=q*(1/range);
            V3 v=cross(u,std::abs(u.y)<.9?V3{0,1,0}:V3{1,0,0});v=v*(1/norm(v));
            V3 arm=cand.R*(st[o.s]-piv);
            for(V3 ax : {v,cross(u,v)}){
                V3 lever=cross(arm,ax);
                double j[6]={lever.x,lever.y,lever.z,ax.x,ax.y,ax.z};
                for(int k=0;k<6;k++)for(int l=0;l<6;l++) h[k][l]+=j[k]*j[l]/(range*range);
            }
        }
        if(!parallax[0]||!parallax[1]||!parallax[2])return false;
        // Cholesky then diagonal of inverse information; .12 degree measurement floor.
        for(int i=0;i<6;i++)for(int j=0;j<=i;j++){
            double s=h[i][j];for(int k=0;k<j;k++)s-=h[i][k]*h[j][k];
            if(i==j){if(!(s>1e-8))return false;h[i][j]=std::sqrt(s);}
            else h[i][j]=s/h[j][j];
        }
        for(int i=0;i<6;i++){
            double col[6]={},sum=0;
            for(int j=0;j<6;j++){
                double s=(i==j);for(int k=0;k<j;k++)s-=h[j][k]*col[k];
                col[j]=s/h[j][j];sum+=col[j]*col[j];
            }
            if(!std::isfinite(sum)||std::sqrt(sum)*.12/kDeg>(i<3?.25/kDeg:.015))return false;
        }
        return true;
    }
public:
    void begin(double captureCutoff_s,Pose old,Pose fresh,V3 pivot_raw,const std::vector<V3>& stations){
        n=0;id=-1;cut=last=captureCutoff_s;tail.fill(-1e99);good=false;
        if(!std::isfinite(cut)||cut<0||stations.size()!=3||!vec(pivot_raw)||
           !vec(old.t)||!vec(fresh.t)||!rot(old.R)||!rot(fresh.R))return;
        if(RotDeg(fresh.R*T(old.R))>max_a||
           norm(fresh.R*pivot_raw+fresh.t-(old.R*pivot_raw+old.t))>max_d)return;
        cand=fresh;piv=pivot_raw;
        for(int i=0;i<3;i++){
            if(!vec(stations[i]))return;
            st[i]=stations[i];a[i]=old.R*st[i]+old.t;b[i]=fresh.R*st[i]+fresh.t;
        }
        if(norm(cross(st[1]-st[0],st[2]-st[0]))<.25)return;
        good=true;
    }
    int station() const{return id;}
    // Supply FIRST representative for EVERY eligible flash track, not only those matching a fit.
    // A new track on any camera near the previous cluster is not a new independent station burst.
    int ray(double capture_s,double track_first_s,V3 origin,V3 dir){
        id=-1;if(!good)return 0;
        if(!std::isfinite(capture_s)||!std::isfinite(track_first_s)||track_first_s>capture_s||
           !vec(origin)||!vec(dir)||std::abs(norm(dir)-1)>.001){good=false;return -1;}
        if(track_first_s<=cut)return 0;
        if(capture_s<last||capture_s-cut>90){good=false;return -1;}last=capture_s;
        int s=-1,count=0;double best=180;
        for(int i=0;i<3;i++){
            const V3 r=a[i]-origin;const double range=norm(r);
            // All possible predicted points lie in a ball about the incumbent station;
            // if camera lies in that ball no direction excludes this station.
            const double radius=max_d+2*std::sin(max_a/(2*kDeg))*norm(st[i]-piv);
            const double half=range<=radius?180.:std::asin(std::min(1.,radius/range))*kDeg+angular_slack;
            const double error=ang(r,dir);best=std::min(best,error);
            if(error<=half){++count;s=i;}
        }
        if(count!=1)s=-1;
        const int bucket=s<0?3:s;
        bool duplicate=capture_s-tail[bucket]<=merge; tail[bucket]=capture_s;
        const double ne=s<0||norm(b[s]-origin)<.20?180:ang(b[s]-origin,dir);
        // Duplicate cameras cannot increase sample size; a gross contradiction from
        // another camera is still a veto, including during a live slew.
        if(s>=0 && duplicate){
            id=s;
            if(ne>.60){good=false;return -1;}
            return ne>.30?-1:0;
        }
        // Unassigned tracks have no identity for safe deduplication: count each as a miss.
        if(n==N){good=false;return -1;}
        // A miss is a 180-degree negative vote for the challenger. The incumbent
        // gets its BEST match to ANY of the three stations (a conservative lower bound).
        obs[n++]={s,capture_s,best,ne,origin,dir};
        id=s;return s<0?0:(ne<=.30?1:-1);
    }
    Score score()const{
        Score z;z.bursts=n;if(!good||n<9)return z;
        std::array<double,N> news{};std::array<double,3> olds{},pernew{};
        int count[3]={};int assigned=0;
        for(int i=0;i<n;i++){news[i]=obs[i].new_e;if(obs[i].s>=0){count[obs[i].s]++;assigned++;}}
        if(assigned<n*.90)return z;
        for(int s=0;s<3;s++){
            if(count[s]<3)return z;
            std::array<double,N> x{},y{};int k=0;
            for(int i=0;i<n;i++)if(obs[i].s==s){x[k]=obs[i].old_e;y[k++]=obs[i].new_e;}
            std::sort(x.begin(),x.begin()+k);std::sort(y.begin(),y.begin()+k);
            olds[s]=x[(k-1)/2];pernew[s]=y[k/2];
        }
        std::sort(olds.begin(),olds.end());std::sort(news.begin(),news.begin()+n);
        z.old_deg=olds[1];z.new_deg=*std::max_element(pernew.begin(),pernew.end());
        z.p90=news[(9*n+9)/10-1];
        if(z.old_deg<.30||z.new_deg>.11||z.p90>.30||z.old_deg-z.new_deg<.15||
            z.old_deg<2*z.new_deg)return z;
        // One COMMON period for all three; no singleton votes. Allow missing cycles.
        bool rhythm=false;for(int k=0;k<=100&&!rhythm;k++){
            double p=7.6+.02*k;int votes=0;bool all=true;
            for(int s=0;s<3;s++){
                int maxvotes=0;
                for(int i=0;i<n;i++)if(obs[i].s==s){
                    int v=0;for(int j=0;j<n;j++)if(obs[j].s==s){
                        double phase=std::remainder(obs[j].time-obs[i].time,p);
                        if(phase>=-.30 && phase<=1.)++v;
                    }
                    maxvotes=std::max(maxvotes,v);
                }
                votes+=maxvotes;all=all&&maxvotes>=3;
            }
            rhythm=all&&votes>=.85*assigned;
        }
        z.pass=rhythm&&rank_ok();return z;
    }
};
} // namespace lhproof
