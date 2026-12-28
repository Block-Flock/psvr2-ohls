// SPDX-License-Identifier: BSL-1.0
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace lhhealth {
enum Reason : unsigned {
    NoRP=1, Shape=2, Count=4, RPAge=8, RPWarm=16, Clock=32, Counters=64,
    CounterProfile=128, HeadAge=256, LDAge=512
};
inline double age(double now,double then) {
    return std::isfinite(now)&&then>=0&&then<=now ? now-then : -1.;
}
inline bool fresh(double a,double limit){return a>=0 && a<=limit;}
inline uint32_t le(const uint8_t *b){return uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);}
// Host monotonic seconds. IF9 RP frames observed ~5.105 s apart on fw 6.00.
// These are conservative admission policies, not firmware/quality guarantees.
constexpr double rp_max_gap_s=8.0, rp_min_warm_s=9.0;
struct Probe {
    bool seen=false, shape=false, have_words=false, broken=false, clock_ok=false;
    uint32_t seq=0,vts=0,n=0,ds=0,dv=0;
    unsigned run=0,counter_run=0;
    uint64_t packets=0,malformed=0,duplicates=0,regressions=0;
    double last=-1,first=-1,counter_first=-1;
    void push(const uint8_t *b,size_t size,double t){
        if(size==0)return; // a completed but empty transfer is not a malformed RP frame
        ++packets;seen=true;
        const bool recent=fresh(age(t,last),rp_max_gap_s);
        clock_ok=std::isfinite(t)&&t>=0&&(last<0||t>last);
        if(clock_ok)last=t;
        shape=b&&size==821120&&b[0]=='R'&&b[1]=='P';
        if(!shape){++malformed;run=counter_run=0;return;}
        uint32_t s=le(b+0x28),v=le(b+0x2c);
        ds=s-seq;dv=v-vts;
        const bool backward=have_words&&(ds>=0x80000000u||dv>=0x80000000u);
        const bool duplicate=have_words&&(!ds||!dv);
        if(backward){broken=true;++regressions;}
        if(duplicate)++duplicates;
        seq=s;vts=v;n=le(b+0x30);have_words=true;
        if(!recent){run=counter_run=0;}
        if(!clock_ok||n<48||n>4096){run=counter_run=0;return;}
        if(!run)first=t;
        if(run<1000)++run;
        if(backward||duplicate||broken){counter_run=0;return;}
        if(!counter_run)counter_first=t;
        if(counter_run<1000)++counter_run;
    }
    unsigned reasons(double now,double head,double ld,bool verified,bool live)const{
        unsigned m=0;
        if(!seen)m|=NoRP;
        else{
            if(!shape)m|=Shape;
            if(!clock_ok)m|=Clock;
            if(!fresh(age(now,last),rp_max_gap_s))m|=RPAge;
            if(shape&&(n<48||n>4096))m|=Count;
            if(run<3||last-first<rp_min_warm_s)m|=RPWarm;
            if(verified&&(broken||counter_run<3||last-counter_first<rp_min_warm_s))m|=Counters;
        }
        if(live&&!verified)m|=CounterProfile;
        if(!fresh(age(now,head),.20))m|=HeadAge;
        if(!fresh(age(now,ld),.30))m|=LDAge;
        return m;
    }
};
// Worker-owned, independent of the optical candidate/proof state. A single veto
// stops updates *now*; debounce only controls the displayed diagnosis/resume.
struct Gate {
    bool occluded=false,armed=false,recovering=false;
    double first_bad=-1,first_good=-1,prev=-1,last_log=-1;
    unsigned prev_mask=~0u,seen_mask=0;
    bool dirty=true;
    bool tick(double t,unsigned m){
        if(!std::isfinite(t))return false;
        if(prev>=0&&(t<prev||t-prev>.35)){first_bad=first_good=-1;armed=false;}
        if(prev>=0&&t<prev)last_log=-1;
        prev=t;
        if(m!=prev_mask)dirty=true;
        prev_mask=m;seen_mask|=m;
        if(m){
            first_good=-1;
            if(first_bad<0)first_bad=t;
            if(t-first_bad>=.25&&!occluded){occluded=true;armed=false;dirty=true;}
            // Brief holes invalidate action immediately, without endlessly
            // imposing a full 0.75s waiting period on isolated delayed frames.
            return false;
        }
        first_bad=-1;if(first_good<0)first_good=t;
        if(!armed && t-first_good>=.75){armed=true;occluded=false;dirty=true;}
        return armed;
    }
    bool should_log(double t)const{return last_log<0 || (dirty&&t-last_log>=1.) || t-last_log>=5.;}
    void logged(double t){last_log=t;dirty=false;seen_mask=0;}
};
}
