// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "psvr2_lighthouse_slew.hpp"

// Single writer; caller serializes reads and writes. All times host monotonic seconds.
// Pivot is raw LH coordinates, target and display are LH->SLAM. A short lease
// bounds even an unannounced worker stall. No catch-up movement after expiry.
namespace lhbiasout {
struct Lease {
    lhmove::Show a{},b{};
    V3 pivot{};
    double start{}, until{};
    bool moving=false;
    static constexpr double duration=.075;
    lhmove::Show sample(double wall) const {
        if(!moving)return a;
        const double u=std::clamp((wall-start)/duration,0.,1.);
        const auto q=Slerp(a.q,b.q,u);
        const auto p=lhmove::point(a,pivot)*(1-u)+lhmove::point(b,pivot)*u;
        return {q,p-ToM3(q)*pivot};
    }
    void freeze(double wall){a=sample(wall);b=a;moving=false;}
    void set(lhmove::Show pose){a=b=pose;moving=false;}
    void advance(double wall, lhmove::Show target,V3 head_lh) {
        const auto from=sample(wall);
        const V3 x=lhmove::point(from,head_lh), y=lhmove::point(target,head_lh);
        const double angle=QuatDeg(from.q,target.q), meters=norm(y-x);
        // 3 mm/s at the HMD pivot, 0.10 deg/s: <=5.7 mm/s within 1.5 m.
        if(!std::isfinite(angle)||!std::isfinite(meters)||!std::isfinite(wall)){set(from);return;}
        const double u=1./std::max({1.,meters/(.003*duration),angle/(.10*duration)});
        const auto q=Slerp(from.q,target.q,u);
        a=from; b={q,x+(y-x)*u-ToM3(q)*head_lh};pivot=head_lh;
        start=wall;until=wall+duration;moving=true;
    }
};
}
