// SPDX-License-Identifier: BSL-1.0
#pragma once
#include "mathx.h"
#include <map>
#include <string>
#include <cmath>
namespace lhsurvey {
using Stations=std::map<std::string,std::pair<V3,M3>>;
enum Reason:unsigned {
 Sticky=1u<<0,Generation=1u<<1,NoLatch=1u<<2,RoomUnverified=1u<<3,
 PublishBlocked=1u<<4,NotLH1=1u<<5,NotThree=1u<<6,LatchMissing=1u<<7,
 LatchMoved=1u<<8,CandidateMissing=1u<<9,CandidateMoved=1u<<10,NoCal=1u<<11,
 LaserMode=1u<<12,RoomStale=1u<<13,IdentityChanged=1u<<14,RawUnavailable=1u<<15
};
struct Delta {bool present=false;double metres=-1,deg=-1;};
inline Delta difference(const Stations&reference,const Stations&current,const std::string&serial){
 auto a=reference.find(serial),b=current.find(serial);
 if(a==reference.end()||b==current.end())return {};
 return {true,norm(a->second.first-b->second.first),RotDeg(a->second.second*T(b->second.second))};
}
inline unsigned compare(const Stations&ref,const Stations&now,unsigned missing,unsigned moved){
 unsigned m=0;
 for(const auto& p:ref){
  const auto d=difference(ref,now,p.first);
  if(!d.present)m|=missing;
  else if(!(d.metres<=.005 && d.deg<=.25))m|=moved;
 }
 return m;
}
inline unsigned mask(bool sticky,bool same_gen,const Stations&latch,const Stations&candidate,const Stations&current,
                     bool verified,bool allow,bool lh1,bool cal,bool lasers,bool fresh,bool identity,bool raw_valid){
 unsigned m=0;
 if(sticky)m|=Sticky;
 if(!same_gen)m|=Generation;
 if(latch.empty())m|=NoLatch;
 if(!verified)m|=RoomUnverified;
 if(!allow)m|=PublishBlocked;
 if(!lh1)m|=NotLH1;
 if(current.size()!=3)m|=NotThree;
 m|=compare(latch,current,LatchMissing,LatchMoved);
 m|=compare(candidate,current,CandidateMissing,CandidateMoved);
 if(!cal)m|=NoCal;
 if(lasers)m|=LaserMode;
 if(!fresh)m|=RoomStale;
 if(!identity)m|=IdentityChanged;
 if(!raw_valid)m|=RawUnavailable;
 return m;
}
}
