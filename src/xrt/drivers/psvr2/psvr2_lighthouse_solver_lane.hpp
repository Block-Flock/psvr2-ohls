// SPDX-License-Identifier: BSL-1.0
#pragma once
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>

// Single producer (ingress owner), single consumer (solver owner). The solver
// reference must outlive this lane. None of the queued closures may capture
// ingress-owned mutable objects; arguments are owned values.
namespace lhsolver {
inline double wall(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
template<class S> class Lane {
public:
 using Transform=decltype(std::declval<S&>().Tick(0.));
 using Status=decltype(std::declval<S&>().GetStatus(0.));
 struct Result {Transform x;Status status;uint64_t epoch,native_generation,tag;double device,requested,completed,tick_ms;bool native_break;};
 explicit Lane(S& owner,size_t capacity=1024):solver(owner),cap(capacity),expected_native(owner.frame_generation()){}
 Lane(const Lane&)=delete;Lane& operator=(const Lane&)=delete;
 ~Lane(){shutdown();}
 void start(){worker=std::thread([this]{run();});}
 void shutdown(){
  {std::lock_guard<std::mutex> l(mu);stop=true;q.clear();result.reset();}
  cv.notify_all();if(worker.joinable())worker.join();
 }
 using Job=std::function<void(S&)>;
 bool push(Job j){
  std::lock_guard<std::mutex> l(mu);
  if(stop||faulted||dead)return false;
  if(q.size()>=cap){fail_locked(false);return false;}
  q.push_back({std::move(j),wall()});peak=std::max(peak,q.size());cv.notify_one();return true;
 }
 bool request(double device,uint64_t tag){
  std::lock_guard<std::mutex> l(mu);
  if(stop||faulted||dead||pending||result)return false;
  if(q.size()>=cap){fail_locked(false);return false;}
  const auto e=epoch;const auto requested=wall();pending=true;
  q.push_back({[this,device,e,tag,requested](S &s){
   const auto begin=wall();auto x=s.Tick(device);auto status=s.GetStatus(device);
   const auto gen=s.frame_generation();const auto completed=wall();
   const bool broken=gen!=expected_native;expected_native=gen;
   std::lock_guard<std::mutex> l(mu);
   if(e==epoch&&!faulted&&!dead&&!stop){
    result=Result{std::move(x),std::move(status),e,gen,tag,device,requested,completed,1000*(completed-begin),broken};pending=false;
   }
  },requested});peak=std::max(peak,q.size());
  cv.notify_one();return true;
 }
 std::optional<Result> take(){
  std::lock_guard<std::mutex> l(mu);auto r=std::move(result);result.reset();return r;
 }
 void abort(){std::lock_guard<std::mutex> l(mu);fail_locked(false);}
 bool fault()const{std::lock_guard<std::mutex> l(mu);return faulted||dead;}
 bool terminal()const{std::lock_guard<std::mutex> l(mu);return dead;}
 uint64_t token()const{std::lock_guard<std::mutex> l(mu);return epoch;}
 struct QueueStats{size_t depth,highwater;double oldest_ms;};
 QueueStats stats()const{std::lock_guard<std::mutex> l(mu);return {q.size(),peak,q.empty()?0.:1000*(wall()-q.front().queued)};}
 void reset(double device){
  std::lock_guard<std::mutex> l(mu);
  ++epoch;q.clear();result.reset();pending=false;
  if(stop||dead)return;
  faulted=false;
  q.push_back({[this,device](S&s){s.InvalidateFrame(device);expected_native=s.frame_generation();},wall()});
  cv.notify_one();
 }
private:
 S& solver;const size_t cap;
 struct Entry{Job fn;double queued;};
 mutable std::mutex mu;std::condition_variable cv;std::deque<Entry> q;size_t peak=0;
 std::optional<Result> result;std::thread worker;
 bool stop=false,dead=false,faulted=false,pending=false;uint64_t epoch=1;
 uint64_t expected_native; // worker-only after start
 void fail_locked(bool fatal){++epoch;q.clear();result.reset();pending=false;faulted=true;dead|=fatal;}
 void run(){
  for(;;){
   Job j;
   {std::unique_lock<std::mutex> l(mu);cv.wait(l,[&]{return stop||!q.empty();});
    if(stop)return;
    j=std::move(q.front().fn);q.pop_front();}
   // Never hold mu around solver calls (especially Tick/file I/O).
   try{j(solver);}catch(...){std::lock_guard<std::mutex> l(mu);fail_locked(true);}
  }
 }
};
}
