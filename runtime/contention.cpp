// SPDX-License-Identifier: MIT
// Use in separate processes. With idle expiry, the receiver must be able to
// borrow grants even while the previous process is still alive.
#include "k3_pool.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <sched.h>
#include <string>
#include <thread>
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
int main(int argc,char**argv){
  if(argc!=2) return 2;
  std::string role=argv[1];
  if(role!="owner" && role!="client") return 2;
  auto t=Clock::now();
  unsigned peak=0, attempts=0;
  do{
    std::atomic<unsigned> mask{0};
    unsigned width=k3pool::run("contention",8,64,[&](std::size_t){mask.fetch_or(1u<<sched_getcpu());});
    ++attempts;
    if(__builtin_popcount(mask.load())!=static_cast<int>(width)) return 3;
    if(width>peak){
      peak=width;
      std::cout<<role<<" width="<<peak<<" mask="<<mask.load()<<" elapsed_ms="
        <<std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-t).count()<<std::endl;
    }
    if(width==8) break;
    std::this_thread::sleep_for(20ms);
  }while(Clock::now()-t<2800ms);
  if(role=="owner"){
    std::this_thread::sleep_for(1600ms);
    std::cout<<"owner retained="<<k3pool::reserved()<<std::endl;
  }
  std::cout<<role<<" attempts="<<attempts<<std::endl;
  return peak==8 ? 0:1;
}
