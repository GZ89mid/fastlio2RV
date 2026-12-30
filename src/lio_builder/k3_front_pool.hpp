// SPDX-License-Identifier: MIT
#pragma once
#include <k3_pool.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <stdexcept>
#include <string>

namespace k3front {
struct Policy {
  unsigned cap=0, budget=14000;
  bool adaptive=false, sweep=false;
  std::string stages;
  std::atomic<unsigned long long> calls{0}, points{0}, fallback{0};
  std::atomic<double> ns_per_point{25000.0};
  Policy() {
    const char* s=std::getenv("K3_FRONT_CORES");
    if (!s || !*s) s=std::getenv("K3_A100_CORES");
    if (!s || !*s) return;
    adaptive=!std::strcmp(s,"auto");
    sweep=!std::strcmp(s,"sweep");
    if (adaptive || sweep) cap=8;
    else if (!s[1] && *s>='0' && *s<='8') cap=*s-'0';
    else throw std::invalid_argument("K3_FRONT_CORES must be 0..8, auto or sweep");
    if (const char* t=std::getenv("K3_MATCH_TARGET_US")) {
      char* end=nullptr;
      const long v=std::strtol(t,&end,10);
      if(*end || v<10 || v>1000000) throw std::invalid_argument("K3_MATCH_TARGET_US");
      budget=static_cast<unsigned>(v);
    }
    const auto* e=std::getenv("K3_A100_STAGES");
    stages=std::string(",")+(e?e:"match")+",";
  }
  ~Policy() {
    if(cap) std::fprintf(stderr,"K3_FRONT cap=%u calls=%llu points=%llu fallback=%llu\n",
                         cap,calls.load(),points.load(),fallback.load());
  }
};
inline Policy& policy() { static Policy p; return p; }
inline bool enabled(const char* name) {
  auto& p=policy();
  return p.cap && (p.stages==",all," || p.stages.find(std::string(",")+name+",")!=std::string::npos);
}
inline bool parallel(const char* name,unsigned cap,int size,const std::function<void(int)>& fn,int grain) {
  if(size<=0 || grain<=0) return false;
  const auto blocks=(static_cast<std::size_t>(size)+grain-1)/grain;
  const auto width=k3pool::run(name,cap,blocks,[&](std::size_t i) {
    const int begin=static_cast<int>(i*grain);
    const int end=begin+std::min(grain,size-begin);
    for(int j=begin;j<end;++j) fn(j);
  });
  if(!width) ++policy().fallback;
  return width!=0;
}
inline bool stage(const char* name,int n,const std::function<void(int)>& fn,int grain=64) {
  return enabled(name) && parallel(name,policy().cap,n,fn,grain);
}
inline bool single(const char* name,const std::function<void()>& fn) {
  return stage(name,1,[&](int){fn();},1);
}
inline bool match(int n,const std::function<void(int)>& fn) {
  if (!enabled("match") || n<=0) return false;
  auto& p=policy();
  const auto seq=p.calls.fetch_add(1);
  unsigned width=p.cap;
  if(p.sweep) width=1+((seq*5+seq/8)%8);
  const double old=p.ns_per_point.load();
  if(p.adaptive) width=std::min(width,1u+static_cast<unsigned>(n*old/(p.budget*900.0)));
  const auto start=std::chrono::steady_clock::now();
  const bool ran=parallel("match",width,n,fn,64);
  if(ran) {
    p.points+=n;
    const auto ns=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count();
    if(p.adaptive) {
      const double rate=static_cast<double>(ns)*std::min(width,k3pool::limit())/n;
      p.ns_per_point.store(old+0.15*(std::clamp(rate,old*0.5,old*2)-old));
    }
    if(p.sweep) std::fprintf(stderr,"K3_SWEEP call=%llu target=%u points=%d wall_ns=%lld\n",seq,width,n,static_cast<long long>(ns));
  }
  return ran;
}
} // namespace k3front
