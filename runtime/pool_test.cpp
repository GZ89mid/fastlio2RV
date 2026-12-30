// SPDX-License-Identifier: MIT
#include "k3_pool.hpp"
#include <atomic>
#include <chrono>
#include <iostream>
#include <sched.h>
#include <stdexcept>
#include <thread>
using namespace std::chrono_literals;
void check(bool ok){if(!ok) throw std::runtime_error("K3 pool check failed");}
int main(){
  for(unsigned width=1;width<=8;++width) {
    std::atomic<unsigned> arrived{0},mask{0},count{0};
    check(k3pool::run("test",width,129,[&](std::size_t i){
      check(k3pool::inside()); ++count;
      if(i<width) {
        mask.fetch_or(1u<<sched_getcpu());
        ++arrived;
        auto deadline=std::chrono::steady_clock::now()+500ms;
        while(arrived<width) check(std::chrono::steady_clock::now()<deadline);
      }
    })==width);
    check(count==129 && __builtin_popcount(mask.load())==int(width));
    std::cout<<"PASS concurrent width="<<width<<" mask="<<mask<<std::endl;
  }
  bool caught=false;
  try {k3pool::run("error",8,128,[](std::size_t i){if(!i)throw 42;});}catch(int i){caught=i==42;}
  check(caught);
  std::atomic<unsigned> count{0};
  auto nested=[&]{
    check(k3pool::run("outer",1,1,[&](std::size_t){
      check(k3pool::run("nested",8,64,[&](std::size_t){++count;})>0);
    })==1);
  };
  std::thread a(nested),b(nested);
  a.join(); b.join();
  check(count==128);
  if(std::getenv("K3_A100_IDLE_MS")){
    std::this_thread::sleep_for(400ms);
    check(k3pool::reserved()==0);
    nested(); check(count==192);
  }
  std::cout<<"PASS exception, overlap, nested, regrant"<<std::endl;
}
