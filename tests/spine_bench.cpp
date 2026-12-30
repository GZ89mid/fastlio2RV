// SPDX-License-Identifier: MIT
// Pair full and compact FP64 products; exclude setup, ROS and disk I/O.
#include "spine_filter.hpp"
#include <Eigen/Core>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <random>
using namespace Eigen;
using Jacobian=Matrix<double,Dynamic,12>;
using Cov=Matrix<double,23,23>;
struct Output {
    Matrix<double,12,12> gram;
    Matrix<double,23,1> gain;
};
static void baseline(const Cov& p,const Jacobian& j,const VectorXd& v,Output& out) {
    Map<const Jacobian> h(j.data(),j.rows(),12);
    out.gram.noalias()=h.transpose()*h;
    out.gain=p.block<23,12>(0,0)*h.transpose()*v;
}
static void compact(const Cov& p,const Jacobian& j,const VectorXd& v,Output& out) {
    if(!spine_filter::gram(j.data(),j.rows(),out.gram.data()) ||
       !spine_filter::gain(p.data(),j.data(),j.rows(),v.data(),out.gain.data())) std::abort();
}
int main(){
    const char* mode=std::getenv("K3_SPINE_FILTER");
    if(!mode || (std::strcmp(mode,"host") && std::strcmp(mode,"pool"))) return 2;
    std::mt19937_64 rng(42);
    auto sample=[&]{return std::ldexp(double(rng()>>11),-52)-1;};
    Cov p;
    for(Index i=0;i<p.size();++i) p.data()[i]=sample();
    std::puts("mode,rows,round,reps,baseline_ns,compact_ns");
    for(int n:{128,789,1024,2047,3651,4096,6000}){
        Jacobian j=Jacobian::Zero(n,12);
        VectorXd v(n);
        for(Index i=0;i<6*n;++i) j.data()[i]=sample();
        for(Index i=0;i<n;++i) v(i)=sample();
        Output x,y;
        for(int k=0;k<6;++k){
            baseline(p,j,v,x);
            compact(p,j,v,y);
            if(std::memcmp(x.gram.data(),y.gram.data(),144*sizeof(double)) ||
               std::memcmp(x.gain.data(),y.gain.data(),23*sizeof(double))) {
                std::fprintf(stderr,"Mismatch at %d rows\n",n);return 1;
            }
        }
        const int reps=std::max(2,8192/n);
        auto measure=[&](decltype(&baseline) fn){
            using Clock=std::chrono::steady_clock;
            auto t=Clock::now();
            for(int r=0;r<reps;++r) {
                fn(p,j,v,x);
                asm volatile("" : : "g"(&x) : "memory");
            }
            return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-t).count();
        };
        for(int r=0;r<16;++r){
            long a,b;
            if(r%2){ b=measure(compact); a=measure(baseline); }
            else { a=measure(baseline); b=measure(compact); }
            std::printf("%s,%d,%d,%d,%ld,%ld\n",mode,n,r,reps,a,b);
        }
    }
}
