// SPDX-License-Identifier: MIT
#include "spine_filter.hpp"
#include "spe_reduce_absmax_nc_f64.h"
#include "lio_builder/k3_front_pool.hpp"
#include <Eigen/Core>
#include <sys/auxv.h>
#include <cmath>
#include <cstdio>
#include <cstring>
namespace spine_filter {
using namespace Eigen;
using Jacobian = Matrix<double, Dynamic, 12>;
using Cov = Matrix<double, 23, 23>;
using Product = Matrix<double,23,Dynamic>;
struct Counts {
    unsigned long long calls=0, hits=0, dispatched=0;
    ~Counts(){ if(calls) std::fprintf(stderr,"K3_SPINE calls=%llu compact=%llu dispatched=%llu\n",calls,hits,dispatched); }
};
static thread_local Counts stats;
static int mode() {
    static const int setting=[]{
        const char* s=std::getenv("K3_SPINE_FILTER");
        if (!s || !(getauxval(AT_HWCAP)&(1UL<<('V'-'A')))) return 0;
        return !std::strcmp(s,"pool") ? 2 : !std::strcmp(s,"host") ? 1 : 0;
    }();
    return setting;
}
bool gram(const double* h, std::ptrdiff_t rows, double* out) {
    if (!mode() || rows < 128) return false;
    ++stats.calls;
    double maxima[1];
    using mlir::speir::spekernel::rvv::spe_reduce_absmax_nc_f64;
    spe_reduce_absmax_nc_f64(h+8*rows,maxima,1,4*rows);
    if (maxima[0]!=0) return false;
    spe_reduce_absmax_nc_f64(h,maxima,1,8*rows);
    if (!std::isfinite(maxima[0])) return false;
    // Retain eight columns, even when only six are active. Removing two
    // additional columns changes the Eigen inner-loop rounding on K3.
    Map<const Jacobian> j(h,rows,12);
    Map<Matrix<double,12,12>> result(out);
    result.setZero();
    const Index k=8;
    // A dynamic destination may switch Eigen to an OpenMP reduction,
    // unlike the original fixed 12x12 destination.
    Matrix<double,8,8> block=j.leftCols(k).transpose()*j.leftCols(k);
    result.topLeftCorner(8,8)=block;
    ++stats.hits;
    return true;
}
bool gain(const double* p,const double* h,std::ptrdiff_t rows,const double* residual,double* out) {
    Map<const Cov> inv(p);
    if (!inv.leftCols(12).allFinite()) return false;
    Map<const Jacobian> j(h,rows,12);
    static thread_local Product tmp;
    tmp.resize(23,rows);
    const Index k=8;
    // Split output columns only. The final product remains ordered on X100.
    Product& tmp_ref=tmp;
    int blocks=rows/128;
    auto tile=[&](int b){
        Index pos=128L*b, count=b==blocks-1 ? rows-pos : 128;
        tmp_ref.middleCols(pos,count).noalias()=inv.leftCols(k)*j.block(pos,0,count,k).transpose();
    };
    if(mode()==2 && blocks>=8 && k3front::stage("gain",blocks,tile,1)) ++stats.dispatched;
    else tmp.noalias()=inv.leftCols(k)*j.leftCols(k).transpose();
    Map<Matrix<double,23,1>> result(out);
    result.noalias()=tmp*Map<const VectorXd>(residual,rows);
    return true;
}
}
