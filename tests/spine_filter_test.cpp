// SPDX-License-Identifier: MIT
#include "spine_filter.hpp"
#include <Eigen/Core>
#include <cstdio>
#include <cstring>
#include <limits>
#include <cstdlib>
using namespace Eigen;
int main(){
    using J=Matrix<double,Dynamic,12>;
    using P=Matrix<double,23,23>;
    P p=P::Random();
    for(int rows:{128,129,257,789,1024,1025,1026,1027,1031,2048,3651,4097}){
        J j=J::Random(rows,12);
        Map<const J> h(j.data(),rows,12);
        VectorXd r=VectorXd::Random(rows);
        Matrix<double,12,12> gram;
        Matrix<double,23,1> gain;
        if(spine_filter::gram(h.data(),rows,gram.data())) return 1;
        j.rightCols<6>().setZero();
        for(double v:{std::numeric_limits<double>::denorm_min(),INFINITY*1.0,std::numeric_limits<double>::quiet_NaN()}){
            j(rows-1,11)=v;
            if(spine_filter::gram(h.data(),rows,gram.data())) return 2;
        }
        j(rows-1,11)=0;
        for(int k:{6,8}){
            if(k==8) j.middleCols<2>(6).setRandom();
            if(!spine_filter::gram(h.data(),rows,gram.data())) return 3;
            Matrix<double,12,12> ref=h.transpose()*h;
            if(std::memcmp(gram.data(),ref.data(),144*sizeof(double))) {
                std::printf("gram mismatch rows=%d k=%d\n",rows,k);return 4;
            }
            if(!spine_filter::gain(p.data(),j.data(),rows,r.data(),gain.data())) return 5;
            Matrix<double,23,1> expected=p.block<23,12>(0,0)*h.transpose()*r;
            if(std::memcmp(gain.data(),expected.data(),23*sizeof(double))){
                std::printf("gain mismatch rows=%d k=%d err=%.17g\n",rows,k,(gain-expected).norm());return 6;
            }
        }
    }
    puts("PASS gram and gain, 24 paired matrices and 48 fallback cases");
}
