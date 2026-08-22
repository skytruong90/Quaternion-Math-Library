#include "quat/quaternion.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
using quat::Quaternion;using quat::Vec3;
static bool near(double a,double b,double e=1e-9){return std::abs(a-b)<e;}
int main(){
    Quaternion id;Vec3 v{1,2,3};auto iv=id.rotate(v);assert(near(iv.x,1)&&near(iv.y,2)&&near(iv.z,3));
    auto q=Quaternion::from_axis_angle({0,0,1},quat::kPi/2);auto r=q.rotate({1,0,0});assert(std::abs(r.x)<1e-9&&near(r.y,1));
    auto prod=q*q.inverse();assert(near(prod.normalized().w,1));
    auto e0=Quaternion::from_euler(.2,-.3,.4);auto e=e0.to_euler();assert(near(e.x,.2,1e-8)&&near(e.y,-.3,1e-8)&&near(e.z,.4,1e-8));
    auto m=e0.to_matrix();for(int i=0;i<3;++i){double n=0;for(int j=0;j<3;++j)n+=m(i,j)*m(i,j);assert(near(n,1,1e-8));}
    auto a=Quaternion::from_axis_angle({0,0,1},0),b=Quaternion::from_axis_angle({0,0,1},quat::kPi);auto mid=Quaternion::slerp(a,b,.5);auto mr=mid.rotate({1,0,0});assert(std::abs(mr.x)<1e-8&&near(mr.y,1,1e-8));
    Quaternion p;for(int i=0;i<1000;++i)p=p.propagated({.1,.2,-.05},.001);assert(near(p.norm(),1,1e-10));
    std::cout<<"Quaternion tests passed\n";
}
