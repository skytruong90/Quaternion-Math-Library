#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace quat {
constexpr double kPi = 3.14159265358979323846;
struct Vec3 { double x{0},y{0},z{0}; };
struct Matrix3 { std::array<double,9> v{}; double operator()(int r,int c)const{return v[3*r+c];} };

struct Quaternion {
    double w{1},x{0},y{0},z{0};
    constexpr Quaternion()=default;
    constexpr Quaternion(double w_,double x_,double y_,double z_):w(w_),x(x_),y(y_),z(z_){}
    double norm_squared()const{return w*w+x*x+y*y+z*z;}
    double norm()const{return std::sqrt(norm_squared());}
    Quaternion conjugate()const{return {w,-x,-y,-z};}
    Quaternion normalized()const{double n=norm();if(n<1e-15)throw std::domain_error("cannot normalize zero quaternion");return{w/n,x/n,y/n,z/n};}
    Quaternion inverse()const{double n2=norm_squared();if(n2<1e-30)throw std::domain_error("cannot invert zero quaternion");auto c=conjugate();return{c.w/n2,c.x/n2,c.y/n2,c.z/n2};}
    Quaternion operator*(const Quaternion&q)const{return{w*q.w-x*q.x-y*q.y-z*q.z,w*q.x+x*q.w+y*q.z-z*q.y,w*q.y-x*q.z+y*q.w+z*q.x,w*q.z+x*q.y-y*q.x+z*q.w};}
    Quaternion operator*(double s)const{return{w*s,x*s,y*s,z*s};}
    Quaternion operator+(const Quaternion&q)const{return{w+q.w,x+q.x,y+q.y,z+q.z};}
    static Quaternion from_axis_angle(Vec3 axis,double angle){double n=std::sqrt(axis.x*axis.x+axis.y*axis.y+axis.z*axis.z);if(n<1e-15)throw std::invalid_argument("axis cannot be zero");double h=.5*angle,s=std::sin(h)/n;return{std::cos(h),axis.x*s,axis.y*s,axis.z*s};}
    static Quaternion from_euler(double roll,double pitch,double yaw){double cr=std::cos(roll/2),sr=std::sin(roll/2),cp=std::cos(pitch/2),sp=std::sin(pitch/2),cy=std::cos(yaw/2),sy=std::sin(yaw/2);return{cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy}.normalized();}
    Vec3 to_euler()const{auto q=normalized();double sinr=2*(q.w*q.x+q.y*q.z),cosr=1-2*(q.x*q.x+q.y*q.y);double roll=std::atan2(sinr,cosr);double sinp=std::clamp(2*(q.w*q.y-q.z*q.x),-1.0,1.0);double pitch=std::asin(sinp);double siny=2*(q.w*q.z+q.x*q.y),cosy=1-2*(q.y*q.y+q.z*q.z);return{roll,pitch,std::atan2(siny,cosy)};}
    Matrix3 to_matrix()const{auto q=normalized();double xx=q.x*q.x,yy=q.y*q.y,zz=q.z*q.z,xy=q.x*q.y,xz=q.x*q.z,yz=q.y*q.z,wx=q.w*q.x,wy=q.w*q.y,wz=q.w*q.z;return{{1-2*(yy+zz),2*(xy-wz),2*(xz+wy),2*(xy+wz),1-2*(xx+zz),2*(yz-wx),2*(xz-wy),2*(yz+wx),1-2*(xx+yy)}};}
    Vec3 rotate(Vec3 v)const{auto q=normalized();Quaternion p{0,v.x,v.y,v.z};auto r=q*p*q.conjugate();return{r.x,r.y,r.z};}
    Quaternion propagated(Vec3 omega,double dt)const{if(dt<=0)throw std::invalid_argument("dt must be positive");Quaternion o{0,omega.x,omega.y,omega.z};Quaternion qdot=((*this)*o)*.5;return((*this)+qdot*dt).normalized();}
    static Quaternion slerp(Quaternion a,Quaternion b,double t){if(t<0||t>1)throw std::invalid_argument("t must be in [0,1]");a=a.normalized();b=b.normalized();double d=a.w*b.w+a.x*b.x+a.y*b.y+a.z*b.z;if(d<0){b=b*-1;d=-d;}d=std::clamp(d,-1.0,1.0);if(d>.9995)return(a*(1-t)+b*t).normalized();double theta=std::acos(d),s=std::sin(theta);return(a*(std::sin((1-t)*theta)/s)+b*(std::sin(t*theta)/s)).normalized();}
};
inline double dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline double norm(Vec3 a){return std::sqrt(dot(a,a));}
}
