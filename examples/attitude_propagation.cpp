#include "quat/quaternion.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
int main(int argc,char**argv){double duration=12;std::string output="artifacts/attitude.csv";for(int i=1;i<argc;++i){std::string a=argv[i];if(a=="--duration"&&i+1<argc)duration=std::stod(argv[++i]);else if(a=="--output"&&i+1<argc)output=argv[++i];}if(duration<=0)return 2;constexpr double dt=.01;quat::Quaternion q=quat::Quaternion::from_euler(0.0,0.15,0.0);std::filesystem::path p(output);if(p.has_parent_path())std::filesystem::create_directories(p.parent_path());std::ofstream csv(output);csv<<"time_s,qw,qx,qy,qz,roll_rad,pitch_rad,yaw_rad,norm\n";for(double t=0;t<=duration;t+=dt){quat::Vec3 omega{0.08,0.04,0.12};q=q.propagated(omega,dt);auto e=q.to_euler();csv<<t<<','<<q.w<<','<<q.x<<','<<q.y<<','<<q.z<<','<<e.x<<','<<e.y<<','<<e.z<<','<<q.norm()<<'\n';}std::cout<<"wrote "<<output<<"\n";return 0;}
