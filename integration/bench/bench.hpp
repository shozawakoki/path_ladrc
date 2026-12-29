#pragma once
#include "path_current_port.hpp"
#include <fstream>
#include <vector>
#include <sstream>

// No physical transport in this build. Pose and health times use the recorded clock.
namespace axle_bench {
using namespace path_ladrc;
using State=std::array<double,6>;
struct Pose { double x,y,h; };
struct Frame {
  double t,age,joint_age;
  Pose p;
  Pair speed;
  State target;
  Pair expected,quantized;
};
inline std::vector<Frame> load(const char* path){
  if(!path) throw std::runtime_error("missing trace");
  std::ifstream file(path);
  std::vector<Frame> rows;
  std::string line;
  while(std::getline(file,line)){
    std::istringstream stream(line);
    Frame f{};
    auto get=[&](double& d){
      if(!(stream>>d) || !std::isfinite(d)) throw std::runtime_error("invalid trace");
    };
    get(f.t); get(f.age); get(f.joint_age); get(f.p.x); get(f.p.y); get(f.p.h);
    for(auto& d:f.speed) get(d);
    for(auto& d:f.target) get(d);
    for(auto& d:f.expected) get(d);
    for(auto& d:f.quantized) get(d);
    if(stream>>line || rows.size()>=100000 || f.age<0 || f.age>.3 ||
       f.joint_age<0 || f.joint_age>.03 ||
       (rows.empty()? f.t!=0 : !(f.t>rows.back().t && f.t-rows.back().t<=.025)))
      throw std::runtime_error("invalid timing or length");
    rows.push_back(f);
  }
  if(!file.eof() || rows.size()<2) throw std::runtime_error("missing rows");
  return rows;
}
inline State rhs(State z,Pose p,Pair u){
  double c=std::cos(p.h),s=std::sin(p.h);
  double dx=p.x+.177*c-z[0],dy=p.y+.177*s-z[1];
  double m=.576*(u[0]+u[1]),n=.576*(u[0]-u[1]);
  return {z[2]+72*dx,z[3]+72*dy,z[4]+m*c-n*s+1728*dx,z[5]+m*s+n*c+1728*dy,
          13824*dx,13824*dy};
}
struct Control {
  State z{};
  Pose prev{};
  double last=-1;
  Pair compute(const Frame& f,Pair ack){
    const auto p=f.p;
    const auto& r=f.target;
    const double c=std::cos(p.h),s=std::sin(p.h);
    if(last<0) z={p.x+.177*c,p.y+.177*s,0,0,0,0};
    else {
      const double dt=f.t-last;
      Pose mid{(prev.x+p.x)/2,(prev.y+p.y)/2,prev.h+std::remainder(p.h-prev.h,2*std::acos(-1.))/2};
      auto add=[this](State k,double h){
        for(int i=0;i<6;i++) k[i]=z[i]+h*k[i];
        return k;
      };
      const auto a=rhs(z,prev,ack), b=rhs(add(a,dt/2),mid,ack);
      const auto d=rhs(add(b,dt/2),mid,ack), e=rhs(add(d,dt),p,ack);
      for(int i=0;i<6;i++) z[i]+=dt*(a[i]+2*b[i]+2*d[i]+e[i])/6;
    }
    prev=p; last=f.t;
    double x=r[4]+9*(r[0]-z[0])+6*(r[2]-z[2])-z[4];
    double y=r[5]+9*(r[1]-z[1])+6*(r[3]-z[3])-z[5];
    double m=x*c+y*s,n=y*c-x*s;
    return {(m+n)/1.152,(m-n)/1.152};
  }
};
// Memory sink emulates the existing signed 16-bit left/right layout.
struct Memory {
  Codes codes{};
  Pair limited{};
  size_t commits=0,stops=0;
  bool fail=false;
  bool commit_pair(Codes c,Pair a) noexcept {
    if(stops || fail) return false;
    codes=c; limited=a; ++commits; return true;
  }
  void safe_stop() noexcept {++stops; codes={};}
};
inline bool same(Pair a,Pair b){
  return std::abs(a[0]-b[0])<=1.e-8 && std::abs(a[1]-b[1])<=1.e-8;
}
// Fixture values only. No conversion of unverified JointState effort to current.
inline Signals fixture(const Frame& f){
  double now=1+f.t;
  return {true,true,true,true,true,true,true,true,std::min(now,std::round((now-f.joint_age)*1e9)/1e9),now,
          std::min(now,std::round((now-f.age)*1e9)/1e9),{f.speed[1],f.speed[0]},{}};
}
struct Bus {
  Memory sink;
  PathCurrentPort<Memory> port{sink,{{.5,1.,2.,1.,32.,.01,.03,.025},.30,.02,.05},
                               {"left_wheel_joint","right_wheel_joint"}};
  Pair ack{};
  bool stopped=false,done=false;
  Pose prev{};
  bool stop(bool success=false){
    if(!stopped){port.finish(); stopped=true; done=success; ack={};}
    return done;
  }
  bool start(Signals health,double now){
    // Simulated rest snapshot preceding the first command.
    health.velocity_time=std::min(health.velocity_time,now-.005);
    health.pose_time=std::min(health.pose_time,now-.005);
    health.current_time=std::min(health.current_time,now-.005);
    return port.arm(true,true,health,now-.005);
  }
  bool write(const Frame& f, Signals health, Pair raw, Pair seq, bool permit){
    const double now=1+f.t;
    const auto n=sink.commits+1;
    if(stopped) return false;
    if(!permit || seq[0]!=n || seq[1]!=n || !same(raw,f.expected) ||
       !std::isfinite(f.p.x+f.p.y+f.p.h) ||
       std::hypot(f.p.x-prev.x,f.p.y-prev.y)>.5 ||
       std::abs(std::remainder(f.p.h-prev.h,2*std::acos(-1.)))>.5) return stop();
    if(n==1 && (f.t!=0 || !start(health,now))) return stop();
    std::array<Channel,2> cmd{{{raw[1],n,now},{raw[0],n,now}}};
    if(!port.write(health,cmd,now,ack) || !same(ack,f.quantized)) return stop();
    prev=f.p;
    return true;
  }
  ~Bus(){stop();}
};
}
