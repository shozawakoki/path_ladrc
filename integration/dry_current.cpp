// Offline only. This executable links neither the ROS plugin nor SocketCAN.
// Input: direction, then one recorded integration interval per line (s).
#include "path_current_port.hpp"
#include "zlac8015d_hardware/path_dry.hpp"
#include <iomanip>
#include <iostream>

using path_ladrc::Pair;

namespace {
struct MemoryOnly {
  int accepted=0, stops=0;
  Pair limited{};
  long left=0, right=0;
  bool commit_pair(path_ladrc::Codes c,Pair amps) noexcept {
    if(stops) return false;
    limited=amps;
    left=c.left;
    right=c.right;
    ++accepted;
    return true;
  }
  void safe_stop() noexcept {++stops;}
};
}

int main(){
  using namespace path_dry;
  int direction=0;
  if(!(std::cin>>direction) || direction < -1 || direction > 1) return 2;
  Loop loop;
  loop.route.direction=direction;
  Plant p;
  MemoryOnly sink;
  // Synthetic health and limits only, never load a vehicle configuration.
  const path_ladrc::PortLimits limits{{cap,1.,slew,1.,32.,.025,.025,.025},.30,.02,.05};
  path_ladrc::PathCurrentPort<MemoryOnly> port(
    sink,limits,{"left_wheel_joint","right_wheel_joint"});
  path_ladrc::Signals health{true,true,true,true,true,true,true,true,0.,0.,0.,{},{}};
  if(!port.arm(true,true,health,0.)) return 3;
  double prev=step, dt;
  std::cout<<std::setprecision(17)
           <<"seq,t_start,t_end,dt,rawR,rawL,limitedR,limitedL,left_code,right_code,"
             "appliedR,appliedL,x,y,yaw,qR,qL\n";
  while(std::cin>>dt){
    if(!period_ok(dt)) return 4;
    // Compute with previous interval and its quantized input. Only then
    // integrate the next plant interval. The initial request is zero.
    const auto req=loop.update(p.pos,p.applied,p.seq,p.phase,prev);
    if(req.seq!=sink.accepted+1 || loop.failed) return 5;
    const double start=p.elapsed;
    const double now=step+start;
    // Mock sources in URDF order L,R. Simulate 10 Hz health stamps only.
    health.velocity_time=health.current_time=now;
    health.pose_time=std::floor(now*10.)/10.;
    health.speed={p.vel[1],p.vel[0]};
    health.measured={p.applied[1],p.applied[0]};
    Pair ack{};
    const auto seq=static_cast<uint64_t>(req.seq);
    const std::array<path_ladrc::Channel,2> channels{{
      {req.raw[1],seq,now},{req.raw[0],seq,now}}};
    if(!port.write(health,channels,now,ack)) return 6;
    p.write({ack,req.seq},prev);
    if(p.phase!=running || std::abs(p.applied[0]-ack[0])>1e-12 ||
       std::abs(p.applied[1]-ack[1])>1e-12) return 7;
    p.applied=ack;
    p.read(dt);
    if(p.phase!=running) return 8;
    const auto pose=integrate(loop.pose,{p.pos[0]-loop.last_pos[0],p.pos[1]-loop.last_pos[1]});
    std::cout<<p.seq<<','<<start<<','<<p.elapsed<<','<<dt<<','
             <<req.raw[0]<<','<<req.raw[1]<<','<<sink.limited[0]<<','<<sink.limited[1]<<','
             <<sink.left<<','<<sink.right<<','<<ack[0]<<','<<ack[1]<<','
             <<pose.x<<','<<pose.y<<','<<pose.h<<','<<p.vel[0]<<','<<p.vel[1]<<'\n';
    prev=dt;
  }
  if(!std::cin.eof() || !sink.accepted) return 9;
  const auto end=loop.update(p.pos,p.applied,p.seq,p.phase,prev);
  p.write(end,prev);
  port.finish();
  if(!loop.done || loop.failed || p.phase!=complete || sink.stops!=1 ||
     port.arm(true,true,health,health.velocity_time)) return 10;
  return 0;
}
