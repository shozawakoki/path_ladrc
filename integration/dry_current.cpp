// Offline only. This executable links neither the ROS plugin nor SocketCAN.
// Input: direction, then one recorded integration interval per line (s).
#include "current_gate.hpp"
#include "zlac8015d_hardware/path_dry.hpp"
#include <iomanip>
#include <iostream>

using path_ladrc::Pair;

namespace {
struct MemoryOnly {
  int accepted=0, stops=0;
  double period=0;
  Pair limited{}, last{};
  long left=0, right=0;
  bool write_once(Pair amps, Pair& ack) noexcept {
    if(stops || !path_dry::valid(amps)) return false;
    limited=amps;
    // Only permit integer steps within both limits. The cap is exactly 500 mA.
    const long delta=static_cast<long>(std::floor(1000*path_dry::slew*period+1.e-9));
    auto step=[&](int i){
      const long old=std::lround(1000*last[i]);
      return std::clamp(std::lround(1000*amps[i]),old-delta,old+delta);
    };
    left=-step(1);
    right=step(0);
    ack={right*.001,-left*.001};
    last=ack;
    ++accepted;
    return true;
  }
  void safe_stop() noexcept {++stops; last={};}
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
  path_ladrc::CurrentGate gate({cap,1.,slew,1.,32.,.025,.025,.025});
  path_ladrc::Health health{true,true,true,true,true,true,0.,{},{}};
  if(!gate.arm(true,true,health,0.)) return 3;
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
    health.feedback_stamp=now;
    health.wheel_rad_s=p.vel;
    health.current_a=p.applied;  // ideal plant feedback, not measured current
    sink.period=prev;
    Pair ack{};
    const path_ladrc::Request in{static_cast<uint64_t>(req.seq),now,req.raw};
    if(!gate.update(sink,health,in,now,ack)) return 6;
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
  gate.stop(sink);
  if(!loop.done || loop.failed || p.phase!=complete || sink.stops!=1 ||
     gate.arm(true,true,health,health.feedback_stamp)) return 10;
  return 0;
}
