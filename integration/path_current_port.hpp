#pragma once
// Single-owner boundary for the dedicated current mode. No device implementation.
// The owner is injected by the caller. Only an in-memory test owner exists here.
#include "current_gate.hpp"
#include <string_view>

namespace path_ladrc {
struct PortLimits {
  Limits gate;
  double ekf_age, rest_v, rest_omega;
};
struct Signals {
  bool can_ok{}, estop_clear{}, drive_ok{}, exclusive{}, velocity_inactive{};
  bool ekf_valid{}, independent_stop_ready{}, mapping_checked{};
  // Same monotonic clock as the request. Each source has its own timestamp.
  double velocity_time=-1, current_time=-1, pose_time=-1;
  Pair speed{}, measured{};  // signed SI in bound joint order
};
struct Channel {
  double amps=0;
  uint64_t sequence=0;
  double stamp=-1;
};
struct Codes {int16_t left=0, right=0;};
enum class PortFault {none, disabled, timing, conflict, interlock, velocity, current,
                      pose, command, transport, finished};

template<class Owner>
class PathCurrentPort {
  Owner& owner;
  const PortLimits limits;
  CurrentGate gate;
  int right=-1;
  double last=-1, last_v=-1, last_i=-1, last_p=-1, period=0;
  bool active=false;
  PortFault fault_=PortFault::none;
  Pair applied{};
  struct Output {
    PathCurrentPort& port;
    void safe_stop() noexcept {port.owner.safe_stop();}
    bool write_once(Pair limited,Pair& ack) noexcept {
      return port.send(limited,ack);
    }
  } out{*this};

  bool send(Pair limited,Pair& ack) noexcept {
    // Existing ZLAC software convention. Check both integer codes BEFORE commit.
    const auto& lim=limits.gate;
    const long cap=static_cast<long>(std::floor(lim.design*1000));
    const long step=static_cast<long>(std::floor(
        std::min(2.*lim.design,lim.slew*period)*1000+1e-9));
    long code[2]{};
    for(int i=0;i<2;++i){
      const long old=std::lround(1000*applied[i]);
      code[i]=std::clamp(std::lround(1000*limited[i]),std::max(-cap,old-step),
                         std::min(cap,old+step));
      ack[i]=code[i]*.001;
      if(std::abs(ack[i])>lim.design ||
         std::abs(ack[i]-applied[i])>lim.slew*period+1.e-12) return false;
    }
    Codes codes{static_cast<int16_t>(-code[1]),static_cast<int16_t>(code[0])};
    if(!owner.commit_pair(codes,limited)){
      fault_=PortFault::transport;
      return false;
    }
    return true;
  }
  bool fail(PortFault f) noexcept {
    if(fault_==PortFault::none) fault_=f;
    if(active){
      active=false;
      gate.stop(out);
    }
    return false;
  }
  bool check(const Signals& s,double now,Health& h) noexcept {
    if(right<0 || !s.mapping_checked) return fail(PortFault::disabled);
    if(!s.exclusive || !s.velocity_inactive) return fail(PortFault::conflict);
    if(!s.can_ok || !s.estop_clear || !s.drive_ok || !s.independent_stop_ready)
      return fail(PortFault::interlock);
    if(!std::isfinite(now) || now<0 || (active && !(now>last && now-last<=limits.gate.cycle)))
      return fail(PortFault::timing);
    const auto fresh=[now](double t,double prev,double max_age){
      return t>=0 && t>=prev && t<=now && now-t<=max_age;
    };
    if(!fresh(s.velocity_time,last_v,limits.gate.feedback_age)) return fail(PortFault::velocity);
    if(!fresh(s.current_time,last_i,limits.gate.feedback_age)) return fail(PortFault::current);
    if(!s.ekf_valid || !fresh(s.pose_time,last_p,limits.ekf_age)) return fail(PortFault::pose);
    last_v=s.velocity_time; last_i=s.current_time; last_p=s.pose_time;
    h={s.can_ok,s.estop_clear,s.drive_ok,s.exclusive,s.velocity_inactive,s.ekf_valid,
       std::min(last_v,last_i),{s.speed[right],s.speed[1-right]},
       {s.measured[right],s.measured[1-right]}};
    for(int i=0;i<2;++i){
      if(!(std::abs(h.wheel_rad_s[i])<limits.gate.max_wheel_rad_s)) return fail(PortFault::velocity);
      if(!(std::abs(h.current_a[i])<limits.gate.trip)) return fail(PortFault::current);
    }
    return true;
  }
 public:
  PathCurrentPort(Owner& io,PortLimits l,std::array<std::string_view,2> joints)
      :owner(io),limits(l),gate(l.gate){
    for(double v:{l.ekf_age,l.rest_v,l.rest_omega})
      if(!(std::isfinite(v)&&v>0)) throw std::invalid_argument("unset limits");
    for(int i=0;i<2;++i)
      if(joints[i]=="right_wheel_joint" && joints[1-i]=="left_wheel_joint") right=i;
    if(right<0) throw std::invalid_argument("joint mapping");
  }
  PortFault fault() const noexcept {return fault_;}
  bool arm(bool permit,bool stationary_confirmed,const Signals& s,double now) noexcept {
    if(active || fault_!=PortFault::none || !permit || !stationary_confirmed) return false;
    Health h{};
    if(!check(s,now,h)) return false;
    const Pair& w=h.wheel_rad_s;
    if(std::abs(.064*(w[0]+w[1])/2)>limits.rest_v ||
       std::abs(.064*(w[0]-w[1])/.354)>limits.rest_omega) return false;
    if(!gate.arm(permit,stationary_confirmed,h,now)) return false;
    active=true; last=now;
    return true;
  }
  bool write(const Signals& s,const std::array<Channel,2>& cmd,double now,Pair& ack) noexcept {
    ack={NAN,NAN};
    if(!active) return fail(PortFault::disabled);
    Health h{};
    if(!check(s,now,h)) return false;
    if(cmd[0].sequence!=cmd[1].sequence || cmd[0].stamp!=cmd[1].stamp)
      return fail(PortFault::command);
    Request req{cmd[0].sequence,cmd[0].stamp,{cmd[right].amps,cmd[1-right].amps}};
    period=now-last;
    Pair result{};
    if(!gate.update(out,h,req,now,result)) return fail(PortFault::command);
    last=now; applied=result; ack=result;  // R,L only on a successful commit
    return true;
  }
  void finish() noexcept {fail(PortFault::finished);}
};
} // namespace path_ladrc
