#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

// Integration seam for the existing hardware write() owner. No CAN socket.
// Call only from one serialized update thread, with a monotonic clock.
namespace path_ladrc {
using Pair = std::array<double,2>; // right, left in robot coordinates
struct Limits {
  double design, continuous, slew, trip, max_wheel_rad_s, command_age, feedback_age, cycle;
};
struct Health {
  bool can_ok, estop_clear, drive_ok, sole_owner, velocity_inactive, ekf_ok;
  double feedback_stamp;
  Pair wheel_rad_s, current_a;
};
struct Request {
  uint64_t sequence;
  double stamp;
  Pair amps;
};
class CurrentGate {
  Limits lim;
  bool armed=false, latched=false;
  double last=0, previous_stamp=-1, armed_at=0;
  uint64_t sequence=0;
  Pair previous{};
  bool healthy(const Health &h,double now) const {
    if (!(h.can_ok && h.estop_clear && h.drive_ok && h.sole_owner &&
          h.velocity_inactive && h.ekf_ok && std::isfinite(now) &&
          now>=0. && h.feedback_stamp>=0. && now>=h.feedback_stamp && now-h.feedback_stamp<=lim.feedback_age)) return false;
    for(int i=0;i<2;i++)
      if (!(std::abs(h.wheel_rad_s[i])<lim.max_wheel_rad_s &&
            std::abs(h.current_a[i])<lim.trip)) return false;
    return true;
  }
 public:
  explicit CurrentGate(Limits l):lim(l) {
    for(double x:{l.design,l.continuous,l.slew,l.trip,l.max_wheel_rad_s,
                  l.command_age,l.feedback_age,l.cycle})
      if(!std::isfinite(x)||x<=0) throw std::invalid_argument("unset protection");
    if(l.design>=l.trip || l.design>std::min(8.,l.continuous)) throw std::invalid_argument("cap");
  }
  CurrentGate(const CurrentGate&)=delete;
  CurrentGate& operator=(const CurrentGate&)=delete;
  bool arm(bool permit, bool stationary, const Health &h,double now) {
    if(armed||latched||!permit||!stationary||!healthy(h,now)) return false;
    last=armed_at=now; armed=true; return true;
  }
  // Owner implements safe_stop() and write_once(pair,ack). Both must be
  // noexcept. ack reports actual signed amperes after device quantization.
  template<class Owner> void stop(Owner &io) noexcept {
    if(!latched) {
      armed=false; latched=true; io.safe_stop();
    }
  }
  template<class Owner> bool update(Owner &io,const Health &h,const Request &r,
                                    double now,Pair &ack) noexcept {
    const double dt=now-last;
    if(!armed || !healthy(h,now) || !(dt>0 && dt<=lim.cycle) ||
       r.sequence!=sequence+1 || !(r.stamp>=armed_at && r.stamp>previous_stamp && now>=r.stamp &&
                                  now-r.stamp<=lim.command_age)) {
      stop(io); return false;
    }
    Pair out{};
    for(int i=0;i<2;i++) {
      if(!std::isfinite(r.amps[i])) {stop(io); return false;}
      const double delta=dt*lim.slew;
      out[i]=std::clamp(std::clamp(r.amps[i],previous[i]-delta,previous[i]+delta),
                        -lim.design,lim.design);
    }
    ack={NAN,NAN};
    if(!io.write_once(out,ack)) {stop(io); return false;}
    for(int i=0;i<2;i++){
      if(!(std::abs(ack[i])<=lim.design &&
           std::abs(ack[i]-previous[i])<=dt*lim.slew+1.e-12)) {
        stop(io); return false;
      }
    }
    previous=ack; last=now; previous_stamp=r.stamp; sequence=r.sequence;
    return true;
  }
};
}
