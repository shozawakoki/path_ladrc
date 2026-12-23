#include "../integration/current_gate.hpp"
#include <cassert>
using namespace path_ladrc;
struct Fake {
  int sent=0,stops=0;
  bool fail=false, bad_ack=false;
  bool write_once(Pair u,Pair &a) noexcept {++sent; a=u; if(bad_ack) a[0]=.45; return !fail;}
  void safe_stop() noexcept {++stops;}
};
int main(){
  Limits lim{.5,1.,2.,1.,5.,.01,.02,.01};
  Health h{true,true,true,true,true,true,0.,{0.,0.},{0.,0.}};
  for (int i=0;i<16;++i) {
    CurrentGate gate(lim); Fake io; auto s=h; Pair ack{};
    assert(!gate.arm(false,true,s,0));
    assert(gate.arm(true,true,s,0));
    Request r{1,.004,{2.,-2.}};
    assert(gate.update(io,s,r,.005,ack));
    assert(ack[0]==.01 && ack[1]==-.01);
    if(i!=0){r.sequence=2;r.stamp=.009;}
    if(i==1)s.can_ok=false;
    if(i==2)s.sole_owner=false;
    if(i==3)s.wheel_rad_s[0]=5.;
    if(i==4)s.current_a[1]=NAN;
    if(i==5)s.ekf_ok=false;
    if(i==6)s.estop_clear=false;
    if(i==7)s.velocity_inactive=false;
    if(i==8)s.drive_ok=false;
    if(i==9)s.current_a[0]=lim.trip;
    if(i==10)s.feedback_stamp=.015;
    if(i==11)r.amps[1]=NAN;
    if(i==12)r.stamp=.003;
    if(i==13)r.sequence=3;
    if(i==14)r.stamp=.012;
    const double now=i==15?.005:.010;
    assert(!gate.update(io,s,r,now,ack));
    assert(io.sent==1 && io.stops==1 && !gate.arm(true,true,h,.011));
  }

  for(int fault=0;fault<6;++fault){
    CurrentGate gate(lim); Fake io; auto s=h; Pair ack{};
    s.feedback_stamp=1.;
    assert(gate.arm(true,true,s,1.));
    Request r{1,1.004,{.005,-.005}};
    if(fault==0)r.stamp=.999;
    if(fault==1)io.fail=true;
    if(fault==2)io.bad_ack=true;
    if(fault==3)s.feedback_stamp=.98;
    if(fault==4)s.feedback_stamp=NAN;
    assert(!gate.update(io,s,r,fault==5?1.015:1.005,ack));
    assert(io.sent==int(fault==1||fault==2));
    assert(!gate.update(io,s,r,1.006,ack));
    assert(io.stops==1 && !gate.arm(true,true,s,1.007));
  }
}
