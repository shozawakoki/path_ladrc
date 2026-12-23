#include "../integration/current_gate.hpp"
#include <cassert>
using namespace path_ladrc;
struct Fake {
  int sent=0,stops=0;
  bool write_once(Pair u,Pair &a) noexcept {++sent; a=u; return true;}
  void safe_stop() noexcept {++stops;}
};
int main(){
  Limits lim{.5,1.,2.,1.,5.,.01,.02,.01};
  Health h{true,true,true,true,true,true,0.,{0.,0.},{0.,0.}};
  for (int i=0;i<6;++i) {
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
    assert(!gate.update(io,s,r,.010,ack));
    assert(io.sent==1 && io.stops==1 && !gate.arm(true,true,h,.011));
  }
}
