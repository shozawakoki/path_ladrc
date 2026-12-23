#include "../integration/path_current_port.hpp"
#include <cassert>
using namespace path_ladrc;
struct Mock {
  int calls=0,stops=0;
  Codes sent{};
  bool success=true;
  bool commit_pair(Codes c,Pair) noexcept {sent=c; ++calls; return success;}
  void safe_stop() noexcept {++stops;}
};
int main(){
  const PortLimits limits{{.5,1.,2.,1.,32.,.01,.03,.025},.3,.02,.05};
  const Signals ok{true,true,true,true,true,true,true,true,1.,1.,1.,{},{}};
  const char* left="left_wheel_joint";
  const char* right="right_wheel_joint";
  Mock invalid;
  try {PathCurrentPort<Mock> p(invalid,limits,{left,left}); assert(false);}
  catch(const std::invalid_argument&) {}
  for(int reverse:{0,1}) for(int f=0;f<15;++f){
    Mock m;
    PathCurrentPort<Mock> p(m,limits,{reverse?right:left,reverse?left:right});
    Signals s=ok;
    assert(!p.arm(false,true,s,1.));
    s.speed={1.,1.};
    assert(!p.arm(true,true,s,1.));
    assert(m.calls==0);
    s=ok;
    assert(p.arm(true,true,s,1.));
    std::array<Channel,2> request{{{-.0045,1,1.004},{.4,1,1.004}}};
    if(reverse)std::swap(request[0],request[1]);
    Pair ack{};
    assert(p.write(s,request,1.005,ack));
    assert(m.sent.left==5 && m.sent.right==10 && m.calls==1);
    assert(ack[0]==.010 && ack[1]==-.005);
    for(auto& r:request){r.stamp=1.009; r.sequence=2;}
    if(f==0)s.exclusive=false;
    if(f==1)s.velocity_inactive=false;
    if(f==2)s.independent_stop_ready=false;
    if(f==3)s.velocity_time=.999;
    if(f==4)s.current_time=.999;
    if(f==5)s.pose_time=.999;
    if(f==6)s.current_time=1.011;
    if(f==7)s.ekf_valid=false;
    if(f==8)request[0].sequence=3;
    if(f==9)request[0].stamp=1.008;
    if(f==10)s.measured={1.,0.};
    if(f==11)s.speed={0.,32.};
    if(f==12)m.success=false;
    if(f==13)s.mapping_checked=false;
    if(f==14)p.finish();
    assert(!p.write(s,request,1.010,ack));
    assert(!std::isfinite(ack[0]) && !std::isfinite(ack[1]));
    assert(!p.arm(true,true,ok,1.012));
    assert(!p.write(ok,request,1.015,ack));
    assert(m.stops==1 && m.calls==(f==12?2:1));
    if(f==12)assert(p.fault()==PortFault::transport);
  }
}
