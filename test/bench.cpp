#include "bench.hpp"
#include <cassert>
using namespace axle_bench;
int main(){
  Frame first{};
  first.target[0]=.177;
  const Pair both{1,1};
  for(int fault=0;fault<19;fault++){
    Bus bus;
    Control ctl;
    auto u=ctl.compute(first,{});
    assert(bus.write(first,fixture(first),u,both,true));
    Frame f=first;
    f.t=.005; f.expected={.08,-.008}; f.quantized={.01,-.008};
    auto health=fixture(f);
    Pair seq{2,2};
    switch(fault){
      case 0:health.exclusive=false;break;
      case 1:health.velocity_inactive=false;break;
      case 2:health.estop_clear=false;break;
      case 3:health.can_ok=false;break;
      case 4:health.drive_ok=false;break;
      case 5:health.pose_time=0;break;
      case 6:health.velocity_time=0;break;
      case 7:health.current_time=0;break;
      case 8:health.measured[1]=1;break;
      case 9:health.speed[1]=32;break;
      case 10:f.p.x=.6;break;
      case 11:f.p.h=.6;break;
      case 12:seq[1]=1;break;
      case 13:seq={1,1};break;
      case 14:bus.sink.fail=true;break;
      case 15:f.t=.03;break;
      case 16:health.independent_stop_ready=false;break;
      case 17:health.mapping_checked=false;break;
      case 18:f.p.y=NAN;break;
    }
    assert(!bus.write(f,health,f.expected,seq,true));
    assert(!bus.write(first,fixture(first),{},both,true));
    assert(bus.sink.commits==1 && bus.sink.stops==1 && !bus.done);
  }
  Bus disabled;
  assert(!disabled.write(first,fixture(first),{},both,false));
  assert(!disabled.write(first,fixture(first),{},both,true));
  assert(disabled.sink.commits==0);
  Bus success;
  assert(success.write(first,fixture(first),{},both,true));
  Frame f=first;
  f.t=.005; f.expected={.08,-.008}; f.quantized={.01,-.008};
  assert(success.write(f,fixture(f),f.expected,{2,2},true));
  assert(success.sink.codes.left==8 && success.sink.codes.right==10);
  assert(success.stop(true) && success.sink.stops==1);
  assert(!success.write(first,fixture(first),{},both,true));
}
