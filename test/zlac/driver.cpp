#include "zlac8015d_hardware/zlac8015d_system.hpp"
#include <cassert>
int main(){
 using namespace zlac_shadow;
 using Driver=zlac8015d_hardware::Zlac8015dSystemHardware;
 hi::HardwareInfo info;
 info.hardware_parameters={{"control_mode","path_current_shadow"},{"current_limit_a","8.0"},{"node_id","1"}};
 for(auto name:{"left_wheel_joint","right_wheel_joint"}) info.joints.push_back({name,{{"current_command_a"},{"bench_sequence"}},{{"sim_applied_a"},{"bench_ack"}}});
 for(int i=0;i<4;++i){
  Driver d;auto h=info;
  if(i==0)h.hardware_parameters["control_mode"]="velocity";
  if(i==1)h.hardware_parameters["current_limit_a"]="9.0";
  if(i==2)h.joints[0].command_interfaces.push_back({"velocity"});
  if(i==3)h.hardware_parameters["can_interface"]="can0";
  assert(d.on_init(h)==CB::ERROR && d.on_activate({})==CB::ERROR);
 }
 {
  Driver d;
  assert(d.on_init(info)==CB::SUCCESS && d.on_activate({})==CB::SUCCESS);
  auto handles=d.export_command_interfaces();
  *handles[1].v=1;*handles[3].v=2;
  assert(d.write({},{})==Result::ERROR);
  *handles[3].v=1;
  assert(d.write({},{})==Result::ERROR);
  assert(d.on_activate({})==CB::ERROR);
 }
 Driver d;
 assert(d.on_init(info)==CB::SUCCESS && d.on_activate({})==CB::SUCCESS);
 auto c=d.export_command_interfaces();auto s=d.export_state_interfaces();
 auto rows=axle_bench::load(std::getenv("AXLE_REPLAY"));
 axle_bench::Control controller;int n=0;
 for(auto& f:rows){
  auto r=controller.compute(f,{*s[0].v,*s[2].v});
  *c[0].v=r[0];*c[2].v=r[1];*c[1].v=*c[3].v=++n;
  assert(d.write({},{})==Result::OK && *s[1].v==n);
 }
 *c[0].v=*c[2].v=0;*c[1].v=*c[3].v=-1;
 assert(d.write({},{})==Result::OK);
 assert(d.on_deactivate({})==CB::SUCCESS && d.on_activate({})==CB::ERROR);
}
