#pragma once
#include "bench.hpp"
#include <linux/can.h>
#include <cstdlib>
#include <iostream>
#include <chrono>

namespace zlac_shadow {
namespace hi=hardware_interface;
using CB=hi::CallbackReturn;
using Result=hi::return_type;
using axle_bench::Pair;
constexpr const char* joints[]={"right_wheel_joint","left_wheel_joint"};
struct Mode {
  axle_bench::Bus bus;
  std::vector<axle_bench::Frame> rows;
  Pair request{},sequence{};
  double ack=0;
  bool ready=false,used=false;
  size_t frames=0,late=0;
  double worst=0;
  using Clock=std::chrono::steady_clock;
  Clock::time_point first{},last{};

  CB init(const hi::HardwareInfo& info){
    const auto& p=info.hardware_parameters;
    auto match=[&](const char* key,const char* value){
      auto it=p.find(key);
      return it!=p.end() && it->second==value;
    };
    if(ready || used || info.joints.size()!=2 || p.size()!=3 ||
       !match("control_mode","path_current_shadow") || !match("node_id","1") ||
       !match("current_limit_a","8.0")) return CB::ERROR;
    for(auto var:{"ZLAC_CONTROL_MODE","ZLAC_WHEEL_ESO_USE_COMMAND","ZLAC_WHEEL_NO_CURRENT_SLEW"})
      if(std::getenv(var)) return CB::ERROR;
    auto matches=[](const auto& list,const char* a,const char* b){
      return list.size()==2 && ((list[0].name==a && list[1].name==b) ||
                                (list[0].name==b && list[1].name==a));
    };
    for(auto name:joints){
      auto it=std::find_if(info.joints.begin(),info.joints.end(),
                           [&](const auto& j){return j.name==name;});
      if(it==info.joints.end() ||
         !matches(it->command_interfaces,"current_command_a","bench_sequence") ||
         !matches(it->state_interfaces,"sim_applied_a","bench_ack")) return CB::ERROR;
    }
    try {rows=axle_bench::load(std::getenv("AXLE_REPLAY"));}
    catch(const std::exception&){return CB::ERROR;}
    ready=true;
    return CB::SUCCESS;
  }
  CB activate(){
    if(!ready || used || bus.stopped) return CB::ERROR;
    used=true;
    return CB::SUCCESS;
  }
  CB deactivate(){bus.stop(); return CB::SUCCESS;}
  std::vector<hi::CommandInterface> commands(){
    std::vector<hi::CommandInterface> out;
    if(ready) for(int i=0;i<2;i++){
      out.emplace_back(joints[i],"current_command_a",&request[i]);
      out.emplace_back(joints[i],"bench_sequence",&sequence[i]);
    }
    return out;
  }
  std::vector<hi::StateInterface> states(){
    std::vector<hi::StateInterface> out;
    if(ready) for(int i=0;i<2;i++){
      out.emplace_back(joints[i],"sim_applied_a",&bus.ack[i]);
      out.emplace_back(joints[i],"bench_ack",&ack);
    }
    return out;
  }
  Result reject(){bus.stop();return Result::ERROR;}
  template<class Pack> Result write(double dt,Pack pack){
    if(bus.stopped) return bus.done?Result::OK:Result::ERROR;
    const auto n=bus.sink.commits;
    if(!n && sequence==Pair{} && request==Pair{}) return Result::OK;
    if(!used || !(dt>0 && dt<=.025)) return reject();
    if(n==rows.size()){
      if(sequence!=Pair{-1,-1} || request!=Pair{} || frames!=n) return reject();
      bus.stop(true);
      const double elapsed=std::chrono::duration<double>(last-first).count();
      std::cout<<"ZLAC_SHADOW_COMPLETE rows="<<n<<" rpdo_checked="<<frames
               <<" stops="<<bus.sink.stops<<" drive=disabled CAN_TX=0"
               <<" Hz="<<(n-1)/elapsed<<" max_ms="<<1000*worst<<" over10ms="<<late<<std::endl;
      return Result::OK;
    }
    const auto now=Clock::now();
    if(!n) first=now;
    else {
      double gap=std::chrono::duration<double>(now-last).count();
      if(!(gap>0 && gap<=.025)) return reject();
      worst=std::max(worst,gap);
      if(gap>.010) ++late;
    }
    last=now;
    const auto& f=rows[n];
    if(!bus.write(f,axle_bench::fixture(f),request,sequence,true)) return reject();
    const auto frame=pack(bus.ack[0],bus.ack[1]);
    auto word=[&](int k){return unsigned(frame.data[k])+256u*frame.data[k+1];};
    if(frame.can_id!=0x201u || frame.can_dlc!=4 ||
       word(0)!=static_cast<uint16_t>(-std::lround(1000*f.quantized[1])) ||
       word(2)!=static_cast<uint16_t>(std::lround(1000*f.quantized[0]))) return reject();
    ++frames;
    ack=static_cast<double>(frames);
    return Result::OK;
  }
};
}
