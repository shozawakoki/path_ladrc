#include "bench.hpp"
#include <cstdlib>
#include <iostream>
#include "hardware_interface/system_interface.hpp"
#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace axle_bench {
namespace hi=hardware_interface;
namespace ci=controller_interface;
using CB=hi::CallbackReturn;
using Life=rclcpp_lifecycle::State;
constexpr const char* names[]={"right_wheel_joint","left_wheel_joint"};
constexpr const char* commands[]={"current_command_a","bench_sequence"};
constexpr const char* states[]={"sim_applied_a","bench_ack"};
static bool prepare(std::vector<Frame>& data){
  try { data=load(std::getenv("AXLE_REPLAY")); return true; }
  catch(const std::exception& e){std::cerr<<e.what()<<'\n'; return false;}
}
class ReplaySystem final : public hi::SystemInterface {
  std::vector<Frame> data;
  Bus bus;
  Pair amps{},seq{};
  double ack=0;
  bool used=false;
  hi::return_type reject(){
    bus.stop();
    return hi::return_type::ERROR;
  }
 public:
  CB on_init(const hi::HardwareInfo& info) override {
    if(hi::SystemInterface::on_init(info)!=CB::SUCCESS || info.joints.size()!=2 ||
       !info.hardware_parameters.empty() || !prepare(data)) return CB::ERROR;
    for(auto name:names){
      auto j=std::find_if(info.joints.begin(),info.joints.end(),
                         [&](const auto& x){return x.name==name;});
      if(j==info.joints.end()) return CB::ERROR;
      auto matches=[](const auto& list,const auto& keys){
        if(list.size()!=2) return false;
        for(auto key:keys)
          if(std::none_of(list.begin(),list.end(),[&](const auto& f){return f.name==key;}))
            return false;
        return true;
      };
      if(!matches(j->command_interfaces,commands) || !matches(j->state_interfaces,states))
        return CB::ERROR;
    }
    return CB::SUCCESS;
  }
  std::vector<hi::CommandInterface> export_command_interfaces() override {
    std::vector<hi::CommandInterface> out;
    for(int i=0;i<2;++i){
      out.emplace_back(names[i],commands[0],&amps[i]);
      out.emplace_back(names[i],commands[1],&seq[i]);
    }
    return out;
  }
  std::vector<hi::StateInterface> export_state_interfaces() override {
    std::vector<hi::StateInterface> out;
    for(int i=0;i<2;++i){
      out.emplace_back(names[i],states[0],&bus.ack[i]);
      out.emplace_back(names[i],states[1],&ack);
    }
    return out;
  }
  CB on_activate(const Life&) override {
    if(used || bus.stopped) return CB::ERROR;
    used=true;
    return CB::SUCCESS;
  }
  CB on_deactivate(const Life&) override {bus.stop(); return CB::SUCCESS;}
  hi::return_type read(const rclcpp::Time&,const rclcpp::Duration&) override {
    return hi::return_type::OK;
  }
  hi::return_type write(const rclcpp::Time&,const rclcpp::Duration& period) override {
    if(bus.stopped) return bus.done?hi::return_type::OK:hi::return_type::ERROR;
    const auto n=bus.sink.commits;
    if(!n && seq==Pair{} && amps==Pair{}) return hi::return_type::OK;
    if(!used || !(period.seconds()>0 && period.seconds()<=.025)) return reject();
    if(n==data.size()){
      if(seq!=Pair{-1,-1} || amps!=Pair{}) return reject();
      bus.stop(true);
      std::cout<<"BENCH_COMPLETE memory_only rows="<<n<<" stops="<<bus.sink.stops<<std::endl;
      return hi::return_type::OK;
    }
    if(!bus.write(data[n],fixture(data[n]),amps,seq,true)) return reject();
    ack=static_cast<double>(bus.sink.commits);
    return hi::return_type::OK;
  }
};

class ReplayController final : public ci::ControllerInterface {
  std::vector<Frame> data;
  Control control;
  std::array<size_t,4> cmd{},state{};
  size_t n=0;
  bool used=false,finished=false;
  static ci::InterfaceConfiguration config(const char* const (&keys)[2]){
    ci::InterfaceConfiguration c;
    c.type=ci::interface_configuration_type::INDIVIDUAL;
    for(auto name:names) for(auto key:keys) c.names.push_back(std::string(name)+"/"+key);
    return c;
  }
  template<typename H>
  static bool bind_handles(const H& handles,const ci::InterfaceConfiguration& c,
                           std::array<size_t,4>& index){
    if(handles.size()!=4) return false;
    for(size_t i=0;i<4;i++){
      auto it=std::find_if(handles.begin(),handles.end(),
                           [&](const auto& h){return h.get_name()==c.names[i];});
      if(it==handles.end()) return false;
      index[i]=it-handles.begin();
    }
    return true;
  }
  void send(Pair a,double seq){
    for(int i=0;i<2;i++){
      command_interfaces_[cmd[2*i]].set_value(a[i]);
      command_interfaces_[cmd[2*i+1]].set_value(seq);
    }
  }
 public:
  ci::CallbackReturn on_init() override {return prepare(data)?CB::SUCCESS:CB::ERROR;}
  ci::InterfaceConfiguration command_interface_configuration() const override {return config(commands);}
  ci::InterfaceConfiguration state_interface_configuration() const override {return config(states);}
  ci::CallbackReturn on_activate(const Life&) override {
    if(used || !bind_handles(command_interfaces_,config(commands),cmd) ||
       !bind_handles(state_interfaces_,config(states),state)) return CB::ERROR;
    used=true;
    return CB::SUCCESS;
  }
  ci::CallbackReturn on_deactivate(const Life&) override {
    if(used && command_interfaces_.size()==4) send({},-2);
    return CB::SUCCESS;
  }
  ci::return_type update(const rclcpp::Time&,const rclcpp::Duration&) override {
    if(finished) return ci::return_type::OK;
    auto get=[&](int i){return state_interfaces_[state[i]].get_value();};
    const Pair previous{get(0),get(2)};
    if(get(1)!=n || get(3)!=n || !same(previous,n?data[n-1].quantized:Pair{})){
      send({},-2); return ci::return_type::ERROR;
    }
    if(n==data.size()){send({},-1); finished=true; return ci::return_type::OK;}
    auto raw=control.compute(data[n],previous);
    send(raw,static_cast<double>(++n));
    return ci::return_type::OK;
  }
};
}
PLUGINLIB_EXPORT_CLASS(axle_bench::ReplaySystem,hardware_interface::SystemInterface)
PLUGINLIB_EXPORT_CLASS(axle_bench::ReplayController,controller_interface::ControllerInterface)
