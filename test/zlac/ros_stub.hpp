#pragma once
#include <map>
#define PLUGINLIB_EXPORT_CLASS(a,b)
#define RCLCPP_ERROR(...)
namespace rclcpp{struct Time{};struct Duration{double seconds()const{return .005;}};}
namespace rclcpp_lifecycle{struct State{};}
namespace hardware_interface{
enum class CallbackReturn{SUCCESS,ERROR};enum class return_type{OK,ERROR};
struct Handle{
std::string name;double* v;
Handle(std::string a,std::string b,double* p):name(a+"/"+b),v(p){}
};
using CommandInterface=Handle;using StateInterface=Handle;
struct Field{std::string name;};struct Joint{std::string name;std::vector<Field> command_interfaces,state_interfaces;};
struct HardwareInfo{std::vector<Joint> joints;std::map<std::string,std::string>hardware_parameters;};
struct SystemInterface{
HardwareInfo info_;
virtual CallbackReturn on_init(const HardwareInfo& h){info_=h;return CallbackReturn::SUCCESS;}
virtual CallbackReturn on_activate(const rclcpp_lifecycle::State&)=0;virtual CallbackReturn on_deactivate(const rclcpp_lifecycle::State&)=0;
virtual std::vector<Handle> export_command_interfaces()=0;virtual std::vector<Handle> export_state_interfaces()=0;
virtual return_type read(const rclcpp::Time&,const rclcpp::Duration&)=0; virtual return_type write(const rclcpp::Time&,const rclcpp::Duration&)=0;};
}
