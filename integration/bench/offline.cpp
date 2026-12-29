#include "bench.hpp"
#include <iostream>
#include <iomanip>
using namespace axle_bench;
int main(int argc,char** argv) try {
  if(argc!=2) return 2;
  auto frames=load(argv[1]);
  Bus bus;
  Control control;
  std::cout<<std::setprecision(17)<<"seq,t,prevR,prevL,rawR,rawL,limitedR,limitedL,left_code,right_code,simR,simL,z1x,z1y,z2x,z2y,z3x,z3y\n";
  for(const auto& f:frames){
    const auto previous=bus.ack;
    const auto req=control.compute(f,previous);
    const double n=bus.sink.commits+1;
    if(!bus.write(f,fixture(f),req,{n,n},true)){
      std::cerr<<"rejected row "<<n<<" port fault "<<int(bus.port.fault())<<"\n"; return 3;
    }
    std::cout<<n<<','<<f.t;
    for(auto p:{previous,req,bus.sink.limited}) for(auto v:p) std::cout<<','<<v;
    std::cout<<','<<bus.sink.codes.left<<','<<bus.sink.codes.right;
    for(auto v:bus.ack) std::cout<<','<<v;
    for(auto v:control.z) std::cout<<','<<v;
    std::cout<<'\n';
  }
  return bus.stop(true) && bus.sink.stops==1 && bus.sink.commits==frames.size()?0:4;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n'; return 5;}
