// Actual OnnxActor CPU/CUDA numerical regression. No ROS initialization or IO.
#include "onnx_actor.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

std::vector<float> load(const char* name) {
  std::ifstream f(name, std::ios::binary | std::ios::ate);
  if (!f) throw std::runtime_error("cannot read test corpus");
  const auto bytes=f.tellg(); f.seekg(0);
  if (bytes<=0 || bytes%sizeof(float)) throw std::runtime_error("invalid corpus length");
  std::vector<float> x(bytes/sizeof(float));
  f.read(reinterpret_cast<char*>(x.data()), bytes);
  return x;
}
void require(bool yes,const char* message) { if (!yes) throw std::runtime_error(message); }

int main(int argc,char** argv) {
  try {
    require(argc==5 || argc==6,"dual_model pose_model observations.f32 cpu116_actions.f32 [graph|graph-high]");
    using agi_x2::OnnxActor;
    bool rejected=false;
    try { OnnxActor bad("unused",3,"invalid"); } catch(const std::runtime_error&) { rejected=true; }
    require(rejected,"invalid provider accepted");
    rejected=false;
    try { OnnxActor bad("unused",0,"cpu"); } catch(const std::runtime_error&) { rejected=true; }
    require(rejected,"invalid thread count accepted");
    rejected=false;
    try { OnnxActor bad("unused",3,"cpu","graph"); } catch(const std::runtime_error&) { rejected=true; }
    require(rejected,"CPU plus CUDA graph accepted");
    rejected=false;
    try { OnnxActor bad("unused",3,"cuda","invalid"); } catch(const std::runtime_error&) { rejected=true; }
    require(rejected,"invalid CUDA mode accepted");
    auto corpus=load(argv[3]),expected=load(argv[4]);
    require(corpus.size()==256*2511 && expected.size()==256*31,"expected 256-row corpus");
    OnnxActor dcpu(argv[1],3,"cpu"),dgpu(argv[1],3,"cuda");
    OnnxActor pcpu(argv[2],3,"cpu"),pgpu(argv[2],3,"cuda");
    require(dgpu.provider()=="cuda" && pgpu.provider()=="cuda","selected provider lost");
    require(dgpu.expected_obs_dim()==2511 && pgpu.expected_obs_dim()==1670,"model contract changed");
    double dual_error=0,pose_error=0;
    for (size_t i=0;i<corpus.size()/2511;++i) {
      std::vector<float> dual(corpus.begin()+i*2511,corpus.begin()+(i+1)*2511);
      const auto a=dcpu.InferObs(dual),b=dgpu.InferObs(dual);
      std::vector<float> tok(dual.begin(),dual.begin()+680),prop(dual.begin()+680,dual.begin()+1670);
      const auto p=pcpu.Infer(tok,prop),q=pgpu.Infer(tok,prop);
      for(size_t j=0;j<31;++j) {
        require(std::isfinite(a[j]) && std::isfinite(b[j]) && std::isfinite(p[j]) && std::isfinite(q[j]),"nonfinite action");
        dual_error=std::max({dual_error,std::abs(a[j]-expected[i*31+j]),std::abs(b[j]-expected[i*31+j])});
        pose_error=std::max(pose_error,std::abs(p[j]-q[j]));
      }
    }
    require(dual_error<=1e-4 && pose_error<=1e-4,"CPU/CUDA actions exceed numerical tolerance");
    if (argc==6) {
      OnnxActor graph(argv[1],3,"cuda",argv[5]);
      double graph_error=0;
      // Alternating heads and changing observations verify that replay reads
      // the current input and completes output copies before returning.
      for(size_t n=0;n<corpus.size()/2511;++n) {
        size_t i=(n%2)*128+n/2;
        std::vector<float> dual(corpus.begin()+i*2511,corpus.begin()+(i+1)*2511);
        agi_x2::OnnxRunTiming timing;
        const auto b=graph.InferObs(dual,&timing),a=dgpu.InferObs(dual);
        require(timing.end>=timing.start && timing.start>0,"invalid graph timing");
        for(size_t j=0;j<31;++j) {
          require(std::isfinite(b[j]),"nonfinite graph output");
          graph_error=std::max(graph_error,std::abs(a[j]-b[j]));
        }
      }
      require(graph_error<=1e-4,"CUDA graph parity failed");
      for(size_t i: {size_t(1),size_t(129),size_t(7),size_t(135)}) {
        std::vector<float> dual(corpus.begin()+i*2511,corpus.begin()+(i+1)*2511);
        const auto expected_action=dgpu.InferObs(dual);
        std::array<double,NUM_DOFS> got{};
        std::exception_ptr failure;
        std::thread caller([&]{try{got=graph.InferObs(dual);}catch(...){failure=std::current_exception();}});
        caller.join();
        if(failure)std::rethrow_exception(failure);
        for(size_t j=0;j<31;++j)require(std::abs(got[j]-expected_action[j])<=1e-4,"changing caller thread broke replay");
      }
      rejected=false;
      try { graph.InferObs(std::vector<float>(2510)); } catch(const std::runtime_error&) { rejected=true; }
      require(rejected,"graph accepted wrong observation width");
      std::cout<<"PASS: graph dual head0/head1 "<<graph.cuda_mode()<<", max_abs="<<graph_error<<"\n";
    }
    rejected=false;
    try { dgpu.InferObs(std::vector<float>(2510)); } catch(const std::runtime_error&) { rejected=true; }
    require(rejected,"wrong observation width accepted");
    std::cout<<"PASS: actual Actor dual/pose CPU/CUDA, ORT="<<dgpu.runtime_version()
             <<", dual_max_abs="<<dual_error<<", pose_max_abs="<<pose_error<<"\n";
    return 0;
  } catch(const std::exception&e) { std::cerr<<e.what()<<"\n"; return 1; }
}
