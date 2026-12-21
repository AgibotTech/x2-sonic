#include "zmq/zmq_pose_input_source.hpp"
#include <nlohmann/json.hpp>
#include <zmq.hpp>
#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <thread>

std::string Packet(float weight, bool present) {
  using nlohmann::json;
  json fields=json::array({{{"name","joint_pos_mj"},{"dtype","f32"},{"shape",{31}}}});
  if (present) fields.push_back({{"name","leg_limit_weight"},{"dtype","f32"},{"shape",{1}}});
  std::string header=json({{"v",5},{"endian","le"},{"count",1},{"fields",fields}}).dump();
  header.resize(1280,'\0');
  std::string result="pose"+header;
  float joints[31]{};
  result.append(reinterpret_cast<const char*>(joints),sizeof(joints));
  if (present) result.append(reinterpret_cast<const char*>(&weight),sizeof(weight));
  return result;
}

int main() {
  zmq::context_t context(1);
  zmq::socket_t publisher(context,zmq::socket_type::pub);
  publisher.set(zmq::sockopt::linger,0);
  publisher.bind("tcp://127.0.0.1:*");
  const std::string endpoint=publisher.get(zmq::sockopt::last_endpoint);
  const int port=std::stoi(endpoint.substr(endpoint.rfind(':')+1));
  auto source=agi_x2::ZmqPoseInputSource::Connect("127.0.0.1",port);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  for (int test=0;test<5;++test) {
    const float weights[]={0.f,.5f,1.f,std::numeric_limits<float>::quiet_NaN(),1.f};
    const bool present=test!=4;
    const double expected=test==1?.5:test==2?1.:0.;
    const auto before=source->total_frames_received();
    const auto packet=Packet(weights[test],present);
    bool passed=false;
    for (int retry=0;retry<50;++retry) {
      publisher.send(zmq::buffer(packet),zmq::send_flags::none);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      if (source->total_frames_received()>before && source->LatestLegLimitWeight()==expected) {
        passed=true;break;
      }
    }
    assert(passed);
  }
  std::cout << "{\"passed\":true,\"pose_weight_decode\":true,\"legacy_missing_weight_zero\":true}\n";
}
