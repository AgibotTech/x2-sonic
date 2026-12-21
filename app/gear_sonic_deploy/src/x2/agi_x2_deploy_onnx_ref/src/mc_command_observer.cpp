// Read-only native DDS observer. Humble's rclpy message metadata omits publisher_gid.
// rclcpp MessageInfo preserves the exact source GID; never infer it from node names.
#include "aimdk_io.hpp"
#include <nlohmann/json.hpp>
#include <cstdio>
#include <fstream>
#include <map>
#include <string>

using Msg=aimdk_msgs::msg::JointCommandArray;
double mono() {return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
int main(int argc,char** argv) {
  std::string output,nonce;
  for(int i=1;i<argc;++i) {
    std::string a=argv[i];
    if((a=="--output" || a=="--nonce") && i+1<argc) (a=="--output"?output:nonce)=argv[++i];
  }
  if(output.empty() || nonce.empty()) return 2;
  rclcpp::init(argc,argv);auto node=rclcpp::Node::make_shared("sonic_mc_command_observer");
  using Gid=std::array<uint8_t,RMW_GID_STORAGE_SIZE>;
  struct Packet {double time;Msg::ConstSharedPtr msg;};
  std::map<std::string,std::map<Gid,Packet>> packets;
  std::vector<rclcpp::Subscription<Msg>::SharedPtr> subscriptions;
  for(const std::string group:{"leg","waist","arm","head"}) {
    subscriptions.push_back(node->create_subscription<Msg>("/aima/hal/joint/"+group+"/command",rclcpp::SensorDataQoS(),
      [&,group](Msg::ConstSharedPtr msg,const rclcpp::MessageInfo& info) {
        Gid gid;std::copy_n(info.get_rmw_message_info().publisher_gid.data,gid.size(),gid.begin());
        auto& entries=packets[group];
        if(entries.size()<16 || entries.count(gid)) entries[gid]={mono(),std::move(msg)};
      }));
  }
  auto timer=node->create_wall_timer(std::chrono::milliseconds(20),[&] {
    double now=mono();nlohmann::json j{{"nonce",nonce},{"time",now},{"groups",nlohmann::json::object()}};
    for(auto& [group,entries]:packets) {
      auto& list=j["groups"][group];list=nlohmann::json::array();
      for(auto it=entries.begin();it!=entries.end();) {
        if(now-it->second.time>2.) {it=entries.erase(it);continue;}
        nlohmann::json p{{"time",it->second.time},{"gid",it->first}};
        for(const auto& cmd:it->second.msg->joints) {
          p["names"].push_back(cmd.name);p["target"].push_back(cmd.position);
          p["kp"].push_back(cmd.stiffness);p["kd"].push_back(cmd.damping);
          p["velocity"].push_back(cmd.velocity);p["effort"].push_back(cmd.effort);
        }
        list.push_back(std::move(p));++it;
      }
    }
    std::string temporary=output+".tmp";
    {std::ofstream f(temporary);f<<j.dump()<<'\n';if(!f.good())throw std::runtime_error("MC packet snapshot write failed");}
    if(std::rename(temporary.c_str(),output.c_str()))throw std::runtime_error("MC packet snapshot commit failed");
  });
  int code=0;try {rclcpp::spin(node);}catch(const std::exception& e) {std::cerr<<e.what()<<'\n';code=3;}
  rclcpp::shutdown();return code;
}
