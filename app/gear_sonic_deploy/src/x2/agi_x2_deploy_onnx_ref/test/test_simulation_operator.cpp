#include "simulation_operator_fsm.hpp"
#include <cassert>
using namespace agi_x2;
int main(int argc,char** argv) {
  assert(argc==3);
  std::ifstream file(argv[1]);nlohmann::json profile;file>>profile;
  RobotState rs{};rs.joint_pos_mj=profile["target"].get<SimulationOperatorFsm::Vec>();
  auto root=profile["root"].get<std::array<double,7>>();
  rs.base_quat_wxyz={root[3],root[4],root[5],root[6]};
  SimulationOperatorFsm f;f.Load(argv[1],argv[2]);SafeCommand command;
  assert(f.Before(rs,true,1,command)==SimulationOperatorFsm::Step::COMMAND);
  f.RequestGo(); // must not queue a premature start
  f.RequestPrepare();f.Before(rs,true,1.1,command);
  f.RequestGo();f.Before(rs,true,2.6,command);
  assert(command.reason=="JOINT_DEFAULT");
  auto prepared=command;
  f.RequestGo();assert(f.Before(rs,true,2.7,command,yaw_from_quat_wxyz(rs.base_quat_wxyz))==SimulationOperatorFsm::Step::START_POLICY);
  SafeCommand policy=prepared;
  for(size_t i=0;i<NUM_DOFS;++i) { policy.target_pos_mj[i]+=.12;policy.stiffness_mj[i]*=.7;policy.damping_mj[i]*=1.4; }
  auto filtered=policy;f.Filter(filtered,rs,2.72);
  assert(filtered.target_pos_mj==prepared.target_pos_mj && filtered.stiffness_mj==prepared.stiffness_mj);
  filtered=policy;f.Filter(filtered,rs,3.72);
  for(size_t i=0;i<NUM_DOFS;++i) {
    double q=rs.joint_pos_mj[i]-.04,dq=.07;
    auto torque=[&](auto& c){return c.stiffness_mj[i]*(c.target_pos_mj[i]-q)-c.damping_mj[i]*dq;};
    assert(std::abs(torque(filtered)-.5*(torque(prepared)+torque(policy)))<1e-10);
  }
  filtered=policy;f.Filter(filtered,rs,4.73);filtered=policy;f.Filter(filtered,rs,5.24);
  std::ifstream status(argv[2]);nlohmann::json j;status>>j;assert(j["phase"]==4);
  f.RequestStop();f.RequestGo();f.RequestPrepare();
  filtered=policy;f.Filter(filtered,rs,5.3);
  for(double kp:filtered.stiffness_mj)assert(kp==0);
  f.Before(rs,false,5.31,command);for(double kp:command.stiffness_mj)assert(kp==0);
  assert(f.ExitComplete(5.7));
  SimulationOperatorFsm g;g.Load(argv[1],argv[2]);g.Before(rs,true,1,command);
  g.Before(rs,false,1.1,command);assert(g.stopping());
  for(double start_yaw : {1.57079632679,-1.57079632679,3.14159265359,3.12413936107}) {
    auto set_yaw=[&](double value) {
      rs.base_quat_wxyz={std::cos(value/2),0.,0.,std::sin(value/2)};
    };
    SimulationOperatorFsm h;h.Load(argv[1],argv[2]);set_yaw(start_yaw);
    h.Before(rs,true,10.,command);h.RequestPrepare();h.Before(rs,true,10.1,command);
    h.Before(rs,true,11.61,command);
    assert(command.target_pos_mj==profile["target"].get<SimulationOperatorFsm::Vec>());
    // A manual heading change while preparing is retained, including the +/-pi wrap.
    double handoff=start_yaw+.05;set_yaw(handoff);h.Before(rs,true,11.7,command);
    h.RequestGo();
    assert(h.Before(rs,true,11.71,command,0.)==SimulationOperatorFsm::Step::COMMAND);
    std::ifstream capture(argv[2]);nlohmann::json state;capture>>state;
    auto r=state["root"].get<std::array<double,7>>();
    double got=yaw_from_quat_wxyz({r[3],r[4],r[5],r[6]});
    assert(std::abs(std::atan2(std::sin(got-handoff),std::cos(got-handoff)))<1e-10);
    assert(h.Before(rs,true,11.75,command,handoff)==SimulationOperatorFsm::Step::START_POLICY);
    auto aligned=command;h.Filter(aligned,rs,11.76);
    aligned=command;h.Filter(aligned,rs,13.77);aligned=command;h.Filter(aligned,rs,14.28);
    std::ifstream active(argv[2]);active>>state;assert(state["phase"]==4);
    h.RequestStop();h.Before(rs,true,14.3,command);
  }
  SimulationOperatorFsm missing;missing.Load(argv[1],argv[2]);
  rs.base_quat_wxyz={1.,0.,0.,0.};missing.Before(rs,true,20.,command);
  missing.RequestPrepare();missing.Before(rs,true,20.1,command);missing.Before(rs,true,21.61,command);
  missing.RequestGo();missing.Before(rs,true,21.7,command);
  missing.Before(rs,true,23.71,command);assert(missing.stopping());
  // Second Enter accepts recorded preparation tilt and the 15-degree boundary.
  for (double tilt_deg : {8.53181,9.55439,10.9972,11.0776,11.4506,14.99,15.0,15.01}) {
    SimulationOperatorFsm capture;capture.Load(argv[1],argv[2]);
    rs.base_quat_wxyz={1.,0.,0.,0.};rs.base_ang_vel.fill(0.);rs.joint_vel_mj.fill(0.);
    capture.Before(rs,true,30.,command);capture.RequestPrepare();
    capture.Before(rs,true,30.1,command);capture.Before(rs,true,31.61,command);
    double angle=tilt_deg*3.141592653589793/180.;
    rs.base_quat_wxyz={std::cos(angle/2),0.,std::sin(angle/2),0.};
    capture.RequestGo();auto result=capture.Before(rs,true,31.7,command,0.);
    assert(result==(tilt_deg<=15. ? SimulationOperatorFsm::Step::START_POLICY : SimulationOperatorFsm::Step::COMMAND));
  }
  for (bool moving_joint : {true,false}) {
    SimulationOperatorFsm blocked;blocked.Load(argv[1],argv[2]);
    rs.base_quat_wxyz={1.,0.,0.,0.};rs.base_ang_vel.fill(0.);rs.joint_vel_mj.fill(0.);
    blocked.Before(rs,true,40.,command);blocked.RequestPrepare();
    blocked.Before(rs,true,40.1,command);blocked.Before(rs,true,41.61,command);
    if(moving_joint) rs.joint_vel_mj[0]=.3; else rs.base_ang_vel[0]=.2;
    blocked.RequestGo();assert(blocked.Before(rs,true,41.7,command,0.)==SimulationOperatorFsm::Step::COMMAND);
  }
  std::cout<<"Capture accepts <=15 degrees; >15 degrees and speed/gyro gates are refused\n";
  std::cout<<"Startup yaw follows preparation and capture; unaligned/missing references cannot start\n";
  std::cout<<"PD blend torque identity, premature Enter, stop latch and stale-state exit verified\n";
}
