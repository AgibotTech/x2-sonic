#include "simulation_operator_fsm.hpp"
#include <cassert>
using namespace agi_x2;
int main(int argc,char** argv) {
  assert(argc==4);
  std::ifstream input(argv[1]);nlohmann::json profile;input>>profile;
  RobotState rs{};rs.joint_pos_mj=profile["target"].get<SimulationOperatorFsm::Vec>();
  auto root=profile["root"].get<std::array<double,7>>();rs.base_quat_wxyz={root[3],root[4],root[5],root[6]};
  auto capture=[&](double now,std::string nonce="unit") {
    nlohmann::json j{{"valid",true},{"nonce",nonce},{"time",now},
      {"target",profile["target"]},{"kp",profile["stand_kp"]},{"kd",profile["stand_kd"]}};
    std::ofstream f(argv[3]);f<<j;
  };
  auto load=[&](SimulationOperatorFsm& f) {f.Load(argv[1],argv[2]);f.EnableMcChange(argv[3],"unit");};
  SafeCommand command;SimulationOperatorFsm f;load(f);
  assert(!f.WriterAllowed());capture(1,"other-session");
  assert(f.Before(rs,true,1,command,0)==SimulationOperatorFsm::Step::WAIT);
  capture(1);assert(f.Before(rs,true,1,command,0)==SimulationOperatorFsm::Step::COMMAND);
  assert(!f.WriterAllowed());f.RequestGo();f.RequestPrepare();f.RequestMcCommit();
  assert(f.Before(rs,true,1.1,command,0)==SimulationOperatorFsm::Step::COMMAND);
  assert(!f.WriterAllowed());f.RequestMcArm();f.Before(rs,true,1.2,command,0);
  f.RequestMcCommit();assert(f.Before(rs,true,1.3,command,0)==SimulationOperatorFsm::Step::START_POLICY);
  assert(f.WriterAllowed());assert(command.target_pos_mj==profile["target"].get<SimulationOperatorFsm::Vec>());
  auto held=command;auto policy=command;
  for(size_t i=0;i<NUM_DOFS;++i){policy.target_pos_mj[i]+=.02;policy.stiffness_mj[i]*=.7;}
  f.Filter(policy,rs,1.31);assert(policy.target_pos_mj==held.target_pos_mj);assert(policy.stiffness_mj==held.stiffness_mj);
  f.RequestMcReturn();
  assert(f.Before(rs,true,1.4,command)==SimulationOperatorFsm::Step::POLICY);
  { std::ifstream s(argv[2]);nlohmann::json state;s>>state;assert(state["phase"]==3); }
  f.Filter(policy,rs,3.32);f.Filter(policy,rs,3.84);
  f.RequestMcReturn();assert(f.Before(rs,true,4,command)==SimulationOperatorFsm::Step::POLICY);
  assert(f.WriterAllowed());f.RequestMcRelease();f.Before(rs,true,4.1,command);
  assert(f.WriterAllowed());assert(!f.ExitComplete(100));
  rs.joint_vel_mj[0]=.3;f.Before(rs,true,40,command);f.RequestMcRelease();f.Before(rs,true,40.1,command);
  assert(f.WriterAllowed());rs.joint_vel_mj[0]=0;
  f.Before(rs,true,40.2,command);f.Before(rs,true,40.8,command);
  f.RequestMcPause();assert(f.Before(rs,true,40.9,command)==SimulationOperatorFsm::Step::WAIT);
  assert(!f.WriterAllowed());assert(!f.ExitComplete(100));assert(!f.stopping());
  f.Before(rs,false,41,command);assert(!f.WriterAllowed()); // No stale capture can re-arm a paused writer.
  f.RequestMcRelease();f.Before(rs,true,41.1,command);
  assert(!f.WriterAllowed());assert(f.ExitComplete(41.5));assert(!f.stopping());
  f.RequestStop();assert(!f.stopping()); // Closing stdin after release must stay silent.
  SimulationOperatorFsm aborted;load(aborted);capture(45);
  aborted.Before(rs,true,45,command,0);aborted.RequestMcArm();aborted.Before(rs,true,45.1,command,0);
  aborted.RequestMcCommit();aborted.RequestMcAbort();
  assert(aborted.Before(rs,false,45.2,command)==SimulationOperatorFsm::Step::WAIT);
  assert(!aborted.WriterAllowed());aborted.Before(rs,true,45.3,command,0);
  assert(!aborted.WriterAllowed()); // Delayed commit is cancelled before MC can restart.
  SimulationOperatorFsm emergency;load(emergency);capture(50);
  emergency.Before(rs,true,50,command,0);emergency.RequestMcArm();emergency.Before(rs,true,50.1,command,0);
  emergency.RequestMcCommit();emergency.Before(rs,true,50.2,command,0);emergency.RequestStop();
  emergency.Before(rs,true,50.3,command);assert(emergency.WriterAllowed());
  for(double k:command.stiffness_mj)assert(k==0);
  assert(!emergency.ExitComplete(51));emergency.RequestMcDampingExit();assert(emergency.ExitComplete(51));
  SimulationOperatorFsm paused_stop;load(paused_stop);capture(60);
  paused_stop.Before(rs,true,60,command,0);paused_stop.RequestMcArm();paused_stop.Before(rs,true,60.1,command,0);
  paused_stop.RequestMcCommit();paused_stop.Before(rs,true,60.2,command,0);
  policy=command;paused_stop.Filter(policy,rs,60.21);paused_stop.Filter(policy,rs,62.3);paused_stop.Filter(policy,rs,62.9);
  paused_stop.RequestMcReturn();paused_stop.Before(rs,true,63,command);
  paused_stop.Before(rs,true,64.1,command);paused_stop.Before(rs,true,64.7,command);
  paused_stop.RequestMcPause();paused_stop.Before(rs,true,64.8,command);assert(!paused_stop.WriterAllowed());
  paused_stop.RequestStop();paused_stop.RequestMcCancel();paused_stop.RequestMcRelease();
  paused_stop.Before(rs,true,64.9,command);assert(!paused_stop.WriterAllowed());
  for(double k:command.stiffness_mj)assert(k==0);
  paused_stop.RequestMcDampingResume();paused_stop.Before(rs,true,65,command);
  assert(paused_stop.WriterAllowed());for(double k:command.stiffness_mj)assert(k==0);
  assert(!paused_stop.ExitComplete(100));paused_stop.RequestMcDampingExit();assert(paused_stop.ExitComplete(100));
  std::cout<<"MC standby silent; exact captured PD; guarded commit; return timeout stays controlled; release silent; emergency damping verified\n";
}
