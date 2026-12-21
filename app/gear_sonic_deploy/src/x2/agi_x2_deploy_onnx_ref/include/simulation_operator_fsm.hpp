#pragma once
// Shared hardware/simulation operator gate. It uses the existing control timer and sole
// 500 Hz writer; there is no second publisher or Python policy implementation.
#include "aimdk_io.hpp"
#include "math_utils.hpp"
#include "safety.hpp"
#include <nlohmann/json.hpp>
#include <atomic>
#include <fstream>
#include <iostream>
#include <cstdio>
#include <limits>
#include <mutex>
#include <chrono>

namespace agi_x2 {
class SimulationOperatorFsm {
 public:
  enum class Phase { WAITING, DAMPING, JOINT_DEFAULT, HANDOFF, ACTIVE, EXIT, MC_RETURN, MC_RELEASED, MC_PAUSED };
  enum class Step { WAIT, COMMAND, START_POLICY, POLICY };
  using Vec = std::array<double, NUM_DOFS>;
  bool enabled() const { return enabled_; }
  bool preparing() const { return phase_.load()<=Phase::JOINT_DEFAULT; }
  bool stopping() const { return stop_.load(std::memory_order_acquire); }
  void EnableMcChange(const std::string& capture, const std::string& nonce) {
    if (!enabled_ || capture.empty() || nonce.empty()) throw std::runtime_error("MC change requires profile, capture and nonce");
    mc_change_=true; mc_capture_path_=capture; mc_nonce_=nonce;
  }
  bool WriterAllowed() const { return !mc_change_ || mc_writer_.load(std::memory_order_acquire); }
  std::unique_lock<std::mutex> WriterGuard() {
    std::unique_lock<std::mutex> guard(mc_writer_mutex_,std::defer_lock);
    if(mc_change_) guard.lock();
    return guard;
  }
  void RequestMcArm() { if(mc_change_ && !stopping() && phase_.load()==Phase::JOINT_DEFAULT) mc_arm_.store(true); }
  void RequestMcCommit() { if(mc_change_ && !stopping() && mc_armed_.load()) mc_commit_.store(true); }
  void RequestMcAbort() { if(mc_change_ && !stopping()) mc_abort_.store(true); }
  void RequestMcReturn() { if(mc_change_ && !stopping() && (phase_.load()==Phase::ACTIVE || phase_.load()==Phase::HANDOFF)) mc_return_.store(true); }
  void RequestMcCancel() { if(mc_change_ && !stopping()) mc_cancel_.store(true); }
  void RequestMcPause() { if(mc_change_ && !stopping() && phase_.load()==Phase::MC_RETURN && mc_return_ready_.load()) mc_pause_.store(true); }
  void RequestMcRelease() { if(mc_change_ && !stopping() && phase_.load()==Phase::MC_PAUSED) mc_release_.store(true); }
  // Supervisor must verify MC stopped and its commands silent before this
  // explicit authorization. Stop alone never opens a muted writer.
  void RequestMcDampingResume() { if(mc_change_ && stopping() && phase_.load()==Phase::EXIT) mc_damping_resume_.store(true); }
  void RequestMcDampingExit() { if(mc_change_ && stopping()) mc_damping_exit_.store(true); }

  void Load(const std::string& profile_path, const std::string& state_path) {
    if (profile_path.empty()) return;
    if (state_path.empty()) throw std::runtime_error("operator FSM needs state path");
    std::ifstream f(profile_path);
    nlohmann::json j; f >> j;
    target_=j.at("target").get<Vec>();
    kp_=j.at("stand_kp").get<Vec>(); kd_=j.at("stand_kd").get<Vec>();
    damp_=j.at("damping_kd").get<Vec>();
    limits_=j.at("limits").get<std::array<std::array<double,2>, NUM_DOFS>>();
    root_=j.at("root").get<std::array<double,7>>();
    std::array<double,4> q{root_[3],root_[4],root_[5],root_[6]};
    double norm=0.;for(double v:q) norm+=v*v;
    for(double v:root_) if(!std::isfinite(v)) norm=-1.;
    if(!std::isfinite(norm) || std::abs(norm-1.)>.01) throw std::runtime_error("invalid preparation root");
    simulation_support_=j.value("simulation_support",true);
    expected_gravity_=body_frame_gravity_from_quat_wxyz(q);
    for (size_t i=0;i<NUM_DOFS;++i) {
      if (!std::isfinite(target_[i]) || !std::isfinite(kp_[i]) || !std::isfinite(kd_[i])
          || !std::isfinite(damp_[i]) || !std::isfinite(limits_[i][0])
          || !std::isfinite(limits_[i][1]) || limits_[i][0]>=limits_[i][1]
          || kp_[i]<0 || kd_[i]<0 || damp_[i]<=0
          || target_[i]<limits_[i][0] || target_[i]>limits_[i][1])
        throw std::runtime_error("invalid preparation profile");
    }
    state_path_=state_path; enabled_=true;
  }
  void RequestPrepare() {
    if (phase_.load()==Phase::DAMPING && !stopping()) prepare_.store(true);
  }
  void RequestGo() {
    // Premature Enter is discarded, never queued for later activation.
    if (phase_.load()==Phase::JOINT_DEFAULT && prepared_.load() && !stopping()) go_.store(true);
  }
  void RequestStop() { if(phase_.load()!=Phase::MC_RELEASED) stop_.store(true,std::memory_order_release); }
  SafeCommand Damping() const {
    SafeCommand sc; sc.target_pos_mj=target_; sc.stiffness_mj.fill(0);
    sc.damping_mj=damp_; sc.reason="operator damping + exit"; return sc;
  }
  Step Before(const RobotState& rs, bool fresh, double now, SafeCommand& out,
              double reference_yaw=std::numeric_limits<double>::quiet_NaN()) {
    if (stopping()) {
      if (exit_at_<0) { exit_at_=now; Set(Phase::EXIT,now); }
      if(mc_damping_resume_.exchange(false)) {
        std::lock_guard<std::mutex> guard(mc_writer_mutex_);mc_writer_.store(true,std::memory_order_release);
      }
      if(mc_change_) Write(now,"DAMPING emergency latched",false);
      out=Damping(); return Step::COMMAND;
    }
    Phase p=phase_.load();
    if(mc_change_ && !mc_writer_.load()) {
      if(p==Phase::MC_RELEASED) return Step::WAIT;
      if(p==Phase::MC_PAUSED) {
        if(mc_release_.exchange(false)) { exit_at_=now;Set(Phase::MC_RELEASED,now);return Step::WAIT; }
        if(mc_cancel_.exchange(false)) {
          mc_pause_.store(false);mc_return_ready_.store(false);
          {std::lock_guard<std::mutex> guard(mc_writer_mutex_);mc_writer_.store(true,std::memory_order_release);}
          Set(Phase::ACTIVE,now);return Step::POLICY;
        }
        Write(now,"MC_PAUSED: Tracker control/writer stopped; emergency standby alive",false);
        return Step::WAIT;
      }
      if(mc_abort_.exchange(false)) {
        mc_arm_.store(false); mc_commit_.store(false); mc_armed_.store(false);
        Write(now,"MC commit cancelled; writer silent",false);
        return Step::WAIT;
      }
      // MC owns HAL throughout model loading, readiness checks and arm/stop RPC.
      if(!fresh) return Step::WAIT;
      if(!ReadMcCapture(now)) return Step::WAIT;
      AnchorHeading(rs);
      if(p==Phase::WAITING) {
        prepared_.store(true); Set(Phase::JOINT_DEFAULT,now); p=Phase::JOINT_DEFAULT;
      }
      const double e=reference_yaw-yaw_from_quat_wxyz({root_[3],root_[4],root_[5],root_[6]});
      bool aligned=std::isfinite(e) && std::abs(std::atan2(std::sin(e),std::cos(e)))<=.001;
      bool quiet=Speed(rs)<=.2 && Gyro(rs)<=.1 && Tilt(rs)<=15.;
      if(mc_arm_.exchange(false) && quiet && aligned) mc_armed_.store(true);
      out=mc_captured_; handoff_from_=mc_captured_;
      Write(now,mc_armed_.load()?"MC armed; waiting for verified stop/commit":"MC READY: Enter to take control",false);
      if(!mc_commit_.exchange(false) || !mc_armed_.load()) return Step::COMMAND;
      // Supervisor already verified stop_app + command silence. Publish the exact
      // last MC PD law before inference, then blend from it. No stand interpolation.
      if(!quiet || !aligned) { mc_armed_.store(false); Write(now,"MC commit refused: posture/reference changed"); return Step::COMMAND; }
      for(size_t i=0;i<NUM_DOFS;++i) {
        recovery_[i][0]=std::min(limits_[i][0],rs.joint_pos_mj[i]);
        recovery_[i][1]=std::max(limits_[i][1],rs.joint_pos_mj[i]);
      }
      policy_at_=now; Set(Phase::HANDOFF,now);
      { std::lock_guard<std::mutex> guard(mc_writer_mutex_);mc_writer_.store(true,std::memory_order_release); }
      return Step::START_POLICY;
    }
    if (!fresh) {
      if(p==Phase::WAITING) return Step::WAIT;
      Fail("robot state stale",now); out=Damping(); return Step::COMMAND;
    }
    for (size_t i=0;i<NUM_DOFS;++i) {
      if (!std::isfinite(rs.joint_pos_mj[i]) || !std::isfinite(rs.joint_vel_mj[i])) {
        Fail("nonfinite robot state",now); out=Damping(); return Step::COMMAND;
      }
    }
    double quat_norm=0;
    for(double v:rs.base_quat_wxyz) quat_norm+=v*v;
    for(double v:rs.base_ang_vel) if(!std::isfinite(v)) quat_norm=-1;
    if(!std::isfinite(quat_norm) || std::abs(quat_norm-1.)>.05) {
      Fail("invalid IMU",now);out=Damping();return Step::COMMAND;
    }
    if (p==Phase::WAITING) { AnchorHeading(rs); Set(Phase::DAMPING,now); p=Phase::DAMPING; }
    if ((p==Phase::DAMPING || p==Phase::JOINT_DEFAULT) && now-heading_write_at_>=.02) {
      if (AnchorHeading(rs)) { Write(now,"Preparation follows current heading",false); heading_write_at_=now; }
    }
    if (Tilt(rs)>60.) { Fail("root tilt exceeds 60 degrees",now); out=Damping(); return Step::COMMAND; }
    // A Ctrl-C during the initial PD blend must not abruptly remove that blend.
    // Keep the return pending until HANDOFF has reached ACTIVE.
    if(mc_change_ && p==Phase::ACTIVE && mc_return_.exchange(false)) {
      mc_return_at_=now;mc_quiet_at_=-1.;mc_return_ready_.store(false);Set(Phase::MC_RETURN,now);p=Phase::MC_RETURN;
    }
    if(mc_change_ && p==Phase::MC_RETURN) {
      if(mc_cancel_.exchange(false)) {
        mc_pause_.store(false);mc_return_ready_.store(false);Set(Phase::ACTIVE,now);return Step::POLICY;
      }
      bool quiet=Speed(rs)<=.2 && Gyro(rs)<=.1 && Tilt(rs)<=15. && now-mc_return_at_>=1.;
      if(!quiet) { mc_quiet_at_=-1.;mc_return_ready_.store(false); }
      else if(mc_quiet_at_<0) mc_quiet_at_=now;
      if(mc_quiet_at_>=0 && now-mc_quiet_at_>=.5) mc_return_ready_.store(true);
      Write(now,"MC_RETURN: settling before break-before-make",false);
      if(mc_pause_.exchange(false) && mc_return_ready_.load()) {
        // Mutex joins any in-flight 500 Hz publish before acknowledging silence.
        { std::lock_guard<std::mutex> guard(mc_writer_mutex_);mc_writer_.store(false,std::memory_order_release);
          mc_writer_released_at_=std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
        Set(Phase::MC_PAUSED,now);return Step::WAIT;
      }
      return Step::POLICY;
    }
    if (p==Phase::DAMPING) {
      // Damping requires a physical support on hardware; simulation provides its bridge support.
      out=Damping(); out.reason="DAMPING";
      if (prepare_.exchange(false)) {
        from_=rs.joint_pos_mj; prepare_at_=now; Set(Phase::JOINT_DEFAULT,now);
      }
      return Step::COMMAND;
    }
    if(p==Phase::JOINT_DEFAULT) {
      double a=std::clamp((now-prepare_at_)/1.5,0.,1.);
      out.target_pos_mj=target_;
      for(size_t i=0;i<NUM_DOFS;++i) out.target_pos_mj[i]=(1-a)*from_[i]+a*target_[i];
      out.stiffness_mj=kp_; out.damping_mj=kd_; out.reason="JOINT_DEFAULT";
      if(a>=1. && !prepared_.exchange(true)) Write(now,"JOINT_DEFAULT interpolation done; Enter to start Tracker");
      if(go_.exchange(false) && pending_go_at_<0) {
        pending_go_at_=now;
        AnchorHeading(rs); Write(now,"Capture heading; waiting for aligned zero reference");
      }
      if(pending_go_at_>=0) {
        double speed=Speed(rs), gyro=Gyro(rs), tilt=Tilt(rs);
        if(speed>.2 || gyro>.1 || tilt>15.) {
          std::cout<<"[operator] Capture refused: joint_speed="<<speed<<" gyro="<<gyro<<" root_error_deg="<<tilt<<"; wait until quiet, then Enter again\n"<<std::flush;
          pending_go_at_=-1.; return Step::COMMAND;
        }
        std::array<double,4> q{root_[3],root_[4],root_[5],root_[6]};
        double error=reference_yaw-yaw_from_quat_wxyz(q);
        if(!std::isfinite(reference_yaw) || std::abs(std::atan2(std::sin(error),std::cos(error)))>.001) {
          if(now-pending_go_at_>2.) { Fail("startup heading reference timeout",now);out=Damping(); }
          return Step::COMMAND;
        }
        pending_go_at_=-1.;
        handoff_from_=out; recovery_=limits_;
        for(size_t i=0;i<NUM_DOFS;++i) {
          recovery_[i][0]=std::min(recovery_[i][0],rs.joint_pos_mj[i]);
          recovery_[i][1]=std::max(recovery_[i][1],rs.joint_pos_mj[i]);
        }
        policy_at_=now; Set(Phase::HANDOFF,now); return Step::START_POLICY;
      }
      return Step::COMMAND;
    }
    if(p==Phase::HANDOFF) {
      if (now-policy_at_>8.) { Fail("HANDOFF stability timeout",now); out=Damping(); return Step::COMMAND; }
      for(size_t i=0;i<NUM_DOFS;++i) {
        double q=rs.joint_pos_mj[i];
        if(q<recovery_[i][0]-1e-6 || q>recovery_[i][1]+1e-6) {
          Fail("new/enlarged joint limit excursion during HANDOFF: joint "+std::to_string(i),now);
          out=Damping(); return Step::COMMAND;
        }
        if(q>=limits_[i][0] && q<=limits_[i][1]) recovery_[i]=limits_[i];
      }
    }
    return Step::POLICY;
  }
  void Filter(SafeCommand& sc,const RobotState& rs,double now) {
    if(stopping()) { sc=Damping(); return; }
    if(sc.tilt_trip) { Fail(sc.reason,now); sc=Damping(); return; }
    if(phase_.load()!=Phase::HANDOFF) return;
    if(first_output_at_<0) { first_output_at_=now; Write(now,"Tracker first output; continuous PD HANDOFF over 2.0s"); }
    double fraction=std::clamp((now-first_output_at_)/2.,0.,1.);
    double a=fraction*fraction*(3-2*fraction);
    if(a==0.) { sc=handoff_from_;sc.reason="HANDOFF";sc.ramp_alpha=0.;return; }
    if(a<1.) for(size_t i=0;i<NUM_DOFS;++i) {
      // Blend PD laws, including the gains, rather than target alone.
      double k=(1-a)*handoff_from_.stiffness_mj[i]+a*sc.stiffness_mj[i];
      sc.target_pos_mj[i]=k>0 ? ((1-a)*handoff_from_.stiffness_mj[i]*handoff_from_.target_pos_mj[i]
                            +a*sc.stiffness_mj[i]*sc.target_pos_mj[i])/k
                            :(1-a)*handoff_from_.target_pos_mj[i]+a*sc.target_pos_mj[i];
      sc.stiffness_mj[i]=k;
      sc.damping_mj[i]=(1-a)*handoff_from_.damping_mj[i]+a*sc.damping_mj[i];
    }
    sc.reason="HANDOFF"; sc.ramp_alpha=a;
    bool joints_ready=true;
    for(size_t i=0;i<NUM_DOFS;++i) joints_ready &= rs.joint_pos_mj[i]>=limits_[i][0] && rs.joint_pos_mj[i]<=limits_[i][1];
    bool ready=fraction>=1 && joints_ready && Speed(rs)<=.2 && Gyro(rs)<=.1 && Tilt(rs)<=3.;
    if(!ready) settled_at_=-1;
    else if(settled_at_<0) settled_at_=now;
    if(settled_at_>=0 && now-settled_at_>=.5) Set(Phase::ACTIVE,now);
  }
  bool ExitComplete(double now) const {
    if(mc_change_ && stopping() && !mc_damping_exit_.load()) return false;
    return exit_at_>=0 && now-exit_at_>=.35;
  }
  void Fail(const std::string& reason,double now) {
    if(fault_.empty()) fault_=reason;
    RequestStop(); if(exit_at_<0) { exit_at_=now; Set(Phase::EXIT,now); }
  }
 private:
  bool ReadMcCapture(double now) {
    try {
      std::ifstream file(mc_capture_path_);nlohmann::json j;file>>j;
      // Last captured MC command remains valid during stop RPC (max 8 seconds).
      if(j.at("nonce")!=mc_nonce_ || !j.at("valid").get<bool>() || now-j.at("time").get<double>()>8.
          || now<j.at("time").get<double>()) return false;
      auto q=j.at("target").get<Vec>(), k=j.at("kp").get<Vec>(), d=j.at("kd").get<Vec>();
      for(size_t i=0;i<NUM_DOFS;++i) if(!std::isfinite(q[i]) || !std::isfinite(k[i]) || !std::isfinite(d[i]) || k[i]<0 || d[i]<0) return false;
      mc_captured_.target_pos_mj=q;mc_captured_.stiffness_mj=k;mc_captured_.damping_mj=d;
      mc_captured_.reason="MC captured PD";return true;
    } catch(const std::exception&) { return false; }
  }
  bool AnchorHeading(const RobotState& rs) {
    std::array<double,4> q{root_[3],root_[4],root_[5],root_[6]};
    double delta=yaw_from_quat_wxyz(rs.base_quat_wxyz)-yaw_from_quat_wxyz(q);
    delta=std::atan2(std::sin(delta),std::cos(delta));
    if(std::abs(delta)<1e-6) return false;
    auto aligned=quat_mul_xyzw({0.,0.,std::sin(delta/2),std::cos(delta/2)},wxyz_to_xyzw(q));
    q=xyzw_to_wxyz(aligned);
    for(size_t i=0;i<4;++i) root_[3+i]=q[i];
    return true;
  }
  double Tilt(const RobotState& rs) const {
    auto g=body_frame_gravity_from_quat_wxyz(rs.base_quat_wxyz);
    double dot=0; for(size_t i=0;i<3;++i) dot+=g[i]*expected_gravity_[i];
    return std::acos(std::clamp(dot,-1.,1.))*180./3.141592653589793;
  }
  double Speed(const RobotState& rs) const {
    double v=0;for(size_t i=0;i<NUM_DOFS;++i) if(kp_[i]>0) v=std::max(v,std::abs(rs.joint_vel_mj[i])); return v;
  }
  double Gyro(const RobotState& rs) const {
    double v=0;for(double x:rs.base_ang_vel) v+=x*x;return std::sqrt(v);
  }
  void Set(Phase phase,double now) {
    phase_.store(phase);
    Write(now,phase==Phase::ACTIVE && !simulation_support_
      ? "ACTIVE at zero speed; W/S/A/D/Q/E, X to stop" : Name(phase));
  }
  static const char* Name(Phase p) {
    switch(p) {
      case Phase::WAITING:return "WAITING";case Phase::DAMPING:return "DAMPING: Enter to prepare";
      case Phase::JOINT_DEFAULT:return "JOINT_DEFAULT";case Phase::HANDOFF:return "HANDOFF";
      case Phase::ACTIVE:return "ACTIVE at zero speed; support released; W/S/A/D/Q/E, X to stop";
      case Phase::EXIT:return "DAMPING + EXIT";
      case Phase::MC_RETURN:return "MC_RETURN";case Phase::MC_RELEASED:return "MC_RELEASED: writer silent";
      case Phase::MC_PAUSED:return "MC_PAUSED: control output stopped";
    } return "UNKNOWN";
  }
  void Write(double now,const std::string& message,bool announce=true) {
    nlohmann::json j{{"phase",static_cast<int>(phase_.load())},{"prepared",prepared_.load()},
      {"first_output_at",first_output_at_},{"root",root_},{"time",now},{"message",message},{"fault",fault_}};
    if(mc_change_) { j["mc_armed"]=mc_armed_.load();j["mc_return_ready"]=mc_return_ready_.load();j["writer_enabled"]=WriterAllowed();
      j["writer_released_at"]=mc_writer_released_at_; }
    std::string tmp=state_path_+".tmp";
    {std::ofstream f(tmp);f<<j.dump()<<'\n';if(!f.good()) throw std::runtime_error("cannot write operator state");}
    if(std::rename(tmp.c_str(),state_path_.c_str())) throw std::runtime_error("cannot commit operator state");
    if(announce) std::cout<<"[operator] "<<message<<(fault_.empty()?"":"; FAULT: "+fault_)<<'\n'<<std::flush;
  }
  bool enabled_=false,simulation_support_=true;
  std::string state_path_,fault_;
  std::atomic<Phase> phase_{Phase::WAITING};
  std::atomic<bool> prepare_{false},go_{false},prepared_{false},stop_{false};
  Vec target_{},kp_{},kd_{},damp_{},from_{};
  std::array<std::array<double,2>, NUM_DOFS> limits_{},recovery_{};
  std::array<double,7> root_{};
  std::array<double,3> expected_gravity_{};
  SafeCommand handoff_from_;
  double prepare_at_=-1,policy_at_=-1,first_output_at_=-1,settled_at_=-1,exit_at_=-1;
  double pending_go_at_=-1,heading_write_at_=-1;
  bool mc_change_=false;
  std::mutex mc_writer_mutex_;
  std::string mc_capture_path_,mc_nonce_;
  SafeCommand mc_captured_;
  std::atomic<bool> mc_writer_{false},mc_arm_{false},mc_armed_{false},mc_commit_{false},mc_abort_{false},mc_return_{false},mc_cancel_{false},mc_release_{false},mc_return_ready_{false};
  std::atomic<bool> mc_damping_exit_{false},mc_pause_{false},mc_damping_resume_{false};
  double mc_return_at_=-1.,mc_quiet_at_=-1.;
  double mc_writer_released_at_=-1.;
};
}
