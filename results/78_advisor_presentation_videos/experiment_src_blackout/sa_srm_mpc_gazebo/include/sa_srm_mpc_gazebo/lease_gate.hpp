#ifndef SA_SRM_MPC_GAZEBO__LEASE_GATE_HPP_
#define SA_SRM_MPC_GAZEBO__LEASE_GATE_HPP_

#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_set>

namespace sa_srm_mpc_gazebo {
struct Command {
  uint64_t session, epoch, goal, plan, seq;
  double stamp, expires, emitted, v, omega, published_steady;
};
struct Decision {
  bool accepted;
  std::string reason;
};

// Callers must serialize access and pass authoritative Gazebo sim time and a
// steady-clock timestamp from the same machine. No ROS /clock subscription.
class LeaseGate {
 public:
  Decision receive(const Command &c, double sim, double steady) {
    last_input_ = c;
    if (!finite(c, sim, steady)) { stop(); return {false,"nonfinite"}; }
    if (c.session == 0 || c.seq == 0) { stop(); return {false,"invalid_id"}; }
    const bool zero = c.v == 0. && c.omega == 0.;
    if (zero) {
      stop();  // Even an old or malformed stop must never re-enable movement.
      if (c.session != session_) {
        if (retired_.count(c.session)) return {false,"retired_session"};
        if (retired_.size() >= 128) return {false,"session_limit"};
        if (session_ != 0) retired_.insert(session_);
        session_=c.session; epoch_=c.epoch; goal_=c.goal; seq_=c.seq; plan_=0;
        barrier_=false;
        return {true,"session_zero"};
      }
      if (c.epoch < epoch_ || (barrier_ && c.epoch <= epoch_)) return {false,"old_epoch"};
      if (c.epoch > epoch_) { epoch_=c.epoch; seq_=0; plan_=0; barrier_=false; }
      if (c.seq <= seq_) return {false,"old_sequence"};
      seq_=c.seq; goal_=c.goal;
      return {true,"zero"};
    }
    if (session_==0 || c.session!=session_ || barrier_) { stop(); return {false,"unarmed_session"}; }
    if (c.epoch != epoch_ || c.goal != goal_) { stop(); return {false,"epoch_or_goal"}; }
    if (c.seq<=seq_) { stop(); return {false,"old_sequence"}; }
    seq_=c.seq;  // Consume invalid/replayed packets as well.
    if (c.plan==0 || c.plan<plan_) { stop(); return {false,"old_plan"}; }
    if (std::fabs((c.expires-c.stamp)-0.1)>1e-8 || c.stamp<=0 ||
        c.emitted<c.stamp || c.emitted>sim+1e-9 || c.stamp>sim+1e-9 ||
        sim>=c.expires || c.emitted>=c.expires || c.published_steady>steady ||
        steady-c.published_steady>=0.1) { stop(); return {false,"expired_or_invalid_time"}; }
    if (c.v<0. || c.v>1. || std::fabs(c.omega)>1.5) { stop(); return {false,"limits"}; }
    plan_=c.plan; active_=true; current_=c; last_receive_=steady;
    return {true,"accepted"};
  }

  Decision tick(double sim, double steady, double physics_step=0.) {
    if (!std::isfinite(sim) || !std::isfinite(steady) || sim<0 ||
        !std::isfinite(physics_step) || physics_step<0) { stop(); barrier_=true; return {false,"invalid_clock"}; }
    if (have_tick_ && (sim+1e-9<last_sim_ || steady<last_steady_ || steady-last_steady_>0.2)) {
      stop(); barrier_=true; last_sim_=sim; last_steady_=steady; return {false,"clock_reset_or_pause"};
    }
    have_tick_=true;last_sim_=sim;last_steady_=steady;
    // Stop before a physics step would integrate beyond the lease deadline.
    if (active_ && (sim+physics_step+1e-9>=current_.expires ||
                    steady-last_receive_>=0.1 || steady<last_receive_)) {
      stop(); return {false,"expired"};
    }
    return {active_,active_?"active":"stopped"};
  }
  void reset() { stop();barrier_=true; }
  void invalidate() { stop(); }
  void invalidate_malformed() { stop(); last_input_ = Command{}; }
  bool active() const {return active_;}
  Command command() const {return current_;}
  Command last_input() const {return last_input_;}
  uint64_t session() const {return session_;}
  uint64_t epoch() const {return epoch_;}
 private:
  static bool finite(const Command &c,double sim,double steady) {
    return std::isfinite(c.stamp)&&std::isfinite(c.expires)&&std::isfinite(c.emitted)&&
      std::isfinite(c.v)&&std::isfinite(c.omega)&&std::isfinite(c.published_steady)&&
      std::isfinite(sim)&&std::isfinite(steady);
  }
  void stop() {active_=false;}
  uint64_t session_=0,epoch_=0,goal_=0,seq_=0,plan_=0;
  bool active_=false,barrier_=false,have_tick_=false;
  double last_receive_=0.,last_sim_=0.,last_steady_=0.;
  Command current_{};
  Command last_input_{};
  std::unordered_set<uint64_t> retired_;
};
}
#endif
