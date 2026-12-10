#include <cassert>
#include <limits>
#include "sa_srm_mpc_gazebo/lease_gate.hpp"
using sa_srm_mpc_gazebo::Command;
using sa_srm_mpc_gazebo::LeaseGate;

Command cmd(uint64_t seq,double stamp,double v=0.2,double w=0.1) {
  return Command{100,0,0,1,seq,stamp,stamp+0.1,stamp+0.01,v,w,stamp+9.01};
}
int main() {
  LeaseGate g;g.tick(1.,10.);
  assert(!g.receive(cmd(2,1.),1.02,10.02).accepted); // unarmed
  auto z=cmd(1,1.,0.,0.);assert(g.receive(z,1.01,10.01).accepted);
  assert(g.receive(cmd(2,1.),1.02,10.02).accepted);assert(g.tick(1.09,10.09).accepted);
  assert(!g.tick(1.1,10.1).accepted);assert(!g.active());
  assert(!g.receive(cmd(3,1.),1.101,10.101).accepted); // late nonzero
  assert(g.receive(cmd(4,1.1),1.12,10.12).accepted);
  assert(!g.receive(cmd(3,1.1),1.13,10.13).accepted);assert(!g.active()); // reorder
  assert(g.receive(cmd(5,1.1),1.14,10.14).accepted);
  auto oldzero=cmd(4,1.1,0,0);assert(!g.receive(oldzero,1.15,10.15).accepted);assert(!g.active());
  auto bad=cmd(6,1.1);bad.expires+=.01;assert(!g.receive(bad,1.16,10.16).accepted);
  bad=cmd(7,1.1);bad.v=std::numeric_limits<double>::quiet_NaN();assert(!g.receive(bad,1.16,10.16).accepted);
  assert(g.receive(cmd(8,1.1),1.16,10.16).accepted);assert(!g.tick(1.17,10.261).accepted); // steady TTL
  assert(g.receive(cmd(9,1.2),1.22,10.27).accepted);
  assert(!g.tick(.5,10.28).accepted); // reset
  assert(!g.receive(cmd(10,.5),.52,10.29).accepted);
  auto rearm=cmd(11,.5,0,0);rearm.epoch=1;assert(g.receive(rearm,.51,10.30).accepted);
  auto fresh=cmd(12,.5);fresh.epoch=1;fresh.published_steady=10.30;assert(g.receive(fresh,.52,10.31).accepted);
  assert(!g.tick(.53,10.6).accepted); // pause/long scheduling gap
  auto start_new=cmd(1,.53,0,0);start_new.session=200;assert(g.receive(start_new,.54,10.61).accepted);
  auto stale=cmd(13,.53);stale.epoch=1;assert(!g.receive(stale,.55,10.62).accepted);
  auto retired_zero=cmd(14,.53,0,0);retired_zero.epoch=2;assert(!g.receive(retired_zero,.55,10.62).accepted);
  auto late=cmd(2,.53);late.session=200;late.published_steady=10.50;
  assert(!g.receive(late,.55,10.62).accepted); // ROS time fresh, transport too old
  LeaseGate step; step.tick(2.,20.);
  auto stop=cmd(1,2.,0.,0.); stop.published_steady=20.;
  assert(step.receive(stop,2.,20.).accepted);
  auto moving=cmd(2,2.); moving.published_steady=20.01;
  assert(step.receive(moving,2.02,20.02).accepted);
  assert(!step.tick(2.0995,20.09,0.001).accepted); // next step crosses expiry
  LeaseGate rounded; rounded.tick(2.,20.);
  assert(rounded.receive(stop,2.,20.).accepted);
  assert(rounded.receive(moving,2.02,20.02).accepted);
  assert(!rounded.tick(2.099,20.09,0.001).accepted); // floating-point boundary
}
