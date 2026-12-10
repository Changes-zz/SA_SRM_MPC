// Standalone Gazebo transport subscriber, independent of ROS/DDS.
#include <gazebo/gazebo_client.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo/msgs/msgs.hh>
#include <time.h>
#include <unistd.h>
#include <atomic>
#include <csignal>
#include <cstdio>
static std::atomic<bool> stop{false};
static void halt(int) { stop.store(true); }
static void on_stats(ConstWorldStatisticsPtr &msg) {
  timespec ts{};clock_gettime(CLOCK_MONOTONIC,&ts);
  std::printf("{\"steady\":%.9f,\"sim\":%.9f,\"paused\":%s}\n", ts.tv_sec+ts.tv_nsec*1e-9,
       msg->sim_time().sec()+msg->sim_time().nsec()*1e-9,msg->paused()?"true":"false");
  std::fflush(stdout);
}
int main(int argc, char **argv) {
  std::signal(SIGINT,halt);std::signal(SIGTERM,halt);
  gazebo::client::setup(argc,argv);
  gazebo::transport::NodePtr node(new gazebo::transport::Node());node->Init();
  gazebo::transport::SubscriberPtr sub=node->Subscribe("/gazebo/default/world_stats",on_stats);
  while(!stop.load()) usleep(50000);
  sub.reset();node.reset();gazebo::client::shutdown();return 0;
}
