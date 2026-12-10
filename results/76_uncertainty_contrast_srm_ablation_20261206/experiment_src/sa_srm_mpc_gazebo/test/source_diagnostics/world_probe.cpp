// Test-only instrumentation of Gazebo's physics update callback; no control output.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <time.h>
#include <fcntl.h>
#include <sys/syscall.h>
#include <unistd.h>
#include <cstdlib>
#include <cstdio>
#include <memory>
namespace gazebo {
class R1WorldProbe : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr) override {
    world_ = world;
    const char *path = std::getenv("R1_WORLD_TRACE");
    if (!path) return;
    fd_ = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd_ < 0) return;
    connection_ = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo &) { Update(); });
  }
  ~R1WorldProbe() override { connection_.reset(); if (fd_ >= 0) close(fd_); }
 private:
  void Update() {
    timespec ts{}; clock_gettime(CLOCK_MONOTONIC, &ts);
    double now = ts.tv_sec + ts.tv_nsec * 1e-9;
    if (now - last_ < .01) return;
    last_ = now;
    char buf[256]; const auto sim = world_->SimTime();
    int n = snprintf(buf, sizeof(buf), "{\"steady\":%.9f,\"sim\":%.9f,\"tid\":%ld,\"iterations\":%lu,\"paused\":%s}\n", now, sim.Double(), syscall(SYS_gettid),
      static_cast<unsigned long>(world_->Iterations()), world_->IsPaused()?"true":"false");
    if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) (void)!write(fd_, buf, n);
  }
  physics::WorldPtr world_; event::ConnectionPtr connection_; int fd_ = -1; double last_ = 0.;
};
GZ_REGISTER_WORLD_PLUGIN(R1WorldProbe)
}
