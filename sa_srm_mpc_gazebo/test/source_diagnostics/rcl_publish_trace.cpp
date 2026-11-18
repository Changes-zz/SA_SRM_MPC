// Test-only interposition: log entry/return of selected ROS publishes in gzserver.
#include <dlfcn.h>
#include <time.h>
#include <sys/syscall.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <mutex>
using Publish = int (*)(const void*, const void*, void*);
using Topic = const char* (*)(const void*);
static std::once_flag once;
static Publish real_publish;
static Topic topic_name;
static int fd = -1;
static void init() {
  real_publish = reinterpret_cast<Publish>(dlsym(RTLD_NEXT, "rcl_publish"));
  topic_name = reinterpret_cast<Topic>(dlsym(RTLD_DEFAULT, "rcl_publisher_get_topic_name"));
  char exe[512]{}; auto n = readlink("/proc/self/exe", exe, sizeof(exe)-1);
  const char *path = std::getenv("R1_RCL_TRACE");
  if (n > 0 && strstr(exe, "gzserver") && path)
    fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
}
static void logline(const char *phase, const char *topic, int result) {
  timespec ts{}; clock_gettime(CLOCK_MONOTONIC, &ts);
  char buf[512]; int n = snprintf(buf, sizeof(buf),
    "{\"steady\":%.9f,\"tid\":%ld,\"phase\":\"%s\",\"topic\":\"%s\",\"result\":%d}\n",
    ts.tv_sec + ts.tv_nsec*1e-9, syscall(SYS_gettid), phase, topic, result);
  if (n > 0 && static_cast<size_t>(n) < sizeof(buf)) (void)!write(fd, buf, n);
}
extern "C" int rcl_publish(const void *publisher, const void *message, void *allocation) {
  std::call_once(once, init);
  if (!real_publish) return 1;
  const char *name = topic_name ? topic_name(publisher) : nullptr;
  const bool selected = fd >= 0 && name && (!strcmp(name,"/clock") || !strcmp(name,"/ground_truth/odom") || !strcmp(name,"/sa_srm_mpc/lease_events"));
  if (selected) logline("enter", name, 0);
  int result = real_publish(publisher, message, allocation);
  if (selected) logline("return", name, result);
  return result;
}
