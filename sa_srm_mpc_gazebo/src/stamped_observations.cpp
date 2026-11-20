// Ground-truth positions sampled and stamped in the same Gazebo world update.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <cmath>
#include <regex>
#include <string>
#include <vector>

namespace gazebo {
class StampedObservations : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
    world_ = world;
    node_ = gazebo_ros::Node::Get(sdf);
    const auto rate = sdf->Get<double>("update_rate", 50.0).first;
    if (!std::isfinite(rate) || rate <= 0) throw std::runtime_error("invalid observation rate");
    period_ = 1.0 / rate;
    if (!sdf->HasElement("model_name")) throw std::runtime_error("at least one observation model is required");
    auto element = sdf->GetElement("model_name");
    while (element) {
      const auto name = element->Get<std::string>();
      if (!std::regex_match(name, std::regex("[A-Za-z][A-Za-z0-9_]*")))
        throw std::runtime_error("invalid observation model name");
      names_.push_back(name);
      publishers_.push_back(node_->create_publisher<geometry_msgs::msg::PoseStamped>(
          "/sa_srm_mpc/observations/" + name, rclcpp::QoS(10)));
      element = element->GetNextElement("model_name");
    }
    connection_ = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info) { Update(info); });
  }

 private:
  void Update(const common::UpdateInfo &info) {
    const double now = info.simTime.Double();
    if (now < last_) last_ = -1.;
    if (last_ >= 0 && now - last_ + 1e-12 < period_) return;
    last_ = now;
    for (size_t i = 0; i < names_.size(); ++i) {
      const auto model = world_->ModelByName(names_[i]);
      if (!model) continue;
      const auto pose = model->WorldPose();
      geometry_msgs::msg::PoseStamped msg;
      msg.header.stamp.sec = static_cast<int32_t>(info.simTime.sec);
      msg.header.stamp.nanosec = static_cast<uint32_t>(info.simTime.nsec);
      msg.header.frame_id = "world";
      msg.pose.position.x = pose.Pos().X();
      msg.pose.position.y = pose.Pos().Y();
      msg.pose.position.z = pose.Pos().Z();
      msg.pose.orientation.w = 1.;
      publishers_[i]->publish(msg);
    }
  }
  physics::WorldPtr world_;
  gazebo_ros::Node::SharedPtr node_;
  event::ConnectionPtr connection_;
  std::vector<std::string> names_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> publishers_;
  double period_{.02};
  double last_{-1.};
};
GZ_REGISTER_WORLD_PLUGIN(StampedObservations)
}  // namespace gazebo
