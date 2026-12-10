#pragma once
#include <chrono>
#include <mutex>
#include <string>
#include <QJsonObject>
#include <OgreMaterial.h>
#include <OgreTexture.h>
#include <rviz_common/display.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/ros_topic_property.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
namespace Ogre {class Overlay; class OverlayContainer;}
namespace sa_srm_mpc_rviz {
class CostHUD : public rviz_common::Display {
  Q_OBJECT
public:
  CostHUD();
  ~CostHUD() override;
  void update(float wall_dt, float ros_dt) override;
  void reset() override;
protected:
  void onInitialize() override;
  void onEnable() override;
  void onDisable() override;
private:
  void subscribe();
  void paint(const QJsonObject & data, bool fresh, bool received, int width);
  rviz_common::properties::RosTopicProperty * topic_;
  rviz_common::properties::IntProperty * width_;
  rviz_common::properties::IntProperty * right_;
  rviz_common::properties::IntProperty * top_;
  rviz_common::properties::FloatProperty * timeout_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  std::mutex mutex_;
  QJsonObject data_;
  std::chrono::steady_clock::time_point receipt_;
  uint64_t revision_ = 0, painted_revision_ = 0;
  bool received_ = false, last_fresh_ = false, dirty_ = true;
  int painted_width_ = 0;
  std::string name_;
  Ogre::Overlay * overlay_ = nullptr;
  Ogre::OverlayContainer * panel_ = nullptr;
  Ogre::TexturePtr texture_;
  Ogre::MaterialPtr material_;
};
}
