#include "sa_srm_mpc_rviz/cost_hud_display.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <QFont>
#include <QImage>
#include <QJsonDocument>
#include <QJsonArray>
#include <QPainter>
#include <OgreHardwarePixelBuffer.h>
#include <OgreMaterialManager.h>
#include <OgrePass.h>
#include <OgreTechnique.h>
#include <OgreTextureManager.h>
#include <Overlay/OgreOverlay.h>
#include <Overlay/OgreOverlayContainer.h>
#include <Overlay/OgreOverlayManager.h>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_manager.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_window.hpp>
#include <rviz_rendering/render_system.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace sa_srm_mpc_rviz {
namespace {
constexpr int W = 1000, H = 300;
const char * keys[] = {"goal", "control", "risk", "slack", "total"};
const char * labels[] = {"GOAL (RAW)", "CONTROL", "WEIGHTED RISK", "SLACK", "TOTAL"};
const QColor colors[] = {QColor("#aae870"), QColor("#ccd2e0"), QColor("#6de0ff"), QColor("#ffaf64"), QColor("#ffffff")};
QString number(double v) {return std::abs(v) >= 10000 ? QString::number(v, 'g', 4) : QString::number(v, 'f', 3);}
bool valid(const QJsonObject & d) {
  if (d.value("schema").toInt() != 1 || !d.value("valid").toBool() ||
      !d.value("accepted").isBool()) return false;
  for (const auto & k : {"N", "dt", "T", "stamp", "speed", "solve_ms"})
    if (!d.value(k).isDouble() || !std::isfinite(d.value(k).toDouble())) return false;
  double n = d.value("N").toDouble(), dt = d.value("dt").toDouble();
  if (n < 1 || n > 1000 || n != std::floor(n) || dt <= 0 || d.value("stamp").toDouble() < 0 ||
      d.value("solve_ms").toDouble() < 0) return false;
  if (d.contains("dt_schedule")) {
    auto steps = d.value("dt_schedule").toArray();
    if (steps.size() != int(n)) return false;
    double duration = 0.;
    for (int i=0; i<steps.size(); ++i) {
      double h = steps[i].toDouble(-1.);
      if (!std::isfinite(h) || h <= 0 || (i<3 && std::abs(h-dt)>1e-12)) return false;
      duration += h;
    }
    if (std::abs(d.value("T").toDouble()-duration)>1e-8) return false;
  } else if (std::abs(d.value("T").toDouble()-n*dt)>1e-8) return false;
  const auto raw = d.value("raw").toObject();
  double sum = 0;
  for (int i = 0; i < 5; ++i) {
    auto v = raw.value(keys[i]);
    if (!v.isDouble() || !std::isfinite(v.toDouble()) || v.toDouble() < 0) return false;
    if (i < 4) sum += v.toDouble();
  }
  return std::abs(sum-raw.value("total").toDouble()) <= 1e-8*std::max(1., sum);
}
}
CostHUD::CostHUD() {
  topic_ = new rviz_common::properties::RosTopicProperty("Topic", "/sa_srm_mpc/cost_hud", "std_msgs/msg/String", "Read-only MPC cost telemetry", this);
  width_ = new rviz_common::properties::IntProperty("Width", 900, "Width in screen pixels; shrinks to fit the viewport", this);
  width_->setMin(400); width_->setMax(2000);
  left_ = new rviz_common::properties::IntProperty("Left", 12, "Left screen margin in pixels", this); left_->setMin(0);
  top_ = new rviz_common::properties::IntProperty("Top", 12, "Top screen margin in pixels", this); top_->setMin(0);
  timeout_ = new rviz_common::properties::FloatProperty("Stale timeout", .5, "Clear numbers after this many wall seconds without telemetry", this);
  timeout_->setMin(.1); timeout_->setMax(10.);
  connect(topic_, &rviz_common::properties::Property::changed, this, [this]() {if (context_ && isEnabled()) subscribe();});
  for (auto p : {width_, left_, top_}) connect(p, &rviz_common::properties::Property::changed, this, [this]() {dirty_ = true;});
}
void CostHUD::onInitialize() {
  static std::atomic<unsigned> serial{0};
  name_ = "MpcCostHud_"+std::to_string(serial++);
  rviz_rendering::RenderSystem::get()->prepareOverlays(scene_manager_);
  auto & manager = Ogre::OverlayManager::getSingleton();
  overlay_ = manager.create(name_); overlay_->setZOrder(500);
  panel_ = static_cast<Ogre::OverlayContainer *>(manager.createOverlayElement("Panel", name_+"Panel"));
  panel_->setMetricsMode(Ogre::GMM_PIXELS);
  overlay_->add2D(panel_);
  texture_ = Ogre::TextureManager::getSingleton().createManual(name_+"Texture", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME,
    Ogre::TEX_TYPE_2D, W, H, 0, Ogre::PF_A8R8G8B8, Ogre::TU_DYNAMIC_WRITE_ONLY_DISCARDABLE);
  material_ = Ogre::MaterialManager::getSingleton().create(name_+"Material", Ogre::ResourceGroupManager::DEFAULT_RESOURCE_GROUP_NAME);
  auto pass = material_->getTechnique(0)->getPass(0);
  pass->setLightingEnabled(false); pass->setDepthCheckEnabled(false); pass->setDepthWriteEnabled(false);
  pass->setSceneBlending(Ogre::SBT_TRANSPARENT_ALPHA);
  pass->createTextureUnitState(texture_->getName())->setTextureFiltering(Ogre::TFO_BILINEAR);
  panel_->setMaterialName(material_->getName());
  topic_->initialize(context_->getRosNodeAbstraction());
}
CostHUD::~CostHUD() {
  subscription_.reset();
  if (overlay_) {
    overlay_->hide(); overlay_->remove2D(panel_);
    auto & m = Ogre::OverlayManager::getSingleton();
    m.destroyOverlayElement(panel_); m.destroy(overlay_);
  }
  if (material_) Ogre::MaterialManager::getSingleton().remove(material_->getName());
  if (texture_) Ogre::TextureManager::getSingleton().remove(texture_->getName());
}
void CostHUD::subscribe() {
  subscription_.reset();
  reset();
  auto abstraction = context_->getRosNodeAbstraction().lock();
  if (!abstraction || topic_->isEmpty()) return;
  try {
    subscription_ = abstraction->get_raw_node()->create_subscription<std_msgs::msg::String>(topic_->getTopicStd(), rclcpp::QoS(1).best_effort(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        QJsonObject next;
        if (msg->data.size() <= 8192) next = QJsonDocument::fromJson(QByteArray::fromStdString(msg->data)).object();
        std::lock_guard<std::mutex> lock(mutex_);
        data_ = next; receipt_ = std::chrono::steady_clock::now(); received_ = true; ++revision_;
      });
  } catch (const std::exception & e) {setStatus(rviz_common::properties::StatusProperty::Error, "HUD", e.what());}
}
void CostHUD::onEnable() {subscribe(); if (overlay_) overlay_->show(); dirty_ = true;}
void CostHUD::onDisable() {subscription_.reset(); if (overlay_) overlay_->hide(); reset();}
void CostHUD::reset() {
  Display::reset();
  std::lock_guard<std::mutex> lock(mutex_);
  data_ = {}; received_ = false; ++revision_; dirty_ = true;
}
void CostHUD::update(float, float) {
  if (!overlay_ || !isEnabled()) return;
  QJsonObject d; bool received, fresh; uint64_t revision;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    d = data_; received = received_; revision = revision_;
    fresh = received && std::chrono::duration<double>(std::chrono::steady_clock::now()-receipt_).count() <= timeout_->getFloat();
  }
  auto window = context_->getViewManager()->getRenderPanel()->getRenderWindow();
  int available = window->width()-left_->getInt()-12;
  // Also fit short viewports; never write numbers beyond the overlay rectangle.
  available = std::min(available, int((window->height()-top_->getInt()-12)*double(W)/H));
  if (available < 100) {overlay_->hide(); return;}
  overlay_->show();
  int width = std::min(width_->getInt(), available);
  if (dirty_ || revision != painted_revision_ || fresh != last_fresh_ || width != painted_width_) {
    paint(d, fresh, received, width);
    painted_revision_ = revision; last_fresh_ = fresh; painted_width_ = width; dirty_ = false;
    context_->queueRender();
  }
}
void CostHUD::paint(const QJsonObject & d, bool fresh, bool received, int width) {
  bool good = fresh && valid(d);
  QImage image(W, H, QImage::Format_ARGB32); image.fill(QColor(12, 20, 32, 235));
  QPainter p(&image); p.setRenderHint(QPainter::TextAntialiasing);
  auto text = [&](int x, int y, const QString & s, int size, QColor color = Qt::white) {
    QFont font("DejaVu Sans Mono"); font.setPixelSize(size); p.setFont(font); p.setPen(color); p.drawText(x, y, s);
  };
  QString title = "MPC COST HUD";
  if (good) {
    title += QString(" | T=%1s N=%2").arg(d["T"].toDouble(),0,'f',2).arg(d["N"].toInt());
    title += d.contains("dt_schedule") ? " | 8x.10 + 12x.20 s" : QString(" | dt=%1s").arg(d["dt"].toDouble(),0,'f',2);
  }
  text(18, 32, title, 25);
  if (good) {
    text(18, 67, QString("t_sim=%1s   v=%2 m/s   solve=%3 ms").arg(d["stamp"].toDouble(),0,'f',2)
      .arg(d["speed"].toDouble(),0,'f',3).arg(d["solve_ms"].toDouble(),0,'f',1), 24,
      d["solve_ms"].toDouble() > 100 ? QColor("#ff6464") : Qt::white);
    text(18, 96, QString("Latest result: %1 | plan %2").arg(d["accepted"].toBool() ? "ACCEPTED" : "REJECTED").arg(d["plan_id"].toInt()), 19, QColor("#ccd2e0"));
  } else {
    text(18, 67, !received ? "WAITING FOR TELEMETRY" : !fresh ? "STALE - NO LIVE DATA" : "INVALID DATA - COSTS CLEARED", 23, QColor("#ffaf64"));
    text(18, 96, "Read-only display | no control commands", 19, QColor("#ccd2e0"));
  }
  auto raw = d["raw"].toObject();
  for (int i=0; i<5; ++i) {
    int x = 18+i*196;
    text(x, 134, labels[i], 20, colors[i]);
    text(x, 170, good ? number(raw[keys[i]].toDouble()) : "--", 27, colors[i]);
    text(x, 207, good ? "/N "+number(raw[keys[i]].toDouble()/d["N"].toDouble()) : "/N --", 22, colors[i]);
  }
  double total = raw["total"].toDouble();
  if (good && total > 0) {
    double x = 18; QString shares;
    const char * names[] = {"Goal", "Control", "Risk", "Slack"};
    for (int i=0; i<4; ++i) {
      double fraction = raw[keys[i]].toDouble()/total;
      p.fillRect(QRectF(x, 229, 964*fraction, 17), colors[i]); x += 964*fraction;
      shares += QString("%1 %2%  ").arg(names[i]).arg(100*fraction,0,'f',1);
    }
    text(18, 278, shares, 20);
  } else text(18, 278, good ? "All cost terms are zero" : "Raw objective terms and per-step /N", 20, QColor("#ccd2e0"));
  p.end();
  texture_->getBuffer()->blitFromMemory(Ogre::PixelBox(W,H,1,Ogre::PF_A8R8G8B8,image.bits()));
  panel_->setPosition(left_->getInt(), top_->getInt()); panel_->setDimensions(width, width*double(H)/W);
  setStatus(good ? rviz_common::properties::StatusProperty::Ok : rviz_common::properties::StatusProperty::Warn,
    "HUD", good ? "Live telemetry" : !received ? "Waiting" : !fresh ? "Stale" : "Invalid telemetry");
}
}
PLUGINLIB_EXPORT_CLASS(sa_srm_mpc_rviz::CostHUD, rviz_common::Display)
