#include "rover_preview_layers/certify_layer.hpp"

#include <random>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rover_preview_layers/generation_mask_layer.hpp"

namespace rover_preview_layers
{

void CertifyLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("CertifyLayer: node expired");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/preview/certified_costmap")));
  node->get_parameter(name_ + ".enabled", enabled_);
  std::string topic;
  node->get_parameter(name_ + ".topic", topic);
  // VOLATILE: a late joiner must never get an old update replayed (Codex 12-23).
  pub_ = node->create_publisher<rover_preview_msgs::msg::CertifiedCostmap>(
    topic, rclcpp::QoS(1).reliable());
  std::random_device rd;
  char buf[17];
  snprintf(buf, sizeof(buf), "%08x%08x", rd(), rd());
  instance_ = buf;
  // Same translation as nav2_costmap_2d::Costmap2DPublisher, so the grid reads like
  // /preview/global_costmap/costmap.
  table_[nav2_costmap_2d::FREE_SPACE] = 0;
  table_[nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE] = 99;
  table_[nav2_costmap_2d::LETHAL_OBSTACLE] = 100;
  table_[nav2_costmap_2d::NO_INFORMATION] = -1;
  for (int i = 1; i < 253; ++i) {
    table_[i] = static_cast<int8_t>(1 + (97 * (i - 1)) / 251);
  }
  current_ = true;
  RCLCPP_INFO(logger_, "%s: certified costmap on %s, instance %s", name_.c_str(), topic.c_str(),
    instance_.c_str());
}

void CertifyLayer::updateCosts(nav2_costmap_2d::Costmap2D & master, int, int, int, int)
{
  if (!enabled_ || !pub_->is_activated()) {
    return;
  }
  // The mask layer of THIS costmap, and what it wrote in THIS update.
  MaskIdentity id;
  for (auto & p : *layered_costmap_->getPlugins()) {
    if (auto m = std::dynamic_pointer_cast<GenerationMaskLayer>(p)) {
      id = m->written();
      break;
    }
  }
  auto msg = std::make_unique<rover_preview_msgs::msg::CertifiedCostmap>();
  msg->header.stamp = clock_->now();
  msg->header.frame_id = layered_costmap_->getGlobalFrameID();
  msg->instance = instance_;
  msg->seq = ++seq_;
  msg->generation = id.generation;
  msg->request_id = id.request_id;
  msg->epoch = id.epoch;
  msg->session_id = id.session_id;
  auto & g = msg->grid;
  g.header = msg->header;
  g.info.map_load_time = msg->header.stamp;
  g.info.resolution = master.getResolution();
  g.info.width = master.getSizeInCellsX();
  g.info.height = master.getSizeInCellsY();
  g.info.origin.position.x = master.getOriginX();
  g.info.origin.position.y = master.getOriginY();
  g.info.origin.orientation.w = 1.0;
  const unsigned char * c = master.getCharMap();
  const size_t n = static_cast<size_t>(g.info.width) * g.info.height;
  g.data.resize(n);
  for (size_t k = 0; k < n; ++k) {
    g.data[k] = table_[c[k]];
  }
  pub_->publish(std::move(msg));
}

}  // namespace rover_preview_layers

PLUGINLIB_EXPORT_CLASS(rover_preview_layers::CertifyLayer, nav2_costmap_2d::Layer)
