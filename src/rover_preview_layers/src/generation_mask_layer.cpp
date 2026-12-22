#include "rover_preview_layers/generation_mask_layer.hpp"

#include <algorithm>
#include <cmath>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace rover_preview_layers
{

void GenerationMaskLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("GenerationMaskLayer: node expired");
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("mask_topic", rclcpp::ParameterValue(std::string("/preview/exclusion_mask")));
  node->get_parameter(name_ + ".enabled", enabled_);
  std::string topic;
  node->get_parameter(name_ + ".mask_topic", topic);
  // Latched like the StaticLayer it replaces: a costmap (re)started after the mask still
  // gets it. Stale latched masks are harmless here -- the consumer only accepts a
  // CertifiedCostmap whose generation is the one IT just published.
  sub_ = node->create_subscription<Mask>(
    topic, rclcpp::QoS(1).reliable().transient_local(),
    std::bind(&GenerationMaskLayer::onMask, this, std::placeholders::_1));
  current_ = true;
  RCLCPP_INFO(logger_, "%s: exclusion masks with generation from %s", name_.c_str(), topic.c_str());
}

void GenerationMaskLayer::onMask(Mask::ConstSharedPtr msg)
{
  const auto & i = msg->grid.info;
  if (i.width == 0 || i.height == 0 || !(i.resolution > 0.0) ||
    msg->grid.data.size() != static_cast<size_t>(i.width) * i.height || msg->generation.empty())
  {
    RCLCPP_ERROR(logger_, "%s: rejected malformed mask (generation '%s')",
      name_.c_str(), msg->generation.c_str());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  pending_ = msg;
}

void GenerationMaskLayer::extent(const Mask & m, double * x0, double * y0, double * x1, double * y1)
{
  const auto & i = m.grid.info;
  *x0 = i.origin.position.x;
  *y0 = i.origin.position.y;
  *x1 = *x0 + i.width * i.resolution;
  *y1 = *y0 + i.height * i.resolution;
}

void GenerationMaskLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_) {
      if (active_) {
        extent(*active_, &old_x0_, &old_y0_, &old_x1_, &old_y1_);
        touch_old_ = true;
      }
      active_ = pending_;
      pending_.reset();
    }
  }
  if (!enabled_ || !active_) {
    return;
  }
  // Every update: the mask is redrawn whole (the master is reset inside the bounds), and
  // a replaced mask's old area once, so removed exclusions really go.
  double x0, y0, x1, y1;
  extent(*active_, &x0, &y0, &x1, &y1);
  if (touch_old_) {
    x0 = std::min(x0, old_x0_);
    y0 = std::min(y0, old_y0_);
    x1 = std::max(x1, old_x1_);
    y1 = std::max(y1, old_y1_);
    touch_old_ = false;
  }
  *min_x = std::min(*min_x, x0);
  *min_y = std::min(*min_y, y0);
  *max_x = std::max(*max_x, x1);
  *max_y = std::max(*max_y, y1);
}

void GenerationMaskLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  written_ = MaskIdentity{};
  if (!enabled_ || !active_) {
    return;
  }
  const auto & g = active_->grid;
  const double ox = g.info.origin.position.x, oy = g.info.origin.position.y;
  const double res = g.info.resolution;
  const int w = static_cast<int>(g.info.width), h = static_cast<int>(g.info.height);
  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double wx, wy;
      master.mapToWorld(i, j, wx, wy);
      const int mi = static_cast<int>(std::floor((wx - ox) / res));
      const int mj = static_cast<int>(std::floor((wy - oy) / res));
      if (mi < 0 || mj < 0 || mi >= w || mj >= h) {
        continue;
      }
      if (g.data[static_cast<size_t>(mj) * w + mi] >= 100) {
        // LETHAL beats everything incl. NO_INFORMATION: max-combine as StaticLayer use_maximum
        master.setCost(i, j, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  written_ = MaskIdentity{active_->generation, active_->request_id, active_->epoch,
    active_->session_id};
}

}  // namespace rover_preview_layers

PLUGINLIB_EXPORT_CLASS(rover_preview_layers::GenerationMaskLayer, nav2_costmap_2d::Layer)
