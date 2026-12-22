// Last plugin of the preview costmap (AFTER inflation; the preview config has no costmap
// filters, so the master grid is final here). Each update it publishes the whole master
// grid TOGETHER WITH the mask generation GenerationMaskLayer wrote in this same update,
// an update sequence number and a per-process instance id: one CertifiedCostmap message
// = one update, so a consumer never has to infer the generation from timing.
// Writes nothing to the costmap.
#pragma once

#include <array>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_preview_msgs/msg/certified_costmap.hpp"

namespace rover_preview_layers
{

class CertifyLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(
    double, double, double, double *, double *, double *, double *) override {}
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override {}
  bool isClearable() override {return false;}
  void activate() override {pub_->on_activate();}
  void deactivate() override {pub_->on_deactivate();}

private:
  rclcpp_lifecycle::LifecyclePublisher<rover_preview_msgs::msg::CertifiedCostmap>::SharedPtr pub_;
  std::string instance_;
  uint64_t seq_{0};
  std::array<int8_t, 256> table_{};
};

}  // namespace rover_preview_layers
