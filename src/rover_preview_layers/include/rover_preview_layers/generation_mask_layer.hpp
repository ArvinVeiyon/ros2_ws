// Exclusion mask layer for the route preview costmap. Replaces nav2 StaticLayer for
// /preview/exclusion_mask so the costmap KNOWS which mask generation it applied.
//
// Same combine rule as the StaticLayer config it replaces (use_maximum, trinary,
// lethal_cost_threshold 100): a mask cell >= 100 makes the master cell LETHAL (over
// unknown too); -1 leaves it alone. Mask cells are looked up per master cell centre, so
// a rolling window and any mask resolution work.
//
// A new mask is swapped in at the start of an update (updateBounds); the generation it
// carries is reported, by CertifyLayer, only for updates whose updateCosts wrote it.
#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rover_preview_msgs/msg/exclusion_mask.hpp"

namespace rover_preview_layers
{

struct MaskIdentity
{
  std::string generation;     // '' = nothing written in this update
  std::string request_id;
  uint64_t epoch{0};
  std::string session_id;
};

class GenerationMaskLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override {}
  bool isClearable() override {return false;}   // a costmap clear must not drop the mask

  // What the LAST updateCosts wrote. Called by CertifyLayer from the same update thread.
  MaskIdentity written() const {return written_;}

private:
  using Mask = rover_preview_msgs::msg::ExclusionMask;
  void onMask(Mask::ConstSharedPtr msg);
  static void extent(const Mask & m, double * x0, double * y0, double * x1, double * y1);

  rclcpp::Subscription<Mask>::SharedPtr sub_;
  std::mutex mutex_;
  Mask::ConstSharedPtr pending_;     // from the subscription thread
  Mask::ConstSharedPtr active_;      // update thread only
  bool touch_old_{false};            // replaced mask: its old extent must be redrawn once
  double old_x0_{0}, old_y0_{0}, old_x1_{0}, old_y1_{0};
  MaskIdentity written_;
};

}  // namespace rover_preview_layers
