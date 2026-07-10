#ifndef MPPI_ACKERMAN__BEV_LAYER_HPP_
#define MPPI_ACKERMAN__BEV_LAYER_HPP_

#include <nav2_costmap_2d/layer.hpp>

namespace MPPI_Ackerman
{

class BevLayer : public nav2_costmap_2d::Layer
{
public:
  BevLayer();
  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void reset() override {}
  bool isClearable() override { return true; }
};

}  // namespace MPPI_Ackerman

#endif
