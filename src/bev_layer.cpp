#include "MPPI_Ackerman/bev_layer.hpp"
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(MPPI_Ackerman::BevLayer, nav2_costmap_2d::Layer)

namespace MPPI_Ackerman
{

BevLayer::BevLayer() {}

void BevLayer::onInitialize() {}

void BevLayer::updateBounds(
  double, double, double,
  double *, double *,
  double *, double *) {}

void BevLayer::updateCosts(
  nav2_costmap_2d::Costmap2D &,
  int, int, int, int) {}

}  // namespace MPPI_Ackerman
