#include "detour_clearance.hpp"
#include "nav2_costmap_2d/obstacle_layer.hpp"
#include "pluginlib/class_list_macros.hpp"
#include <mutex>

namespace edubot
{
class DetourObstacleLayer : public nav2_costmap_2d::ObstacleLayer
{
public:
  void onInitialize() override
  {
    ObstacleLayer::onInitialize();
    declareParameter("planning_clearance", rclcpp::ParameterValue(0.0));
    node_.lock()->get_parameter(name_ + ".planning_clearance", clearance_);
  }

  void matchSize() override
  {
    ObstacleLayer::matchSize();
    seeds_.assign(static_cast<size_t>(getSizeInCellsX()) * getSizeInCellsY(), 0);
  }

  void updateBounds(double x, double y, double yaw, double * xmin, double * ymin,
    double * xmax, double * ymax) override
  {
    ObstacleLayer::updateBounds(x, y, yaw, xmin, ymin, xmax, ymax);
    robot_x_ = x;
    robot_y_ = y;
    if (!enabled_) {return;}
    const double pad = clearance_ + 2 * getResolution();
    // Include the vicinity of the robot as its escape direction changes.
    *xmin = std::min(*xmin, x-pad) - pad;
    *ymin = std::min(*ymin, y-pad) - pad;
    *xmax = std::max(*xmax, x+pad) + pad;
    *ymax = std::max(*ymax, y+pad) + pad;
  }

  void updateCosts(nav2_costmap_2d::Costmap2D & master, int x0, int y0, int x1, int y1) override
  {
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*getMutex());
    if (!enabled_) {return;}
    const int width = master.getSizeInCellsX();
    const int height = master.getSizeInCellsY();
    seeds_.resize(static_cast<size_t>(width) * height);
    updateSeeds(seeds_, getCharMap(), master.getCharMap(), width, x0, y0, x1, y1);
    ObstacleLayer::updateCosts(master, x0, y0, x1, y1);
    const double resolution = master.getResolution();
    applyClearance(master.getCharMap(), getCharMap(), seeds_, width, height, x0, y0, x1, y1,
      clearance_/resolution, (robot_x_-master.getOriginX())/resolution-0.5,
      (robot_y_-master.getOriginY())/resolution-0.5);
  }

private:
  double clearance_{0.0}, robot_x_{0.0}, robot_y_{0.0};
  std::vector<unsigned char> seeds_;
};
}
PLUGINLIB_EXPORT_CLASS(edubot::DetourObstacleLayer, nav2_costmap_2d::Layer)
