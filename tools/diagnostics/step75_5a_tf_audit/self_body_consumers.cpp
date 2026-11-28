// Check the installed Karto occupancy and laser projection paths without ROS or hardware startup.
#include <iostream>
#include <limits>
#include <stdexcept>

#include <karto_sdk/Karto.h>
#include <laser_geometry/laser_geometry.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/buffer_core.hpp>

class GridProbe : public karto::OccupancyGrid
{
public:
  explicit GridProbe(karto::LocalizedRangeScan & scan)
  : karto::OccupancyGrid(301, 201, {-0.2, -1.0}, 0.01)
  {
    CreateFromScans({&scan});
  }

  auto passes(double x, double y)
  {
    auto * counts = GetCellPassCounts();
    const auto cell = counts->WorldToGrid({x, y});
    if (!counts->IsValidGridIndex(cell)) {
      throw std::runtime_error("Fixture cell outside Karto grid");
    }
    return counts->GetValue(cell);
  }
};

int main()
{
  try {
    const karto::Name name("sie_self_body_fixture");
    karto::Dataset dataset;
    auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(
      karto::LaserRangeFinder_Custom, name);
    laser->SetMinimumRange(0.05);
    laser->SetMaximumRange(5.0);
    laser->SetRangeThreshold(4.0);
    laser->SetMinimumAngle(-0.5);
    laser->SetMaximumAngle(0.5);
    laser->SetAngularResolution(0.5);
    dataset.Add(laser);

    const auto nan = std::numeric_limits<float>::quiet_NaN();
    karto::LocalizedRangeScan raw(name, {2.0, 0.22, 2.0});
    karto::LocalizedRangeScan masked(name, {2.0, nan, 2.0});
    GridProbe raw_grid(raw);
    GridProbe filtered_grid(masked);
    if (raw_grid.passes(0.12, 0.0) == 0 || raw_grid.passes(0.22, 0.0) == 0 ||
      filtered_grid.passes(0.12, 0.0) != 0 || filtered_grid.passes(0.22, 0.0) != 0 ||
      filtered_grid.passes(0.5, 0.0) != 0 ||
      filtered_grid.passes(0.88, 0.48) == 0)
    {
      throw std::runtime_error("Karto mask changed ray or control behavior unexpectedly");
    }

    sensor_msgs::msg::LaserScan scan;
    scan.header.frame_id = "ld19_sensor";
    scan.angle_min = -0.5F;
    scan.angle_max = 0.5F;
    scan.angle_increment = 0.5F;
    scan.range_min = 0.05F;
    scan.range_max = 5.0F;
    scan.ranges = {2.0F, nan, 2.0F};
    sensor_msgs::msg::PointCloud2 hit_cloud;
    laser_geometry::LaserProjection projector;
    tf2::BufferCore transforms;
    projector.transformLaserScanToPointCloud(scan.header.frame_id, scan, hit_cloud, transforms, -1.0,
      laser_geometry::channel_option::Index);
    sensor_msgs::PointCloud2ConstIterator<int> index(hit_cloud, "index");
    if (hit_cloud.width != 2 || *index != 0 || *(++index) != 2) {
      throw std::runtime_error("Laser projection emitted the masked beam or changed valid indices");
    }
    std::cout << "PASS: installed Karto produces no trace for the masked ray; "
              << "laser_geometry returns only beam indices 0 and 2\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "SELF_BODY_CONSUMER_FIXTURE_REFUSED: " << error.what() << '\n';
    return 1;
  }
}
