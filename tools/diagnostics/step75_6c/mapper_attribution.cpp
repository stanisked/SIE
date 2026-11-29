// Read a trusted local SLAM Toolbox snapshot. Never submit it back to ROS.
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <karto_sdk/Mapper.h>

class Raster : public karto::OccupancyGrid
{
public:
  using OccupancyGrid::AddScan;

  Raster(int width, int height, double x, double y, double resolution, unsigned min_passes,
    double threshold)
  : OccupancyGrid(width, height, {x, y}, resolution)
  {
    SetMinPassThrough(min_passes);
    SetOccupancyThreshold(threshold);
    CreateFromScans({});
  }

  auto counters(const karto::Vector2<kt_int32s> & cell)
  {
    if (!IsValidGridIndex(cell)) {
      throw std::runtime_error("Survey region is outside the observed map");
    }
    return std::pair(GetCellPassCounts()->GetValue(cell), GetCellHitsCounts()->GetValue(cell));
  }
};

void describe(karto::LocalizedRangeScan * scan)
{
  const auto body = scan->GetCorrectedPose();
  const auto odom = scan->GetOdometricPose();
  const auto sensor = scan->GetSensorPose();
  const auto * laser = scan->GetLaserRangeFinder();
  if (!laser) {
    throw std::runtime_error("Accepted scan lacks a laser model");
  }
  std::cout << "SCAN " << scan->GetUniqueId() << ' ' << scan->GetTime();
  for (const auto & pose : {body, odom, sensor}) {
    std::cout << ' ' << pose.GetX() << ' ' << pose.GetY() << ' ' << pose.GetHeading();
  }
  std::cout << ' ' << scan->GetNumberOfRangeReadings()
            << ' ' << laser->GetMinimumAngle() << ' ' << laser->GetAngularResolution()
            << ' ' << laser->GetMinimumRange() << ' ' << laser->GetMaximumRange()
            << ' ' << laser->GetRangeThreshold() << '\n';
}

int main(int argc, char ** argv)
{
  try {
    if (argc != 2 && argc != 8) {
      throw std::runtime_error("Expected snapshot prefix, optionally width height x y resolution cell_count");
    }
    const std::string prefix(argv[1]);
    karto::Dataset dataset;
    dataset.LoadFromFile(prefix + ".data");
    if (dataset.GetLasers().size() != 1) {
      throw std::runtime_error("Expected one serialized laser");
    }
    auto * laser = dynamic_cast<karto::LaserRangeFinder *>(dataset.GetLasers().front());
    if (!laser) {
      throw std::runtime_error("Invalid serialized laser");
    }
    karto::SensorManager::GetInstance()->RegisterSensor(laser);
    karto::Mapper mapper;
    mapper.LoadFromFile(prefix + ".posegraph");
    std::map<int, karto::LocalizedRangeScan *> scans;
    for (auto * scan : mapper.GetAllProcessedScans()) {
      if (!scan || !scans.emplace(scan->GetUniqueId(), scan).second) {
        throw std::runtime_error("Missing or duplicate accepted scan");
      }
      const auto * stored = dynamic_cast<const karto::LocalizedRangeScan *>(
        dataset.GetData().at(scan->GetUniqueId()));
      if (!stored || scan->GetTime() != stored->GetTime() ||
        scan->GetCorrectedPose() != stored->GetCorrectedPose())
      {
        throw std::runtime_error("Posegraph and dataset disagree");
      }
    }
    if (scans.empty() || scans.size() != dataset.GetData().size() || scans.size() > 4096) {
      throw std::runtime_error("Unexpected accepted scan count");
    }
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    const unsigned min_passes = mapper.getParamMinPassThrough();
    const double threshold = mapper.getParamOccupancyThreshold();
    std::cout << "PARAM " << min_passes << ' ' << threshold << '\n';
    if (argc == 2) {
      for (const auto & [id, scan] : scans) {
        describe(scan);
      }
      return 0;
    }
    const int width = std::stoi(argv[2]);
    const int height = std::stoi(argv[3]);
    const int count = std::stoi(argv[7]);
    if (width <= 0 || height <= 0 || static_cast<long long>(width) * height > 10000000 ||
      count <= 0 || count > 64)
    {
      throw std::runtime_error("Raster bounds outside diagnostic limits");
    }
    Raster grid(width, height, std::stod(argv[4]), std::stod(argv[5]), std::stod(argv[6]),
      min_passes, threshold);
    std::vector<karto::Vector2<kt_int32s>> cells;
    for (int i = 0; i < count; ++i) {
      int x, y;
      if (!(std::cin >> x >> y)) {
        throw std::runtime_error("Missing projected survey cell");
      }
      cells.emplace_back(x, y);
      grid.counters(cells.back());
    }
    for (const auto & [id, scan] : scans) {
      std::vector<std::pair<unsigned, unsigned>> before;
      for (const auto & cell : cells) {
        before.push_back(grid.counters(cell));
      }
      grid.AddScan(scan, true);
      for (std::size_t i = 0; i < cells.size(); ++i) {
        const auto [pass, hit] = grid.counters(cells[i]);
        const auto added_hits = hit - before[i].second;
        const auto added_visits = pass - before[i].first - added_hits;
        std::cout << "RAY " << id << ' ' << cells[i].GetX() << ' ' << cells[i].GetY()
                  << ' ' << added_visits << ' ' << added_hits << '\n';
      }
    }
    for (const auto & cell : cells) {
      const auto [pass, hit] = grid.counters(cell);
      std::cout << "CELL " << cell.GetX() << ' ' << cell.GetY() << ' ' << pass << ' ' << hit
                << ' ' << static_cast<int>(grid.GetValue(cell)) << '\n';
    }
  } catch (const std::exception & error) {
    std::cerr << "MAPPER_ATTRIBUTION_REFUSED: " << error.what() << '\n';
    return 1;
  }
}
