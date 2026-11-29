// Offline fixed-pose raster using the original Karto coordinate converter and ray tracer.
#include <algorithm>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <karto_sdk/Karto.h>

class Raster : public karto::OccupancyGrid
{
public:
  Raster(int width, int height, double x, double y, double resolution, unsigned min_passes,
    double threshold, const karto::LocalizedRangeScanVector & scans)
  : OccupancyGrid(width, height, {x, y}, resolution)
  {
    SetMinPassThrough(min_passes);
    SetOccupancyThreshold(threshold);
    CreateFromScans(scans);
  }

  void report(int x, int y)
  {
    const karto::Vector2<kt_int32s> index(x, y);
    if (!IsValidGridIndex(index)) {
      throw std::runtime_error("Diagnostic cell is outside replay grid");
    }
    const auto passes = GetCellPassCounts()->GetValue(index);
    const auto hits = GetCellHitsCounts()->GetValue(index);
    // Karto adds one pass for the endpoint hit, in addition to the traced ray.
    std::cout << "CELL " << x << ' ' << y << ' ' << passes << ' ' << hits << ' '
              << passes - hits << ' ' << static_cast<int>(GetValue(index)) << '\n';
  }
};

int main(int argc, char ** argv)
{
  if (argc != 2) {
    return 2;
  }
  try {
    std::ifstream input(argv[1]);
    double ox, oy, resolution, threshold, sx, sy, limit;
    int width, height;
    unsigned min_passes, scan_count;
    if (!(input >> width >> height >> ox >> oy >> resolution >> min_passes >> threshold >>
      sx >> sy >> limit >> scan_count) || scan_count == 0)
    {
      throw std::runtime_error("Invalid raster header");
    }
    karto::Dataset dataset;
    std::vector<std::unique_ptr<karto::LocalizedRangeScan>> storage;
    karto::LocalizedRangeScanVector scans;
    for (unsigned row = 0; row < scan_count; ++row) {
      int n;
      double first, step, minimum, maximum;
      if (!(input >> n >> first >> step >> minimum >> maximum) ||
        n < 2 || step <= 0 || minimum >= maximum)
      {
        throw std::runtime_error("Invalid scan geometry");
      }
      const karto::Name name("scan_" + std::to_string(row));
      auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(karto::LaserRangeFinder_Custom, name);
      laser->SetMinimumRange(minimum);
      laser->SetMaximumRange(maximum);
      laser->SetRangeThreshold(std::min(maximum, limit));
      laser->SetMinimumAngle(first);
      laser->SetMaximumAngle(first + (n - 1) * step);
      laser->SetAngularResolution(step);
      laser->SetOffsetPose(karto::Pose2(sx, sy, 0.0));
      dataset.Add(laser);
      karto::RangeReadingsVector ranges;
      for (int i = 0; i < n; ++i) {
        std::string value;
        if (!(input >> value)) {
          throw std::runtime_error("Incomplete scan");
        }
        ranges.push_back(std::stod(value));
      }
      storage.push_back(std::make_unique<karto::LocalizedRangeScan>(name, ranges));
      storage.back()->SetCorrectedPose(karto::Pose2(0, 0, 0));
      scans.push_back(storage.back().get());
    }
    std::string extra;
    if (input >> extra) {
      throw std::runtime_error("Trailing evidence in raster input");
    }
    Raster grid(width, height, ox, oy, resolution, min_passes, threshold, scans);
    grid.report(34, 74);
    grid.report(35, 75);
  } catch (const std::exception & error) {
    std::cerr << "KARTO_REPLAY_REFUSED: " << error.what() << '\n';
    return 1;
  }
}
