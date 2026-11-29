// Create a real Karto archive with one rejected stationary observation.
#include <cmath>
#include <memory>
#include <string>

#include <karto_sdk/Mapper.h>

int main(int argc, char ** argv)
{
  if (argc != 2) {
    return 1;
  }
  karto::Dataset dataset;
  const karto::Name name("fixture");
  auto * laser = karto::LaserRangeFinder::CreateLaserRangeFinder(karto::LaserRangeFinder_Custom, name);
  laser->SetMinimumRange(0.02);
  laser->SetMaximumRange(2.0);
  laser->SetRangeThreshold(1.8);
  laser->SetMinimumAngle(-0.5);
  laser->SetMaximumAngle(0.5);
  laser->SetAngularResolution(0.01);
  laser->SetOffsetPose(karto::Pose2(-0.025, 0, 0));
  dataset.Add(laser);
  karto::Mapper mapper;
  mapper.setParamMinimumTravelDistance(0.5);
  mapper.setParamUseScanMatching(false);
  for (int sample = 0; sample < 3; ++sample) {
    karto::RangeReadingsVector ranges(101, 1.2);
    auto scan = std::make_unique<karto::LocalizedRangeScan>(name, ranges);
    scan->SetTime(1795900545.0 + sample * 0.1);
    scan->SetOdometricPose(karto::Pose2(sample == 2 ? 0.6 : 0.0, 0, 0));
    scan->SetCorrectedPose(scan->GetOdometricPose());
    if (mapper.Process(scan.get(), nullptr)) {
      dataset.Add(scan.release());
    } else if (sample != 1) {
      return 2;
    }
  }
  if (dataset.GetData().size() != 2) {
    return 3;
  }
  const std::string prefix(argv[1]);
  mapper.SaveToFile(prefix + ".posegraph");
  dataset.SaveToFile(prefix + ".data");
}
