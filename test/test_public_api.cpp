#include <gtest/gtest.h>

#include <pcl/point_types.h>
#include <pclomp/gicp_omp.h>
#include <pclomp/ndt_omp.h>

#include <random>

TEST(PublicApi, ConstructsExportedPointXyzRegistrations)
{
  pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
  ndt.setNumThreads(2);
  ndt.setNeighborhoodSearchMethod(pclomp::DIRECT7);
  ndt.setResolution(1.0);

  pclomp::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
  gicp.setMaximumIterations(5);

  EXPECT_DOUBLE_EQ(ndt.getResolution(), 1.0);
  EXPECT_EQ(gicp.getMaximumIterations(), 5);
}

// The voxel grid has the resolution that was set, whichever of the calls comes first.
TEST(PublicApi, ResolutionAppliesInAnyOrder)
{
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  Cloud::Ptr cloud(new Cloud);
  std::mt19937 random(1);
  std::uniform_real_distribution<float> xy(-10.0f, 10.0f);
  std::normal_distribution<float> z(0.0f, 0.05f);
  for (int i = 0; i < 20000; ++i) {
    cloud->push_back(pcl::PointXYZ(xy(random), xy(random), z(random)));
  }
  const auto probability = [&cloud](bool target_first) {
      pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
      ndt.setNumThreads(1);
      if (target_first) {
        ndt.setInputTarget(cloud);
        ndt.setResolution(2.0);
      } else {
        ndt.setResolution(2.0);
        ndt.setInputTarget(cloud);
      }
      ndt.setInputSource(cloud);
      Cloud aligned;
      ndt.align(aligned);
      return ndt.getTransformationProbability();
    };
  const double expected = probability(false);
  EXPECT_GT(expected, 0.0);
  EXPECT_EQ(probability(true), expected);
}

TEST(PublicApi, PtrIsThePclRegistrationPointer)
{
  using P = pcl::PointXYZ;
  pcl::Registration<P, P>::Ptr registration(
    pclomp::NormalDistributionsTransform<P, P>::Ptr(new pclomp::NormalDistributionsTransform<P, P>()));
  EXPECT_EQ(registration->getClassName(), "NormalDistributionsTransform");
  registration = pclomp::GeneralizedIterativeClosestPoint<P, P>::Ptr(
    new pclomp::GeneralizedIterativeClosestPoint<P, P>());
  EXPECT_TRUE(registration);
}

TEST(PublicApi, OutlierRatioUnderBothSpellings)
{
  pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
  ndt.setOutlierRatio(0.3);
  EXPECT_DOUBLE_EQ(ndt.getOulierRatio(), 0.3);
  ndt.setOulierRatio(0.4);
  EXPECT_DOUBLE_EQ(ndt.getOutlierRatio(), 0.4);
}
