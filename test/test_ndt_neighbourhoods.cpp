// The voxel lookups NDT runs on every point, and the derivative sums it spreads over
// threads.
//
// VoxelGridCovariance finds a point's voxels through a hash table over its leaves. Its
// neighbourhoods must be the ones a lookup in getLeaves() gives, in the same order, and
// a copy must hand out its own leaves. NDT sums the derivatives in per-thread locals;
// the score, gradient and Hessian must not depend on the thread count.
//
// The kdtree searches must not return voxels of a previous target, nor a null leaf.
#include <gtest/gtest.h>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>
#include <pclomp/ndt_omp.h>
#include <pclomp/voxel_grid_covariance_omp.h>

#include <Eigen/Core>
#include <cmath>
#include <random>
#include <vector>

namespace
{

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using Grid = pclomp::VoxelGridCovariance<Point>;

// A 20 x 20 m ground with noise, two walls, and a sparse cloud above them, so that the
// grid has full voxels, voxels with too few points, and empty ones.
Cloud::Ptr makeCloud(float shift, unsigned seed)
{
  std::mt19937 random(seed);
  std::uniform_real_distribution<float> unit(0.0f, 1.0f);
  std::normal_distribution<float> noise(0.0f, 0.03f);
  Cloud::Ptr cloud(new Cloud);
  const auto add = [&cloud, shift](float x, float y, float z) {
      cloud->push_back(Point(x + shift, y, z));
    };
  for (int i = 0; i < 40000; ++i) {
    add(20.0f * unit(random) - 10.0f, 20.0f * unit(random) - 10.0f, noise(random));
  }
  for (int i = 0; i < 8000; ++i) {
    add(-6.0f + noise(random), 16.0f * unit(random) - 8.0f, 4.0f * unit(random));
    add(12.0f * unit(random) - 6.0f, 7.0f + noise(random), 4.0f * unit(random));
  }
  for (int i = 0; i < 300; ++i) {
    add(20.0f * unit(random) - 10.0f, 20.0f * unit(random) - 10.0f, 1.0f + 5.0f * unit(random));
  }
  return cloud;
}

Grid makeGrid(const Cloud::Ptr & cloud)
{
  Grid grid;
  grid.setLeafSize(1.0f, 1.0f, 1.0f);
  grid.setInputCloud(cloud);
  grid.filter(true);
  return grid;
}

Eigen::MatrixXi offsets7()
{
  Eigen::MatrixXi offsets = Eigen::MatrixXi::Zero(3, 7);
  offsets(0, 1) = 1;
  offsets(0, 2) = -1;
  offsets(1, 3) = 1;
  offsets(1, 4) = -1;
  offsets(2, 5) = 1;
  offsets(2, 6) = -1;
  return offsets;
}

// The neighbourhood found by looking each voxel up in getLeaves(), the std::map.
std::vector<Grid::LeafConstPtr> leafMapNeighbourhood(
  Grid & grid, const Eigen::MatrixXi & offsets, const Point & point)
{
  const Eigen::Vector3f leaf_size = grid.getLeafSize();
  const Eigen::Vector3i min_b = grid.getMinBoxCoordinates();
  const Eigen::Vector3i max_b = grid.getMaxBoxCoordinates();
  const Eigen::Vector3i multiplier = grid.getDivisionMultiplier();
  const Eigen::Vector3i ijk(
    static_cast<int>(std::floor(point.x / leaf_size[0])),
    static_cast<int>(std::floor(point.y / leaf_size[1])),
    static_cast<int>(std::floor(point.z / leaf_size[2])));
  std::vector<Grid::LeafConstPtr> neighbours;
  for (int i = 0; i < offsets.cols(); ++i) {
    const Eigen::Vector3i cell = ijk + offsets.col(i);
    if ((cell.array() < min_b.array()).any() || (cell.array() > max_b.array()).any()) {
      continue;
    }
    const auto leaf = grid.getLeaves().find((cell - min_b).dot(multiplier));
    if (leaf != grid.getLeaves().end() && leaf->second.nr_points >= grid.getMinPointPerVoxel()) {
      neighbours.push_back(&leaf->second);
    }
  }
  return neighbours;
}

// Query points over and around the grid, some outside its bounds.
std::vector<Point> queryPoints()
{
  std::mt19937 random(7);
  std::uniform_real_distribution<float> unit(0.0f, 1.0f);
  std::vector<Point> points;
  for (int i = 0; i < 20000; ++i) {
    points.emplace_back(
      26.0f * unit(random) - 13.0f, 26.0f * unit(random) - 13.0f, 8.0f * unit(random) - 1.5f);
  }
  return points;
}

// Every query's DIRECT1, DIRECT7 and DIRECT26 neighbourhood matches the leaf map's.
// Returns the number of leaves found, so that a caller can check the queries hit some.
std::size_t expectNeighbourhoodsMatchLeafMap(Grid & grid)
{
  const Eigen::MatrixXi one = Eigen::MatrixXi::Zero(3, 1);
  const Eigen::MatrixXi seven = offsets7();
  const Eigen::MatrixXi twenty_six = pcl::getAllNeighborCellIndices();
  std::vector<Grid::LeafConstPtr> neighbours;
  std::size_t found = 0;
  for (const Point & point : queryPoints()) {
    grid.getNeighborhoodAtPoint1(point, neighbours);
    EXPECT_EQ(neighbours, leafMapNeighbourhood(grid, one, point));
    grid.getNeighborhoodAtPoint7(point, neighbours);
    EXPECT_EQ(neighbours, leafMapNeighbourhood(grid, seven, point));
    found += neighbours.size();
    grid.getNeighborhoodAtPoint(point, neighbours);
    EXPECT_EQ(neighbours, leafMapNeighbourhood(grid, twenty_six, point));
  }
  return found;
}

TEST(VoxelGridNeighbourhoods, MatchTheLeafMap)
{
  Grid grid = makeGrid(makeCloud(0.0f, 1));
  std::size_t valid = 0;
  for (const auto & leaf : grid.getLeaves()) {
    valid += leaf.second.nr_points >= grid.getMinPointPerVoxel();
  }
  // Some voxels hold too few points; the lookups must skip them.
  ASSERT_GT(valid, 100u);
  ASSERT_LT(valid, grid.getLeaves().size());
  EXPECT_GT(expectNeighbourhoodsMatchLeafMap(grid), 10000u);
}

TEST(VoxelGridNeighbourhoods, CopiesHandOutTheirOwnLeaves)
{
  Grid original = makeGrid(makeCloud(0.0f, 2));
  Grid copy(original);
  Grid assigned;
  assigned = original;
  // The original goes away: leaves pointing into it would dangle.
  original = makeGrid(makeCloud(3.0f, 3));
  EXPECT_GT(expectNeighbourhoodsMatchLeafMap(copy), 10000u);
  EXPECT_GT(expectNeighbourhoodsMatchLeafMap(assigned), 10000u);
  EXPECT_GT(expectNeighbourhoodsMatchLeafMap(original), 10000u);
}

TEST(VoxelGridNeighbourhoods, FilteringAgainReplacesTheLeaves)
{
  Grid grid = makeGrid(makeCloud(0.0f, 4));
  grid.setInputCloud(makeCloud(0.5f, 5));
  grid.filter(true);
  EXPECT_GT(expectNeighbourhoodsMatchLeafMap(grid), 10000u);
}

// Points 2 m apart: every 1 m voxel holds one point, too few for a distribution.
Cloud::Ptr makeSparseCloud()
{
  Cloud::Ptr cloud(new Cloud);
  for (int i = 0; i < 100; ++i) {
    cloud->push_back(Point(2.0f * (i % 10) - 9.0f, 2.0f * (i / 10) - 9.0f, 0.5f));
  }
  return cloud;
}

TEST(VoxelGridKdtree, FindsNothingWithoutUsableVoxels)
{
  Grid grid = makeGrid(makeCloud(0.0f, 8));
  std::vector<Grid::LeafConstPtr> leaves;
  std::vector<float> distances;
  const Point query(0.5f, 0.5f, 0.0f);
  ASSERT_GT(grid.radiusSearch(query, 1.0, leaves, distances), 0);

  grid.setInputCloud(makeSparseCloud());
  grid.filter(true);
  ASSERT_TRUE(grid.getCentroids()->empty());
  EXPECT_EQ(grid.radiusSearch(query, 1.0, leaves, distances), 0);
  EXPECT_TRUE(leaves.empty());
  EXPECT_TRUE(distances.empty());
  EXPECT_EQ(grid.nearestKSearch(query, 3, leaves, distances), 0);
  EXPECT_TRUE(leaves.empty());
  EXPECT_TRUE(distances.empty());
}

TEST(VoxelGridKdtree, AlignsToTargetsWithoutUsableVoxels)
{
  const Cloud::Ptr dense = makeCloud(0.0f, 9);
  pcl::VoxelGrid<Point> downsample;
  downsample.setLeafSize(0.7f, 0.7f, 0.7f);
  downsample.setInputCloud(makeCloud(0.0f, 11));
  Cloud::Ptr source(new Cloud);
  downsample.filter(*source);
  pclomp::NormalDistributionsTransform<Point, Point> ndt;
  ndt.setResolution(1.0);
  ndt.setNumThreads(2);
  ndt.setNeighborhoodSearchMethod(pclomp::KDTREE);
  ndt.setInputSource(source);
  Cloud aligned;
  // As the first target, and in place of a usable one.
  ndt.setInputTarget(makeSparseCloud());
  ndt.align(aligned);
  EXPECT_EQ(ndt.getTransformationProbability(), 0.0);
  ndt.setInputTarget(dense);
  ndt.align(aligned);
  EXPECT_GT(ndt.getTransformationProbability(), 1.0);
  ndt.setInputTarget(makeSparseCloud());
  ndt.align(aligned);
  EXPECT_EQ(ndt.getTransformationProbability(), 0.0);
}

// Loses one leaf, which the public interface cannot do.
class LeafLosingGrid : public Grid
{
public:
  void lose(LeafConstPtr lost)
  {
    for (auto it = leaves_.begin(); it != leaves_.end(); ++it) {
      if (&it->second == lost) {
        leaves_.erase(it);
        break;
      }
    }
    leaf_table_.clear();
  }
};

TEST(VoxelGridKdtree, SkipsAMissingLeafAndItsDistance)
{
  LeafLosingGrid grid;
  grid.setLeafSize(1.0f, 1.0f, 1.0f);
  grid.setInputCloud(makeCloud(0.0f, 10));
  grid.filter(true);
  std::vector<Grid::LeafConstPtr> leaves;
  std::vector<float> distances;
  const Point query(0.5f, 0.5f, 0.0f);
  ASSERT_GE(grid.radiusSearch(query, 1.5, leaves, distances), 3);

  std::vector<Grid::LeafConstPtr> expected_leaves = leaves;
  std::vector<float> expected_distances = distances;
  expected_leaves.erase(expected_leaves.begin() + 1);
  expected_distances.erase(expected_distances.begin() + 1);
  grid.lose(leaves[1]);
  EXPECT_EQ(
    grid.radiusSearch(query, 1.5, leaves, distances), static_cast<int>(expected_leaves.size()));
  EXPECT_EQ(leaves, expected_leaves);
  EXPECT_EQ(distances, expected_distances);
}

// A cloud elsewhere, with one point so far away that the voxel indices would overflow.
Cloud::Ptr makeOversizedCloud()
{
  const Cloud::Ptr cloud = makeCloud(500.0f, 12);
  cloud->push_back(Point(90000.0f, 90000.0f, 200.0f));
  return cloud;
}

TEST(OversizedTarget, LeavesNoVoxelsOfThePreviousOne)
{
  Grid grid = makeGrid(makeCloud(0.0f, 13));
  const Point query(0.5f, 0.5f, 0.0f);
  std::vector<Grid::LeafConstPtr> leaves;
  ASSERT_GT(grid.getNeighborhoodAtPoint7(query, leaves), 0);
  grid.setInputCloud(makeOversizedCloud());
  grid.filter(true);
  EXPECT_TRUE(grid.getLeaves().empty());
  EXPECT_EQ(grid.getNeighborhoodAtPoint7(query, leaves), 0);
}

TEST(OversizedTarget, IsNotAlignedToThePreviousOne)
{
  pcl::VoxelGrid<Point> downsample;
  downsample.setLeafSize(0.7f, 0.7f, 0.7f);
  downsample.setInputCloud(makeCloud(0.0f, 14));
  Cloud::Ptr source(new Cloud);
  downsample.filter(*source);
  for (const auto method : {pclomp::KDTREE, pclomp::DIRECT26, pclomp::DIRECT7, pclomp::DIRECT1}) {
    pclomp::NormalDistributionsTransform<Point, Point> ndt;
    ndt.setResolution(1.0);
    ndt.setNumThreads(2);
    ndt.setNeighborhoodSearchMethod(method);
    ndt.setInputSource(source);
    Cloud aligned;
    ndt.setInputTarget(makeCloud(0.0f, 15));
    ndt.align(aligned);
    EXPECT_GT(ndt.getTransformationProbability(), 1.0) << "method " << method;
    ndt.setInputTarget(makeOversizedCloud());
    ndt.align(aligned);
    EXPECT_EQ(ndt.getTransformationProbability(), 0.0) << "method " << method;
  }
}

// Exposes one derivative pass of NDT, at the identity or at a given pose.
class NdtProbe : public pclomp::NormalDistributionsTransform<Point, Point>
{
public:
  double derivatives(Eigen::Matrix<double, 6, 1> & gradient, Eigen::Matrix<double, 6, 6> & hessian)
  {
    Cloud source = *input_;
    Eigen::Matrix<double, 6, 1> p = Eigen::Matrix<double, 6, 1>::Zero();
    return computeDerivatives(gradient, hessian, source, p, true);
  }

  double derivativesAt(
    Eigen::Matrix<double, 6, 1> p, Eigen::Matrix<double, 6, 1> & gradient,
    Eigen::Matrix<double, 6, 6> & hessian)
  {
    Eigen::Matrix4f transform;
    convertTransform(p, transform);
    Cloud source;
    pcl::transformPointCloud(*input_, source, transform);
    return computeDerivatives(gradient, hessian, source, p, true);
  }
};

// The Hessian is the derivative of the gradient, at a pose with a large pitch too. One voxel and
// points near its centre keep the correspondences fixed.
TEST(NdtDerivatives, HessianMatchesFiniteDifferences)
{
  using Vector6 = Eigen::Matrix<double, 6, 1>;
  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  std::mt19937 random(3);
  std::normal_distribution<float> noise(0.0f, 1.0f);
  Cloud::Ptr target(new Cloud);
  for (int i = 0; i < 300; ++i) {
    target->push_back(
      Point(
        0.5f + 0.12f * noise(random), 0.5f + 0.12f * noise(random), 0.5f + 0.12f * noise(random)));
  }
  Vector6 pose;
  pose << 1.0, -2.0, 0.5, 0.2, 0.6, 0.4;
  Eigen::Matrix4f transform;
  NdtProbe::convertTransform(pose, transform);
  Cloud scan;
  for (int i = 0; i < 400; ++i) {
    scan.push_back(
      Point(
        0.56f + 0.06f * noise(random), 0.45f + 0.06f * noise(random),
        0.53f + 0.06f * noise(random)));
  }
  Cloud::Ptr source(new Cloud);
  pcl::transformPointCloud(scan, *source, Eigen::Matrix4f(transform.inverse()));

  NdtProbe ndt;
  ndt.setNumThreads(1);
  ndt.setNeighborhoodSearchMethod(pclomp::DIRECT1);
  ndt.setInputTarget(target);
  ndt.setInputSource(source);
  Vector6 gradient;
  Matrix6 hessian, unused, numeric;
  ndt.derivativesAt(pose, gradient, hessian);
  const double step = 1e-3;
  for (int i = 0; i < 6; ++i) {
    Vector6 before = pose, after = pose, gradient_before, gradient_after;
    before(i) -= step;
    after(i) += step;
    ndt.derivativesAt(before, gradient_before, unused);
    ndt.derivativesAt(after, gradient_after, unused);
    numeric.col(i) = (gradient_after - gradient_before) / (2.0 * step);
  }
  const double tolerance = 1e-3 * numeric.cwiseAbs().maxCoeff();
  EXPECT_LT((hessian - numeric).cwiseAbs().maxCoeff(), tolerance)
    << "analytic\n" << hessian << "\nnumeric\n" << numeric;
}

TEST(NdtDerivatives, DoNotDependOnTheThreadCount)
{
  const Cloud::Ptr target = makeCloud(0.0f, 6);
  // A sparser scan of the same scene, moved by 0.3 m.
  pcl::VoxelGrid<Point> downsample;
  downsample.setLeafSize(0.7f, 0.7f, 0.7f);
  downsample.setInputCloud(makeCloud(0.3f, 7));
  Cloud::Ptr source(new Cloud);
  downsample.filter(*source);
  ASSERT_GT(source->size(), 500u);

  for (const auto method : {pclomp::KDTREE, pclomp::DIRECT26, pclomp::DIRECT7, pclomp::DIRECT1}) {
    double reference_score = 0.0;
    double reference_distance = 0.0;
    Eigen::Matrix<double, 6, 1> reference_gradient;
    Eigen::Matrix<double, 6, 6> reference_hessian;
    for (const int threads : {1, 2, 3, 4, 8}) {
      NdtProbe ndt;
      ndt.setResolution(1.0);
      ndt.setNumThreads(threads);
      ndt.setNeighborhoodSearchMethod(method);
      ndt.setInputTarget(target);
      ndt.setInputSource(source);
      // One alignment sets up the target grid and the Gaussian constants.
      ndt.setMaximumIterations(1);
      Cloud aligned;
      ndt.align(aligned);

      Eigen::Matrix<double, 6, 1> gradient;
      Eigen::Matrix<double, 6, 6> hessian;
      const double score = ndt.derivatives(gradient, hessian);
      const double distance = ndt.getLastMeanCorrespondenceDistance();
      if (threads == 1) {
        reference_score = score;
        reference_distance = distance;
        reference_gradient = gradient;
        reference_hessian = hessian;
        ASSERT_GT(std::abs(score), 1.0) << "method " << method;
        ASSERT_GT(gradient.norm(), 1.0) << "method " << method;
        continue;
      }
      const double tolerance = 1e-9;
      EXPECT_NEAR(score, reference_score, tolerance * std::abs(reference_score))
        << "method " << method << ", " << threads << " threads";
      EXPECT_NEAR(distance, reference_distance, tolerance * reference_distance)
        << "method " << method << ", " << threads << " threads";
      EXPECT_LE((gradient - reference_gradient).norm(), tolerance * reference_gradient.norm())
        << "method " << method << ", " << threads << " threads";
      EXPECT_LE((hessian - reference_hessian).norm(), tolerance * reference_hessian.norm())
        << "method " << method << ", " << threads << " threads";
    }
  }
}

// Guess and prior are both the true pose, so the prior must not move the result. Eigen's
// eulerAngles() gives a negative roll as roll + pi.
TEST(NdtRotationPrior, HoldsForBothSignsOfRoll)
{
  const Cloud::Ptr target = makeCloud(0.0f, 16);
  pcl::VoxelGrid<Point> downsample;
  downsample.setLeafSize(0.7f, 0.7f, 0.7f);
  downsample.setInputCloud(makeCloud(0.0f, 17));
  Cloud scan;
  downsample.filter(scan);
  using Ndt = pclomp::NormalDistributionsTransform<Point, Point>;
  for (const double roll : {0.02, -0.02}) {
    Eigen::Matrix<double, 6, 1> p;
    p << 0.1, 0.0, 0.0, roll, 0.03, -0.5;
    Eigen::Matrix4f truth;
    Ndt::convertTransform(p, truth);
    Cloud::Ptr source(new Cloud);
    pcl::transformPointCloud(scan, *source, Eigen::Matrix4f(truth.inverse()));
    Ndt ndt;
    ndt.setResolution(1.0);
    ndt.setNumThreads(2);
    ndt.setTransformationEpsilon(0.01);
    ndt.setInputTarget(target);
    ndt.setInputSource(source);
    ndt.setRotationPrior(p.tail<3>(), 1e5, false);
    Cloud aligned;
    ndt.align(aligned, truth);
    EXPECT_LT((ndt.getFinalTransformation() - truth).cwiseAbs().maxCoeff(), 0.05f) << "roll " << roll;
  }
}

}  // namespace

TEST(NdtScore, UsesTheChosenNeighbourSearch)
{
  // Points in the cell [0, 1)^3 only; the scored point lies in the empty cell next to it,
  // 0.8 m from that cell's mean, so a 1 m radius search finds the cell and DIRECT1 does not.
  Cloud::Ptr target(new Cloud);
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> inside(0.2f, 0.8f);
  for (int i = 0; i < 50; ++i) {
    target->push_back(Point(inside(rng), inside(rng), inside(rng)));
  }
  Cloud scored;
  scored.push_back(Point(1.3f, 0.5f, 0.5f));

  pclomp::NormalDistributionsTransform<Point, Point> ndt;
  ndt.setResolution(1.0);
  ndt.setInputTarget(target);
  ndt.setNeighborhoodSearchMethod(pclomp::KDTREE);
  EXPECT_NE(ndt.calculateScore(scored), 0.0);
  ndt.setNeighborhoodSearchMethod(pclomp::DIRECT1);
  EXPECT_EQ(ndt.calculateScore(scored), 0.0);
}

// Points in one 1 m voxel, and their historical and sample covariance.
struct OneVoxel
{
  Cloud::Ptr cloud{new Cloud};
  Eigen::Matrix3d historical;
  Eigen::Matrix3d sample;
};

OneVoxel makeOneVoxel(int count)
{
  OneVoxel voxel;
  std::mt19937 random(18);
  std::uniform_real_distribution<float> xy(0.05f, 0.95f);
  std::normal_distribution<float> z(0.5f, 0.05f);
  Eigen::MatrixXd points(3, count);
  for (int i = 0; i < count; ++i) {
    voxel.cloud->push_back(Point(xy(random), xy(random), z(random)));
    points.col(i) = voxel.cloud->back().getVector3fMap().cast<double>();
  }
  points.colwise() -= points.rowwise().mean().eval();
  const Eigen::Matrix3d scatter = points * points.transpose();
  voxel.sample = scatter / (count - 1);
  // The default: the sum starts from the identity and is scaled by (n - 1) / n.
  voxel.historical = (scatter + Eigen::Matrix3d::Identity()) / count * (count - 1.0) / count;
  return voxel;
}

TEST(VoxelCovariance, SampleCovarianceIsOptIn)
{
  for (const int count : {10, 100, 1000}) {
    const OneVoxel voxel = makeOneVoxel(count);
    for (const bool sample : {false, true}) {
      Grid grid;
      EXPECT_FALSE(grid.getSampleCovariance());
      grid.setSampleCovariance(sample);
      grid.setLeafSize(1.0f, 1.0f, 1.0f);
      grid.setInputCloud(voxel.cloud);
      grid.filter(true);
      ASSERT_EQ(grid.getLeaves().size(), 1u);
      const Eigen::Matrix3d covariance = grid.getLeaves().begin()->second.getCov();
      const Eigen::Matrix3d & expected = sample ? voxel.sample : voxel.historical;
      EXPECT_LT((covariance - expected).cwiseAbs().maxCoeff(), 1e-6) << count << " points, sample " << sample;
    }
  }
}

class NdtCells : public pclomp::NormalDistributionsTransform<Point, Point>
{
public:
  Eigen::Matrix3d onlyCovariance()
  {
    EXPECT_EQ(target_cells_.getLeaves().size(), 1u);
    return target_cells_.getLeaves().begin()->second.getCov();
  }
};

// Switching after setInputTarget() rebuilds the voxels, in both directions.
TEST(VoxelCovariance, NdtSwitchRebuildsTheTarget)
{
  const OneVoxel voxel = makeOneVoxel(100);
  NdtCells ndt;
  ndt.setResolution(1.0);
  ndt.setInputTarget(voxel.cloud);
  EXPECT_LT((ndt.onlyCovariance() - voxel.historical).cwiseAbs().maxCoeff(), 1e-6);
  ndt.setSampleCovariance(true);
  EXPECT_TRUE(ndt.getSampleCovariance());
  EXPECT_LT((ndt.onlyCovariance() - voxel.sample).cwiseAbs().maxCoeff(), 1e-6);
  ndt.setSampleCovariance(false);
  EXPECT_LT((ndt.onlyCovariance() - voxel.historical).cwiseAbs().maxCoeff(), 1e-6);
}
