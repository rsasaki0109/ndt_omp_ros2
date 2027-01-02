// Regression fixture for the PCL BFGS gradient callback contract.
#include <pclomp/gicp_omp.h>
#include <gtest/gtest.h>
#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <omp.h>
#include <cmath>
#include <random>
namespace {
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;
// A floor and two walls of 1200 random points each.
Cloud::Ptr makeTarget() {
  Cloud::Ptr target(new Cloud);
  std::mt19937 random(20260924);
  std::uniform_real_distribution<float> uniform(-1.5f, 1.5f);
  for (int i=0;i<1200;++i) {
    const float a=uniform(random), b=uniform(random);
    Point p; p.intensity=0;
    p.x=a;p.y=b;p.z=0;target->push_back(p);
    p.x=-2;p.y=a;p.z=b+1.7f;target->push_back(p);
    p.x=a+.4f;p.y=2.2f;p.z=b+1.9f;target->push_back(p);
  }
  return target;
}
struct GicpWithCovariances : pclomp::GeneralizedIterativeClosestPoint<Point,Point> {
  const MatricesVector & targetCovariances() const {return *target_covariances_;}
};
}  // namespace
// Moving the map must not change the shape of its surfaces.
TEST(GicpOmp, CovariancesDoNotDependOnTheOrigin) {
  const Cloud::Ptr near = makeTarget();
  Cloud::Ptr far(new Cloud);
  for (auto & p : *near) {  // on a 1/1024 m grid, so that adding 4096 m is exact
    p.x=std::round(p.x*1024)/1024;p.y=std::round(p.y*1024)/1024;p.z=std::round(p.z*1024)/1024;
    far->push_back(p);far->back().x+=4096;far->back().y-=4096;
  }
  std::vector<GicpWithCovariances::MatricesVector> covariances;
  for (const auto & cloud : {near,far}) {
    GicpWithCovariances reg;
    reg.setInputSource(cloud);reg.setInputTarget(cloud);
    Cloud aligned;reg.align(aligned);
    covariances.push_back(reg.targetCovariances());
  }
  int different=0;
  for (std::size_t i=0;i<near->size();++i) different+=(covariances[0][i]-covariances[1][i]).cwiseAbs().maxCoeff()>.05;
  EXPECT_LT(different,static_cast<int>(near->size()/100)) << "of " << near->size();
}
TEST(GicpOmp, RecoversKnownTransforms) {
  const Cloud::Ptr target = makeTarget();
  for (int c=0;c<4;++c) {
    Eigen::Matrix4f truth=Eigen::Matrix4f::Identity();
    if(c==1)truth.block<3,1>(0,3)=Eigen::Vector3f(.08f,-.04f,.03f);
    if(c==2)truth.block<3,3>(0,0)=Eigen::AngleAxisf(.04f,Eigen::Vector3f::UnitZ()).toRotationMatrix();
    if(c==3) {
      truth.block<3,1>(0,3)=Eigen::Vector3f(-.06f,.08f,-.02f);
      truth.block<3,3>(0,0)=(Eigen::AngleAxisf(.03f,Eigen::Vector3f::UnitX())*Eigen::AngleAxisf(-.04f,Eigen::Vector3f::UnitY())).toRotationMatrix();
    }
    Cloud::Ptr source(new Cloud);
    pcl::transformPointCloud(*target,*source,truth.inverse().eval());
    pclomp::GeneralizedIterativeClosestPoint<Point,Point> reg;
    reg.setInputSource(source);reg.setInputTarget(target);
    reg.setCorrespondenceRandomness(20);reg.setMaxCorrespondenceDistance(.5);
    reg.setTransformationEpsilon(.0001);reg.setMaximumIterations(40);
    Cloud aligned;reg.align(aligned,Eigen::Matrix4f::Identity());
    const auto result=reg.getFinalTransformation();
    const float position=(result.block<3,1>(0,3)-truth.block<3,1>(0,3)).norm();
    const float angle=std::abs(Eigen::AngleAxisf(truth.block<3,3>(0,0).transpose()*result.block<3,3>(0,0)).angle());
    const bool passed=reg.hasConverged()&&result.allFinite()&&position<.01f&&angle<.01f;
    EXPECT_TRUE(passed) << "case=" << c << " converged=" << reg.hasConverged()
                        << " translation_error=" << position << " rotation_error=" << angle;
  }
}
// The threads sum the cost and gradient in their own locals and collect their own
// correspondences; the result must not depend on how many there are.
TEST(GicpOmp, SameTransformOnEveryThreadCount) {
  const Cloud::Ptr target = makeTarget();
  Eigen::Matrix4f truth=Eigen::Matrix4f::Identity();
  truth.block<3,1>(0,3)=Eigen::Vector3f(-.06f,.08f,-.02f);
  truth.block<3,3>(0,0)=(Eigen::AngleAxisf(.03f,Eigen::Vector3f::UnitX())*Eigen::AngleAxisf(-.04f,Eigen::Vector3f::UnitY())).toRotationMatrix();
  Cloud::Ptr source(new Cloud);
  pcl::transformPointCloud(*target,*source,truth.inverse().eval());
  const int default_threads=omp_get_max_threads();
  Eigen::Matrix4f reference;
  for (const int threads : {1,2,3,4,8}) {
    omp_set_num_threads(threads);
    pclomp::GeneralizedIterativeClosestPoint<Point,Point> reg;
    reg.setInputSource(source);reg.setInputTarget(target);
    reg.setCorrespondenceRandomness(20);reg.setMaxCorrespondenceDistance(.5);
    reg.setTransformationEpsilon(.0001);reg.setMaximumIterations(40);
    Cloud aligned;reg.align(aligned,Eigen::Matrix4f::Identity());
    ASSERT_TRUE(reg.hasConverged()) << threads << " threads";
    const Eigen::Matrix4f result=reg.getFinalTransformation();
    if (threads==1) {
      reference=result;
      EXPECT_LT((result.block<3,1>(0,3)-truth.block<3,1>(0,3)).norm(),.01f);
      continue;
    }
    EXPECT_LT((result-reference).cwiseAbs().maxCoeff(),1e-5f) << threads << " threads";
  }
  omp_set_num_threads(default_threads);
}
// A cloud with fewer points than the covariances need ends the alignment at the guess,
// and the same object works again with the next good cloud.
void expectTooFewPointsThenRecovery(bool few_source) {
  const Cloud::Ptr target = makeTarget();
  Eigen::Matrix4f truth=Eigen::Matrix4f::Identity();
  truth.block<3,1>(0,3)=Eigen::Vector3f(.08f,-.04f,.03f);
  Cloud::Ptr source(new Cloud);
  pcl::transformPointCloud(*target,*source,truth.inverse().eval());
  const Cloud::Ptr good = few_source ? source : target;
  Eigen::Matrix4f guess=Eigen::Matrix4f::Identity();
  guess(0,3)=.02f;
  const auto configure=[](auto & reg) {
    reg.setCorrespondenceRandomness(20);reg.setMaxCorrespondenceDistance(.5);
    reg.setTransformationEpsilon(.0001);reg.setMaximumIterations(40);
  };
  pclomp::GeneralizedIterativeClosestPoint<Point,Point> fresh, reg;
  configure(fresh);configure(reg);
  fresh.setInputSource(source);fresh.setInputTarget(target);
  Cloud aligned;fresh.align(aligned,guess);
  ASSERT_TRUE(fresh.hasConverged());

  const auto set=[&](const Cloud::Ptr & cloud) {
    if (few_source) reg.setInputSource(cloud); else reg.setInputTarget(cloud);
  };
  reg.setInputSource(source);reg.setInputTarget(target);
  reg.align(aligned,guess);  // the covariances of the good clouds are cached now
  for (const std::size_t points : {1u,13u,19u}) {
    Cloud::Ptr few(new Cloud);
    few->insert(few->end(),good->begin(),good->begin()+points);
    set(few);
    reg.align(aligned,guess);
    EXPECT_FALSE(reg.hasConverged()) << points << " points";
    EXPECT_EQ(reg.getFinalTransformation(),guess) << points << " points";
    EXPECT_EQ(aligned.size(),few_source ? points : source->size());
  }
  set(good);
  reg.align(aligned,guess);
  EXPECT_TRUE(reg.hasConverged());
  EXPECT_LT((reg.getFinalTransformation()-fresh.getFinalTransformation()).cwiseAbs().maxCoeff(),1e-5f);
}
// The same scene, scan and start error give the same accuracy wherever the map has its origin.
TEST(GicpOmp, RecoversKnownTransformFarFromTheOrigin) {
  const Cloud::Ptr local = makeTarget();
  Eigen::Matrix4f motion=Eigen::Matrix4f::Identity();
  motion.block<3,1>(0,3)=Eigen::Vector3f(-.06f,.08f,-.02f);
  motion.block<3,3>(0,0)=Eigen::AngleAxisf(.04f,Eigen::Vector3f::UnitZ()).toRotationMatrix();
  Cloud::Ptr source(new Cloud);
  pcl::transformPointCloud(*local,*source,motion.inverse().eval());
  for (const float offset : {0.f,100.f,500.f,2000.f}) {
    Eigen::Matrix4f place=Eigen::Matrix4f::Identity();
    place(0,3)=offset;place(1,3)=-offset/2;
    Cloud::Ptr target(new Cloud);
    pcl::transformPointCloud(*local,*target,place);
    pclomp::GeneralizedIterativeClosestPoint<Point,Point> reg;
    reg.setInputSource(source);reg.setInputTarget(target);
    reg.setCorrespondenceRandomness(20);reg.setMaxCorrespondenceDistance(.5);
    reg.setTransformationEpsilon(.0001);reg.setMaximumIterations(40);
    Cloud aligned;reg.align(aligned,place);
    ASSERT_TRUE(reg.hasConverged()) << offset;
    const Eigen::Matrix4f truth=place*motion, result=reg.getFinalTransformation();
    EXPECT_LT((result.block<3,1>(0,3)-truth.block<3,1>(0,3)).norm(),.01f) << offset << " m from the origin";
    EXPECT_LT((result.block<3,3>(0,0)-truth.block<3,3>(0,0)).cwiseAbs().maxCoeff(),.002f) << offset << " m from the origin";
  }
}
TEST(GicpOmp, TooFewSourcePoints) { expectTooFewPointsThenRecovery(true); }
TEST(GicpOmp, TooFewTargetPoints) { expectTooFewPointsThenRecovery(false); }
