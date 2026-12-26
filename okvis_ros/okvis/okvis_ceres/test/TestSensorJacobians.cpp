// Finite-difference checks of the 3D sonar odometry and DVL residual Jacobians.
//
// Each analytic Jacobian is compared with central differences taken through
// PoseManifold::plus, both in its minimal form (used by marginalization) and as
// Ceres sees it (ambient Jacobian times the manifold's plus-Jacobian).

#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <random>

#include <okvis/ceres/DvlError.hpp>
#include <okvis/ceres/PoseManifold.hpp>
#include <okvis/ceres/Sonar3DOdometryError.hpp>
#include <okvis/kinematics/Transformation.hpp>

namespace {

using okvis::ceres::DvlError;
using okvis::ceres::PoseManifold;
using okvis::ceres::Sonar3DOdometryError;
using okvis::kinematics::Transformation;

template <int R, int C>
using RowMat = Eigen::Matrix<double, R, C, Eigen::RowMajor>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector9d = Eigen::Matrix<double, 9, 1>;

const double kStep = 1e-6;
const double kRelTolerance = 1e-6;
const int kNumRandomTrials = 20;

class Random {
 public:
  explicit Random(unsigned seed) : rng_(seed) {}
  double uniform(double s) { return std::uniform_real_distribution<double>(-s, s)(rng_); }
  Eigen::Vector3d vector(double s) { return Eigen::Vector3d(uniform(s), uniform(s), uniform(s)); }
  Transformation pose(double translation, double angle) {
    const Eigen::Quaterniond q(Eigen::AngleAxisd(uniform(angle), vector(1.0).normalized()));
    return Transformation(vector(translation), q);
  }

 private:
  std::mt19937 rng_;
};

Vector7d toParameters(const Transformation& T) {
  Vector7d p;
  p << T.r(), T.q().x(), T.q().y(), T.q().z(), T.q().w();
  return p;
}

// Central differences of `residual` with respect to a minimal pose perturbation at x.
template <int R>
RowMat<R, 6> numericPoseJacobian(const Vector7d& x,
                                 const std::function<Eigen::Matrix<double, R, 1>(const Vector7d&)>& residual) {
  RowMat<R, 6> J;
  for (int d = 0; d < 6; ++d) {
    Eigen::Matrix<double, 6, 1> delta = Eigen::Matrix<double, 6, 1>::Zero();
    Vector7d xPlus, xMinus;
    delta[d] = kStep;
    PoseManifold::plus(x.data(), delta.data(), xPlus.data());
    delta[d] = -kStep;
    PoseManifold::plus(x.data(), delta.data(), xMinus.data());
    J.col(d) = (residual(xPlus) - residual(xMinus)) / (2.0 * kStep);
  }
  return J;
}

template <int R>
RowMat<R, 6> toMinimal(const RowMat<R, 7>& ambient, const Vector7d& x) {
  RowMat<7, 6> plusJacobian;
  PoseManifold::plusJacobian(x.data(), plusJacobian.data());
  return ambient * plusJacobian;
}

template <typename A, typename B>
void expectClose(const A& analytic, const B& numeric, const char* what) {
  EXPECT_LT((analytic - numeric).norm(), kRelTolerance * std::max(1.0, numeric.norm()))
      << what << "\nanalytic:\n" << analytic << "\nnumeric:\n" << numeric;
}

void checkSonar(const Transformation& T_WS_0, const Transformation& T_WS_1, const Transformation& T_SL,
                const Transformation& T_L_old, const Transformation& T_L_new) {
  Eigen::Matrix<double, 6, 1> covariance;
  covariance << 0.01, 0.02, 0.005, 1e-3, 1e-3, 1e-3;
  const Sonar3DOdometryError error(T_L_old, T_L_new, covariance, T_SL);

  const Vector7d x[2] = {toParameters(T_WS_0), toParameters(T_WS_1)};
  const double* parameters[2] = {x[0].data(), x[1].data()};
  Eigen::Matrix<double, 6, 1> residual;
  RowMat<6, 7> J[2];
  RowMat<6, 6> Jmin[2];
  double* jacobians[2] = {J[0].data(), J[1].data()};
  double* jacobiansMinimal[2] = {Jmin[0].data(), Jmin[1].data()};
  ASSERT_TRUE(error.EvaluateWithMinimalJacobians(parameters, residual.data(), jacobians, jacobiansMinimal));

  for (int k = 0; k < 2; ++k) {
    SCOPED_TRACE(k == 0 ? "old pose T_WS_0" : "new pose T_WS_1");
    const RowMat<6, 6> numeric = numericPoseJacobian<6>(x[k], [&](const Vector7d& xk) {
      const double* p[2] = {k == 0 ? xk.data() : x[0].data(), k == 0 ? x[1].data() : xk.data()};
      Eigen::Matrix<double, 6, 1> r;
      error.EvaluateWithMinimalJacobians(p, r.data(), NULL, NULL);
      return r;
    });
    EXPECT_GT(numeric.norm(), 1.0);  // guards against a vacuous comparison with zero
    expectClose(Jmin[k], numeric, "minimal Jacobian");
    expectClose(toMinimal<6>(J[k], x[k]), numeric, "ambient Jacobian * plusJacobian");
  }
}

void checkDvl(const Transformation& T_WS, const Vector9d& speedAndBias, const Transformation& T_SV,
              const Eigen::Vector3d& velocity, const Eigen::Vector3d& gyro, bool constrainZ) {
  const DvlError error(velocity, Eigen::Vector3d(0.01, 0.02, 0.005), T_SV, gyro, constrainZ);

  const Vector7d x = toParameters(T_WS);
  const double* parameters[2] = {x.data(), speedAndBias.data()};
  Eigen::Vector3d residual;
  RowMat<3, 7> J0;
  RowMat<3, 6> J0min;
  RowMat<3, 9> J1, J1min;
  double* jacobians[2] = {J0.data(), J1.data()};
  double* jacobiansMinimal[2] = {J0min.data(), J1min.data()};
  ASSERT_TRUE(error.EvaluateWithMinimalJacobians(parameters, residual.data(), jacobians, jacobiansMinimal));

  const auto evaluate = [&](const Vector7d& pose, const Vector9d& sb) {
    const double* p[2] = {pose.data(), sb.data()};
    Eigen::Vector3d r;
    error.EvaluateWithMinimalJacobians(p, r.data(), NULL, NULL);
    return r;
  };

  const RowMat<3, 6> numericPose =
      numericPoseJacobian<3>(x, [&](const Vector7d& xk) { return evaluate(xk, speedAndBias); });
  EXPECT_GT(numericPose.norm(), 1e-3);
  expectClose(J0min, numericPose, "DVL minimal pose Jacobian");
  expectClose(toMinimal<3>(J0, x), numericPose, "DVL ambient pose Jacobian * plusJacobian");

  RowMat<3, 3> numericVelocity;
  for (int d = 0; d < 3; ++d) {
    Vector9d plus = speedAndBias, minus = speedAndBias;
    plus[d] += kStep;
    minus[d] -= kStep;
    numericVelocity.col(d) = (evaluate(x, plus) - evaluate(x, minus)) / (2.0 * kStep);
  }
  expectClose(J1.leftCols<3>(), numericVelocity, "DVL velocity Jacobian");
  expectClose(J1min.leftCols<3>(), numericVelocity, "DVL minimal velocity Jacobian");
  // The bias columns are zero by design: the residual uses the gyro bias but
  // deliberately does not drive its estimate, so they are not differenced here.
  EXPECT_EQ(0.0, J1.rightCols<6>().norm());
}

}  // namespace

TEST(okvisTestSuite, Sonar3DOdometryErrorJacobiansRandom) {
  Random random(42);
  for (int i = 0; i < kNumRandomTrials; ++i) {
    SCOPED_TRACE(i);
    checkSonar(random.pose(10.0, 3.0), random.pose(10.0, 3.0), random.pose(0.5, 1.5), random.pose(2.0, 3.0),
               random.pose(2.0, 3.0));
  }
}

TEST(okvisTestSuite, Sonar3DOdometryErrorJacobiansRealistic) {
  Random random(7);
  const Eigen::Quaterniond yaw0(Eigen::AngleAxisd(1.20, Eigen::Vector3d::UnitZ()));
  const Eigen::Quaterniond yaw1(Eigen::AngleAxisd(1.25, Eigen::Vector3d::UnitZ()));
  checkSonar(Transformation(Eigen::Vector3d(5.0, 3.0, -6.0), yaw0),
             Transformation(Eigen::Vector3d(5.2, 3.2, -6.05), yaw1), random.pose(0.4, 1.5), random.pose(2.0, 3.0),
             random.pose(2.0, 3.0));
}

// With zero_old_pose_jacobian only the old pose's Jacobians may change.
TEST(okvisTestSuite, Sonar3DOdometryErrorZeroOldPoseJacobian) {
  Random random(3);
  for (int i = 0; i < kNumRandomTrials; ++i) {
    SCOPED_TRACE(i);
    const Transformation T_L_old = random.pose(2.0, 3.0), T_L_new = random.pose(2.0, 3.0), T_SL = random.pose(0.5, 1.5);
    const Eigen::Matrix<double, 6, 1> covariance = Eigen::Matrix<double, 6, 1>::Constant(0.01);
    const Vector7d x[2] = {toParameters(random.pose(10.0, 3.0)), toParameters(random.pose(10.0, 3.0))};
    const double* parameters[2] = {x[0].data(), x[1].data()};

    Eigen::Matrix<double, 6, 1> residual[2];
    RowMat<6, 7> J[2][2];
    RowMat<6, 6> Jmin[2][2];
    for (int zeroOld = 0; zeroOld < 2; ++zeroOld) {
      const Sonar3DOdometryError error(T_L_old, T_L_new, covariance, T_SL, zeroOld == 1);
      double* jacobians[2] = {J[zeroOld][0].data(), J[zeroOld][1].data()};
      double* jacobiansMinimal[2] = {Jmin[zeroOld][0].data(), Jmin[zeroOld][1].data()};
      ASSERT_TRUE(error.EvaluateWithMinimalJacobians(parameters, residual[zeroOld].data(), jacobians, jacobiansMinimal));
    }
    EXPECT_GT(Jmin[0][0].norm(), 1.0);
    EXPECT_EQ(0.0, Jmin[1][0].norm());
    EXPECT_EQ(0.0, J[1][0].norm());
    EXPECT_TRUE(residual[0] == residual[1]);
    EXPECT_TRUE(Jmin[0][1] == Jmin[1][1]);
    EXPECT_TRUE(J[0][1] == J[1][1]);
  }
}

TEST(okvisTestSuite, DvlErrorJacobians) {
  Random random(42);
  for (int i = 0; i < kNumRandomTrials; ++i) {
    SCOPED_TRACE(i);
    Vector9d speedAndBias;
    speedAndBias << random.vector(1.0), random.vector(0.05), random.vector(0.1);
    const Transformation T_WS = random.pose(10.0, 3.0);
    const Transformation T_SV = random.pose(0.5, 1.5);
    const Eigen::Vector3d velocity = random.vector(1.0);
    const Eigen::Vector3d gyro = random.vector(0.5);
    checkDvl(T_WS, speedAndBias, T_SV, velocity, gyro, true);
    checkDvl(T_WS, speedAndBias, T_SV, velocity, gyro, false);
  }
}

TEST(okvisTestSuite, DvlErrorFloorsZeroCovariance) {
  const DvlError error(Eigen::Vector3d(0.1, 0.2, 0.3), Eigen::Vector3d(0.0, 1e-9, 0.04), Transformation(),
                       Eigen::Vector3d::Zero());
  EXPECT_DOUBLE_EQ(1e-6, error.covariance()(0, 0));
  EXPECT_DOUBLE_EQ(1e-6, error.covariance()(1, 1));
  EXPECT_DOUBLE_EQ(0.04, error.covariance()(2, 2));
  EXPECT_TRUE(error.information().allFinite());
}
