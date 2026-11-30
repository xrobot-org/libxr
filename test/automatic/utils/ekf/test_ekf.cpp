/**
 * @file test_ekf.cpp
 * @brief 独立单 TU 固定尺寸 EKF 完整功能与零堆分配测试 /
 *        Standalone single-TU fixed-size EKF functional and zero-malloc tests.
 *
 * 在独立可执行目标中统一定义 EIGEN_RUNTIME_NO_MALLOC 并覆写 eigen_assert，
 * 保证 Debug 与 Release (-DNDEBUG) 下所有预测、更新、门控、回滚与边界路径均在
 * 禁堆分配检查下执行，且无跨 TU ODR 冲突。
 * Defines EIGEN_RUNTIME_NO_MALLOC and overrides eigen_assert in an isolated single-TU
 * executable so all predict, update, gating, rollback, and boundary paths run under
 * allocation enforcement in both Debug and Release (-DNDEBUG) builds without ODR issues.
 */

#ifndef EIGEN_RUNTIME_NO_MALLOC
#define EIGEN_RUNTIME_NO_MALLOC
#endif

#include "test_assert.hpp"

#if defined(LIBXR_SYSTEM_POSIX_HOST)
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>

namespace
{
constexpr int EXIT_EIGEN_ASSERT = 42;
constexpr int EXIT_CTOR_ASSERT = 43;
bool g_expect_eigen_assert_exit = false;
bool g_expect_ctor_assert_exit = false;
}  // namespace

#undef eigen_assert
#define eigen_assert(x)               \
  do                                  \
  {                                   \
    if (!(x))                         \
    {                                 \
      if (g_expect_eigen_assert_exit) \
      {                               \
        _exit(EXIT_EIGEN_ASSERT);     \
      }                               \
      TEST_ASSERT(x);                 \
    }                                 \
  } while (0)
#else
#undef eigen_assert
#define eigen_assert(x) TEST_ASSERT(x)
#endif

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <type_traits>

#include "ekf.hpp"

extern "C" void libxr_fatal_error(const char*, uint32_t, bool) { std::abort(); }
extern "C" void libxr_fatal_error_and_print(const char*, uint32_t, bool)
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  if (g_expect_ctor_assert_exit)
  {
    _exit(EXIT_CTOR_ASSERT);
  }
#endif
  std::abort();
}

namespace
{

struct NoMallocGuard
{
  bool previous;

  NoMallocGuard() : previous(Eigen::internal::is_malloc_allowed())
  {
    Eigen::internal::set_is_malloc_allowed(false);
  }

  ~NoMallocGuard() { Eigen::internal::set_is_malloc_allowed(previous); }
};

template <typename Scalar>
constexpr Scalar TestTol()
{
  if constexpr (std::is_same_v<Scalar, double>)
  {
    return 1e-10;
  }
  else
  {
    return 1e-4f;
  }
}

template <typename Scalar>
constexpr Scalar StrictTol()
{
  if constexpr (std::is_same_v<Scalar, double>)
  {
    return 1e-12;
  }
  else
  {
    return 1e-5f;
  }
}

template <typename Scalar>
Scalar WrapAngle(Scalar angle)
{
  constexpr Scalar kPi = static_cast<Scalar>(LibXR::PI);
  constexpr Scalar kTwoPi = static_cast<Scalar>(LibXR::TWO_PI);
  Scalar wrapped = std::fmod(angle + kPi, kTwoPi);
  if (wrapped < static_cast<Scalar>(0))
  {
    wrapped += kTwoPi;
  }
  return wrapped - kPi;
}

struct WrapFirstComponentAdd
{
  template <typename StateVector>
  static auto Add(const StateVector& state, const StateVector& delta)
  {
    using Scalar = typename StateVector::Scalar;
    StateVector out = state + delta;
    out(0) = WrapAngle<Scalar>(out(0));
    return out;
  }
};

struct ExprAdd
{
  template <typename StateVector>
  static auto Add(const StateVector& state, const StateVector& delta)
  {
    // 返回 Eigen 惰性表达式，验证静态契约与直接初始化构造 / Return an Eigen lazy
    // expression to verify static concept and direct initialization.
    return state + delta;
  }
};

struct FailingStateAdd
{
  template <typename StateVector>
  static StateVector Add(const StateVector& state, const StateVector& delta)
  {
    using Scalar = typename StateVector::Scalar;
    StateVector out = state + delta;
    out(0) = std::numeric_limits<Scalar>::quiet_NaN();
    return out;
  }
};

template <typename Filter, typename Fn>
concept CanPredictWith = requires(Filter& f, const typename Filter::TransitionMatrix& F,
                                  const typename Filter::StateCovariance& Q,
                                  Fn&& fn) { f.Predict(F, Q, std::forward<Fn>(fn)); };

template <typename Filter, int MeasDim, typename Fn>
concept CanUpdateObsWith =
    requires(Filter& f, const typename Filter::template MeasVector<MeasDim>& z,
             const typename Filter::template ObservationMatrix<MeasDim>& H,
             const typename Filter::template MeasCovariance<MeasDim>& R,
             Fn&& fn) { f.Update(z, H, R, std::forward<Fn>(fn)); };

template <typename Filter, int MeasDim, typename Fn>
concept CanUpdateResWith =
    requires(Filter& f, const typename Filter::template MeasVector<MeasDim>& z,
             const typename Filter::template ObservationMatrix<MeasDim>& H,
             const typename Filter::template MeasCovariance<MeasDim>& R,
             Fn&& fn) { f.UpdateWithResidual(z, H, R, std::forward<Fn>(fn)); };

struct FakeVectorMeta
{
  using Scalar = double;
  static constexpr Eigen::Index RowsAtCompileTime = 2;
  static constexpr Eigen::Index ColsAtCompileTime = 1;
};

template <typename Scalar>
struct DerivedVec3 : public Eigen::Matrix<Scalar, 3, 1>
{
  using Base = Eigen::Matrix<Scalar, 3, 1>;
  using Base::Base;
};

using DoubleFilter2 = LibXR::EKF<2, double>;
using DoubleFilter3 = LibXR::EKF<3, double>;
using StateVec2 = DoubleFilter2::StateVector;
using StateMemberFn2 = decltype(&StateVec2::eval);
using WrongDimFn2 = Eigen::Matrix<double, 3, 1> (*)(const Eigen::Matrix<double, 2, 1>&);
using DynamicVecFn2 =
    Eigen::Matrix<double, Eigen::Dynamic, 1> (*)(const Eigen::Matrix<double, 2, 1>&);
using BadScalarFn2 = Eigen::Matrix<float, 2, 1> (*)(const Eigen::Matrix<double, 2, 1>&);
using NonEigenFn2 = int (*)(const Eigen::Matrix<double, 2, 1>&);
using VoidFn2 = void (*)(const Eigen::Matrix<double, 2, 1>&);
using FakeVectorMetaFn = FakeVectorMeta (*)(const Eigen::Matrix<double, 2, 1>&);
using DerivedVec3Fn = DerivedVec3<double> (*)(const Eigen::Matrix<double, 3, 1>&);
using WrongMeasObsFn =
    Eigen::Matrix<double, 3, 1> (*)(const Eigen::Matrix<double, 2, 1>&);
using WrongMeasResFn = Eigen::Matrix<double, 3, 1> (*)(
    const Eigen::Matrix<double, 2, 1>&, const Eigen::Matrix<double, 2, 1>&);

// 对成员函数指针 std::invocable 为真，但直接调用约束必须将其拒绝 /
// A matching member-function pointer satisfies std::invocable yet must be rejected by
// direct-call constraints.
static_assert(std::invocable<StateMemberFn2&, const StateVec2&>);
static_assert(!CanPredictWith<DoubleFilter2, StateMemberFn2>);
static_assert(!CanUpdateObsWith<DoubleFilter2, 2, StateMemberFn2>);
static_assert(!CanPredictWith<DoubleFilter2, WrongDimFn2>);
static_assert(!CanPredictWith<DoubleFilter2, DynamicVecFn2>);
static_assert(!CanPredictWith<DoubleFilter2, BadScalarFn2>);
static_assert(!CanPredictWith<DoubleFilter2, NonEigenFn2>);
static_assert(!CanPredictWith<DoubleFilter2, VoidFn2>);
static_assert(!CanPredictWith<DoubleFilter2, FakeVectorMetaFn>);
static_assert(CanPredictWith<DoubleFilter3, DerivedVec3Fn>);
static_assert(CanUpdateObsWith<DoubleFilter3, 3, DerivedVec3Fn>);
static_assert(!CanUpdateObsWith<DoubleFilter2, 2, WrongMeasObsFn>);
static_assert(!CanUpdateResWith<DoubleFilter2, 2, WrongMeasResFn>);

template <typename DerivedA, typename DerivedB>
void ExpectMatrixNear(const Eigen::MatrixBase<DerivedA>& actual,
                      const Eigen::MatrixBase<DerivedB>& expected, double tol)
{
  TEST_ASSERT(actual.rows() == expected.rows());
  TEST_ASSERT(actual.cols() == expected.cols());
  for (Eigen::Index r = 0; r < actual.rows(); ++r)
  {
    for (Eigen::Index c = 0; c < actual.cols(); ++c)
    {
      const double diff = std::abs(static_cast<double>(actual(r, c)) -
                                   static_cast<double>(expected(r, c)));
      TEST_ASSERT(diff <= tol);
    }
  }
}

template <typename DerivedA, typename DerivedB>
void ExpectMatrixExact(const Eigen::MatrixBase<DerivedA>& actual,
                       const Eigen::MatrixBase<DerivedB>& expected)
{
  TEST_ASSERT(actual.rows() == expected.rows());
  TEST_ASSERT(actual.cols() == expected.cols());
  for (Eigen::Index r = 0; r < actual.rows(); ++r)
  {
    for (Eigen::Index c = 0; c < actual.cols(); ++c)
    {
      TEST_ASSERT(actual(r, c) == expected(r, c));
    }
  }
}

template <typename Scalar>
void TestLinearConstantVelocityAndZeroQ()
{
  using Filter = LibXR::EKF<2, Scalar>;
  using Vec2 = typename Filter::StateVector;
  using Mat2 = typename Filter::StateCovariance;
  using Meas1 = typename Filter::template MeasVector<1>;
  using Obs1 = typename Filter::template ObservationMatrix<1>;
  using Cov1 = typename Filter::template MeasCovariance<1>;

  const Scalar tol = TestTol<Scalar>();

  Vec2 x0;
  x0 << static_cast<Scalar>(1.0), static_cast<Scalar>(2.0);
  Mat2 p0_asym;
  p0_asym << static_cast<Scalar>(2.0), static_cast<Scalar>(0.2), static_cast<Scalar>(0.4),
      static_cast<Scalar>(1.0);

  Filter ekf(x0, p0_asym);
  Mat2 expected_p0;
  expected_p0 << static_cast<Scalar>(2.0), static_cast<Scalar>(0.3),
      static_cast<Scalar>(0.3), static_cast<Scalar>(1.0);
  ExpectMatrixNear(ekf.GetState(), x0, static_cast<double>(StrictTol<Scalar>()));
  ExpectMatrixNear(ekf.GetCovariance(), expected_p0,
                   static_cast<double>(StrictTol<Scalar>()));

  const Scalar dt = static_cast<Scalar>(0.1);
  Mat2 F;
  F << static_cast<Scalar>(1.0), dt, static_cast<Scalar>(0.0), static_cast<Scalar>(1.0);
  const Mat2 q_zero = Mat2::Zero();

  // 先验证 Q = 0 的单步预测闭式结果，并在更新前检查预测协方差精确对称性 /
  // Verify single-step prediction with Q = 0 and exact pre-update covariance symmetry.
  TEST_ASSERT(ekf.Predict(F, q_zero) == Filter::Status::OK);
  const Vec2 expected_x1 = F * x0;
  const Mat2 expected_p1_raw = F * expected_p0 * F.transpose();
  const Mat2 expected_p1 = static_cast<Scalar>(0.5) * expected_p1_raw +
                           static_cast<Scalar>(0.5) * expected_p1_raw.transpose();
  ExpectMatrixNear(ekf.GetState(), expected_x1, static_cast<double>(tol));
  ExpectMatrixNear(ekf.GetCovariance(), expected_p1, static_cast<double>(tol));
  ExpectMatrixExact(ekf.GetCovariance(), ekf.GetCovariance().transpose().eval());

  // 用会产生 ULP 非对称的矩阵验证 Predict 对称化确实生效 /
  // Verify Predict symmetrization eliminates ULP-level product asymmetry.
  {
    using Filter3 = LibXR::EKF<3, Scalar>;
    using Vec3 = typename Filter3::StateVector;
    using Mat3 = typename Filter3::StateCovariance;

    Mat3 p_round;
    p_round << static_cast<Scalar>(3.1), static_cast<Scalar>(0.3),
        static_cast<Scalar>(-0.7), static_cast<Scalar>(0.3), static_cast<Scalar>(3.7),
        static_cast<Scalar>(0.9), static_cast<Scalar>(-0.7), static_cast<Scalar>(0.9),
        static_cast<Scalar>(2.4);
    Mat3 f_round;
    f_round << static_cast<Scalar>(1.3), static_cast<Scalar>(-0.7),
        static_cast<Scalar>(0.2), static_cast<Scalar>(0.11), static_cast<Scalar>(1.7),
        static_cast<Scalar>(-0.4), static_cast<Scalar>(-0.3), static_cast<Scalar>(0.17),
        static_cast<Scalar>(0.9);
    const Mat3 q_round = Mat3::Identity() * static_cast<Scalar>(1e-2);

    Filter3 ekf_sym(Vec3::Zero(), p_round);
    const Mat3 p_raw_check =
        f_round * ekf_sym.GetCovariance() * f_round.transpose() + q_round;
    TEST_ASSERT((p_raw_check - p_raw_check.transpose()).cwiseAbs().maxCoeff() >
                static_cast<Scalar>(0));
    TEST_ASSERT(ekf_sym.Predict(f_round, q_round) == Filter3::Status::OK);
    ExpectMatrixExact(ekf_sym.GetCovariance(),
                      ekf_sym.GetCovariance().transpose().eval());
  }

  // 解析一步 Joseph 后验协方差校验（缺少 K*R*K^T 时直接暴露误差）/
  // Analytical single-step Joseph posterior covariance check (kills dropped K*R*K^T).
  {
    Mat2 p_ana;
    p_ana << static_cast<Scalar>(2.0), static_cast<Scalar>(0.0), static_cast<Scalar>(0.0),
        static_cast<Scalar>(1.0);
    Filter ekf_ana(Vec2::Zero(), p_ana);
    Obs1 h_ana;
    h_ana << static_cast<Scalar>(1.0), static_cast<Scalar>(0.0);
    Cov1 r_ana;
    r_ana << static_cast<Scalar>(2.0);
    Meas1 z_ana;
    z_ana << static_cast<Scalar>(1.0);
    TEST_ASSERT(ekf_ana.Update(z_ana, h_ana, r_ana) == Filter::Status::OK);

    Mat2 p_expected;
    p_expected << static_cast<Scalar>(1.0), static_cast<Scalar>(0.0),
        static_cast<Scalar>(0.0), static_cast<Scalar>(1.0);
    ExpectMatrixNear(ekf_ana.GetCovariance(), p_expected, static_cast<double>(tol));
  }

  // 多步线性常速模型预测+更新收敛验证 / Multi-step CV filter convergence check.
  Vec2 x_init;
  x_init << static_cast<Scalar>(0.0), static_cast<Scalar>(0.0);
  Mat2 p_init = Mat2::Identity() * static_cast<Scalar>(10.0);
  TEST_ASSERT(ekf.Reset(x_init, p_init) == Filter::Status::OK);

  Mat2 Q;
  Q << static_cast<Scalar>(1e-4), static_cast<Scalar>(0.0), static_cast<Scalar>(0.0),
      static_cast<Scalar>(1e-3);
  Obs1 H;
  H << static_cast<Scalar>(1.0), static_cast<Scalar>(0.0);
  Cov1 R;
  R << static_cast<Scalar>(0.05);

  const Scalar true_vel = static_cast<Scalar>(1.5);
  for (int step = 1; step <= 60; ++step)
  {
    TEST_ASSERT(ekf.Predict(F, Q) == Filter::Status::OK);
    Meas1 z;
    z << true_vel * dt * static_cast<Scalar>(step);
    TEST_ASSERT(ekf.Update(z, H, R) == Filter::Status::OK);
    const Mat2& P = ekf.GetCovariance();
    ExpectMatrixNear(P, P.transpose().eval(), static_cast<double>(StrictTol<Scalar>()));
  }

  const Vec2& x_est = ekf.GetState();
  const Scalar expected_pos = true_vel * dt * static_cast<Scalar>(60);
  TEST_ASSERT(std::abs(static_cast<double>(x_est(0) - expected_pos)) < 0.05);
  TEST_ASSERT(std::abs(static_cast<double>(x_est(1) - true_vel)) < 0.05);
}

template <typename Scalar>
void TestHeterogeneousSensorsOnSingleInstance()
{
  using Filter = LibXR::EKF<4, Scalar>;
  using Vec4 = typename Filter::StateVector;
  using Mat4 = typename Filter::StateCovariance;

  const Scalar tol = TestTol<Scalar>();

  Vec4 x0;
  x0 << static_cast<Scalar>(1.0), static_cast<Scalar>(-0.5), static_cast<Scalar>(2.0),
      static_cast<Scalar>(0.25);
  const Mat4 p0 = Mat4::Identity() * static_cast<Scalar>(0.8);
  Filter ekf(x0, p0);

  // 1 维传感器 + 仅传 diagnostics 不开 gate / 1D sensor with diagnostics and no gate.
  Eigen::Matrix<Scalar, 1, 1> z1;
  z1 << static_cast<Scalar>(1.2);
  typename Filter::template ObservationMatrix<1> H1;
  H1 << static_cast<Scalar>(1.0), static_cast<Scalar>(0.0), static_cast<Scalar>(0.0),
      static_cast<Scalar>(0.0);
  Eigen::Matrix<Scalar, 1, 1> R1;
  R1 << static_cast<Scalar>(0.2);

  typename Filter::template UpdateDiagnostics<1> diag1{};
  TEST_ASSERT(ekf.Update(z1, H1, R1, {.diagnostics = &diag1}) == Filter::Status::OK);
  // 期望先验新息 = 1.2 - 1.0 = 0.2, S = 0.8 + 0.2 = 1.0, nis = 0.04
  TEST_ASSERT(std::abs(static_cast<double>(diag1.innovation(0)) - 0.2) <=
              static_cast<double>(tol));
  TEST_ASSERT(std::abs(static_cast<double>(diag1.nis) - 0.04) <=
              static_cast<double>(tol));

  // 2 维传感器 / 2D sensor update.
  typename Filter::template MeasVector<2> z2;
  z2 << static_cast<Scalar>(2.1), static_cast<Scalar>(0.2);
  typename Filter::template ObservationMatrix<2> H2 =
      Filter::template ObservationMatrix<2>::Zero();
  H2(0, 2) = static_cast<Scalar>(1.0);
  H2(1, 3) = static_cast<Scalar>(1.0);
  typename Filter::template MeasCovariance<2> R2 =
      Filter::template MeasCovariance<2>::Identity() * static_cast<Scalar>(0.25);
  typename Filter::template UpdateDiagnostics<2> diag2{};
  TEST_ASSERT(ekf.Update(z2, H2, R2, {.diagnostics = &diag2}) == Filter::Status::OK);
  TEST_ASSERT(std::abs(static_cast<double>(diag2.innovation(0)) - 0.1) <=
              static_cast<double>(tol));
  TEST_ASSERT(std::abs(static_cast<double>(diag2.innovation(1)) + 0.05) <=
              static_cast<double>(tol));

  // 3 维传感器 / 3D sensor update.
  typename Filter::template MeasVector<3> z3;
  z3 << ekf.GetState()(0) + static_cast<Scalar>(0.05),
      ekf.GetState()(1) - static_cast<Scalar>(0.03),
      ekf.GetState()(2) + static_cast<Scalar>(0.02);
  typename Filter::template ObservationMatrix<3> H3 =
      Filter::template ObservationMatrix<3>::Zero();
  H3.template block<3, 3>(0, 0) = Eigen::Matrix<Scalar, 3, 3>::Identity();
  typename Filter::template MeasCovariance<3> R3 =
      Eigen::Matrix<Scalar, 3, 3>::Identity() * static_cast<Scalar>(0.1);
  TEST_ASSERT(ekf.Update(z3, H3, R3) == Filter::Status::OK);
}

template <typename Scalar>
void TestNonlinearModelsAndCustomStateOps()
{
  static_assert(std::is_empty_v<LibXR::DefaultStateAdd>);
  static_assert(std::is_empty_v<WrapFirstComponentAdd>);
  static_assert(std::is_empty_v<ExprAdd>);

  // 无状态策略零内存开销校验 / Verify stateless policy incurs zero storage overhead.
  using WrappedFilter = LibXR::EKF<2, Scalar, WrapFirstComponentAdd>;
  using DefaultFilter = LibXR::EKF<2, Scalar, LibXR::DefaultStateAdd>;
  static_assert(sizeof(WrappedFilter) == sizeof(DefaultFilter));

  using Vec2 = typename WrappedFilter::StateVector;
  using Mat2 = typename WrappedFilter::StateCovariance;
  using Meas1 = typename WrappedFilter::template MeasVector<1>;
  using Obs1 = typename WrappedFilter::template ObservationMatrix<1>;
  using Cov1 = typename WrappedFilter::template MeasCovariance<1>;

  const Scalar tol = TestTol<Scalar>();
  constexpr Scalar kPi = static_cast<Scalar>(LibXR::PI);

  // 1) UpdateWithResidual 跨 +-pi 分支切割 / UpdateWithResidual across +-pi cut.
  {
    Vec2 x0;
    x0 << kPi - static_cast<Scalar>(0.05), static_cast<Scalar>(0.0);
    const Mat2 p0 = Mat2::Identity() * static_cast<Scalar>(0.5);
    WrappedFilter ekf(x0, p0);

    Meas1 z;
    z << -kPi + static_cast<Scalar>(0.15);
    Obs1 H;
    H << static_cast<Scalar>(1.0), static_cast<Scalar>(0.0);
    Cov1 R;
    R << static_cast<Scalar>(0.5);

    typename WrappedFilter::template UpdateDiagnostics<1> diag{};
    const auto z_wrap_sub = [](const Meas1& meas, const Meas1& pred)
    {
      Meas1 diff;
      diff(0) = WrapAngle<Scalar>(meas(0) - pred(0));
      return diff;
    };

    TEST_ASSERT(ekf.UpdateWithResidual(z, H, R, z_wrap_sub, {.diagnostics = &diag}) ==
                WrappedFilter::Status::OK);

    // 未回绕残差约 -2*pi + 0.2，正确回绕残差为 +0.2；
    // K = [0.5, 0]，欧氏和 = pi + 0.05 > pi，经 WrapFirstComponentAdd 回绕至 -pi + 0.05
    TEST_ASSERT(std::abs(static_cast<double>(diag.innovation(0)) - 0.2) <=
                static_cast<double>(tol));
    TEST_ASSERT(std::abs(static_cast<double>(ekf.GetState()(0)) -
                         static_cast<double>(-kPi + static_cast<Scalar>(0.05))) <=
                static_cast<double>(tol));
  }

  // 2) 非线性 f / h + 完整 6 参 Update / Nonlinear Predict + Update(h) + full Update.
  {
    using ExprFilter = LibXR::EKF<2, Scalar, ExprAdd>;
    Vec2 x0;
    x0 << static_cast<Scalar>(1.5), static_cast<Scalar>(0.5);
    const Mat2 p0 = Mat2::Identity() * static_cast<Scalar>(0.2);
    ExprFilter ekf(x0, p0);

    Mat2 F;
    F << static_cast<Scalar>(1.0), static_cast<Scalar>(0.1), static_cast<Scalar>(0.0),
        static_cast<Scalar>(1.0);
    const Mat2 Q = Mat2::Identity() * static_cast<Scalar>(0.01);

    // 返回引用外层变量的惰性乘积表达式，测试 direct-init 物化且避免悬垂引用 / Return
    // a non-dangling Eigen lazy expression to verify direct-init materialization.
    const auto f_fn = [&F](const Vec2& s) { return F * s; };
    TEST_ASSERT(ekf.Predict(F, Q, f_fn) == ExprFilter::Status::OK);
    // x_prior = [1.55, 0.5]
    TEST_ASSERT(std::abs(static_cast<double>(ekf.GetState()(0)) - 1.55) <=
                static_cast<double>(tol));

    // h(x) = [x0^2]
    const auto h_fn = [](const Vec2& s)
    {
      Meas1 y_pred;
      y_pred << s(0) * s(0);
      return y_pred;
    };
    Obs1 H;
    H << static_cast<Scalar>(2.0) * ekf.GetState()(0), static_cast<Scalar>(0.0);
    Cov1 R;
    R << static_cast<Scalar>(0.1);
    Meas1 z;
    z << static_cast<Scalar>(2.5);

    typename ExprFilter::template UpdateDiagnostics<1> diag_h{};
    TEST_ASSERT(ekf.Update(z, H, R, h_fn, {.diagnostics = &diag_h}) ==
                ExprFilter::Status::OK);
    const double expected_innov = 2.5 - 1.55 * 1.55;
    TEST_ASSERT(std::abs(static_cast<double>(diag_h.innovation(0)) - expected_innov) <=
                static_cast<double>(tol));

    // 全 6 参非线性 + 自定义残差表达式回调 / 6-arg overload with expression callbacks.
    const Scalar before = ekf.GetState()(0);
    Meas1 z_full;
    z_full << before * before + static_cast<Scalar>(0.05);
    H << static_cast<Scalar>(2.0) * before, static_cast<Scalar>(0.0);
    const auto sub_expr = [](const Meas1& a, const Meas1& b) { return a - b; };
    TEST_ASSERT(ekf.Update(z_full, H, R, h_fn, sub_expr) == ExprFilter::Status::OK);
  }
}

template <typename Scalar>
void TestAnalyticalNisAndGatingBoundaries()
{
  using Filter = LibXR::EKF<6, Scalar>;
  using Vec6 = typename Filter::StateVector;
  using Mat6 = typename Filter::StateCovariance;
  using Meas5 = typename Filter::template MeasVector<5>;
  using Obs5 = typename Filter::template ObservationMatrix<5>;
  using Cov5 = typename Filter::template MeasCovariance<5>;

  const Scalar tol = TestTol<Scalar>();

  const Vec6 x0 = Vec6::Constant(static_cast<Scalar>(1.0));
  Mat6 p0 = Mat6::Identity();
  p0(0, 1) = static_cast<Scalar>(0.25);
  p0(1, 0) = static_cast<Scalar>(0.25);
  p0(2, 3) = static_cast<Scalar>(-0.15);
  p0(3, 2) = static_cast<Scalar>(-0.15);

  Filter ekf(x0, p0);

  Obs5 H = Obs5::Zero();
  H.template block<5, 5>(0, 0) = Eigen::Matrix<Scalar, 5, 5>::Identity();
  H(0, 5) = static_cast<Scalar>(0.5);

  Cov5 R = Cov5::Identity() * static_cast<Scalar>(0.4);
  R(0, 1) = static_cast<Scalar>(0.1);
  R(1, 0) = static_cast<Scalar>(0.1);
  R(3, 4) = static_cast<Scalar>(-0.08);
  R(4, 3) = static_cast<Scalar>(-0.08);

  Meas5 y_target;
  y_target << static_cast<Scalar>(0.3), static_cast<Scalar>(-0.4),
      static_cast<Scalar>(0.2), static_cast<Scalar>(0.5), static_cast<Scalar>(-0.1);
  const Meas5 z = H * x0 + y_target;

  // 独立参考计算精确 S 与 NIS / Independent reference computation of S and NIS.
  const Cov5 S_ref = H * ekf.GetCovariance() * H.transpose() + R;
  const Meas5 s_inv_y = S_ref.ldlt().solve(y_target);
  const Scalar expected_nis = y_target.dot(s_inv_y);

  // 1) 非法负阈值 / NaN / +Inf 不修改状态、协方差和旧诊断 / Invalid gate thresholds.
  {
    const Mat6 P_saved = ekf.GetCovariance();
    typename Filter::template UpdateDiagnostics<5> diag{};
    diag.innovation = Meas5::Constant(static_cast<Scalar>(42.0));
    diag.nis = static_cast<Scalar>(99.0);
    const Meas5 saved_innov = diag.innovation;

    const Scalar bad_thresholds[] = {
        static_cast<Scalar>(-1e-4),
        std::numeric_limits<Scalar>::quiet_NaN(),
        std::numeric_limits<Scalar>::infinity(),
        -std::numeric_limits<Scalar>::infinity(),
    };

    for (Scalar bad_th : bad_thresholds)
    {
      TEST_ASSERT(ekf.Update(z, H, R, {.gate_threshold = bad_th, .diagnostics = &diag}) ==
                  Filter::Status::INVALID_GATE_THRESHOLD);
      ExpectMatrixExact(ekf.GetState(), x0);
      ExpectMatrixExact(ekf.GetCovariance(), P_saved);
      ExpectMatrixExact(diag.innovation, saved_innov);
      TEST_ASSERT(diag.nis == static_cast<Scalar>(99.0));
    }
  }

  // 2) 门控拒绝：NIS > threshold 时返回 REJECTED_BY_GATE，x_/P_ 不变，写出有效诊断 /
  //    Gate rejection preserves x_/P_ while populating valid diagnostics.
  {
    typename Filter::template UpdateDiagnostics<5> diag{};
    const Mat6 P_before = ekf.GetCovariance();
    const Scalar strict_low_gate = expected_nis * static_cast<Scalar>(0.5);

    TEST_ASSERT(
        ekf.Update(z, H, R, {.gate_threshold = strict_low_gate, .diagnostics = &diag}) ==
        Filter::Status::REJECTED_BY_GATE);
    ExpectMatrixExact(ekf.GetState(), x0);
    ExpectMatrixExact(ekf.GetCovariance(), P_before);
    ExpectMatrixNear(diag.innovation, y_target, static_cast<double>(tol));
    TEST_ASSERT(std::abs(static_cast<double>(diag.nis - expected_nis)) <=
                static_cast<double>(tol));
  }

  // 3) 门限边界 nis == threshold 允许通过 / Exact boundary nis == threshold is accepted.
  {
    Filter ekf_bound(x0, p0);
    typename Filter::template UpdateDiagnostics<5> diag{};
    // 先取一次精确计算得到的 nis 值 / Measure exact computed NIS first.
    TEST_ASSERT(ekf_bound.Update(
                    z, H, R,
                    {.gate_threshold = static_cast<Scalar>(0.0), .diagnostics = &diag}) ==
                Filter::Status::REJECTED_BY_GATE);
    const Scalar exact_nis = diag.nis;

    TEST_ASSERT(ekf_bound.Update(z, H, R, {.gate_threshold = exact_nis}) ==
                Filter::Status::OK);
    TEST_ASSERT(!ekf_bound.GetState().isApprox(x0, static_cast<Scalar>(1e-6)));
  }

  // 4) threshold = 0 且 y = 0 允许通过 / Zero innovation passes threshold = 0.
  {
    Filter ekf_zero(x0, p0);
    const Meas5 z_exact = H * x0;
    typename Filter::template UpdateDiagnostics<5> diag{};
    TEST_ASSERT(ekf_zero.Update(z_exact, H, R,
                                {.gate_threshold = static_cast<Scalar>(0.0),
                                 .diagnostics = &diag}) == Filter::Status::OK);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(0.0));
  }
}

template <typename Scalar>
void TestTransactionalRollbackAndRecovery()
{
  using Filter = LibXR::EKF<2, Scalar>;
  using Vec2 = typename Filter::StateVector;
  using Mat2 = typename Filter::StateCovariance;
  using Meas2 = typename Filter::template MeasVector<2>;
  using Obs2 = typename Filter::template ObservationMatrix<2>;
  using Cov2 = typename Filter::template MeasCovariance<2>;

  const Scalar qnan = std::numeric_limits<Scalar>::quiet_NaN();
  const Scalar inf = std::numeric_limits<Scalar>::infinity();
  const Scalar max_val = std::numeric_limits<Scalar>::max();

  Vec2 x0;
  x0 << static_cast<Scalar>(1.0), static_cast<Scalar>(-2.0);
  const Mat2 p0 = Mat2::Identity() * static_cast<Scalar>(0.5);
  Filter ekf(x0, p0);

  const Mat2 p0_saved = ekf.GetCovariance();
  const Mat2 F_valid = Mat2::Identity();
  const Mat2 Q_valid = Mat2::Identity() * static_cast<Scalar>(0.1);
  const Meas2 z_valid = Meas2::Zero();
  const Obs2 H_valid = Obs2::Identity();
  const Cov2 R_valid = Cov2::Identity() * static_cast<Scalar>(0.2);

  typename Filter::template UpdateDiagnostics<2> diag{};
  diag.innovation = Meas2::Constant(static_cast<Scalar>(7.0));
  diag.nis = static_cast<Scalar>(77.0);
  const Meas2 diag_innov_saved = diag.innovation;

  // 1) 非有限输入 (Predict & Update) -> NON_FINITE_INPUT，不改 x_/P_/diagnostics.
  {
    Mat2 F_bad = F_valid;
    F_bad(0, 1) = qnan;
    TEST_ASSERT(ekf.Predict(F_bad, Q_valid) == Filter::Status::NON_FINITE_INPUT);

    Mat2 Q_bad = Q_valid;
    Q_bad(1, 1) = inf;
    TEST_ASSERT(ekf.Predict(F_valid, Q_bad) == Filter::Status::NON_FINITE_INPUT);

    Meas2 z_bad = z_valid;
    z_bad(0) = qnan;
    TEST_ASSERT(ekf.Update(z_bad, H_valid, R_valid, {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_INPUT);

    Obs2 H_bad = H_valid;
    H_bad(1, 0) = inf;
    TEST_ASSERT(ekf.Update(z_valid, H_bad, R_valid, {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_INPUT);

    Cov2 R_bad = R_valid;
    R_bad(0, 0) = qnan;
    TEST_ASSERT(ekf.Update(z_valid, H_valid, R_bad, {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_INPUT);

    ExpectMatrixExact(ekf.GetState(), x0);
    ExpectMatrixExact(ekf.GetCovariance(), p0_saved);
    ExpectMatrixExact(diag.innovation, diag_innov_saved);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(77.0));
  }

  // 2) 非有限回调输出 (f, h, z_subtract, StateOps::Add) -> NON_FINITE_RESULT.
  {
    const auto f_nan = [&](const Vec2&) { return Vec2::Constant(qnan); };
    TEST_ASSERT(ekf.Predict(F_valid, Q_valid, f_nan) ==
                Filter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(ekf.GetState(), x0);
    ExpectMatrixExact(ekf.GetCovariance(), p0_saved);

    const auto h_nan = [&](const Vec2&) { return Meas2::Constant(inf); };
    TEST_ASSERT(ekf.Update(z_valid, H_valid, R_valid, h_nan, {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(ekf.GetState(), x0);
    ExpectMatrixExact(ekf.GetCovariance(), p0_saved);
    ExpectMatrixExact(diag.innovation, diag_innov_saved);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(77.0));

    const auto sub_nan = [&](const Meas2&, const Meas2&)
    { return Meas2::Constant(qnan); };
    TEST_ASSERT(ekf.UpdateWithResidual(z_valid, H_valid, R_valid, sub_nan,
                                       {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(ekf.GetState(), x0);
    ExpectMatrixExact(ekf.GetCovariance(), p0_saved);
    ExpectMatrixExact(diag.innovation, diag_innov_saved);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(77.0));
  }

  // 3) StateOps::Add 在生成合法诊断后返回非有限状态 -> NON_FINITE_RESULT 且保留新诊断.
  {
    using FailFilter = LibXR::EKF<2, Scalar, FailingStateAdd>;
    FailFilter fail_ekf(x0, p0);
    typename FailFilter::template UpdateDiagnostics<2> post_diag{};
    Meas2 z_test;
    z_test << static_cast<Scalar>(0.5), static_cast<Scalar>(-1.5);
    TEST_ASSERT(fail_ekf.Update(z_test, H_valid, R_valid, {.diagnostics = &post_diag}) ==
                FailFilter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(fail_ekf.GetState(), x0);
    ExpectMatrixExact(fail_ekf.GetCovariance(), p0_saved);
    // y = z_test - H * x0 = [-0.5, 0.5], S = 0.7 * I => nis finite and positive
    TEST_ASSERT(std::isfinite(post_diag.nis));
    TEST_ASSERT(post_diag.nis > static_cast<Scalar>(0.0));
    ExpectMatrixNear(post_diag.innovation, z_test - H_valid * x0,
                     static_cast<double>(TestTol<Scalar>()));
  }

  // 4) 溢出触发 NON_FINITE_RESULT（Predict 与 Update 协方差溢出）/ Overflow tests.
  {
    const Mat2 F_huge = F_valid * (std::sqrt(max_val) * static_cast<Scalar>(2.0));
    TEST_ASSERT(ekf.Predict(F_huge, Q_valid) == Filter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(ekf.GetState(), x0);
    ExpectMatrixExact(ekf.GetCovariance(), p0_saved);

    const Mat2 p_max = Mat2::Identity() * max_val;
    Filter ekf_ovf(Vec2::Zero(), p_max);
    TEST_ASSERT(ekf_ovf.Predict(F_valid, p_max) == Filter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(ekf_ovf.GetState(), Vec2::Zero());
    ExpectMatrixExact(ekf_ovf.GetCovariance(), p_max);

    const Cov2 r_max = Cov2::Identity() * max_val;
    TEST_ASSERT(ekf_ovf.Update(z_valid, H_valid, r_max, {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(ekf_ovf.GetState(), Vec2::Zero());
    ExpectMatrixExact(ekf_ovf.GetCovariance(), p_max);
    ExpectMatrixExact(diag.innovation, diag_innov_saved);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(77.0));
  }

  // 5) 合规 PSD 前置条件下的奇异新息协方差 S -> INVALID_INNOVATION_COVARIANCE.
  {
    // P = 0, R = 0 => S = 0（合法 PSD 但不可 Cholesky 分解）
    Filter ekf_zero(x0, Mat2::Zero());
    const Cov2 R_zero = Cov2::Zero();
    TEST_ASSERT(ekf_zero.Update(z_valid, H_valid, R_zero, {.diagnostics = &diag}) ==
                Filter::Status::INVALID_INNOVATION_COVARIANCE);
    ExpectMatrixExact(ekf_zero.GetState(), x0);
    ExpectMatrixExact(ekf_zero.GetCovariance(), Mat2::Zero());
    ExpectMatrixExact(diag.innovation, diag_innov_saved);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(77.0));

    // 欠秩 PSD 测量噪声矩阵 R = [1, 1; 1, 1] 与 P = 0 => S 奇异
    Cov2 R_rank1;
    R_rank1 << static_cast<Scalar>(1.0), static_cast<Scalar>(1.0),
        static_cast<Scalar>(1.0), static_cast<Scalar>(1.0);
    TEST_ASSERT(ekf_zero.Update(z_valid, H_valid, R_rank1, {.diagnostics = &diag}) ==
                Filter::Status::INVALID_INNOVATION_COVARIANCE);
    ExpectMatrixExact(ekf_zero.GetState(), x0);
    ExpectMatrixExact(ekf_zero.GetCovariance(), Mat2::Zero());
    ExpectMatrixExact(diag.innovation, diag_innov_saved);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(77.0));

    // 有限大新息与正定 S = I 导致 NIS 上溢 -> NON_FINITE_RESULT，且诊断哨兵均不被改写 /
    // Finite innovation with PD S causing NIS overflow preserves diagnostics sentinels.
    Filter ekf_nis_ovf(Vec2::Zero(), Mat2::Zero());
    const Meas2 z_nis_ovf =
        Meas2::Constant(std::sqrt(max_val) * static_cast<Scalar>(0.8));
    const Cov2 r_unit = Cov2::Identity();
    TEST_ASSERT(ekf_nis_ovf.Update(z_nis_ovf, H_valid, r_unit, {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(ekf_nis_ovf.GetState(), Vec2::Zero());
    ExpectMatrixExact(ekf_nis_ovf.GetCovariance(), Mat2::Zero());
    ExpectMatrixExact(diag.innovation, diag_innov_saved);
    TEST_ASSERT(diag.nis == static_cast<Scalar>(77.0));
  }

  // 6) 上述一系列失败之后紧接着执行合法 Predict + Update 仍完全正常恢复 / Recovery.
  TEST_ASSERT(ekf.Predict(F_valid, Q_valid) == Filter::Status::OK);
  TEST_ASSERT(ekf.Update(z_valid, H_valid, R_valid, {.diagnostics = &diag}) ==
              Filter::Status::OK);
  TEST_ASSERT(ekf.GetState().allFinite());
  TEST_ASSERT(ekf.GetCovariance().allFinite());
  TEST_ASSERT(std::isfinite(diag.nis));
}

template <typename Scalar>
void TestResetExtremeSymmetrizationAndJosephLongRun()
{
  using Filter = LibXR::EKF<3, Scalar>;
  using Vec3 = typename Filter::StateVector;
  using Mat3 = typename Filter::StateCovariance;
  using Meas2 = typename Filter::template MeasVector<2>;
  using Obs2 = typename Filter::template ObservationMatrix<2>;
  using Cov2 = typename Filter::template MeasCovariance<2>;

  const Scalar max_val = std::numeric_limits<Scalar>::max();
  const Scalar qnan = std::numeric_limits<Scalar>::quiet_NaN();
  const Scalar inf = std::numeric_limits<Scalar>::infinity();

  const Vec3 x0 = Vec3::UnitX();
  const Mat3 p0 = Mat3::Identity();
  Filter ekf(x0, p0);

  // 极值对称化：P = 0.7 * max * I 不能因先相加再乘 0.5 而溢出 /
  // Extreme symmetrization: 0.7 * max * I must not overflow.
  {
    const Vec3 x_ext = Vec3::Zero();
    const Mat3 p_ext = Mat3::Identity() * (static_cast<Scalar>(0.7) * max_val);
    TEST_ASSERT(ekf.Reset(x_ext, p_ext) == Filter::Status::OK);
    TEST_ASSERT(ekf.GetCovariance().allFinite());
    ExpectMatrixNear(ekf.GetCovariance(), p_ext,
                     static_cast<double>(p_ext(0, 0) * static_cast<Scalar>(1e-5)));
  }

  // 非法 Reset 不破坏原状态与协方差 / Invalid Reset preserves prior state.
  {
    const Vec3 valid_x = Vec3::Constant(static_cast<Scalar>(2.0));
    Mat3 valid_p_asym = Mat3::Identity();
    valid_p_asym(0, 2) = static_cast<Scalar>(0.2);
    TEST_ASSERT(ekf.Reset(valid_x, valid_p_asym) == Filter::Status::OK);
    Mat3 expected_p = Mat3::Identity();
    expected_p(0, 2) = static_cast<Scalar>(0.1);
    expected_p(2, 0) = static_cast<Scalar>(0.1);
    ExpectMatrixNear(ekf.GetCovariance(), expected_p,
                     static_cast<double>(StrictTol<Scalar>()));
    const Mat3 valid_p = ekf.GetCovariance();

    Vec3 bad_x = valid_x;
    bad_x(1) = qnan;
    TEST_ASSERT(ekf.Reset(bad_x, Mat3::Identity()) == Filter::Status::NON_FINITE_INPUT);
    ExpectMatrixExact(ekf.GetState(), valid_x);
    ExpectMatrixExact(ekf.GetCovariance(), valid_p);

    Mat3 bad_p = Mat3::Identity();
    bad_p(2, 2) = inf;
    TEST_ASSERT(ekf.Reset(Vec3::Zero(), bad_p) == Filter::Status::NON_FINITE_INPUT);
    ExpectMatrixExact(ekf.GetState(), valid_x);
    ExpectMatrixExact(ekf.GetCovariance(), valid_p);
  }

  // 次正规对角元在构造、Reset 与 Q=0 预测对称化中不得被冲刷归零，且应保留 DerivedVec3
  // 支持 / Subnormal diagonals must survive construction, Reset, and Q=0 Predict without
  // flush.
  {
    const Scalar tiny = std::numeric_limits<Scalar>::denorm_min();
    const Mat3 p_sub = Mat3::Identity() * tiny;
    Filter ekf_sub(Vec3::Zero(), p_sub);
    TEST_ASSERT(ekf_sub.GetCovariance()(0, 0) == tiny);
    TEST_ASSERT(ekf_sub.GetCovariance()(2, 2) == tiny);

    TEST_ASSERT(ekf_sub.Predict(Mat3::Identity(), Mat3::Zero()) == Filter::Status::OK);
    TEST_ASSERT(ekf_sub.GetCovariance()(0, 0) == tiny);

    TEST_ASSERT(ekf_sub.Reset(Vec3::Zero(), p_sub) == Filter::Status::OK);
    TEST_ASSERT(ekf_sub.GetCovariance()(1, 1) == tiny);

    // 验证继承自 Eigen::Matrix 的类（如 LibXR::Position/Axis）可直接用于 f/h /
    // Verify Eigen::Matrix subclasses (like LibXR::Position/Axis) work directly in f/h.
    TEST_ASSERT(ekf_sub.Reset(Vec3::Constant(static_cast<Scalar>(1.0)),
                              Mat3::Identity()) == Filter::Status::OK);
    const auto f_derived = [](const Vec3& s)
    { return DerivedVec3<Scalar>(s * static_cast<Scalar>(2.0)); };
    const auto h_derived = [](const Vec3& s) { return DerivedVec3<Scalar>(s); };
    const Mat3 f_id = Mat3::Identity();
    const Mat3 q_der = Mat3::Identity() * static_cast<Scalar>(0.1);
    const Vec3 z_der = Vec3::Constant(static_cast<Scalar>(2.0));
    const Mat3 r_der = Mat3::Identity() * static_cast<Scalar>(0.5);
    TEST_ASSERT(ekf_sub.Predict(f_id, q_der, f_derived) == Filter::Status::OK);
    TEST_ASSERT(ekf_sub.Update(z_der, f_id, r_der, h_derived) == Filter::Status::OK);
  }

  // 长程 Joseph 协方差性质（含 Q = 0 与病态小 R）/ Long-run Joseph PSD & symmetry.
  {
    const Vec3 init_x = Vec3::Zero();
    const Mat3 init_p = Mat3::Identity() * static_cast<Scalar>(100.0);
    TEST_ASSERT(ekf.Reset(init_x, init_p) == Filter::Status::OK);

    Mat3 F = Mat3::Identity();
    F(0, 1) = static_cast<Scalar>(0.02);
    F(1, 2) = static_cast<Scalar>(0.02);
    const Mat3 Q_zero = Mat3::Zero();

    Obs2 H = Obs2::Zero();
    H(0, 0) = static_cast<Scalar>(1.0);
    H(1, 1) = static_cast<Scalar>(1.0);
    Cov2 R = Cov2::Identity() * static_cast<Scalar>(1e-3);

    for (int i = 0; i < 400; ++i)
    {
      TEST_ASSERT(ekf.Predict(F, Q_zero) == Filter::Status::OK);
      Meas2 z;
      z << static_cast<Scalar>(1.0), static_cast<Scalar>(0.5);
      TEST_ASSERT(ekf.Update(z, H, R) == Filter::Status::OK);

      const Mat3& P = ekf.GetCovariance();
      TEST_ASSERT(P.allFinite());
      ExpectMatrixExact(P, P.transpose().eval());
      Eigen::LDLT<Mat3> ldlt(P);
      TEST_ASSERT(ldlt.info() == Eigen::Success);
      TEST_ASSERT(ldlt.isPositive());
    }
  }
}

template <int StateDim, int MeasDim, typename Scalar>
void TestDimensionNoMallocAndBasicStep()
{
  using Filter = LibXR::EKF<StateDim, Scalar>;
  using StateVec = typename Filter::StateVector;
  using StateMat = typename Filter::StateCovariance;
  using MeasVec = typename Filter::template MeasVector<MeasDim>;
  using ObsMat = typename Filter::template ObservationMatrix<MeasDim>;
  using MeasCov = typename Filter::template MeasCovariance<MeasDim>;

  const StateVec x0 = StateVec::Constant(static_cast<Scalar>(0.5));
  const StateMat p0 = StateMat::Identity() * static_cast<Scalar>(2.0);
  Filter ekf(x0, p0);

  const StateMat F = StateMat::Identity();
  const StateMat Q = StateMat::Identity() * static_cast<Scalar>(0.05);
  ObsMat H = ObsMat::Zero();
  for (int i = 0; i < StateDim && i < MeasDim; ++i)
  {
    H(i, i) = static_cast<Scalar>(1.0);
  }
  const MeasVec z = MeasVec::Constant(static_cast<Scalar>(1.0));
  const MeasCov R = MeasCov::Identity() * static_cast<Scalar>(0.25);

  TEST_ASSERT(ekf.Predict(F, Q) == Filter::Status::OK);
  typename Filter::template UpdateDiagnostics<MeasDim> diag{};
  TEST_ASSERT(ekf.Update(z, H, R,
                         {.gate_threshold = static_cast<Scalar>(100.0),
                          .diagnostics = &diag}) == Filter::Status::OK);
  TEST_ASSERT(ekf.GetState().allFinite());
  TEST_ASSERT(ekf.GetCovariance().allFinite());
  TEST_ASSERT(std::isfinite(diag.nis));
}

template <typename Scalar>
void RunAllForScalar()
{
  NoMallocGuard guard;

  TestLinearConstantVelocityAndZeroQ<Scalar>();
  TestHeterogeneousSensorsOnSingleInstance<Scalar>();
  TestNonlinearModelsAndCustomStateOps<Scalar>();
  TestAnalyticalNisAndGatingBoundaries<Scalar>();
  TestTransactionalRollbackAndRecovery<Scalar>();
  TestResetExtremeSymmetrizationAndJosephLongRun<Scalar>();

  TestDimensionNoMallocAndBasicStep<1, 1, Scalar>();
  TestDimensionNoMallocAndBasicStep<2, 1, Scalar>();
  TestDimensionNoMallocAndBasicStep<3, 2, Scalar>();
  TestDimensionNoMallocAndBasicStep<4, 2, Scalar>();
  TestDimensionNoMallocAndBasicStep<6, 3, Scalar>();
  TestDimensionNoMallocAndBasicStep<12, 6, Scalar>();
}

#if defined(LIBXR_SYSTEM_POSIX_HOST)
void ExpectChildExitCode(void (*fn)(), int expected_code)
{
  std::fflush(nullptr);
  const pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    fn();
    _exit(0);
  }
  int status = 0;
  pid_t waited;
  do
  {
    waited = waitpid(child, &status, 0);
  } while (waited == -1 && errno == EINTR);
  TEST_ASSERT(waited == child);
  TEST_ASSERT(WIFEXITED(status));
  TEST_ASSERT(WEXITSTATUS(status) == expected_code);
}

void TriggerDynamicEigenAllocation()
{
  g_expect_eigen_assert_exit = true;
  NoMallocGuard guard;
  Eigen::VectorXd dynamic_vec(4);
  dynamic_vec.setOnes();
  volatile double sink = dynamic_vec(0);
  (void)sink;
}

#if defined(LIBXR_DEBUG_BUILD)
void TriggerNonFiniteCtorAssert()
{
  using Filter = LibXR::EKF<2, double>;
  g_expect_ctor_assert_exit = true;
  typename Filter::StateVector bad_x = Filter::StateVector::Zero();
  bad_x(0) = std::numeric_limits<double>::quiet_NaN();
  Filter ekf(bad_x, Filter::StateCovariance::Identity());
  (void)ekf;
}
#endif
#endif

}  // namespace

int main()
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  ExpectChildExitCode(&TriggerDynamicEigenAllocation, EXIT_EIGEN_ASSERT);
#if defined(LIBXR_DEBUG_BUILD)
  ExpectChildExitCode(&TriggerNonFiniteCtorAssert, EXIT_CTOR_ASSERT);
#endif
#endif

  RunAllForScalar<double>();
  RunAllForScalar<float>();
  return 0;
}
