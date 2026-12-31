/**
 * @file test_ekf.cpp
 * @brief 独立单 TU 固定尺寸 EKF 完整功能与零堆分配测试 /
 *        Standalone single-TU fixed-size EKF functional and zero-malloc tests.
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
constexpr int EXIT_EIGEN_ASSERT = 42, EXIT_CTOR_ASSERT = 43;
bool expect_eigen_assert_exit = false, expect_ctor_assert_exit = false;
}  // namespace

#undef eigen_assert
#define eigen_assert(x)                                       \
  do                                                          \
  {                                                           \
    if (!(x))                                                 \
    {                                                         \
      if (expect_eigen_assert_exit) _exit(EXIT_EIGEN_ASSERT); \
      TEST_ASSERT(x);                                         \
    }                                                         \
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
  if (expect_ctor_assert_exit) _exit(EXIT_CTOR_ASSERT);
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
  return std::is_same_v<Scalar, double> ? Scalar(1e-10) : Scalar(1e-4);
}
template <typename Scalar>
constexpr Scalar StrictTol()
{
  return std::is_same_v<Scalar, double> ? Scalar(1e-12) : Scalar(1e-5);
}

template <typename Scalar>
Scalar WrapAngle(Scalar angle)
{
  constexpr Scalar PI = static_cast<Scalar>(LibXR::PI);
  constexpr Scalar TWO_PI = static_cast<Scalar>(LibXR::TWO_PI);
  Scalar w = std::fmod(angle + PI, TWO_PI);
  return (w < static_cast<Scalar>(0)) ? (w + TWO_PI - PI) : (w - PI);
}

struct WrapFirstComponentAdd
{
  template <typename SV>
  static auto Add(const SV& state, const SV& delta)
  {
    SV out = state + delta;
    out(0) = WrapAngle<typename SV::Scalar>(out(0));
    return out;
  }
};
struct ExprAdd
{
  template <typename SV>
  static auto Add(const SV& state, const SV& delta)
  {
    return state + delta;
  }
};
struct FailingStateAdd
{
  template <typename SV>
  static SV Add(const SV& state, const SV& delta)
  {
    SV out = state + delta;
    out(0) = std::numeric_limits<typename SV::Scalar>::quiet_NaN();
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
  static constexpr Eigen::Index RowsAtCompileTime = 2, ColsAtCompileTime = 1;
};
template <typename Scalar>
struct DerivedVec3 : public Eigen::Matrix<Scalar, 3, 1>
{
  using Eigen::Matrix<Scalar, 3, 1>::Matrix;
};

using F2 = LibXR::EKF<2, double>;
using F3 = LibXR::EKF<3, double>;
using MemFn2 = decltype(&F2::StateVector::eval);
static_assert(std::invocable<MemFn2&, const F2::StateVector&>);
static_assert(!CanPredictWith<F2, MemFn2> && !CanUpdateObsWith<F2, 2, MemFn2>);
static_assert(
    !CanPredictWith<F2, Eigen::Matrix<double, 3, 1> (*)(const F2::StateVector&)>);
static_assert(!CanPredictWith<
              F2, Eigen::Matrix<double, Eigen::Dynamic, 1> (*)(const F2::StateVector&)>);
static_assert(
    !CanPredictWith<F2, Eigen::Matrix<float, 2, 1> (*)(const F2::StateVector&)>);
static_assert(!CanPredictWith<F2, int (*)(const F2::StateVector&)>);
static_assert(!CanPredictWith<F2, void (*)(const F2::StateVector&)>);
static_assert(!CanPredictWith<F2, FakeVectorMeta (*)(const F2::StateVector&)>);
static_assert(CanPredictWith<F3, DerivedVec3<double> (*)(const F3::StateVector&)>);
static_assert(CanUpdateObsWith<F3, 3, DerivedVec3<double> (*)(const F3::StateVector&)>);
static_assert(
    !CanUpdateObsWith<F2, 2, Eigen::Matrix<double, 3, 1> (*)(const F2::StateVector&)>);
static_assert(!CanUpdateResWith<F2, 2,
                                Eigen::Matrix<double, 3, 1> (*)(const F2::StateVector&,
                                                                const F2::StateVector&)>);

template <typename A, typename B>
void ExpectMatrixNear(const Eigen::MatrixBase<A>& a, const Eigen::MatrixBase<B>& b,
                      double tol)
{
  TEST_ASSERT(a.rows() == b.rows() && a.cols() == b.cols());
  for (Eigen::Index r = 0; r < a.rows(); ++r)
    for (Eigen::Index c = 0; c < a.cols(); ++c)
      TEST_ASSERT(std::abs(static_cast<double>(a(r, c)) - static_cast<double>(b(r, c))) <=
                  tol);
}

template <typename A, typename B>
void ExpectMatrixExact(const Eigen::MatrixBase<A>& a, const Eigen::MatrixBase<B>& b)
{
  TEST_ASSERT(a.rows() == b.rows() && a.cols() == b.cols());
  for (Eigen::Index r = 0; r < a.rows(); ++r)
    for (Eigen::Index c = 0; c < a.cols(); ++c) TEST_ASSERT(a(r, c) == b(r, c));
}

template <typename Filter, typename Diag>
void ExpectRolledBack(const Filter& ekf, const typename Filter::StateVector& x0,
                      const typename Filter::StateCovariance& p0, const Diag& diag,
                      const decltype(diag.innovation)& saved_innov,
                      typename Filter::StateVector::Scalar saved_nis)
{
  ExpectMatrixExact(ekf.GetState(), x0);
  ExpectMatrixExact(ekf.GetCovariance(), p0);
  ExpectMatrixExact(diag.innovation, saved_innov);
  TEST_ASSERT(diag.nis == saved_nis);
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
  x0 << Scalar(1.0), Scalar(2.0);
  Mat2 p0_asym;
  p0_asym << Scalar(2.0), Scalar(0.2), Scalar(0.4), Scalar(1.0);
  Filter ekf(x0, p0_asym);
  Mat2 exp_p0;
  exp_p0 << Scalar(2.0), Scalar(0.3), Scalar(0.3), Scalar(1.0);
  ExpectMatrixNear(ekf.GetState(), x0, double(StrictTol<Scalar>()));
  ExpectMatrixNear(ekf.GetCovariance(), exp_p0, double(StrictTol<Scalar>()));

  const Scalar dt = Scalar(0.1);
  Mat2 F;
  F << Scalar(1.0), dt, Scalar(0.0), Scalar(1.0);
  TEST_ASSERT(ekf.Predict(F, Mat2::Zero()) == Filter::Status::OK);
  const Mat2 p1_raw = F * exp_p0 * F.transpose();
  const Mat2 exp_p1 = Scalar(0.5) * p1_raw + Scalar(0.5) * p1_raw.transpose();
  ExpectMatrixNear(ekf.GetState(), F * x0, double(tol));
  ExpectMatrixNear(ekf.GetCovariance(), exp_p1, double(tol));
  ExpectMatrixExact(ekf.GetCovariance(), ekf.GetCovariance().transpose().eval());

  {
    using Filter3 = LibXR::EKF<3, Scalar>;
    using Vec3 = typename Filter3::StateVector;
    using Mat3 = typename Filter3::StateCovariance;
    Mat3 p_r, f_r;
    p_r << Scalar(3.1), Scalar(0.3), Scalar(-0.7), Scalar(0.3), Scalar(3.7), Scalar(0.9),
        Scalar(-0.7), Scalar(0.9), Scalar(2.4);
    f_r << Scalar(1.3), Scalar(-0.7), Scalar(0.2), Scalar(0.11), Scalar(1.7),
        Scalar(-0.4), Scalar(-0.3), Scalar(0.17), Scalar(0.9);
    const Mat3 q_r = Mat3::Identity() * Scalar(1e-2);
    Filter3 ekf_sym(Vec3::Zero(), p_r);
    const Mat3 raw = f_r * ekf_sym.GetCovariance() * f_r.transpose() + q_r;
    TEST_ASSERT((raw - raw.transpose()).cwiseAbs().maxCoeff() > Scalar(0));
    TEST_ASSERT(ekf_sym.Predict(f_r, q_r) == Filter3::Status::OK);
    ExpectMatrixExact(ekf_sym.GetCovariance(),
                      ekf_sym.GetCovariance().transpose().eval());
  }

  {
    Mat2 p_a;
    p_a << Scalar(2.0), Scalar(0.0), Scalar(0.0), Scalar(1.0);
    Filter ekf_a(Vec2::Zero(), p_a);
    Obs1 h_a;
    h_a << Scalar(1.0), Scalar(0.0);
    TEST_ASSERT(ekf_a.template Update<1>(Meas1::Constant(Scalar(1.0)), h_a,
                                         Cov1::Constant(Scalar(2.0))) ==
                Filter::Status::OK);
    Mat2 p_exp;
    p_exp << Scalar(1.0), Scalar(0.0), Scalar(0.0), Scalar(1.0);
    ExpectMatrixNear(ekf_a.GetCovariance(), p_exp, double(tol));
  }

  TEST_ASSERT(ekf.Reset(Vec2::Zero(), Mat2::Identity() * Scalar(10.0)) ==
              Filter::Status::OK);
  Mat2 Q;
  Q << Scalar(1e-4), Scalar(0.0), Scalar(0.0), Scalar(1e-3);
  Obs1 H;
  H << Scalar(1.0), Scalar(0.0);
  Cov1 R = Cov1::Constant(Scalar(0.05));
  const Scalar true_vel = Scalar(1.5);
  for (int step = 1; step <= 60; ++step)
  {
    TEST_ASSERT(ekf.Predict(F, Q) == Filter::Status::OK);
    TEST_ASSERT(ekf.template Update<1>(Meas1::Constant(true_vel * dt * Scalar(step)), H,
                                       R) == Filter::Status::OK);
    ExpectMatrixNear(ekf.GetCovariance(), ekf.GetCovariance().transpose().eval(),
                     double(StrictTol<Scalar>()));
  }
  TEST_ASSERT(std::abs(double(ekf.GetState()(0) - true_vel * dt * Scalar(60))) < 0.05 &&
              std::abs(double(ekf.GetState()(1) - true_vel)) < 0.05);
}

template <typename Scalar>
void TestHeterogeneousSensorsOnSingleInstance()
{
  using Filter = LibXR::EKF<4, Scalar>;
  using Vec4 = typename Filter::StateVector;
  using Mat4 = typename Filter::StateCovariance;
  const Scalar tol = TestTol<Scalar>();

  Vec4 x0;
  x0 << Scalar(1.0), Scalar(-0.5), Scalar(2.0), Scalar(0.25);
  Filter ekf(x0, Mat4::Identity() * Scalar(0.8));

  typename Filter::template ObservationMatrix<1> H1 =
      Filter::template ObservationMatrix<1>::Zero();
  H1(0, 0) = Scalar(1.0);
  typename Filter::template UpdateDiagnostics<1> d1{};
  TEST_ASSERT(ekf.template Update<1>(Eigen::Matrix<Scalar, 1, 1>::Constant(Scalar(1.2)),
                                     H1,
                                     Eigen::Matrix<Scalar, 1, 1>::Constant(Scalar(0.2)),
                                     {.diagnostics = &d1}) == Filter::Status::OK);
  TEST_ASSERT(std::abs(double(d1.innovation(0)) - 0.2) <= double(tol) &&
              std::abs(double(d1.nis) - 0.04) <= double(tol));

  typename Filter::template MeasVector<2> z2;
  z2 << Scalar(2.1), Scalar(0.2);
  typename Filter::template ObservationMatrix<2> H2 =
      Filter::template ObservationMatrix<2>::Zero();
  H2(0, 2) = Scalar(1.0);
  H2(1, 3) = Scalar(1.0);
  typename Filter::template UpdateDiagnostics<2> d2{};
  TEST_ASSERT(ekf.template Update<2>(
                  z2, H2, Filter::template MeasCovariance<2>::Identity() * Scalar(0.25),
                  {.diagnostics = &d2}) == Filter::Status::OK);
  TEST_ASSERT(std::abs(double(d2.innovation(0)) - 0.1) <= double(tol) &&
              std::abs(double(d2.innovation(1)) + 0.05) <= double(tol));

  typename Filter::template MeasVector<3> z3;
  z3 << ekf.GetState()(0) + Scalar(0.05), ekf.GetState()(1) - Scalar(0.03),
      ekf.GetState()(2) + Scalar(0.02);
  typename Filter::template ObservationMatrix<3> H3 =
      Filter::template ObservationMatrix<3>::Zero();
  H3.template block<3, 3>(0, 0) = Eigen::Matrix<Scalar, 3, 3>::Identity();
  TEST_ASSERT(ekf.template Update<3>(
                  z3, H3, Eigen::Matrix<Scalar, 3, 3>::Identity() * Scalar(0.1)) ==
              Filter::Status::OK);
}

template <typename Scalar>
void TestNonlinearModelsAndCustomStateOps()
{
  static_assert(std::is_empty_v<LibXR::DefaultStateAdd> &&
                std::is_empty_v<WrapFirstComponentAdd> && std::is_empty_v<ExprAdd>);
  using WrappedFilter = LibXR::EKF<2, Scalar, WrapFirstComponentAdd>;
  using DefaultFilter = LibXR::EKF<2, Scalar, LibXR::DefaultStateAdd>;
  static_assert(sizeof(WrappedFilter) == sizeof(DefaultFilter));

  using Vec2 = typename WrappedFilter::StateVector;
  using Mat2 = typename WrappedFilter::StateCovariance;
  using Meas1 = typename WrappedFilter::template MeasVector<1>;
  using Obs1 = typename WrappedFilter::template ObservationMatrix<1>;
  using Cov1 = typename WrappedFilter::template MeasCovariance<1>;
  const Scalar tol = TestTol<Scalar>();
  constexpr Scalar PI = static_cast<Scalar>(LibXR::PI);

  {
    Vec2 x0;
    x0 << PI - Scalar(0.05), Scalar(0.0);
    WrappedFilter ekf(x0, Mat2::Identity() * Scalar(0.5));
    Obs1 H;
    H << Scalar(1.0), Scalar(0.0);
    typename WrappedFilter::template UpdateDiagnostics<1> diag{};
    auto z_sub = [](const Meas1& m, const Meas1& p)
    { return Meas1::Constant(WrapAngle<Scalar>(m(0) - p(0))); };
    TEST_ASSERT(ekf.template UpdateWithResidual<1>(
                    Meas1::Constant(-PI + Scalar(0.15)), H, Cov1::Constant(Scalar(0.5)),
                    z_sub, {.diagnostics = &diag}) == WrappedFilter::Status::OK);
    TEST_ASSERT(std::abs(double(diag.innovation(0)) - 0.2) <= double(tol) &&
                std::abs(double(ekf.GetState()(0) - (-PI + Scalar(0.05)))) <=
                    double(tol));
  }

  {
    using ExprFilter = LibXR::EKF<2, Scalar, ExprAdd>;
    Vec2 x0;
    x0 << Scalar(1.5), Scalar(0.5);
    ExprFilter ekf(x0, Mat2::Identity() * Scalar(0.2));
    Mat2 F;
    F << Scalar(1.0), Scalar(0.1), Scalar(0.0), Scalar(1.0);
    TEST_ASSERT(ekf.Predict(F, Mat2::Identity() * Scalar(0.01), [&F](const Vec2& s)
                            { return F * s; }) == ExprFilter::Status::OK);
    TEST_ASSERT(std::abs(double(ekf.GetState()(0)) - 1.55) <= double(tol));

    auto h_fn = [](const Vec2& s) { return Meas1::Constant(s(0) * s(0)); };
    Obs1 H;
    H << Scalar(2.0) * ekf.GetState()(0), Scalar(0.0);
    Cov1 R = Cov1::Constant(Scalar(0.1));
    typename ExprFilter::template UpdateDiagnostics<1> diag{};
    TEST_ASSERT(ekf.template Update<1>(Meas1::Constant(Scalar(2.5)), H, R, h_fn,
                                       {.diagnostics = &diag}) == ExprFilter::Status::OK);
    TEST_ASSERT(std::abs(double(diag.innovation(0)) - (2.5 - 1.55 * 1.55)) <=
                double(tol));

    const Scalar before = ekf.GetState()(0);
    H << Scalar(2.0) * before, Scalar(0.0);
    TEST_ASSERT(ekf.template Update<1>(Meas1::Constant(before * before + Scalar(0.05)), H,
                                       R, h_fn, [](const Meas1& a, const Meas1& b)
                                       { return a - b; }) == ExprFilter::Status::OK);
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

  const Vec6 x0 = Vec6::Constant(Scalar(1.0));
  Mat6 p0 = Mat6::Identity();
  p0(0, 1) = p0(1, 0) = Scalar(0.25);
  p0(2, 3) = p0(3, 2) = Scalar(-0.15);
  Filter ekf(x0, p0);

  Obs5 H = Obs5::Zero();
  H.template block<5, 5>(0, 0) = Eigen::Matrix<Scalar, 5, 5>::Identity();
  H(0, 5) = Scalar(0.5);
  Cov5 R = Cov5::Identity() * Scalar(0.4);
  R(0, 1) = R(1, 0) = Scalar(0.1);
  R(3, 4) = R(4, 3) = Scalar(-0.08);
  Meas5 y_target;
  y_target << Scalar(0.3), Scalar(-0.4), Scalar(0.2), Scalar(0.5), Scalar(-0.1);
  const Meas5 z = H * x0 + y_target;
  const Cov5 S_ref = H * ekf.GetCovariance() * H.transpose() + R;
  const Scalar expected_nis = y_target.dot(S_ref.ldlt().solve(y_target));

  const Mat6 p_saved = ekf.GetCovariance();
  typename Filter::template UpdateDiagnostics<5> diag{};
  diag.innovation = Meas5::Constant(Scalar(42.0));
  diag.nis = Scalar(99.0);
  const Meas5 saved_innov = diag.innovation;
  for (Scalar bad : {Scalar(-1e-4), std::numeric_limits<Scalar>::quiet_NaN(),
                     std::numeric_limits<Scalar>::infinity(),
                     -std::numeric_limits<Scalar>::infinity()})
  {
    TEST_ASSERT(ekf.Update(z, H, R, {.gate_threshold = bad, .diagnostics = &diag}) ==
                Filter::Status::INVALID_GATE_THRESHOLD);
    ExpectRolledBack(ekf, x0, p_saved, diag, saved_innov, Scalar(99.0));
  }

  TEST_ASSERT(ekf.Update(z, H, R,
                         {.gate_threshold = expected_nis * Scalar(0.5),
                          .diagnostics = &diag}) == Filter::Status::REJECTED_BY_GATE);
  ExpectMatrixExact(ekf.GetState(), x0);
  ExpectMatrixExact(ekf.GetCovariance(), p_saved);
  ExpectMatrixNear(diag.innovation, y_target, double(tol));
  TEST_ASSERT(std::abs(double(diag.nis - expected_nis)) <= double(tol));

  {
    Filter ekf_b(x0, p0);
    typename Filter::template UpdateDiagnostics<5> d_b{};
    TEST_ASSERT(
        ekf_b.Update(z, H, R, {.gate_threshold = Scalar(0.0), .diagnostics = &d_b}) ==
        Filter::Status::REJECTED_BY_GATE);
    TEST_ASSERT(ekf_b.Update(z, H, R, {.gate_threshold = d_b.nis}) == Filter::Status::OK);
    TEST_ASSERT(!ekf_b.GetState().isApprox(x0, Scalar(1e-6)));
  }

  {
    Filter ekf_z(x0, p0);
    typename Filter::template UpdateDiagnostics<5> d_z{};
    TEST_ASSERT(ekf_z.template Update<5>(
                    H * x0, H, R, {.gate_threshold = Scalar(0.0), .diagnostics = &d_z}) ==
                Filter::Status::OK);
    TEST_ASSERT(d_z.nis == Scalar(0.0));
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
  x0 << Scalar(1.0), Scalar(-2.0);
  const Mat2 p0 = Mat2::Identity() * Scalar(0.5);
  Filter ekf(x0, p0);
  const Mat2 p0_saved = ekf.GetCovariance();
  const Mat2 F_v = Mat2::Identity(), Q_v = Mat2::Identity() * Scalar(0.1);
  const Meas2 z_v = Meas2::Zero();
  const Obs2 H_v = Obs2::Identity();
  const Cov2 R_v = Cov2::Identity() * Scalar(0.2);

  typename Filter::template UpdateDiagnostics<2> diag{};
  diag.innovation = Meas2::Constant(Scalar(7.0));
  diag.nis = Scalar(77.0);
  const Meas2 saved_innov = diag.innovation;

  {
    Mat2 F_b = F_v, Q_b = Q_v;
    F_b(0, 1) = qnan;
    Q_b(1, 1) = inf;
    Meas2 z_b = z_v;
    z_b(0) = qnan;
    Obs2 H_b = H_v;
    H_b(1, 0) = inf;
    Cov2 R_b = R_v;
    R_b(0, 0) = qnan;
    TEST_ASSERT(ekf.Predict(F_b, Q_v) == Filter::Status::NON_FINITE_INPUT &&
                ekf.Predict(F_v, Q_b) == Filter::Status::NON_FINITE_INPUT &&
                ekf.Update(z_b, H_v, R_v, {.diagnostics = &diag}) ==
                    Filter::Status::NON_FINITE_INPUT &&
                ekf.Update(z_v, H_b, R_v, {.diagnostics = &diag}) ==
                    Filter::Status::NON_FINITE_INPUT &&
                ekf.Update(z_v, H_v, R_b, {.diagnostics = &diag}) ==
                    Filter::Status::NON_FINITE_INPUT);
    ExpectRolledBack(ekf, x0, p0_saved, diag, saved_innov, Scalar(77.0));
  }

  {
    TEST_ASSERT(
        ekf.Predict(F_v, Q_v, [&](const Vec2&) { return Vec2::Constant(qnan); }) ==
        Filter::Status::NON_FINITE_RESULT);
    TEST_ASSERT(ekf.Update(z_v, H_v, R_v,
                           [&](const Vec2&) { return Meas2::Constant(inf); },
                           {.diagnostics = &diag}) == Filter::Status::NON_FINITE_RESULT);
    TEST_ASSERT(ekf.UpdateWithResidual(z_v, H_v, R_v, [&](const Meas2&, const Meas2&)
                                       { return Meas2::Constant(qnan); },
                                       {.diagnostics = &diag}) ==
                Filter::Status::NON_FINITE_RESULT);
    ExpectRolledBack(ekf, x0, p0_saved, diag, saved_innov, Scalar(77.0));
  }

  {
    using FailFilter = LibXR::EKF<2, Scalar, FailingStateAdd>;
    FailFilter fe(x0, p0);
    typename FailFilter::template UpdateDiagnostics<2> pd{};
    Meas2 z_t;
    z_t << Scalar(0.5), Scalar(-1.5);
    TEST_ASSERT(fe.Update(z_t, H_v, R_v, {.diagnostics = &pd}) ==
                FailFilter::Status::NON_FINITE_RESULT);
    ExpectMatrixExact(fe.GetState(), x0);
    ExpectMatrixExact(fe.GetCovariance(), p0_saved);
    TEST_ASSERT(std::isfinite(pd.nis) && pd.nis > Scalar(0.0));
    ExpectMatrixNear(pd.innovation, z_t - H_v * x0, double(TestTol<Scalar>()));
  }

  {
    TEST_ASSERT(ekf.Predict(F_v * (std::sqrt(max_val) * Scalar(2.0)), Q_v) ==
                Filter::Status::NON_FINITE_RESULT);
    ExpectRolledBack(ekf, x0, p0_saved, diag, saved_innov, Scalar(77.0));
    const Mat2 p_max = Mat2::Identity() * max_val;
    Filter ekf_ovf(Vec2::Zero(), p_max);
    TEST_ASSERT(ekf_ovf.Predict(F_v, p_max) == Filter::Status::NON_FINITE_RESULT &&
                ekf_ovf.template Update<2>(z_v, H_v, Cov2::Identity() * max_val,
                                           {.diagnostics = &diag}) ==
                    Filter::Status::NON_FINITE_RESULT);
    ExpectRolledBack(ekf_ovf, Vec2::Zero(), p_max, diag, saved_innov, Scalar(77.0));
  }

  {
    Filter ekf_z(x0, Mat2::Zero());
    Cov2 R_rk1 = Cov2::Constant(Scalar(1.0));
    TEST_ASSERT(
        ekf_z.template Update<2>(z_v, H_v, Cov2::Zero(), {.diagnostics = &diag}) ==
            Filter::Status::INVALID_INNOVATION_COVARIANCE &&
        ekf_z.Update(z_v, H_v, R_rk1, {.diagnostics = &diag}) ==
            Filter::Status::INVALID_INNOVATION_COVARIANCE);
    ExpectRolledBack(ekf_z, x0, Mat2::Zero(), diag, saved_innov, Scalar(77.0));

    Filter ekf_no(Vec2::Zero(), Mat2::Zero());
    TEST_ASSERT(ekf_no.template Update<2>(
                    Meas2::Constant(std::sqrt(max_val) * Scalar(0.8)), H_v,
                    Cov2::Identity(),
                    {.diagnostics = &diag}) == Filter::Status::NON_FINITE_RESULT);
    ExpectRolledBack(ekf_no, Vec2::Zero(), Mat2::Zero(), diag, saved_innov, Scalar(77.0));
  }

  TEST_ASSERT(ekf.Predict(F_v, Q_v) == Filter::Status::OK &&
              ekf.Update(z_v, H_v, R_v, {.diagnostics = &diag}) == Filter::Status::OK &&
              ekf.GetState().allFinite() && ekf.GetCovariance().allFinite() &&
              std::isfinite(diag.nis));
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

  Filter ekf(Vec3::UnitX(), Mat3::Identity());
  {
    const Mat3 p_ext = Mat3::Identity() * (Scalar(0.7) * max_val);
    TEST_ASSERT(ekf.Reset(Vec3::Zero(), p_ext) == Filter::Status::OK &&
                ekf.GetCovariance().allFinite());
    ExpectMatrixNear(ekf.GetCovariance(), p_ext, double(p_ext(0, 0) * Scalar(1e-5)));
  }

  {
    const Vec3 vx = Vec3::Constant(Scalar(2.0));
    Mat3 vp_asym = Mat3::Identity(), exp_p = Mat3::Identity();
    vp_asym(0, 2) = Scalar(0.2);
    exp_p(0, 2) = exp_p(2, 0) = Scalar(0.1);
    TEST_ASSERT(ekf.Reset(vx, vp_asym) == Filter::Status::OK);
    ExpectMatrixNear(ekf.GetCovariance(), exp_p, double(StrictTol<Scalar>()));
    const Mat3 vp = ekf.GetCovariance();
    Vec3 bx = vx;
    bx(1) = std::numeric_limits<Scalar>::quiet_NaN();
    Mat3 bp = Mat3::Identity();
    bp(2, 2) = std::numeric_limits<Scalar>::infinity();
    TEST_ASSERT(ekf.Reset(bx, Mat3::Identity()) == Filter::Status::NON_FINITE_INPUT &&
                ekf.Reset(Vec3::Zero(), bp) == Filter::Status::NON_FINITE_INPUT);
    ExpectMatrixExact(ekf.GetState(), vx);
    ExpectMatrixExact(ekf.GetCovariance(), vp);
  }

  {
    const Scalar tiny = std::numeric_limits<Scalar>::denorm_min();
    const Mat3 p_sub = Mat3::Identity() * tiny;
    Filter es(Vec3::Zero(), p_sub);
    TEST_ASSERT(es.GetCovariance()(0, 0) == tiny && es.GetCovariance()(2, 2) == tiny &&
                es.Predict(Mat3::Identity(), Mat3::Zero()) == Filter::Status::OK &&
                es.GetCovariance()(0, 0) == tiny &&
                es.Reset(Vec3::Zero(), p_sub) == Filter::Status::OK &&
                es.GetCovariance()(1, 1) == tiny);

    TEST_ASSERT(es.Reset(Vec3::Constant(Scalar(1.0)), Mat3::Identity()) ==
                Filter::Status::OK);
    const Mat3 f_id = Mat3::Identity();
    TEST_ASSERT(es.Predict(f_id, Mat3::Identity() * Scalar(0.1), [](const Vec3& s)
                           { return DerivedVec3<Scalar>(s * Scalar(2.0)); }) ==
                    Filter::Status::OK &&
                es.template Update<3>(Vec3::Constant(Scalar(2.0)), f_id,
                                      Mat3::Identity() * Scalar(0.5), [](const Vec3& s)
                                      { return DerivedVec3<Scalar>(s); }) ==
                    Filter::Status::OK);
  }

  {
    TEST_ASSERT(ekf.Reset(Vec3::Zero(), Mat3::Identity() * Scalar(100.0)) ==
                Filter::Status::OK);
    Mat3 F = Mat3::Identity();
    F(0, 1) = F(1, 2) = Scalar(0.02);
    Obs2 H = Obs2::Zero();
    H(0, 0) = H(1, 1) = Scalar(1.0);
    Cov2 R = Cov2::Identity() * Scalar(1e-3);
    Meas2 z;
    z << Scalar(1.0), Scalar(0.5);
    for (int i = 0; i < 400; ++i)
    {
      TEST_ASSERT(ekf.Predict(F, Mat3::Zero()) == Filter::Status::OK &&
                  ekf.Update(z, H, R) == Filter::Status::OK);
      const Mat3& P = ekf.GetCovariance();
      TEST_ASSERT(P.allFinite());
      ExpectMatrixExact(P, P.transpose().eval());
      Eigen::LDLT<Mat3> ldlt(P);
      TEST_ASSERT(ldlt.info() == Eigen::Success && ldlt.isPositive());
    }
  }
}

template <int StateDim, int MeasDim, typename Scalar>
void TestDimensionNoMallocAndBasicStep()
{
  using Filter = LibXR::EKF<StateDim, Scalar>;
  using ObsMat = typename Filter::template ObservationMatrix<MeasDim>;
  Filter ekf(Filter::StateVector::Constant(Scalar(0.5)),
             Filter::StateCovariance::Identity() * Scalar(2.0));
  ObsMat H = ObsMat::Zero();
  for (int i = 0; i < StateDim && i < MeasDim; ++i) H(i, i) = Scalar(1.0);
  typename Filter::template UpdateDiagnostics<MeasDim> diag{};
  TEST_ASSERT(ekf.Predict(Filter::StateCovariance::Identity(),
                          Filter::StateCovariance::Identity() * Scalar(0.05)) ==
                  Filter::Status::OK &&
              ekf.template Update<MeasDim>(
                  Filter::template MeasVector<MeasDim>::Constant(Scalar(1.0)), H,
                  Filter::template MeasCovariance<MeasDim>::Identity() * Scalar(0.25),
                  {.gate_threshold = Scalar(100.0), .diagnostics = &diag}) ==
                  Filter::Status::OK &&
              ekf.GetState().allFinite() && ekf.GetCovariance().allFinite() &&
              std::isfinite(diag.nis));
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
  TEST_ASSERT(waited == child && WIFEXITED(status) &&
              WEXITSTATUS(status) == expected_code);
}
#endif
}  // namespace

int main()
{
#if defined(LIBXR_SYSTEM_POSIX_HOST)
  ExpectChildExitCode(
      []
      {
        expect_eigen_assert_exit = true;
        NoMallocGuard guard;
        Eigen::VectorXd v(4);
        v.setOnes();
        volatile double sink = v(0);
        (void)sink;
      },
      EXIT_EIGEN_ASSERT);
#if defined(LIBXR_DEBUG_BUILD)
  ExpectChildExitCode(
      []
      {
        using Filter = LibXR::EKF<2, double>;
        expect_ctor_assert_exit = true;
        typename Filter::StateVector bx = Filter::StateVector::Zero();
        bx(0) = std::numeric_limits<double>::quiet_NaN();
        Filter ekf(bx, Filter::StateCovariance::Identity());
        (void)ekf;
      },
      EXIT_CTOR_ASSERT);
#endif
#endif
  RunAllForScalar<double>();
  RunAllForScalar<float>();
  return 0;
}
