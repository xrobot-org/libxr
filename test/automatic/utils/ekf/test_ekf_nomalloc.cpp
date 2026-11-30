/**
 * @file test_ekf_nomalloc.cpp
 * @brief 独立单 TU EKF 零动态内存分配测试 / Standalone single-TU EKF zero-malloc
 * tests.
 *
 * 在独立可执行目标中统一定义 EIGEN_RUNTIME_NO_MALLOC 并覆写 eigen_assert，
 * 保证 Debug 与 Release (-DNDEBUG) 下均可生效且无跨 TU ODR 冲突；
 * 子进程负向校验通过受控 _exit 状态码确认预期断言触发，避免核心转储噪声。
 * Defines EIGEN_RUNTIME_NO_MALLOC and overrides eigen_assert in an isolated single-TU
 * binary so allocation checks stay active in both Debug and Release (-DNDEBUG) builds
 * without cross-TU ODR violations; negative child checks assert expected _exit codes
 * cleanly without core-dump noise.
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

struct WrapFirstAdd
{
  template <typename StateVector>
  static StateVector Add(const StateVector& state, const StateVector& delta)
  {
    using Scalar = typename StateVector::Scalar;
    constexpr Scalar kPi = static_cast<Scalar>(LibXR::PI);
    constexpr Scalar kTwoPi = static_cast<Scalar>(LibXR::TWO_PI);
    StateVector out = state + delta;
    Scalar wrapped = std::fmod(out(0) + kPi, kTwoPi);
    if (wrapped < static_cast<Scalar>(0))
    {
      wrapped += kTwoPi;
    }
    out(0) = wrapped - kPi;
    return out;
  }
};

template <int StateDim, int MeasDim, typename Scalar>
void RunDimensionNoMalloc()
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

  NoMallocGuard guard;

  TEST_ASSERT(ekf.Predict(F, Q) == Filter::Status::OK);
  TEST_ASSERT(ekf.Predict(F, Q, [&F](const StateVec& s) { return F * s; }) ==
              Filter::Status::OK);

  typename Filter::template UpdateDiagnostics<MeasDim> diag{};
  TEST_ASSERT(ekf.Update(z, H, R,
                         {.gate_threshold = static_cast<Scalar>(100.0),
                          .diagnostics = &diag}) == Filter::Status::OK);
  TEST_ASSERT(ekf.Update(z, H, R, [&H](const StateVec& s) { return H * s; }) ==
              Filter::Status::OK);
  TEST_ASSERT(ekf.UpdateWithResidual(z, H, R, [](const MeasVec& a, const MeasVec& b)
                                     { return a - b; }) == Filter::Status::OK);
  TEST_ASSERT(ekf.Update(
                  z, H, R, [&H](const StateVec& s) { return H * s; },
                  [](const MeasVec& a, const MeasVec& b) { return a - b; },
                  {.gate_threshold = static_cast<Scalar>(0.0)}) ==
              Filter::Status::REJECTED_BY_GATE);
  TEST_ASSERT(ekf.Update(z, H, R, {.gate_threshold = static_cast<Scalar>(-1.0)}) ==
              Filter::Status::INVALID_GATE_THRESHOLD);
  TEST_ASSERT(ekf.Reset(x0, p0) == Filter::Status::OK);
  TEST_ASSERT(ekf.GetState().allFinite());
  TEST_ASSERT(ekf.GetCovariance().allFinite());
  TEST_ASSERT(std::isfinite(diag.nis));
}

template <typename Scalar>
void RunAllNoMallocForScalar()
{
  RunDimensionNoMalloc<1, 1, Scalar>();
  RunDimensionNoMalloc<2, 1, Scalar>();
  RunDimensionNoMalloc<3, 2, Scalar>();
  RunDimensionNoMalloc<4, 2, Scalar>();
  RunDimensionNoMalloc<6, 3, Scalar>();
  RunDimensionNoMalloc<12, 6, Scalar>();

  using WrapFilter = LibXR::EKF<2, Scalar, WrapFirstAdd>;
  using Vec2 = typename WrapFilter::StateVector;
  using Mat2 = typename WrapFilter::StateCovariance;
  using Meas1 = typename WrapFilter::template MeasVector<1>;
  using Obs1 = typename WrapFilter::template ObservationMatrix<1>;
  using Cov1 = typename WrapFilter::template MeasCovariance<1>;

  const Vec2 x0 = Vec2::Constant(static_cast<Scalar>(3.0));
  const Mat2 p0 = Mat2::Identity() * static_cast<Scalar>(0.5);
  WrapFilter ekf(x0, p0);
  Obs1 H;
  H << static_cast<Scalar>(1.0), static_cast<Scalar>(0.0);
  Meas1 z;
  z << static_cast<Scalar>(-3.0);
  Cov1 R;
  R << static_cast<Scalar>(0.5);

  NoMallocGuard guard;
  TEST_ASSERT(ekf.UpdateWithResidual(z, H, R, [](const Meas1& a, const Meas1& b)
                                     { return a - b; }) == WrapFilter::Status::OK);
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

  RunAllNoMallocForScalar<double>();
  RunAllNoMallocForScalar<float>();
  return 0;
}
