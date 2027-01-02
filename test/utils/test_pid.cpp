/**
 * @file test_pid.cpp
 * @brief PID 响应与状态测试 / PID response and state tests.
 */

#include <cmath>
#include <limits>

#include "libxr_def.hpp"
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wdouble-promotion"
#endif
#include "pid.hpp"
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif
#include "test.hpp"
#include "test_assert.hpp"

static inline bool Near(double a, double b, double eps = 1e-6)
{
  return std::abs(a - b) <= eps;
}

void test_pid()
{
  using P = LibXR::PID<>::Param;
  {
    P p{.k = 1.0, .p = 2.0, .i = 0.5, .d = 0.1, .i_limit = 1.0, .out_limit = 5.0};
    LibXR::PID<> pid(p);
    TEST_ASSERT(Equal(pid.Calculate(1.0, 0.0, 0.1), 2.05) &&
                Equal(pid.Calculate(1.0, 0.0, 0.1), 2.1));
    for (int i = 0; i < 50; ++i) (void)pid.Calculate(1.0, 0.0, 0.1);
    TEST_ASSERT(std::abs(pid.GetIntegralError()) <= p.i_limit + 1e-6 &&
                std::abs(pid.LastOutput()) <= p.out_limit + 1e-6);

    const double prev = pid.LastOutput();
    TEST_ASSERT(std::isfinite(prev));
    TEST_ASSERT(Near(pid.Calculate(1.0, 0.0, 0.0), prev, 1e-12) &&
                Near(pid.LastOutput(), prev, 1e-12));
    TEST_ASSERT(Near(pid.Calculate(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.1),
                     prev, 1e-12) &&
                Near(pid.LastOutput(), prev, 1e-12));
    TEST_ASSERT(Near(pid.Calculate(std::numeric_limits<double>::infinity(), 0.0, 0.1),
                     prev, 1e-12) &&
                Near(pid.LastOutput(), prev, 1e-12));
    pid.Reset();
    TEST_ASSERT(
        Near(pid.GetIntegralError(), 0.0, 1e-12) && Near(pid.LastError(), 0.0, 1e-12) &&
        Near(pid.LastFeedback(), 0.0, 1e-12) && Near(pid.LastOutput(), 0.0, 1e-12) &&
        Near(pid.LastDerivative(), 0.0, 1e-12));
  }

  {
    LibXR::PID<> pid(P{.k = 1.0, .p = 100.0, .out_limit = 1.0});
    const double out = pid.Calculate(1.0, 0.0, 0.1);
    TEST_ASSERT(std::abs(out) <= 1.0 + 1e-6 && Near(out, 1.0) &&
                Near(pid.LastOutput(), 1.0));
  }

  {
    LibXR::PID<> pid(
        P{.k = 1.0, .p = 100.0, .i = 1.0, .i_limit = 10.0, .out_limit = 1.0});
    for (int i = 0; i < 50; ++i) (void)pid.Calculate(1.0, 0.0, 0.1);
    TEST_ASSERT(std::abs(pid.GetIntegralError()) <= 1e-6 &&
                std::abs(pid.LastOutput()) <= 1.0 + 1e-6);
  }

  {
    LibXR::PID<> pid(P{.k = 1.0, .i = 1.0, .i_limit = 10.0, .out_limit = 0.5});
    pid.SetIntegralError(1.0);
    TEST_ASSERT(std::abs(pid.Calculate(0.0, 0.0, 0.1)) <= 0.5 + 1e-6);
    for (int i = 0; i < 10; ++i) (void)pid.Calculate(-1.0, 0.0, 0.1);
    TEST_ASSERT(pid.GetIntegralError() < 1.0 && std::abs(pid.LastOutput()) <= 0.5 + 1e-6);
  }

  {
    LibXR::PID<> pid(
        P{.k = 1.0, .p = 2.0, .i = 0.5, .d = 0.1, .i_limit = 1.0, .out_limit = 5.0});
    TEST_ASSERT(Near(pid.Calculate(1.0, 0.0, 10.0, 0.1), 1.05));
  }

  {
    LibXR::PID<> pid(P{.k = 3.0});
    (void)pid.Calculate(0.0, 0.3, 0.1);
    TEST_ASSERT(Near(pid.LastFeedback(), 0.3));
  }
  {
    LibXR::PID<> pid(P{.k = 2.0});
    (void)pid.Calculate(0.0, 0.0, 0.1);
    (void)pid.Calculate(0.0, 1.0, 0.1);
    TEST_ASSERT(Near(pid.LastDerivative(), 20.0));
  }
  {
    LibXR::PID<> pid(P{.k = 1.0, .i = 1.0, .i_limit = 0.0});
    pid.SetIntegralError(1.0);
    (void)pid.Calculate(1.0, 0.0, 0.1);
    TEST_ASSERT(Near(pid.GetIntegralError(), 0.0, 1e-12) &&
                Near(pid.LastOutput(), 0.0, 1e-12));
  }
  {
    LibXR::PID<> pid(P{.k = 1.0, .p = 100.0, .out_limit = 0.0});
    const double out = pid.Calculate(1.0, 0.0, 0.1);
    TEST_ASSERT(Near(out, 100.0) && Near(pid.LastOutput(), 100.0));
  }

  {
    P p{.k = 1.0, .p = 1.0, .cycle = false};
    using S = decltype(p.k);
    const S sp = S(1000.0), fb = S(0.2), dt = S(0.1);
    LibXR::PID<> lin(p);
    TEST_ASSERT(Near(lin.Calculate(sp, fb, dt), double(sp - fb)) &&
                Near(lin.LastError(), double(sp - fb)));

    p.cycle = true;
    LibXR::PID<> cyc(p);
    const double exp_c = double(LibXR::CycleValue<S>(sp) - fb);
    TEST_ASSERT(std::isfinite(exp_c) && std::abs(exp_c - double(sp - fb)) > 1.0 &&
                Near(cyc.Calculate(sp, fb, dt), exp_c) && Near(cyc.LastError(), exp_c));
  }

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic error "-Wdouble-promotion"
#endif
  {
    using Pf = LibXR::PID<float>::Param;
    LibXR::PID<float> pid_f(Pf{
        .k = 1.0f, .p = 2.0f, .i = 0.5f, .d = 0.1f, .i_limit = 1.0f, .out_limit = 5.0f});
    TEST_ASSERT(std::abs(pid_f.Calculate(1.0f, 0.0f, 0.1f) - 2.05f) < 1e-5f &&
                std::abs(pid_f.Calculate(1.0f, 0.0f, 10.0f, 0.1f) - 1.1f) < 1e-5f);
  }
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif
}
