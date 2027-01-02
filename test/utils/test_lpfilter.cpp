/**
 * @file test_lpfilter.cpp
 * @brief 一阶低通滤波器的阶跃响应、系数换算与状态语义测试。 /
 * Step response, coefficient conversion and state semantics of LPFilter.
 */

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>

#include "libxr_def.hpp"
#include "lpfilter.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_lpfilter()
{
  {
    LibXR::LPFilter<> filter(LibXR::LPFilter<>::Param{.time_constant = 0.1f});
    filter.Update(0.0f, 0.01f);
    TEST_ASSERT(Equal(double(filter.State()), 0.0));

    const double alpha = 0.01 / 0.11;
    double expected = 0.0;
    for (int i = 0; i < 10; ++i)
    {
      filter.Update(1.0f, 0.01f);
      expected += alpha * (1.0 - expected);
    }
    TEST_ASSERT(Equal(double(filter.State()), expected));

    const float before = filter.State();
    for (float bad_dt : {0.0f, -0.01f, std::numeric_limits<float>::infinity(),
                         std::numeric_limits<float>::quiet_NaN()})
    {
      filter.Update(10.0f, bad_dt);
      TEST_ASSERT(Equal(double(filter.State()), double(before)));
    }

    filter.Reset();
    TEST_ASSERT(!filter.IsInitialized());
    filter.Update(5.0f, 0.01f);
    TEST_ASSERT(filter.IsInitialized() && Equal(double(filter.State()), 5.0));
  }

  {
    LibXR::LPFilter<> filter(LibXR::LPFilter<>::Param{.time_constant = 1.0f});
    filter.SetAlpha(0.2f, 0.001f);
    TEST_ASSERT(std::abs(filter.GetParam().time_constant - 0.004f) < 1e-6f &&
                std::abs(filter.GetAlpha(0.001f) - 0.2f) < 1e-6f &&
                std::abs(filter.GetAlpha(0.002f) - 1.0f / 3.0f) < 1e-6f);

    filter.SetCutoffFrequency(40.0f);
    TEST_ASSERT(std::abs(double(filter.GetParam().time_constant) - 0.003978873577297384) <
                1e-7);

    filter.Reset();
    const float dt = 1.0f / 4000.0f;
    float steady_peak = 0.0f;
    for (int i = 0; i < 400; ++i)
    {
      const float y =
          filter.Update(std::sin(2.0f * 3.14159265358979323846f * 40.0f * i * dt), dt);
      if (i >= 300) steady_peak = std::max(steady_peak, std::abs(y));
    }
    TEST_ASSERT(std::abs(double(steady_peak) - 0.70710678) < 0.03);

    filter.SetParam(LibXR::LPFilter<>::Param{.time_constant = 0.5f});
    TEST_ASSERT(std::abs(filter.GetParam().time_constant - 0.5f) < 1e-6f);
  }

  {
    LibXR::LPFilter<> filter(LibXR::LPFilter<>::Param{.time_constant = 0.1f});
    filter.Update(1.0f, 0.1f);
    filter.SetParam(LibXR::LPFilter<>::Param{.time_constant = 0.5f});
    TEST_ASSERT(Equal(double(filter.State()), 1.0) &&
                std::abs(filter.GetParam().time_constant - 0.5f) < 1e-6f);
  }

  {
    using Vector = Eigen::Matrix<float, 3, 1>;
    using Filter = LibXR::LPFilter<Vector>;
    static_assert(
        std::is_same_v<decltype(std::declval<Filter>().GetAlpha(0.01f)), float>);
    Filter filter(Filter::Param{.time_constant = 0.1f});
    Vector one;
    one << 1.0f, 2.0f, 3.0f;
    filter.Update(Vector::Zero(), 0.01f);
    filter.Update(one, 0.01f);
    TEST_ASSERT((filter.State() - (0.01f / 0.11f) * one).norm() < 1e-6f);
  }
}
