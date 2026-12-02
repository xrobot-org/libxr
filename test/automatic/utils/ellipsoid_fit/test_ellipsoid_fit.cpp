/**
 * @file test_ellipsoid_fit.cpp
 * @brief 椭球拟合测试 / Ellipsoid fit tests.
 *
 * 检查无噪声和带噪声的恢复、float 与 double、退化输入、非有限值、Solve 不改状态和重置。
 * Check recovery without and with noise, float against double, degenerate input,
 * non-finite samples, Solve keeping the state, and reset.
 */

#include <cmath>
#include <cstdint>
#include <limits>

#include "ellipsoid_fit.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{

// 固定序列的伪随机数，结果可复现
// Pseudo-random numbers from a fixed sequence, so the results repeat
class Lcg
{
 public:
  double Uniform()
  {
    state_ = state_ * 6364136223846793005ULL + 1442695040888963407ULL;
    return static_cast<double>(state_ >> 11) / 9007199254740992.0;
  }

  double Gauss()
  {
    const double u = 1.0 - Uniform();
    const double v = Uniform();
    return std::sqrt(-2.0 * std::log(u)) * std::cos(6.283185307179586 * v);
  }

 private:
  uint64_t state_ = 1;
};

template <typename Scalar>
void FeedSurface(LibXR::EllipsoidFit<Scalar>& fit, const double center[3],
                 const double radius[3], int n, double noise, Lcg& rng)
{
  for (int i = 0; i < n; i++)
  {
    double d[3] = {rng.Gauss(), rng.Gauss(), rng.Gauss()};
    const double norm = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    fit.Add(
        static_cast<Scalar>(center[0] + radius[0] * d[0] / norm + noise * rng.Gauss()),
        static_cast<Scalar>(center[1] + radius[1] * d[1] / norm + noise * rng.Gauss()),
        static_cast<Scalar>(center[2] + radius[2] * d[2] / norm + noise * rng.Gauss()));
  }
}

template <typename Scalar>
bool Matches(const typename LibXR::EllipsoidFit<Scalar>::Result& r,
             const double center[3], const double radius[3], double tol)
{
  for (int i = 0; i < 3; i++)
  {
    if (std::fabs(static_cast<double>(r.center[i]) - center[i]) > tol ||
        std::fabs(static_cast<double>(r.radius[i]) - radius[i]) > tol)
    {
      return false;
    }
  }
  return true;
}

}  // namespace

void test_ellipsoid_fit()
{
  const double center[3] = {-0.023, -0.028, 0.013};
  const double radius[3] = {1.008, 1.005, 0.991};

  // 1) 无噪声，两种精度
  // 1) No noise, both precisions
  {
    Lcg rng;
    LibXR::EllipsoidFit<double> fit;
    FeedSurface(fit, center, radius, 200, 0.0, rng);
    LibXR::EllipsoidFit<double>::Result r;
    TEST_ASSERT(fit.Solve(&r));
    TEST_ASSERT(Matches<double>(r, center, radius, 1e-9));
    TEST_ASSERT(r.residual < 1e-6);
  }
  {
    Lcg rng;
    LibXR::EllipsoidFit<float> fit;
    FeedSurface(fit, center, radius, 200, 0.0, rng);
    LibXR::EllipsoidFit<float>::Result r;
    TEST_ASSERT(fit.Solve(&r));
    TEST_ASSERT(Matches<float>(r, center, radius, 2e-4));
  }

  // 2) 带噪声：残差接近噪声；float 接近 double
  // 2) With noise: the residual is near the noise; float is near double
  {
    Lcg a, b;
    LibXR::EllipsoidFit<float> ff;
    LibXR::EllipsoidFit<double> fd;
    FeedSurface(ff, center, radius, 2000, 1e-3, a);
    FeedSurface(fd, center, radius, 2000, 1e-3, b);
    LibXR::EllipsoidFit<float>::Result rf;
    LibXR::EllipsoidFit<double>::Result rd;
    TEST_ASSERT(ff.Solve(&rf));
    TEST_ASSERT(fd.Solve(&rd));
    TEST_ASSERT(Matches<double>(rd, center, radius, 3e-4));
    TEST_ASSERT(Matches<float>(rf, center, radius, 5e-4));
    TEST_ASSERT(rd.residual > 0.7e-3 && rd.residual < 1.3e-3);
    TEST_ASSERT(rf.residual > 0.5e-3 && rf.residual < 1.5e-3);
    for (int i = 0; i < 3; i++)
    {
      TEST_ASSERT(std::fabs(static_cast<double>(rf.center[i]) - rd.center[i]) < 2e-4);
    }
  }

  // 3) float 在 Kahan 补偿下能稳定承受 1e5 样本，半轴与残差不退化
  // 3) Float copes with 1e5 samples cleanly via Kahan compensation without residual loss
  {
    Lcg rng;
    LibXR::EllipsoidFit<float> fit;
    FeedSurface(fit, center, radius, 100000, 1e-3, rng);
    LibXR::EllipsoidFit<float>::Result r;
    TEST_ASSERT(fit.Count() == 100000);
    TEST_ASSERT(fit.Solve(&r));
    TEST_ASSERT(Matches<float>(r, center, radius, 2e-4));
    TEST_ASSERT(r.residual > 0.7e-3f && r.residual < 1.3e-3f);
  }

  // 4) 退化输入不写结果
  // 4) Degenerate input does not write the result
  {
    LibXR::EllipsoidFit<float>::Result r = {};
    r.center[0] = 7.0f;

    LibXR::EllipsoidFit<float> empty;
    TEST_ASSERT(!empty.Solve(&r));

    LibXR::EllipsoidFit<float> few;
    few.Add(1.0f, 0.0f, 0.0f);
    few.Add(0.0f, 1.0f, 0.0f);
    few.Add(0.0f, 0.0f, 1.0f);
    few.Add(-1.0f, 0.0f, 0.0f);
    few.Add(0.0f, -1.0f, 0.0f);
    TEST_ASSERT(!few.Solve(&r));

    LibXR::EllipsoidFit<float> same;
    for (int i = 0; i < 100; i++)
    {
      same.Add(0.0f, 0.0f, 1.0f);
    }
    TEST_ASSERT(!same.Solve(&r));

    LibXR::EllipsoidFit<float> flat;
    for (int i = 0; i < 100; i++)
    {
      const float t = 0.0628f * static_cast<float>(i);
      flat.Add(std::cos(t), std::sin(t), 0.0f);
    }
    TEST_ASSERT(!flat.Solve(&r));

    LibXR::EllipsoidFit<float> cap;
    for (int i = 0; i < 300; i++)
    {
      const float t = 0.0628f * static_cast<float>(i);
      cap.Add(std::cos(t), std::sin(t), 1.0f);
    }
    TEST_ASSERT(!cap.Solve(&r));
    TEST_ASSERT(r.center[0] == 7.0f);

    // 几乎共面：主元很小时不能给出一个看似正常的结果
    // Almost coplanar: a tiny pivot must not give a plausible looking result
    LibXR::EllipsoidFit<float> thin;
    Lcg rng;
    for (int i = 0; i < 300; i++)
    {
      const float t = 0.0628f * static_cast<float>(i);
      thin.Add(std::cos(t), std::sin(t), static_cast<float>(1e-4 * rng.Gauss()));
    }
    TEST_ASSERT(!thin.Solve(&r));

    // 双曲面不是椭球：a 或 b 为负
    // A hyperboloid is not an ellipsoid: a or b is negative
    LibXR::EllipsoidFit<double> hyper_z, hyper_y;
    LibXR::EllipsoidFit<double>::Result rd = {};
    for (int i = 0; i < 300; i++)
    {
      const double t = 0.0628 * static_cast<double>(i);
      const double h = -1.0 + 2.0 * rng.Uniform();
      const double k = std::sqrt(1.0 + h * h);
      hyper_z.Add(k * std::cos(t), k * std::sin(t), h);
      hyper_y.Add(k * std::cos(t), h, k * std::sin(t));
    }
    TEST_ASSERT(!hyper_z.Solve(&rd));
    TEST_ASSERT(!hyper_y.Solve(&rd));
  }

  // 5) 非有限值被跳过，也不影响最值
  // 5) Non-finite samples are skipped and do not reach min and max
  {
    Lcg a, b;
    LibXR::EllipsoidFit<float> clean, dirty;
    FeedSurface(clean, center, radius, 100, 0.0, a);
    FeedSurface(dirty, center, radius, 100, 0.0, b);
    const float inf = std::numeric_limits<float>::infinity();
    TEST_ASSERT(!dirty.Add(std::nanf(""), 0.0f, 0.0f));
    TEST_ASSERT(!dirty.Add(0.0f, inf, 0.0f));
    TEST_ASSERT(!dirty.Add(0.0f, 0.0f, -inf));
    TEST_ASSERT(dirty.Count() == clean.Count());
    LibXR::EllipsoidFit<float>::Result rc, rd;
    TEST_ASSERT(clean.Solve(&rc));
    TEST_ASSERT(dirty.Solve(&rd));
    TEST_ASSERT(rc.center[0] == rd.center[0] && rc.radius[2] == rd.radius[2]);
    TEST_ASSERT(dirty.Max()[1] == clean.Max()[1] && dirty.Min()[2] == clean.Min()[2]);
  }

  // 6) Solve 不改状态，可以继续累加；范围和计数
  // 6) Solve keeps the state, more samples may follow; range and count
  {
    Lcg a, b;
    LibXR::EllipsoidFit<float> split, whole;
    FeedSurface(split, center, radius, 100, 0.0, a);
    LibXR::EllipsoidFit<float>::Result first, second;
    TEST_ASSERT(split.Solve(&first));
    TEST_ASSERT(split.Solve(&second));
    TEST_ASSERT(first.center[1] == second.center[1]);
    FeedSurface(split, center, radius, 100, 0.0, a);
    FeedSurface(whole, center, radius, 200, 0.0, b);
    TEST_ASSERT(split.Solve(&first));
    TEST_ASSERT(whole.Solve(&second));
    TEST_ASSERT(first.center[1] == second.center[1]);
    TEST_ASSERT(split.Count() == 200);
    for (int i = 0; i < 3; i++)
    {
      TEST_ASSERT(split.Min()[i] < static_cast<float>(center[i]));
      TEST_ASSERT(split.Max()[i] > static_cast<float>(center[i]));
      TEST_ASSERT(split.Max()[i] <= static_cast<float>(center[i] + radius[i]) + 1e-5f);
    }
  }

  // 7) 重置
  // 7) Reset
  {
    Lcg rng;
    LibXR::EllipsoidFit<float> fit;
    FeedSurface(fit, center, radius, 100, 0.0, rng);
    fit.Reset();
    LibXR::EllipsoidFit<float>::Result r;
    TEST_ASSERT(fit.Count() == 0);
    TEST_ASSERT(!fit.Solve(&r));
    TEST_ASSERT(fit.Min()[0] == 0.0f && fit.Max()[2] == 0.0f);
  }

  // 8) nullptr 输出检查（空状态与合法累加后）
  // 8) Null output pointer check (both empty and with valid samples)
  {
    Lcg rng;
    LibXR::EllipsoidFit<float> empty_fit;
    TEST_ASSERT(!empty_fit.Solve(nullptr));

    LibXR::EllipsoidFit<float> valid_fit;
    FeedSurface(valid_fit, center, radius, 100, 0.0, rng);
    TEST_ASSERT(!valid_fit.Solve(nullptr));
    LibXR::EllipsoidFit<float>::Result r;
    TEST_ASSERT(valid_fit.Solve(&r));
    TEST_ASSERT(Matches<float>(r, center, radius, 1e-4));
  }

  // 9) 尺度不变性与大中心偏置：极小尺度 (1e-3)、极大尺度 (1e4) 与大偏置
  // 9) Scale invariance and large center offset: tiny (1e-3), huge (1e4), and large
  // offset
  {
    const double tiny_center[3] = {0.0, 0.0, 0.0};
    const double tiny_radius[3] = {1e-3, 1e-3, 1e-3};
    {
      Lcg rng_d, rng_f;
      LibXR::EllipsoidFit<double> fit_d;
      FeedSurface(fit_d, tiny_center, tiny_radius, 200, 0.0, rng_d);
      LibXR::EllipsoidFit<double>::Result rd;
      TEST_ASSERT(fit_d.Solve(&rd));
      TEST_ASSERT(Matches<double>(rd, tiny_center, tiny_radius, 1e-12));

      LibXR::EllipsoidFit<float> fit_f;
      FeedSurface(fit_f, tiny_center, tiny_radius, 200, 0.0, rng_f);
      LibXR::EllipsoidFit<float>::Result rf;
      TEST_ASSERT(fit_f.Solve(&rf));
      TEST_ASSERT(Matches<float>(rf, tiny_center, tiny_radius, 1e-7));
    }

    const double huge_center[3] = {1e4, -2e4, 5e4};
    const double huge_radius[3] = {1e4, 1.2e4, 0.8e4};
    {
      Lcg rng_d, rng_f;
      LibXR::EllipsoidFit<double> fit_d;
      FeedSurface(fit_d, huge_center, huge_radius, 200, 0.0, rng_d);
      LibXR::EllipsoidFit<double>::Result rd;
      TEST_ASSERT(fit_d.Solve(&rd));
      TEST_ASSERT(Matches<double>(rd, huge_center, huge_radius, 1e-5));

      LibXR::EllipsoidFit<float> fit_f;
      FeedSurface(fit_f, huge_center, huge_radius, 200, 0.0, rng_f);
      LibXR::EllipsoidFit<float>::Result rf;
      TEST_ASSERT(fit_f.Solve(&rf));
      TEST_ASSERT(Matches<float>(rf, huge_center, huge_radius, 1.0));
    }

    const double offset_center[3] = {1e4, -2e4, 5e4};
    const double offset_radius[3] = {1.0, 1.2, 0.8};
    {
      Lcg rng_d, rng_f;
      LibXR::EllipsoidFit<double> fit_d;
      FeedSurface(fit_d, offset_center, offset_radius, 300, 0.0, rng_d);
      LibXR::EllipsoidFit<double>::Result rd;
      TEST_ASSERT(fit_d.Solve(&rd));
      TEST_ASSERT(Matches<double>(rd, offset_center, offset_radius, 1e-9));

      LibXR::EllipsoidFit<float> fit_f;
      FeedSurface(fit_f, offset_center, offset_radius, 300, 0.0, rng_f);
      LibXR::EllipsoidFit<float>::Result rf;
      TEST_ASSERT(fit_f.Solve(&rf));
      TEST_ASSERT(Matches<float>(rf, offset_center, offset_radius, 2e-2));
    }
  }

  // 10) 强各向异性椭球与 double 近共面拒绝、平移溢出样本保护
  // 10) Strongly anisotropic ellipsoid, double near-coplanar rejection, shift overflow
  {
    const double aniso_center[3] = {0.2, -0.5, 0.3};
    const double aniso_radii[3][3] = {
        {100.0, 1.0, 1.0},
        {1.0, 100.0, 1.0},
        {1.0, 1.0, 100.0},
    };
    for (int axis = 0; axis < 3; axis++)
    {
      Lcg rng_d, rng_f;
      LibXR::EllipsoidFit<double> fit_d;
      FeedSurface(fit_d, aniso_center, aniso_radii[axis], 400, 0.0, rng_d);
      LibXR::EllipsoidFit<double>::Result rd;
      TEST_ASSERT(fit_d.Solve(&rd));
      TEST_ASSERT(Matches<double>(rd, aniso_center, aniso_radii[axis], 1e-6));
      TEST_ASSERT(rd.residual / aniso_radii[axis][0] < 1e-6);

      LibXR::EllipsoidFit<float> fit_f;
      FeedSurface(fit_f, aniso_center, aniso_radii[axis], 400, 0.0, rng_f);
      LibXR::EllipsoidFit<float>::Result rf;
      TEST_ASSERT(fit_f.Solve(&rf));
      TEST_ASSERT(Matches<float>(rf, aniso_center, aniso_radii[axis], 5e-2f));
      TEST_ASSERT(rf.residual / static_cast<float>(aniso_radii[axis][0]) < 2e-3f);
    }

    LibXR::EllipsoidFit<double> thin_d;
    Lcg rng_thin;
    for (int i = 0; i < 300; i++)
    {
      const double t = 0.0628 * static_cast<double>(i);
      thin_d.Add(std::cos(t), std::sin(t), 1e-4 * rng_thin.Gauss());
    }
    LibXR::EllipsoidFit<double>::Result rd = {};
    rd.center[0] = 7.0;
    TEST_ASSERT(!thin_d.Solve(&rd));
    TEST_ASSERT(rd.center[0] == 7.0);

    Lcg rng_clean, rng_ov;
    LibXR::EllipsoidFit<float> clean_fit, overflow_fit;
    FeedSurface(clean_fit, center, radius, 100, 0.0, rng_clean);
    FeedSurface(overflow_fit, center, radius, 100, 0.0, rng_ov);
    TEST_ASSERT(!overflow_fit.Add(1e10f, 0.0f, 0.0f));
    TEST_ASSERT(!overflow_fit.Add(1e38f, 0.0f, 0.0f));
    TEST_ASSERT(!overflow_fit.Add(-1e25f, 0.0f, 0.0f));
    TEST_ASSERT(overflow_fit.Count() == clean_fit.Count());
    for (int i = 0; i < 3; i++)
    {
      TEST_ASSERT(overflow_fit.Min()[i] == clean_fit.Min()[i]);
      TEST_ASSERT(overflow_fit.Max()[i] == clean_fit.Max()[i]);
    }
    LibXR::EllipsoidFit<float>::Result rc, rf;
    TEST_ASSERT(clean_fit.Solve(&rc));
    TEST_ASSERT(overflow_fit.Solve(&rf));
    for (int i = 0; i < 3; i++)
    {
      TEST_ASSERT(rf.center[i] == rc.center[i]);
      TEST_ASSERT(rf.radius[i] == rc.radius[i]);
    }
    TEST_ASSERT(rf.residual == rc.residual);

    // 超出 float 跨度上限 (R = 5e9f) 时，Add() 返回 false 让调用方感知部分四次溢出拒绝
    // Past the float span limit (R = 5e9f), Add() returns false on partial quartic
    // overflow
    LibXR::EllipsoidFit<float> big_fit;
    TEST_ASSERT(big_fit.Add(5e9f, 0.0f, 0.0f));
    TEST_ASSERT(!big_fit.Add(-5e9f, 0.0f, 0.0f));
    TEST_ASSERT(big_fit.Count() == 1U);
  }
}
