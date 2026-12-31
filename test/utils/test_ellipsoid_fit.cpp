/**
 * @file test_ellipsoid_fit.cpp
 * @brief 椭球拟合测试 / Ellipsoid fit tests.
 */

#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>

#include "ellipsoid_fit.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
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
    return std::sqrt(-2.0 * std::log(1.0 - Uniform())) *
           std::cos(6.283185307179586 * Uniform());
  }

 private:
  uint64_t state_ = 1;
};

template <typename Scalar>
void FeedSurface(LibXR::EllipsoidFit<Scalar>& fit, const double c[3], const double r[3],
                 int n, double noise, Lcg& rng)
{
  for (int i = 0; i < n; i++)
  {
    double d[3] = {rng.Gauss(), rng.Gauss(), rng.Gauss()};
    const double norm = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    fit.Add(static_cast<Scalar>(c[0] + r[0] * d[0] / norm + noise * rng.Gauss()),
            static_cast<Scalar>(c[1] + r[1] * d[1] / norm + noise * rng.Gauss()),
            static_cast<Scalar>(c[2] + r[2] * d[2] / norm + noise * rng.Gauss()));
  }
}

template <typename Scalar>
bool Matches(const typename LibXR::EllipsoidFit<Scalar>::Result& res, const double c[3],
             const double r[3], double tol)
{
  for (int i = 0; i < 3; i++)
  {
    if (std::fabs(double(res.center[i]) - c[i]) > tol ||
        std::fabs(double(res.radius[i]) - r[i]) > tol)
      return false;
  }
  return true;
}

template <typename Scalar>
typename LibXR::EllipsoidFit<Scalar>::Result SolveSurface(const double c[3],
                                                          const double r[3], int n,
                                                          double noise, double tol)
{
  Lcg rng;
  LibXR::EllipsoidFit<Scalar> fit;
  FeedSurface(fit, c, r, n, noise, rng);
  typename LibXR::EllipsoidFit<Scalar>::Result res{};
  TEST_ASSERT(fit.Count() == static_cast<size_t>(n) && fit.Solve(&res) &&
              Matches<Scalar>(res, c, r, tol));
  return res;
}
}  // namespace

void test_ellipsoid_fit()
{
  const double center[3] = {-0.023, -0.028, 0.013};
  const double radius[3] = {1.008, 1.005, 0.991};

  TEST_ASSERT(SolveSurface<double>(center, radius, 200, 0.0, 1e-9).residual < 1e-6);
  SolveSurface<float>(center, radius, 200, 0.0, 2e-4);

  {
    auto rf = SolveSurface<float>(center, radius, 2000, 1e-3, 5e-4);
    auto rd = SolveSurface<double>(center, radius, 2000, 1e-3, 3e-4);
    TEST_ASSERT(rd.residual > 0.7e-3 && rd.residual < 1.3e-3 && rf.residual > 0.5e-3 &&
                rf.residual < 1.5e-3);
    for (int i = 0; i < 3; i++)
      TEST_ASSERT(std::fabs(double(rf.center[i]) - rd.center[i]) < 2e-4);
  }

  {
    auto r = SolveSurface<float>(center, radius, 100000, 1e-3, 2e-4);
    TEST_ASSERT(r.residual > 0.7e-3f && r.residual < 1.3e-3f);
  }

  {
    LibXR::EllipsoidFit<float>::Result r{};
    r.center[0] = 7.0f;
    LibXR::EllipsoidFit<float> empty, few, same, flat, cap, thin;
    TEST_ASSERT(!empty.Solve(&r));
    for (auto pt : std::initializer_list<std::array<float, 3>>{
             {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-1, 0, 0}, {0, -1, 0}})
      few.Add(pt[0], pt[1], pt[2]);
    TEST_ASSERT(!few.Solve(&r));
    for (int i = 0; i < 100; i++) same.Add(0.0f, 0.0f, 1.0f);
    TEST_ASSERT(!same.Solve(&r));
    Lcg rng;
    for (int i = 0; i < 300; i++)
    {
      const float t = 0.0628f * float(i);
      if (i < 100) flat.Add(std::cos(t), std::sin(t), 0.0f);
      cap.Add(std::cos(t), std::sin(t), 1.0f);
      thin.Add(std::cos(t), std::sin(t), float(1e-4 * rng.Gauss()));
    }
    TEST_ASSERT(!flat.Solve(&r) && !cap.Solve(&r) && !thin.Solve(&r) &&
                r.center[0] == 7.0f);

    LibXR::EllipsoidFit<double> hz, hy;
    LibXR::EllipsoidFit<double>::Result rd{};
    for (int i = 0; i < 300; i++)
    {
      const double t = 0.0628 * double(i), h = -1.0 + 2.0 * rng.Uniform(),
                   k = std::sqrt(1.0 + h * h);
      hz.Add(k * std::cos(t), k * std::sin(t), h);
      hy.Add(k * std::cos(t), h, k * std::sin(t));
    }
    TEST_ASSERT(!hz.Solve(&rd) && !hy.Solve(&rd));
  }

  {
    Lcg a, b;
    LibXR::EllipsoidFit<float> clean, dirty;
    FeedSurface(clean, center, radius, 100, 0.0, a);
    FeedSurface(dirty, center, radius, 100, 0.0, b);
    const float inf = std::numeric_limits<float>::infinity();
    TEST_ASSERT(!dirty.Add(std::nanf(""), 0.0f, 0.0f) && !dirty.Add(0.0f, inf, 0.0f) &&
                !dirty.Add(0.0f, 0.0f, -inf) && dirty.Count() == clean.Count());
    LibXR::EllipsoidFit<float>::Result rc, rd;
    TEST_ASSERT(clean.Solve(&rc) && dirty.Solve(&rd) && rc.center[0] == rd.center[0] &&
                rc.radius[2] == rd.radius[2] && dirty.Max()[1] == clean.Max()[1] &&
                dirty.Min()[2] == clean.Min()[2]);
  }

  {
    Lcg a, b;
    LibXR::EllipsoidFit<float> split, whole;
    FeedSurface(split, center, radius, 100, 0.0, a);
    LibXR::EllipsoidFit<float>::Result f1, f2;
    TEST_ASSERT(split.Solve(&f1) && split.Solve(&f2) && f1.center[1] == f2.center[1]);
    FeedSurface(split, center, radius, 100, 0.0, a);
    FeedSurface(whole, center, radius, 200, 0.0, b);
    TEST_ASSERT(split.Solve(&f1) && whole.Solve(&f2) && f1.center[1] == f2.center[1] &&
                split.Count() == 200);
    for (int i = 0; i < 3; i++)
      TEST_ASSERT(split.Min()[i] < float(center[i]) &&
                  split.Max()[i] > float(center[i]) &&
                  split.Max()[i] <= float(center[i] + radius[i]) + 1e-5f);
    split.Reset();
    TEST_ASSERT(split.Count() == 0 && !split.Solve(&f1) && split.Min()[0] == 0.0f &&
                split.Max()[2] == 0.0f);
    TEST_ASSERT(!split.Solve(nullptr) && !whole.Solve(nullptr));
  }

  struct ScaleCase
  {
    double c[3], r[3];
    int n;
    double tol_d, tol_f;
  };
  for (const auto& sc : std::initializer_list<ScaleCase>{
           {{0, 0, 0}, {1e-3, 1e-3, 1e-3}, 200, 1e-12, 1e-7},
           {{1e4, -2e4, 5e4}, {1e4, 1.2e4, 0.8e4}, 200, 1e-5, 1.0},
           {{1e4, -2e4, 5e4}, {1.0, 1.2, 0.8}, 300, 1e-9, 2e-2}})
  {
    SolveSurface<double>(sc.c, sc.r, sc.n, 0.0, sc.tol_d);
    SolveSurface<float>(sc.c, sc.r, sc.n, 0.0, sc.tol_f);
  }

  {
    const double ac[3] = {0.2, -0.5, 0.3};
    const double ar[3][3] = {{100, 1, 1}, {1, 100, 1}, {1, 1, 100}};
    for (int ax = 0; ax < 3; ax++)
    {
      TEST_ASSERT(SolveSurface<double>(ac, ar[ax], 400, 0.0, 1e-6).residual / ar[ax][0] <
                  1e-6);
      TEST_ASSERT(SolveSurface<float>(ac, ar[ax], 400, 0.0, 5e-2f).residual /
                      float(ar[ax][0]) <
                  2e-3f);
    }
    LibXR::EllipsoidFit<double> thin_d;
    Lcg rng;
    for (int i = 0; i < 300; i++)
      thin_d.Add(std::cos(0.0628 * i), std::sin(0.0628 * i), 1e-4 * rng.Gauss());
    LibXR::EllipsoidFit<double>::Result rd{};
    rd.center[0] = 7.0;
    TEST_ASSERT(!thin_d.Solve(&rd) && rd.center[0] == 7.0);

    Lcg ra, rb;
    LibXR::EllipsoidFit<float> clean_f, ov_f, big_f;
    FeedSurface(clean_f, center, radius, 100, 0.0, ra);
    FeedSurface(ov_f, center, radius, 100, 0.0, rb);
    TEST_ASSERT(!ov_f.Add(1e10f, 0, 0) && !ov_f.Add(1e38f, 0, 0) &&
                !ov_f.Add(-1e25f, 0, 0) && ov_f.Count() == clean_f.Count());
    LibXR::EllipsoidFit<float>::Result rc, rf;
    TEST_ASSERT(clean_f.Solve(&rc) && ov_f.Solve(&rf) && rf.residual == rc.residual);
    for (int i = 0; i < 3; i++)
      TEST_ASSERT(ov_f.Min()[i] == clean_f.Min()[i] &&
                  ov_f.Max()[i] == clean_f.Max()[i] && rf.center[i] == rc.center[i] &&
                  rf.radius[i] == rc.radius[i]);
    TEST_ASSERT(big_f.Add(5e9f, 0, 0) && !big_f.Add(-5e9f, 0, 0) && big_f.Count() == 1U);
  }
}
