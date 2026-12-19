#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "libxr_def.hpp"

namespace LibXR
{

using DefaultScalar = LIBXR_DEFAULT_SCALAR;

/**
 * @brief 轴对齐椭球的最小二乘拟合，只累加法方程，不保存样本。
 *        Least-squares fit of an axis-aligned ellipsoid that accumulates the normal
 *        equations and stores no samples.
 *
 * 拟合 a y² + b z² + c x + d y + e z + f = -x²。结果是中心和三个半轴。
 * Fits a y² + b z² + c x + d y + e z + f = -x². The result is the centre and the three
 * semi-axes.
 *
 * 本类只做拟合：哪些样本可以参与、结果代表什么，都由调用方决定。比如加速度计只能喂静止时的
 * 样本，磁力计可以喂转动中的样本；调用方应在喂入前过滤上电离群毛刺，避免首个样本锚定
 * 原点或最值扩张影响拟合。内部采用纯 Scalar Kahan 补偿求和（假设符合 IEEE-754 非结合律
 * 浮点语义，全局开启 `-ffast-math` 会使补偿项失效），float 下可稳定累加至 1e5 样本；
 * 为避免四次项局部溢出，请控制坐标跨度在 float 下远小于 1e8、在 double 下远小于 1e75。
 * This class only fits: which samples may take part and what the result means are up to
 * the caller. For example an accelerometer must feed still samples only, while a
 * magnetometer may feed samples taken while turning; callers should filter transient
 * outlier glitches before feeding, because the first sample anchors the shift origin
 * and min/max bounds expand monotonically. Sums use Scalar Kahan compensation (assuming
 * IEEE-754 non-associative arithmetic; `-ffast-math` defeats compensation), keeping float
 * accurate up to 1e5 samples; keep coordinate span well below 1e8 for float
 * (N * span^4 < FLT_MAX) and well below 1e75 for double to avoid quartic overflow.
 *
 * @tparam Scalar 浮点数值类型。
 *                Floating-point numeric type.
 */
template <typename Scalar = DefaultScalar>
class EllipsoidFit
{
  static_assert(std::is_floating_point_v<Scalar>,
                "EllipsoidFit requires a floating-point Scalar type");

 public:
  /**
   * @brief 拟合结果。
   *        Fit result.
   */
  struct Result
  {
    Scalar center[3];  ///< 中心 / Centre
    Scalar radius[3];  ///< 半轴 / Semi-axes
    /// 缩放后的代数均方根残差（sqrt(mean(F²)) / (2 * radius[0])，其中
    /// F = (x-x0)² + a(y-y0)² + b(z-z0)² - radius[0]²），单位同输入；
    /// 近球面且误差较小时近似几何曲面均方根距离。
    /// Scaled RMS algebraic residual (sqrt(mean(F²)) / (2 * radius[0]) for
    /// F = (x-x0)² + a(y-y0)² + b(z-z0)² - radius[0]²) in input units;
    /// approximates geometric RMS surface distance for near-spherical
    /// ellipsoids with small error.
    Scalar residual;
  };

  /**
   * @brief 清空已累加的样本。
   *        Clear the accumulated samples.
   */
  void Reset() { *this = EllipsoidFit(); }

  /**
   * @brief 累加一个样本。含非有限值、相对首样本平移或任何累加项溢出，或样本数达到
   *        UINT32_MAX 时整条跳过且不修改状态。
   *        Accumulate one sample. Skipped without modifying state if non-finite, if
   *        shifted terms or any accumulated sum overflow, or once Count() reaches
   *        UINT32_MAX.
   *
   * @return 样本被接受并累加时返回 true；被跳过且未修改状态时返回 false。
   *         True when the sample is accepted and accumulated; false when skipped with
   *         state unchanged.
   */
  bool Add(Scalar x, Scalar y, Scalar z)
  {
    if (count_ == std::numeric_limits<uint32_t>::max())
    {
      return false;
    }
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    {
      return false;
    }

    const Scalar ox = (count_ == 0) ? x : origin_[0];
    const Scalar oy = (count_ == 0) ? y : origin_[1];
    const Scalar oz = (count_ == 0) ? z : origin_[2];
    const Scalar dx = x - ox;
    const Scalar dy = y - oy;
    const Scalar dz = z - oz;
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz))
    {
      return false;
    }

    const Scalar t = -dx * dx;
    const Scalar v[UNKNOWNS] = {dy * dy, dz * dz, dx, dy, dz, static_cast<Scalar>(1)};
    if (!std::isfinite(t) || !std::isfinite(v[0]) || !std::isfinite(v[1]))
    {
      return false;
    }

    Scalar next_mat[SYM_SIZE];
    Scalar next_mat_c[SYM_SIZE];
    Scalar next_rhs[UNKNOWNS];
    Scalar next_rhs_c[UNKNOWNS];
    for (size_t i = 0; i < SYM_SIZE; i++)
    {
      next_mat[i] = mat_[i];
      next_mat_c[i] = mat_comp_[i];
    }
    for (size_t i = 0; i < UNKNOWNS; i++)
    {
      next_rhs[i] = rhs_[i];
      next_rhs_c[i] = rhs_comp_[i];
    }

    for (size_t r = 0; r < UNKNOWNS; r++)
    {
      for (size_t c = r; c < UNKNOWNS; c++)
      {
        const size_t idx = SymIndex(r, c);
        if (!KahanAdd(next_mat[idx], next_mat_c[idx], v[r] * v[c]))
        {
          return false;
        }
      }
      if (!KahanAdd(next_rhs[r], next_rhs_c[r], v[r] * t))
      {
        return false;
      }
    }

    Scalar next_target = target_sum_;
    Scalar next_target_c = target_comp_;
    if (!KahanAdd(next_target, next_target_c, t * t))
    {
      return false;
    }

    if (count_ == 0)
    {
      origin_[0] = x;
      origin_[1] = y;
      origin_[2] = z;
    }

    for (size_t i = 0; i < SYM_SIZE; i++)
    {
      mat_[i] = next_mat[i];
      mat_comp_[i] = next_mat_c[i];
    }
    for (size_t i = 0; i < UNKNOWNS; i++)
    {
      rhs_[i] = next_rhs[i];
      rhs_comp_[i] = next_rhs_c[i];
    }
    target_sum_ = next_target;
    target_comp_ = next_target_c;

    const Scalar sample[3] = {x, y, z};
    for (size_t i = 0; i < 3; i++)
    {
      if (count_ == 0 || sample[i] < min_[i])
      {
        min_[i] = sample[i];
      }
      if (count_ == 0 || sample[i] > max_[i])
      {
        max_[i] = sample[i];
      }
    }
    count_++;
    return true;
  }

  /**
   * @brief 已累加的样本数。
   *        Number of accumulated samples.
   */
  uint32_t Count() const { return count_; }

  /**
   * @brief 各轴的最小值，没有样本时为 0。
   *        Minimum of each axis, 0 without samples.
   */
  const Scalar* Min() const { return min_; }

  /**
   * @brief 各轴的最大值，没有样本时为 0。
   *        Maximum of each axis, 0 without samples.
   */
  const Scalar* Max() const { return max_; }

  /**
   * @brief 用已累加的样本求解，不改变累加状态，之后可以继续累加。
   *        Solve from the accumulated samples without changing them, so more samples may
   *        follow.
   *
   * @param out 结果，传入 nullptr 或返回 false 时不写。
   *            Result, not written when nullptr is passed or false is returned.
   * @return 样本确定了一个有效椭球且 out 非空时返回 true；out 为空、样本太少、共面或
   *         最小/最大轴跨度比不大于 1e-3 等退化情况返回 false。
   *         True when out is non-null and the samples determine a valid ellipsoid; false
   *         for nullptr, too few samples, coplanar samples, axis-span ratio not greater
   *         than 1e-3, and other degenerate cases.
   */
  bool Solve(Result* out) const
  {
    if (out == nullptr || count_ < UNKNOWNS)
    {
      return false;
    }

    const Scalar half = static_cast<Scalar>(0.5);
    const Scalar lx = (max_[0] - min_[0]) * half;
    const Scalar ly = (max_[1] - min_[1]) * half;
    const Scalar lz = (max_[2] - min_[2]) * half;
    const Scalar max_l = std::fmax(lx, std::fmax(ly, lz));
    const Scalar min_l = std::fmin(lx, std::fmin(ly, lz));
    if (!(max_l > static_cast<Scalar>(0)) || !std::isfinite(max_l) ||
        !(min_l > max_l * MIN_AXIS_RATIO))
    {
      return false;
    }

    const Scalar inv_lx = static_cast<Scalar>(1) / lx;
    const Scalar inv_ly = static_cast<Scalar>(1) / ly;
    const Scalar inv_lz = static_cast<Scalar>(1) / lz;
    const Scalar inv_lx2 = inv_lx * inv_lx;
    const Scalar inv_ly2 = inv_ly * inv_ly;
    const Scalar inv_lz2 = inv_lz * inv_lz;
    const Scalar inv = static_cast<Scalar>(1) / static_cast<Scalar>(count_);
    if (!std::isfinite(inv_lx) || !std::isfinite(inv_ly) || !std::isfinite(inv_lz) ||
        !std::isfinite(inv_lx2) || !std::isfinite(inv_ly2) || !std::isfinite(inv_lz2))
    {
      return false;
    }

    const Scalar col_scale[UNKNOWNS] = {inv_ly2, inv_lz2, inv_lx,
                                        inv_ly,  inv_lz,  static_cast<Scalar>(1)};
    Scalar normalized_matrix[UNKNOWNS][UNKNOWNS];
    Scalar rhs_norm[UNKNOWNS];
    for (size_t r = 0; r < UNKNOWNS; r++)
    {
      for (size_t c = r; c < UNKNOWNS; c++)
      {
        const Scalar val = (mat_[SymIndex(r, c)] * inv) * col_scale[r] * col_scale[c];
        if (!std::isfinite(val))
        {
          return false;
        }
        normalized_matrix[r][c] = val;
        normalized_matrix[c][r] = val;
      }
      const Scalar rhs_val = (rhs_[r] * inv) * col_scale[r] * inv_lx2;
      if (!std::isfinite(rhs_val))
      {
        return false;
      }
      rhs_norm[r] = rhs_val;
    }

    Scalar eq[UNKNOWNS];
    for (size_t k = 0; k < UNKNOWNS; k++)
    {
      if (!(normalized_matrix[k][k] > static_cast<Scalar>(0)) ||
          !std::isfinite(normalized_matrix[k][k]))
      {
        return false;
      }
      eq[k] = static_cast<Scalar>(1) / std::sqrt(normalized_matrix[k][k]);
      if (!std::isfinite(eq[k]) || !(eq[k] > static_cast<Scalar>(0)))
      {
        return false;
      }
    }

    Scalar m[UNKNOWNS][UNKNOWNS + 1];
    for (size_t r = 0; r < UNKNOWNS; r++)
    {
      for (size_t c = 0; c < UNKNOWNS; c++)
      {
        m[r][c] = normalized_matrix[r][c] * eq[r] * eq[c];
      }
      m[r][UNKNOWNS] = rhs_norm[r] * eq[r];
    }

    Scalar u[UNKNOWNS];
    if (!Eliminate(m, u))
    {
      return false;
    }

    Scalar normalized_solution[UNKNOWNS];
    for (size_t k = 0; k < UNKNOWNS; k++)
    {
      normalized_solution[k] = u[k] * eq[k];
      if (!std::isfinite(normalized_solution[k]))
      {
        return false;
      }
    }

    const Scalar a_n = normalized_solution[0];
    const Scalar b_n = normalized_solution[1];
    if (!(a_n > static_cast<Scalar>(0)) || !(b_n > static_cast<Scalar>(0)))
    {
      return false;
    }

    const Scalar u0 = -normalized_solution[2] * half;
    const Scalar v0 = -normalized_solution[3] * half / a_n;
    const Scalar w0 = -normalized_solution[4] * half / b_n;
    const Scalar r2_u = u0 * u0 + a_n * v0 * v0 + b_n * w0 * w0 - normalized_solution[5];
    if (!(r2_u > static_cast<Scalar>(0)) || !std::isfinite(r2_u))
    {
      return false;
    }
    const Scalar ru = std::sqrt(r2_u);
    const Scalar rx = ru * lx;
    const Scalar ry = (ru / std::sqrt(a_n)) * ly;
    const Scalar rz = (ru / std::sqrt(b_n)) * lz;
    const Scalar cx = origin_[0] + u0 * lx;
    const Scalar cy = origin_[1] + v0 * ly;
    const Scalar cz = origin_[2] + w0 * lz;

    // 按各轴半跨度归一化后的代数残差平方和 = sᵀMs - 2sᵀc + Σt²（无量纲），F 满足 x²
    // 系数为 1，最终以 2 * rx 缩放到输入单位；对强各向异性椭球不等于按逐点 |∇F|
    // 归一化后的几何距离
    // Per-axis-normalized algebraic SSE = sᵀMs - 2sᵀc + Σt² (dimensionless) for F with
    // unit x² coefficient, scaled by 2 * rx into input units; on strongly anisotropic
    // ellipsoids this does not equal point-wise |∇F|-normalized geometric distance
    Scalar sse_norm = (target_sum_ * inv) * inv_lx2 * inv_lx2;
    for (size_t r = 0; r < UNKNOWNS; r++)
    {
      Scalar row = static_cast<Scalar>(0);
      for (size_t c = 0; c < UNKNOWNS; c++)
      {
        row += normalized_matrix[r][c] * normalized_solution[c];
      }
      sse_norm += normalized_solution[r] * (row - static_cast<Scalar>(2) * rhs_norm[r]);
    }
    const Scalar res = sse_norm > static_cast<Scalar>(0)
                           ? std::sqrt(sse_norm) * lx * half / ru
                           : static_cast<Scalar>(0);

    constexpr Scalar MIN_NORMAL = std::numeric_limits<Scalar>::min();
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(cz) ||
        !(rx >= MIN_NORMAL) || !std::isfinite(rx) || !(ry >= MIN_NORMAL) ||
        !std::isfinite(ry) || !(rz >= MIN_NORMAL) || !std::isfinite(rz) ||
        !std::isfinite(res))
    {
      return false;
    }

    out->center[0] = cx;
    out->center[1] = cy;
    out->center[2] = cz;
    out->radius[0] = rx;
    out->radius[1] = ry;
    out->radius[2] = rz;
    out->residual = res;
    return true;
  }

 private:
  static constexpr size_t UNKNOWNS = 6;
  static constexpr size_t SYM_SIZE = UNKNOWNS * (UNKNOWNS + 1) / 2;
  static constexpr Scalar MIN_AXIS_RATIO = static_cast<Scalar>(1e-3);

  static constexpr size_t SymIndex(size_t r, size_t c)
  {
    return r * (2 * UNKNOWNS - r - 1) / 2 + c;
  }

  static bool KahanAdd(Scalar& sum, Scalar& comp, Scalar term)
  {
    const Scalar y = term - comp;
    const Scalar t = sum + y;
    const Scalar next_comp = (t - sum) - y;
    if (!std::isfinite(t) || !std::isfinite(next_comp))
    {
      return false;
    }
    sum = t;
    comp = next_comp;
    return true;
  }

  /**
   * @brief 在按轴归一化并对称平衡后的矩阵上执行列主元高斯消元。
   *        Gaussian elimination with partial pivoting on the axis-normalized,
   * symmetrically equilibrated system.
   *
   * @return 主元非有限或相对过小时返回 false。
   *         False when a pivot is non-finite or relatively too small.
   */
  static bool Eliminate(Scalar (&m)[UNKNOWNS][UNKNOWNS + 1], Scalar (&s)[UNKNOWNS])
  {
    constexpr Scalar PIVOT_LIMIT = (sizeof(Scalar) <= sizeof(float))
                                       ? static_cast<Scalar>(1e-5)
                                       : static_cast<Scalar>(1e-10);
    for (size_t c = 0; c < UNKNOWNS; c++)
    {
      size_t pivot = c;
      for (size_t r = c + 1; r < UNKNOWNS; r++)
      {
        if (std::fabs(m[r][c]) > std::fabs(m[pivot][c]))
        {
          pivot = r;
        }
      }
      if (!std::isfinite(m[pivot][c]) || !(std::fabs(m[pivot][c]) > PIVOT_LIMIT))
      {
        return false;
      }
      if (pivot != c)
      {
        for (size_t k = c; k <= UNKNOWNS; k++)
        {
          const Scalar tmp = m[c][k];
          m[c][k] = m[pivot][k];
          m[pivot][k] = tmp;
        }
      }
      for (size_t r = c + 1; r < UNKNOWNS; r++)
      {
        const Scalar f = m[r][c] / m[c][c];
        for (size_t k = c; k <= UNKNOWNS; k++)
        {
          m[r][k] -= f * m[c][k];
        }
      }
    }
    for (size_t r = UNKNOWNS; r-- > 0;)
    {
      Scalar v = m[r][UNKNOWNS];
      for (size_t c = r + 1; c < UNKNOWNS; c++)
      {
        v -= m[r][c] * s[c];
      }
      s[r] = v / m[r][r];
    }
    return true;
  }

  Scalar mat_[SYM_SIZE] = {};
  Scalar mat_comp_[SYM_SIZE] = {};
  Scalar rhs_[UNKNOWNS] = {};
  Scalar rhs_comp_[UNKNOWNS] = {};
  Scalar target_sum_ = static_cast<Scalar>(0);
  Scalar target_comp_ = static_cast<Scalar>(0);
  Scalar origin_[3] = {};
  Scalar min_[3] = {};
  Scalar max_[3] = {};
  uint32_t count_ = 0;
};

}  // namespace LibXR
