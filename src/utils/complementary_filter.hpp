#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

#include "libxr_def.hpp"

namespace LibXR
{

/**
 * @brief 互补滤波姿态估计（陀螺积分 + 加速度计慢修正）。
 *        Complementary attitude estimate: the gyro integrates the attitude and the
 *        accelerometer corrects it slowly.
 *
 * 内部维护一个四元数姿态状态、一个陀螺零偏状态和一组参数（修正增益、零偏积分增益、
 * 加速度计有效窗口）。每次 `Update()` 先用陀螺推一步，再用“实测重力方向 × 预测重力
 * 方向”的叉积修正角速度（并把该误差积分进零偏）。增益越大跟得越快、越信加速度计。
 * Maintains a quaternion attitude state, a gyro-bias state and a parameter set
 * (correction gain, bias-integration gain, accelerometer validity window). Each
 * `Update()` integrates the gyro first, then adds the cross product of the measured and
 * predicted gravity directions, scaled by the correction gain, to the angular rate
 * before integrating, and integrates the same error into the bias. A larger gain
 * follows faster and trusts the accelerometer more.
 *
 * 契约 / Contract:
 * - `q_` 为 body→world（世界系 +Z 向上）。
 * - `GetEuler()` 返回 ZYX 顺序的 (roll, pitch, yaw)，单位弧度；pitch = ±π/2 为奇异点。
 * - `accel` 为比力，单位 g；仅当 |accel| ∈ (1 - g_tol, 1 + g_tol) 时参与修正。
 * - 首个有效 `accel` 只对齐倾角（roll/pitch），保留此前由陀螺积分得到的航向。
 * - 无磁力计时航向不可观测，`GetEuler()` 的 yaw 只是陀螺积分的结果，会漂。
 * - `q_` is body→world (world +Z is up).
 * - `GetEuler()` returns ZYX (roll, pitch, yaw) in radians; pitch = ±π/2 is singular.
 * - `accel` is specific force in g and corrects only while
 *   |accel| ∈ (1 - g_tol, 1 + g_tol).
 * - The first valid `accel` aligns tilt (roll/pitch) only and keeps the heading that
 *   the gyro integrated so far.
 * - Heading is unobservable without a magnetometer, so yaw is a pure gyro integral and
 *   will drift.
 *
 * @tparam Scalar 标量类型 / Scalar type.
 */
template <typename Scalar = LIBXR_DEFAULT_SCALAR>
class ComplementaryFilter
{
 public:
  /// @brief 修正增益、零偏积分增益与加速度计有效窗口 / Gains and accel window.
  struct Param
  {
    Scalar gain = static_cast<Scalar>(0.5);        ///< 加速度计修正强度 / accel gain
    Scalar bias_gain = static_cast<Scalar>(0.05);  ///< 零偏积分增益 / bias gain
    Scalar g_tol = static_cast<Scalar>(0.25);      ///< |accel| 相对 1g 的有效窗口
                                                   ///< accel window around 1 g
  };

  /// @brief 使用默认参数构造 / Construct with default parameters.
  ComplementaryFilter() = default;

  /// @brief 用参数构造 / Construct with parameters.
  explicit ComplementaryFilter(const Param& param) { SetParam(param); }

  /// @brief 回到“水平、零偏为零” / Return to "level, zero bias".
  void Reset()
  {
    q_ = Eigen::Quaternion<Scalar>(static_cast<Scalar>(1), static_cast<Scalar>(0),
                                   static_cast<Scalar>(0), static_cast<Scalar>(0));
    bias_.setZero();
    tilt_initialized_ = false;
  }

  /// @brief 设置全部参数 / Set all parameters.
  void SetParam(const Param& param)
  {
    ASSERT(std::isfinite(param.gain) && param.gain >= static_cast<Scalar>(0));
    ASSERT(std::isfinite(param.bias_gain) && param.bias_gain >= static_cast<Scalar>(0));
    ASSERT(std::isfinite(param.g_tol) && param.g_tol > static_cast<Scalar>(0));
    param_ = param;
  }

  /// @brief 当前参数 / Current parameters.
  [[nodiscard]] const Param& GetParam() const { return param_; }

  /// @brief 设置修正增益 / Set the correction gain.
  void SetGain(Scalar gain)
  {
    ASSERT(std::isfinite(gain) && gain >= static_cast<Scalar>(0));
    param_.gain = gain;
  }

  /// @brief 设置零偏积分增益 / Set the bias integration gain.
  void SetBiasGain(Scalar gain)
  {
    ASSERT(std::isfinite(gain) && gain >= static_cast<Scalar>(0));
    param_.bias_gain = gain;
  }

  /// @brief 首帧有效加速度是否已对齐倾角 / Whether tilt has been aligned.
  [[nodiscard]] bool IsInitialized() const { return tilt_initialized_; }

  /**
   * @brief 推进一步 / Advance one step.
   * @param gyro  机体角速度（rad/s）/ Body angular rate in rad/s.
   * @param accel 机体加速度（单位 g，静止模长约 1）/ Body acceleration in g (~1 at
   *              rest).
   * @param dt    步长（s）/ Step in seconds.
   */
  void Update(const Eigen::Matrix<Scalar, 3, 1>& gyro,
              const Eigen::Matrix<Scalar, 3, 1>& accel, Scalar dt)
  {
    if (!(std::isfinite(dt) && dt > static_cast<Scalar>(0)) || !gyro.allFinite())
    {
      return;
    }

    Eigen::Matrix<Scalar, 3, 1> rate = gyro - bias_;
    const Scalar accel_norm = accel.allFinite() ? accel.norm() : static_cast<Scalar>(0);

    // 加速度计只在“有可信重力方向”时参与修正：自由落体或剧烈机动时 |a| 远离 1g。
    // The accelerometer only corrects when it carries a believable gravity direction: in
    // free fall or hard manoeuvres |a| moves away from 1g.
    const Scalar accel_lo = static_cast<Scalar>(1) - param_.g_tol;
    const Scalar accel_hi = static_cast<Scalar>(1) + param_.g_tol;
    const bool accel_valid =
        std::isfinite(accel_norm) && accel_norm > accel_lo && accel_norm < accel_hi;

    if (accel_valid)
    {
      const Eigen::Matrix<Scalar, 3, 1> measured = accel / accel_norm;
      if (!tilt_initialized_)
      {
        // 首帧有效重力只对齐倾角：在世界系做最短弧修正再左乘，保留已有航向。
        // Align tilt from the first valid gravity sample in the world frame so that a
        // delayed first sample keeps the heading integrated so far.
        const Eigen::Matrix<Scalar, 3, 1> measured_world = q_ * measured;
        const Eigen::Quaternion<Scalar> q_corr =
            Eigen::Quaternion<Scalar>::FromTwoVectors(measured_world, UpVector());
        q_ = q_corr * q_;
        tilt_initialized_ = true;
      }
      else
      {
        // 预测的“上”方向：把世界系的 +Z 转到机体系再比 / predicted up in body frame
        const Eigen::Matrix<Scalar, 3, 1> predicted = q_.conjugate() * UpVector();
        Eigen::Matrix<Scalar, 3, 1> error = measured.cross(predicted);
        // 实测与预测恰好反向时叉积为零，取一个与两者垂直的轴打破对称；该向量不是真实
        // 误差，只用于姿态修正，不进入零偏积分。
        // When measured and predicted are exactly opposite the cross product vanishes;
        // break the symmetry with an axis perpendicular to both. That vector is not a
        // real error, so it corrects the rate only and never enters the bias integral.
        const bool anti_parallel = measured.dot(predicted) < kAntiParallelDot &&
                                   error.norm() < kAntiParallelCross;
        if (anti_parallel)
        {
          error = measured.unitOrthogonal();
        }

        rate += param_.gain * error;
        if (!anti_parallel)
        {
          bias_ -= param_.bias_gain * error * dt;
        }
      }
    }

    Integrate(rate, dt);
    q_.normalize();
  }

  /// @brief 当前四元数（body→world）/ Current quaternion (body→world).
  [[nodiscard]] const Eigen::Quaternion<Scalar>& GetQuaternion() const { return q_; }

  /// @brief 当前欧拉角（横滚、俯仰、航向，弧度）/ Current Euler angles in radians.
  [[nodiscard]] Eigen::Matrix<Scalar, 3, 1> GetEuler() const
  {
    const Eigen::Matrix<Scalar, 3, 3> r = q_.toRotationMatrix();
    Eigen::Matrix<Scalar, 3, 1> euler;
    euler(0) = std::atan2(r(2, 1), r(2, 2));  // roll
    euler(1) = std::asin(
        -std::clamp(r(2, 0), static_cast<Scalar>(-1), static_cast<Scalar>(1)));  // pitch
    euler(2) = std::atan2(r(1, 0), r(0, 0));                                     // yaw
    return euler;
  }

  /// @brief 当前陀螺零偏估计（rad/s）/ Current gyro bias estimate.
  [[nodiscard]] const Eigen::Matrix<Scalar, 3, 1>& GetBias() const { return bias_; }

 private:
  /// @brief 反平行判据：dot 低于该值且叉积接近零 / Anti-parallel detection.
  static constexpr Scalar kAntiParallelDot = static_cast<Scalar>(-0.999);
  static constexpr Scalar kAntiParallelCross = static_cast<Scalar>(1e-3);

  static Eigen::Matrix<Scalar, 3, 1> UpVector()
  {
    return Eigen::Matrix<Scalar, 3, 1>(static_cast<Scalar>(0), static_cast<Scalar>(0),
                                       static_cast<Scalar>(1));
  }

  /// @brief 按角速度把四元数推进一步（一阶龙格-库塔）/ Integrate the quaternion (RK1).
  void Integrate(const Eigen::Matrix<Scalar, 3, 1>& rate, Scalar dt)
  {
    const Scalar rate_norm = rate.norm();
    const Scalar angle = rate_norm * dt;
    if (!std::isfinite(rate_norm) || !std::isfinite(angle) ||
        angle <= static_cast<Scalar>(0))
    {
      return;
    }

    const Eigen::Matrix<Scalar, 3, 1> axis = rate / rate_norm;
    const Scalar half = angle * static_cast<Scalar>(0.5);
    const Scalar sin_half = std::sin(half);
    const Eigen::Quaternion<Scalar> delta(std::cos(half), axis(0) * sin_half,
                                          axis(1) * sin_half, axis(2) * sin_half);
    q_ = q_ * delta;
  }

  Param param_{};
  Eigen::Quaternion<Scalar> q_{static_cast<Scalar>(1), static_cast<Scalar>(0),
                               static_cast<Scalar>(0), static_cast<Scalar>(0)};
  Eigen::Matrix<Scalar, 3, 1> bias_{Eigen::Matrix<Scalar, 3, 1>::Zero()};
  bool tilt_initialized_ = false;
};

}  // namespace LibXR
