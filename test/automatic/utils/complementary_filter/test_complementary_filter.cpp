/**
 * @file test_complementary_filter.cpp
 * @brief 互补滤波器的姿态收敛、零偏估计、失重抑制与边界语义测试。
 *        Attitude convergence, bias estimation, gravity gating and boundary tests
 *        for ComplementaryFilter.
 */

#include <Eigen/Dense>
#include <cmath>
#include <limits>

#include "complementary_filter.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_complementary_filter()
{
  using Filter = LibXR::ComplementaryFilter<double>;
  using Vec3 = Eigen::Matrix<double, 3, 1>;

  // 1. 水平起步后，倾斜重力经 gain 修正把横滚/俯仰拉向真值；gain=0 时不修正。
  // Check: from level, a tilted gravity is pulled to truth by the gain term alone.
  {
    const double target_roll = 0.25;
    const double target_pitch = -0.15;
    const Eigen::Quaterniond q_true = Eigen::AngleAxisd(target_pitch, Vec3::UnitY()) *
                                      Eigen::AngleAxisd(target_roll, Vec3::UnitX());
    const Vec3 accel = q_true.conjugate() * Vec3(0.0, 0.0, 1.0);

    // 负对照：gain = 0 时叉积不进入角速度，姿态应一直停在水平。
    // Negative control: with gain = 0 the cross product never reaches the rate.
    Filter no_correction(Filter::Param{.gain = 0.0, .bias_gain = 0.0});
    no_correction.Update(Vec3::Zero(), Vec3(0.0, 0.0, 1.0), 0.01);
    for (int i = 0; i < 600; ++i)
    {
      no_correction.Update(Vec3::Zero(), accel, 0.01);
    }
    TEST_ASSERT(std::abs(no_correction.GetEuler()(0)) < 1e-9);
    TEST_ASSERT(std::abs(no_correction.GetEuler()(1)) < 1e-9);

    Filter filter(Filter::Param{.gain = 2.0, .bias_gain = 0.0});
    filter.Update(Vec3::Zero(), Vec3(0.0, 0.0, 1.0), 0.01);  // 水平初始对准
    for (int i = 0; i < 600; ++i)
    {
      filter.Update(Vec3::Zero(), accel, 0.01);
    }

    const Vec3 euler = filter.GetEuler();
    TEST_ASSERT(std::abs(euler(0) - target_roll) < 1e-3);
    TEST_ASSERT(std::abs(euler(1) - target_pitch) < 1e-3);
  }

  // 2. 恒定陀螺零偏下，零偏估计收敛，姿态保持水平。
  // Check: constant gyro bias is estimated while roll/pitch stay near level.
  {
    Filter filter(Filter::Param{.gain = 1.5, .bias_gain = 0.5});
    const Vec3 true_bias(0.04, -0.03, 0.0);
    const Vec3 accel(0.0, 0.0, 1.0);

    for (int i = 0; i < 3000; ++i)
    {
      filter.Update(true_bias, accel, 0.01);
    }

    const Vec3 bias = filter.GetBias();
    const Vec3 euler = filter.GetEuler();
    TEST_ASSERT(std::abs(bias(0) - true_bias(0)) < 2e-3);
    TEST_ASSERT(std::abs(bias(1) - true_bias(1)) < 2e-3);
    TEST_ASSERT(std::abs(euler(0)) < 5e-3);
    TEST_ASSERT(std::abs(euler(1)) < 5e-3);
  }

  // 3. 失重或超重时屏蔽加速度计修正，仅按陀螺积分。
  // Check: out-of-range |accel| (free fall / high-g) disables accel correction.
  {
    Filter filter(Filter::Param{.gain = 5.0, .bias_gain = 0.5});
    const Vec3 low_g(0.0, 0.2, 0.0);
    const Vec3 high_g(0.0, 3.0, 0.0);

    filter.Update(Vec3::Zero(), low_g, 0.05);
    filter.Update(Vec3::Zero(), high_g, 0.05);
    TEST_ASSERT(filter.GetQuaternion().angularDistance(Eigen::Quaterniond::Identity()) <
                1e-12);
    TEST_ASSERT(filter.GetBias().norm() < 1e-12);
  }

  // 4. dt <= 0 或非有限值时保持状态不变，Reset() 清零姿态与零偏。
  // Check: non-positive / non-finite dt keeps state; Reset() clears attitude and bias.
  {
    Filter filter;
    filter.Update(Vec3(0.2, 0.0, 0.0), Vec3(0.0, 0.0, 1.0), 0.05);
    const Eigen::Quaterniond before_q = filter.GetQuaternion();
    const Vec3 before_b = filter.GetBias();

    filter.Update(Vec3(1.0, 1.0, 1.0), Vec3(0.0, 1.0, 0.0), 0.0);
    filter.Update(Vec3(1.0, 1.0, 1.0), Vec3(0.0, 1.0, 0.0), -0.01);
    filter.Update(Vec3(1.0, 1.0, 1.0), Vec3(0.0, 1.0, 0.0),
                  std::numeric_limits<double>::infinity());
    filter.Update(Vec3(1.0, 1.0, 1.0), Vec3(0.0, 1.0, 0.0),
                  std::numeric_limits<double>::quiet_NaN());

    TEST_ASSERT(filter.GetQuaternion().angularDistance(before_q) < 1e-12);
    TEST_ASSERT((filter.GetBias() - before_b).norm() < 1e-12);

    filter.Reset();
    TEST_ASSERT(filter.GetQuaternion().angularDistance(Eigen::Quaterniond::Identity()) <
                1e-12);
    TEST_ASSERT(filter.GetBias().norm() < 1e-12);
  }

  // 5. 180° 破对称只修正姿态：gain=0 时该人造向量不得进入零偏积分。
  // Check: the 180 deg anti-parallel fallback never enters the bias integral.
  {
    Filter filter(Filter::Param{.gain = 0.0, .bias_gain = 0.5});
    filter.Update(Vec3::Zero(), Vec3(0.0, 0.0, 1.0), 0.01);
    for (int i = 0; i < 100; ++i)
    {
      filter.Update(Vec3::Zero(), Vec3(0.0, 0.0, -1.0), 0.01);
    }
    TEST_ASSERT(filter.GetBias().norm() < 1e-12);
  }

  // 6. 首个有效加速度迟到时只对齐倾角，保留此前的陀螺航向。
  // Check: a delayed first valid accel keeps the gyro-integrated heading.
  {
    Filter filter;
    // 高 g（3 g）期间加速度计被门限挡住，载体以 1 rad/s 绕 Z 旋转约 1 s。
    // During high-g (3 g) the accel is gated out while the body yaws at 1 rad/s.
    for (int i = 0; i < 100; ++i)
    {
      filter.Update(Vec3(0.0, 0.0, 1.0), Vec3(0.0, 0.0, 3.0), 0.01);
    }
    const double yaw_before = filter.GetEuler()(2);
    TEST_ASSERT(std::abs(yaw_before - 1.0) < 5e-2);

    filter.Update(Vec3(0.0, 0.0, 1.0), Vec3(0.0, 0.0, 1.0), 0.01);  // 首帧有效 accel
    const double yaw_after = filter.GetEuler()(2);
    TEST_ASSERT(std::abs(yaw_after - yaw_before) < 5e-2);
    TEST_ASSERT(std::abs(yaw_after - 1.0) < 5e-2);
  }

  // 7. 倒置上电且静止（accel = (0, 0, -1), gyro = 0）时直接对齐倒置姿态，不卡在水平。
  // Check: upside-down stationary startup aligns immediately instead of reporting level.
  {
    Filter filter;
    const Vec3 upside_down_accel(0.0, 0.0, -1.0);
    filter.Update(Vec3::Zero(), upside_down_accel, 0.01);

    const Vec3 predicted_up = filter.GetQuaternion().conjugate() * Vec3::UnitZ();
    TEST_ASSERT((predicted_up - upside_down_accel).norm() < 1e-12);
    TEST_ASSERT(std::abs(std::abs(filter.GetEuler()(0)) - LibXR::PI) < 1e-6 ||
                std::abs(std::abs(filter.GetEuler()(1)) - LibXR::PI * 0.5) < 1e-6);

    // Reset() 后再次倒置上电仍能重新对齐。
    // Reset() followed by another upside-down startup realigns as well.
    filter.Reset();
    filter.Update(Vec3::Zero(), upside_down_accel, 0.01);
    TEST_ASSERT(
        (filter.GetQuaternion().conjugate() * Vec3::UnitZ() - upside_down_accel).norm() <
        1e-12);
  }

  // 8. float 下超大但有限的角速度不应把四元数永久写成 NaN。
  // Check: a huge but finite rate cannot turn the float quaternion into NaN.
  {
    LibXR::ComplementaryFilter<float> filter;
    const Eigen::Matrix<float, 3, 1> gyro(1e20F, 1e20F, 0.0F);
    TEST_ASSERT(gyro.allFinite());
    filter.Update(gyro, Eigen::Matrix<float, 3, 1>(0.0F, 0.0F, 1.0F), 0.01F);
    TEST_ASSERT(filter.GetQuaternion().coeffs().allFinite());
  }

  // 9. float 实例的收敛与边界（MCU 常用标量）。
  // Check: the float instantiation converges as well.
  {
    LibXR::ComplementaryFilter<float> filter(
        LibXR::ComplementaryFilter<float>::Param{.gain = 2.0F, .bias_gain = 0.0F});
    const float roll = 0.2F;
    const float pitch = -0.1F;
    const Eigen::Quaternionf q_true = Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()) *
                                      Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX());
    const Eigen::Vector3f accel = q_true.conjugate() * Eigen::Vector3f::UnitZ();

    filter.Update(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ(), 0.01F);
    for (int i = 0; i < 600; ++i)
    {
      filter.Update(Eigen::Vector3f::Zero(), accel, 0.01F);
    }
    TEST_ASSERT(std::abs(filter.GetEuler()(0) - roll) < 1e-3F);
    TEST_ASSERT(std::abs(filter.GetEuler()(1) - pitch) < 1e-3F);
  }
}
