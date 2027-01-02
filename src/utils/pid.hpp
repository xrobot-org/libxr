#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

#include "cycle_value.hpp"

namespace LibXR
{
using DefaultScalar = LIBXR_DEFAULT_SCALAR;

constexpr DefaultScalar PID_SIGMA =
    1e-6f;  ///< PID 浮点除零保护阈值 / Epsilon threshold guarding PID division.

/**
 * @brief 通用 PID 控制器（支持周期误差、积分抗饱和与输出限幅） / Generic PID
 *        controller (cyclic wrap, anti-windup, output limit)
 * @tparam Scalar 标量类型 / Scalar type
 */
template <typename Scalar = DefaultScalar>
class PID
{
 public:
  /// @brief PID 参数 / PID parameters
  struct Param
  {
    Scalar k = Scalar(1);  ///< 全局比例因子 / Global gain
    Scalar p = Scalar(0);  ///< 比例项 / Proportional gain
    Scalar i = Scalar(0);  ///< 积分项 / Integral gain
    Scalar d = Scalar(0);  ///< 微分项 / Derivative gain
    Scalar i_limit =
        Scalar(0);  ///< 积分限幅（0 禁用积分） / Integral limit (0 disables I)
    Scalar out_limit = Scalar(0);  ///< 输出限幅 / Output limit
    bool cycle = false;            ///< 是否处理周期误差 / Whether input is cyclic
  };

  /// @brief 构造 PID 控制器并重置状态 / Construct PID controller and reset state
  template <typename P>
  PID(P&& p) : param_(std::forward<P>(p))
  {
    Reset();
  }

  /**
   * @brief 使用反馈值计算 PID 输出 / Compute output from setpoint and feedback
   *        out = p * k * err + i * ∫(k * err)dt - d * k * (fb - last_fb) / dt + ff
   */
  Scalar Calculate(Scalar sp, Scalar fb, Scalar dt)
  {
    if (!std::isfinite(sp) || !std::isfinite(fb) || !std::isfinite(dt) || dt <= Scalar(0))
    {
      return last_out_;
    }

    const Scalar err = param_.cycle ? (CycleValue<Scalar>(sp) - fb) : (sp - fb);
    const Scalar e_k = err * param_.k;

    Scalar fb_dot = (fb - last_fb_) / dt;
    if (!std::isfinite(fb_dot))
    {
      fb_dot = Scalar(0);
    }

    Scalar fb_d_k = fb_dot * param_.k;
    if (!std::isfinite(fb_d_k))
    {
      fb_d_k = Scalar(0);
    }

    const Scalar output_pd = (e_k * param_.p) - (fb_d_k * param_.d);

    // Anti-windup: i_limit == 0 disables I; when saturated, only allow I to unwind
    if (param_.i > SIGMA && param_.i_limit > SIGMA)
    {
      Scalar i_candidate = i_ + e_k * dt;

      if (std::isfinite(i_candidate))
      {
        i_candidate = std::clamp(i_candidate, -param_.i_limit, param_.i_limit);

        bool accept = true;

        if (param_.out_limit > SIGMA)
        {
          const Scalar out_before = output_pd + (i_ * param_.i) + feed_forward_;
          const Scalar out_after = output_pd + (i_candidate * param_.i) + feed_forward_;

          if (std::isfinite(out_before) && std::isfinite(out_after))
          {
            const bool before_sat = (std::abs(out_before) > param_.out_limit);
            const bool after_sat = (std::abs(out_after) > param_.out_limit);

            if (after_sat)
            {
              accept = before_sat && (std::abs(out_after) < std::abs(out_before));
            }
          }
          else
          {
            accept = false;
          }
        }

        if (accept)
        {
          i_ = i_candidate;
        }
      }
    }
    else
    {
      i_ = Scalar(0);
    }

    const Scalar i_out = i_ * param_.i;

    Scalar output = output_pd + i_out + feed_forward_;
    if (std::isfinite(output) && param_.out_limit > SIGMA)
    {
      output = std::clamp(output, -param_.out_limit, param_.out_limit);
    }

    last_err_ = err;
    last_fb_ = fb;
    last_out_ = output;
    last_der_ = fb_d_k;
    return output;
  }

  /**
   * @brief 使用外部导数计算 PID 输出 / Compute output using external feedback derivative
   *        out = p * k * err + i * ∫(k * err)dt - d * k * fb_dot + ff
   */
  Scalar Calculate(Scalar sp, Scalar fb, Scalar fb_dot, Scalar dt)
  {
    if (!std::isfinite(sp) || !std::isfinite(fb) || !std::isfinite(fb_dot) ||
        !std::isfinite(dt) || dt <= Scalar(0))
    {
      return last_out_;
    }

    const Scalar err = param_.cycle ? (CycleValue<Scalar>(sp) - fb) : (sp - fb);
    const Scalar e_k = err * param_.k;

    Scalar fb_d_k = fb_dot * param_.k;
    if (!std::isfinite(fb_d_k))
    {
      fb_d_k = Scalar(0);
    }

    const Scalar output_pd = (e_k * param_.p) - (fb_d_k * param_.d);

    // Anti-windup: i_limit == 0 disables I; when saturated, only allow I to unwind
    if (param_.i > SIGMA && param_.i_limit > SIGMA)
    {
      Scalar i_candidate = i_ + e_k * dt;

      if (std::isfinite(i_candidate))
      {
        i_candidate = std::clamp(i_candidate, -param_.i_limit, param_.i_limit);

        bool accept = true;

        if (param_.out_limit > SIGMA)
        {
          const Scalar out_before = output_pd + (i_ * param_.i) + feed_forward_;
          const Scalar out_after = output_pd + (i_candidate * param_.i) + feed_forward_;

          if (std::isfinite(out_before) && std::isfinite(out_after))
          {
            const bool before_sat = (std::abs(out_before) > param_.out_limit);
            const bool after_sat = (std::abs(out_after) > param_.out_limit);

            if (after_sat)
            {
              accept = before_sat && (std::abs(out_after) < std::abs(out_before));
            }
          }
          else
          {
            accept = false;
          }
        }

        if (accept)
        {
          i_ = i_candidate;
        }
      }
    }
    else
    {
      i_ = Scalar(0);
    }

    const Scalar i_out = i_ * param_.i;

    Scalar output = output_pd + i_out + feed_forward_;
    if (std::isfinite(output) && param_.out_limit > SIGMA)
    {
      output = std::clamp(output, -param_.out_limit, param_.out_limit);
    }

    last_err_ = err;
    last_fb_ = fb;
    last_out_ = output;
    last_der_ = fb_d_k;
    return output;
  }

  /// 设置全局比例系数 / Set global proportional gain
  void SetK(Scalar k) { param_.k = k; }
  /// 设置 P 项系数 / Set proportional gain
  void SetP(Scalar p) { param_.p = p; }
  /// 设置 I 项系数 / Set integral gain
  void SetI(Scalar i) { param_.i = i; }
  /// 设置 D 项系数 / Set derivative gain
  void SetD(Scalar d) { param_.d = d; }
  /// 设置积分限幅 / Set integral limit
  void SetILimit(Scalar limit) { param_.i_limit = limit; }
  /// 设置输出限幅 / Set output limit
  void SetOutLimit(Scalar limit) { param_.out_limit = limit; }

  /// 获取全局比例系数 / Get global proportional gain
  Scalar K() const { return param_.k; }
  /// 获取 P 项系数 / Get proportional gain
  Scalar P() const { return param_.p; }
  /// 获取 I 项系数 / Get integral gain
  Scalar I() const { return param_.i; }
  /// 获取 D 项系数 / Get derivative gain
  Scalar D() const { return param_.d; }
  /// 获取积分限幅 / Get integral limit
  Scalar ILimit() const { return param_.i_limit; }
  /// 获取输出限幅 / Get output limit
  Scalar OutLimit() const { return param_.out_limit; }
  /// 获取上一次误差 / Get last error
  Scalar LastError() const { return last_err_; }
  /// 获取上一次反馈值（未缩放） / Get last feedback (raw)
  Scalar LastFeedback() const { return last_fb_; }
  /// 获取上一次输出 / Get last output
  Scalar LastOutput() const { return last_out_; }
  /// 获取上一次导数（k * d(fb)/dt 或 k * fb_dot） / Get last derivative (scaled by k)
  Scalar LastDerivative() const { return last_der_; }

  /// @brief 重置内部状态 / Reset internal states
  void Reset()
  {
    i_ = 0;
    last_err_ = 0;
    last_fb_ = 0;
    last_out_ = 0;
    last_der_ = 0;
  }

  /// @brief 设置积分累计值 / Set integral state
  void SetIntegralError(Scalar err) { i_ = err; }

  /// @brief 获取积分累计值 / Get integral state
  Scalar GetIntegralError() const { return i_; }

  /// @brief 设置前馈项 / Set feedforward
  void SetFeedForward(Scalar feed_forward) { feed_forward_ = feed_forward; }

  /// @brief 获取前馈项 / Get feedforward
  Scalar GetFeedForward() const { return feed_forward_; }

 private:
  static constexpr Scalar SIGMA = static_cast<Scalar>(
      PID_SIGMA);                ///< 当前标量类型下的除零保护阈值 / Epsilon in Scalar.
  Param param_;                  ///< PID 参数 / PID parameter set
  Scalar i_ = Scalar(0);         ///< 积分状态 / Integral state
  Scalar last_err_ = Scalar(0);  ///< 上次误差 / Last error
  Scalar last_fb_ = Scalar(0);   ///< 上次反馈（未缩放） / Last feedback (raw)
  Scalar last_der_ = Scalar(0);  ///< 上次导数（k 缩放） / Last derivative (scaled by k)
  Scalar last_out_ = Scalar(0);  ///< 上次输出 / Last output
  Scalar feed_forward_ = Scalar(0);  ///< 前馈项 / Feedforward term
};

}  // namespace LibXR
