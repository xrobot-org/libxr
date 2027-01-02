/**
 * @file ekf.hpp
 * @brief 固定尺寸扩展卡尔曼滤波器 / Fixed-size Extended Kalman Filter
 */

#pragma once

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <cmath>
#include <concepts>
#include <cstdint>
#include <optional>
#include <type_traits>
#include <utility>

#include "libxr_def.hpp"

namespace LibXR
{

/// @brief 默认浮点标量类型 / Default floating-point scalar type.
using DefaultScalar = LIBXR_DEFAULT_SCALAR;

namespace Detail
{

/// @brief 将 Eigen 表达式绑定为基类引用（仅用于概念约束） / Bind Eigen expression to
/// base reference (for concept constraints only)
template <typename Derived>
const Eigen::MatrixBase<Derived>& AsMatrixBase(const Eigen::MatrixBase<Derived>& expr);

/// @brief 约束为与 TargetVec 同标量、同固定维度的 Eigen 表达式 / Eigen expression
/// matching TargetVec scalar and fixed dimensions
template <typename Expr, typename TargetVec>
concept FixedVectorExpression =
    std::is_class_v<std::remove_cvref_t<Expr>> &&
    requires(const std::remove_cvref_t<Expr>& expr) {
      { Detail::AsMatrixBase(expr) };
    } && requires(const std::remove_cvref_t<Expr>& expr) {
      requires std::is_same_v<
          typename std::remove_cvref_t<decltype(Detail::AsMatrixBase(expr))>::Scalar,
          typename TargetVec::Scalar>;
      requires(
          std::remove_cvref_t<decltype(Detail::AsMatrixBase(expr))>::RowsAtCompileTime ==
          TargetVec::RowsAtCompileTime);
      requires(
          std::remove_cvref_t<decltype(Detail::AsMatrixBase(expr))>::ColsAtCompileTime ==
          TargetVec::ColsAtCompileTime);
    } && std::constructible_from<TargetVec, Expr>;

/// @brief 约束为返回兼容固定维度向量的直接可调用对象 / Direct callable returning a
/// compatible fixed-size vector expression
template <typename Fn, typename TargetVec, typename... Args>
concept DirectVectorCallable =
    std::invocable<Fn&, Args...> && requires(Fn& fn, Args... args) {
      { fn(std::forward<Args>(args)...) } -> FixedVectorExpression<TargetVec>;
    };

}  // namespace Detail

/// @brief 默认欧氏状态加法策略 / Default Euclidean state addition policy
struct DefaultStateAdd
{
  /// @brief 将状态增量叠加到先验状态 / Add increment to prior state
  template <typename StateVector>
  static StateVector Add(const StateVector& state, const StateVector& delta)
  {
    return state + delta;
  }
};

/**
 * @brief 固定尺寸扩展卡尔曼滤波器模板类。
 *        Fixed-size Extended Kalman Filter template class.
 *
 * 仅在编译期确定状态维度 `StateDim` 与浮点精度 `Scalar`，不支持运行期动态尺寸。
 * 适用范围包括欧氏状态空间与由调用方通过无状态 `StateOps::Add` 和 `z_subtract`
 * 处理周期角回绕的模型；不承担 SO(3)/四元数 ESKF 的复位雅可比与群重投影。
 * Operates on compile-time fixed `StateDim` and `Scalar` without heap allocation.
 * Covers Euclidean spaces and user-wrapped periodic angles via stateless
 * `StateOps::Add` and `z_subtract`; does not handle SO(3)/quaternion ESKF covariance
 * reset Jacobians.
 *
 * @tparam StateDim 状态向量维度（必须大于 0）/ State dimension (must be positive).
 * @tparam Scalar 标量浮点类型（仅支持 `float` 或 `double`），默认为 `DefaultScalar` /
 *                Scalar floating-point type (`float` or `double` only), defaults to
 *                `DefaultScalar`.
 * @tparam StateOps 无状态状态更新策略类型，须提供静态成员函数 `Add(state, delta)`，
 *                  默认为 `DefaultStateAdd` / Stateless state-addition policy providing
 *                  static `Add(state, delta)`, defaults to `DefaultStateAdd`.
 */
template <int StateDim, typename Scalar = DefaultScalar,
          typename StateOps = DefaultStateAdd>
class EKF
{
 public:
  using StateVector = Eigen::Matrix<Scalar, StateDim, 1>;  ///< 状态向量 / State vector
  using StateCovariance =
      Eigen::Matrix<Scalar, StateDim, StateDim>;  ///< 状态协方差 / State covariance
  using TransitionMatrix =
      Eigen::Matrix<Scalar, StateDim, StateDim>;  ///< 转移雅可比 / Transition Jacobian

  /// @brief 观测向量类型 / Measurement vector type
  template <int MeasDim>
  using MeasVector = Eigen::Matrix<Scalar, MeasDim, 1>;

  /// @brief 观测雅可比类型 / Observation Jacobian type
  template <int MeasDim>
  using ObservationMatrix = Eigen::Matrix<Scalar, MeasDim, StateDim>;

  /// @brief 观测与新息协方差类型 / Measurement and innovation covariance type
  template <int MeasDim>
  using MeasCovariance = Eigen::Matrix<Scalar, MeasDim, MeasDim>;

  /// @brief 卡尔曼增益矩阵类型 / Kalman gain matrix type
  template <int MeasDim>
  using KalmanGain = Eigen::Matrix<Scalar, StateDim, MeasDim>;

  static_assert(StateDim > 0, "StateDim must be positive");
  static_assert(std::is_same_v<Scalar, float> || std::is_same_v<Scalar, double>,
                "EKF only supports float and double");
  static_assert(std::is_empty_v<StateOps>, "StateOps must be a stateless policy type");
  static_assert(
      requires(const StateVector& state, const StateVector& delta) {
        { StateOps::Add(state, delta) } -> Detail::FixedVectorExpression<StateVector>;
      }, "StateOps::Add(state, delta) must return a compatible fixed-size state vector");

  /// @brief 滤波器操作状态码 / Filter operation status codes
  enum class [[nodiscard]] Status : uint8_t
  {
    OK = 0,                ///< 成功并已提交更新 / Succeeded and committed
    NON_FINITE_INPUT = 1,  ///< 输入或内部状态含非有限值 / Input or state contains NaN/Inf
    INVALID_GATE_THRESHOLD = 2,  ///< 门控阈值非有限或为负 / Gate threshold invalid (<0 or
                                 ///< non-finite)
    INVALID_INNOVATION_COVARIANCE =
        3,                 ///< 新息协方差 LLT 分解失败 / Innovation covariance LLT failed
    REJECTED_BY_GATE = 4,  ///< 被 NIS 门控拒绝 / Rejected by NIS gate
    NON_FINITE_RESULT =
        5,  ///< 中间或候选结果非有限 / Intermediate or candidate result non-finite
  };

  /**
   * @brief 单次观测更新输出诊断信息。
   *        Per-update diagnostic outputs parameterized by measurement dimension.
   *
   * 仅当生成有限先验新息与有限非负 NIS 后才会被写入；在 `REJECTED_BY_GATE`、
   * 后续步骤导致的 `NON_FINITE_RESULT` 与 `OK` 时均保留当次结果，而在更早期的
   * 错误返回时保持原值不被修改。
   * Written only after finite prior innovation and finite non-negative NIS are computed;
   * preserved on `REJECTED_BY_GATE`, later `NON_FINITE_RESULT`, and `OK`, and left
   * untouched on earlier failures.
   *
   * @tparam MeasDim 观测向量维度（必须大于 0）/ Measurement dimension (positive).
   */
  template <int MeasDim>
  struct UpdateDiagnostics
  {
    static_assert(MeasDim > 0, "MeasDim must be positive");
    MeasVector<MeasDim> innovation =
        MeasVector<MeasDim>::Zero();  ///< 先验新息向量 / Prior innovation vector.
    Scalar nis =
        static_cast<Scalar>(0);  ///< 归一化新息平方 / Normalized innovation squared.
  };

  /**
   * @brief 单次观测更新的可选配置项。
   *        Optional configuration for a single measurement update.
   *
   * @tparam MeasDim 观测向量维度（必须大于 0）/ Measurement dimension (positive).
   */
  template <int MeasDim>
  struct UpdateOptions
  {
    static_assert(MeasDim > 0, "MeasDim must be positive");
    /// 可选 NIS 门限；`std::nullopt` 表示关闭门控 / Optional NIS gate threshold;
    /// `std::nullopt` disables gating.
    std::optional<Scalar> gate_threshold{};
    /// 可选诊断输出结构体指针 / Optional pointer to receive update diagnostics.
    UpdateDiagnostics<MeasDim>* diagnostics = nullptr;
  };

  /// @brief 禁止默认构造，必须显式提供初始状态与协方差 / Default construction is
  /// disabled; initial state and covariance are required.
  EKF() = delete;

  /**
   * @brief 使用初始状态向量与初始协方差矩阵构造 EKF 实例。
   *        Construct an EKF with initial state vector and covariance matrix.
   *
   * 调用方须保证 `x0` 与 `P0` 有限，且 `P0` 为对称半正定（PSD）协方差矩阵；
   * 构造函数对严格下三角元素取均值对称化（保持对角元原样不动），调试期通过 `ASSERT`
   * 检查有限性。
   * Caller must pass finite `x0` and finite symmetric PSD `P0`; covariance is
   * symmetrized across strictly lower-triangular pairs (preserving diagonal entries)
   * and checked for finiteness via `ASSERT`.
   *
   * @param x0 初始状态向量 / Initial state vector.
   * @param P0 初始状态协方差矩阵（有限、对称半正定）/ Initial state covariance matrix
   *           (finite, symmetric PSD).
   */
  EKF(const StateVector& x0, const StateCovariance& P0)
      : x_(x0), P_(Symmetrize<StateDim>(P0))
  {
    ASSERT(x0.allFinite() && P0.allFinite());
  }

  /**
   * @brief 成对重置滤波器状态与协方差矩阵。
   *        Atomically reset both state vector and covariance matrix.
   *
   * 调用方须保证 `covariance` 为对称半正定（PSD）矩阵。输入含非有限值时返回
   * `Status::NON_FINITE_INPUT` 且保持原状态不变。
   * Caller must supply a symmetric PSD `covariance`. Non-finite inputs return
   * `Status::NON_FINITE_INPUT` without modifying the current state or covariance.
   *
   * @param state 新的状态向量 / New state vector.
   * @param covariance 新的状态协方差矩阵（有限、对称半正定）/ New covariance matrix
   *                   (finite, symmetric PSD).
   * @return 操作状态码 / Operation status code.
   */
  Status Reset(const StateVector& state, const StateCovariance& covariance)
  {
    if (!state.allFinite() || !covariance.allFinite())
    {
      return Status::NON_FINITE_INPUT;
    }

    StateCovariance p_cand = Symmetrize<StateDim>(covariance);
    if (!p_cand.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    x_ = state;
    P_ = p_cand;
    return Status::OK;
  }

  /// @brief 获取当前状态只读引用 / Get const reference to current state
  [[nodiscard]] const StateVector& GetState() const { return x_; }

  /// @brief 获取当前协方差只读引用 / Get const reference to current covariance
  [[nodiscard]] const StateCovariance& GetCovariance() const { return P_; }

  /// @brief 线性状态预测 / Linear state prediction
  Status Predict(const TransitionMatrix& F, const StateCovariance& Q)
  {
    return Predict(F, Q, [&F](const StateVector& state) { return F * state; });
  }

  /**
   * @brief 非线性状态预测步骤。
   *        Nonlinear state prediction step.
   *
   * 使用非线性转移函数 `f(x_)` 预测状态，并用其在先验处的雅可比 `F` 传播协方差。
   * 调用方须保证 `Q` 有限且对称半正定，`f` 不抛异常、不分配堆内存且不重入本实例。
   * Propagates state via `f(x_)` and covariance via Jacobian `F` evaluated at the prior
   * state. Caller ensures finite symmetric PSD `Q`, and that `f` neither throws,
   * allocates, nor reenters this filter instance.
   *
   * @tparam TransitionFn 可调用对象类型，签名为 `(const StateVector&) -> StateVector` /
   *                      Callable mapping `const StateVector&` to `StateVector`.
   * @param F `f` 在当前状态处的转移雅可比矩阵 / Transition Jacobian of `f` at current
   *          state.
   * @param Q 过程噪声协方差矩阵（有限、对称半正定）/ Process noise covariance
   *          (finite, symmetric PSD).
   * @param f 非线性状态转移函数 / Nonlinear state transition callable.
   * @return 操作状态码 / Operation status code.
   */
  template <typename TransitionFn>
    requires Detail::DirectVectorCallable<TransitionFn, StateVector, const StateVector&>
  Status Predict(const TransitionMatrix& F, const StateCovariance& Q, TransitionFn&& f)
  {
    if (!x_.allFinite() || !P_.allFinite() || !F.allFinite() || !Q.allFinite())
    {
      return Status::NON_FINITE_INPUT;
    }

    const StateVector x_cand(f(x_));
    if (!x_cand.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    StateCovariance p_cand = F * P_ * F.transpose() + Q;
    if (!p_cand.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    SymmetrizeInPlace<StateDim>(p_cand);
    if (!p_cand.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    x_ = x_cand;
    P_ = p_cand;
    return Status::OK;
  }

  /// @brief 线性观测与欧氏残差更新 / Linear observation update with Euclidean residual
  template <int MeasDim>
  Status Update(const MeasVector<MeasDim>& z, const ObservationMatrix<MeasDim>& H,
                const MeasCovariance<MeasDim>& R,
                const UpdateOptions<MeasDim>& options = {})
  {
    return Update<MeasDim>(
        z, H, R, [&H](const StateVector& state) { return H * state; },
        [](const MeasVector<MeasDim>& meas, const MeasVector<MeasDim>& pred)
        { return meas - pred; }, options);
  }

  /// @brief 非线性观测与欧氏残差更新 / Nonlinear observation update with Euclidean
  /// residual
  template <int MeasDim, typename ObservationFn>
    requires Detail::DirectVectorCallable<ObservationFn, MeasVector<MeasDim>,
                                          const StateVector&>
  Status Update(const MeasVector<MeasDim>& z, const ObservationMatrix<MeasDim>& H,
                const MeasCovariance<MeasDim>& R, ObservationFn&& h,
                const UpdateOptions<MeasDim>& options = {})
  {
    return Update<MeasDim>(
        z, H, R, std::forward<ObservationFn>(h),
        [](const MeasVector<MeasDim>& meas, const MeasVector<MeasDim>& pred)
        { return meas - pred; }, options);
  }

  /// @brief 线性观测与自定义残差更新 / Linear observation update with custom residual
  template <int MeasDim, typename ResidualFn>
    requires Detail::DirectVectorCallable<ResidualFn, MeasVector<MeasDim>,
                                          const MeasVector<MeasDim>&,
                                          const MeasVector<MeasDim>&>
  Status UpdateWithResidual(const MeasVector<MeasDim>& z,
                            const ObservationMatrix<MeasDim>& H,
                            const MeasCovariance<MeasDim>& R, ResidualFn&& z_subtract,
                            const UpdateOptions<MeasDim>& options = {})
  {
    return Update<MeasDim>(
        z, H, R, [&H](const StateVector& state) { return H * state; },
        std::forward<ResidualFn>(z_subtract), options);
  }

  /**
   * @brief 完整非线性观测模型与自定义残差函数的观测更新。
   *        Full nonlinear measurement update with custom observation and residual models.
   *
   * 全部失败路径均保持当前状态与协方差不变；仅通过单次 `Eigen::LLT` 完成求解与可选
   * NIS 计算，并采用 Joseph 形式对称化更新协方差。
   * Preserves state and covariance on every non-`OK` return; uses a single `Eigen::LLT`
   * factorization for gain and optional whitened NIS, and updates covariance via
   * symmetrized Joseph form.
   *
   * @tparam MeasDim 观测维度（由参数自动推导，必须大于 0）/ Measurement dimension
   *                 (deduced, must be positive).
   * @tparam ObservationFn 非线性观测可调用对象类型 / Nonlinear observation callable
   *                       type.
   * @tparam ResidualFn 自定义残差可调用对象类型 / Custom residual callable type.
   * @param z 观测向量 / Measurement vector.
   * @param H `h` 在当前先验状态处的观测雅可比矩阵 / Observation Jacobian of `h` at
   *          prior state.
   * @param R 观测噪声协方差矩阵（有限、对称半正定）/ Measurement noise covariance
   *          (finite, symmetric PSD).
   * @param h 非线性观测函数 / Nonlinear observation callable.
   * @param z_subtract 自定义新息计算函数 `z_subtract(z, z_pred)` / Custom residual
   *                   callable `z_subtract(z, z_pred)`.
   * @param options 可选门控与诊断输出配置 / Optional gating and diagnostics options.
   * @return 操作状态码 / Operation status code.
   */
  template <int MeasDim, typename ObservationFn, typename ResidualFn>
    requires Detail::DirectVectorCallable<ObservationFn, MeasVector<MeasDim>,
                                          const StateVector&> &&
             Detail::DirectVectorCallable<ResidualFn, MeasVector<MeasDim>,
                                          const MeasVector<MeasDim>&,
                                          const MeasVector<MeasDim>&>
  Status Update(const MeasVector<MeasDim>& z, const ObservationMatrix<MeasDim>& H,
                const MeasCovariance<MeasDim>& R, ObservationFn&& h,
                ResidualFn&& z_subtract, const UpdateOptions<MeasDim>& options = {})
  {
    static_assert(MeasDim > 0, "MeasDim must be positive");

    if (options.gate_threshold.has_value() &&
        !(std::isfinite(*options.gate_threshold) &&
          *options.gate_threshold >= static_cast<Scalar>(0)))
    {
      return Status::INVALID_GATE_THRESHOLD;
    }

    if (!x_.allFinite() || !P_.allFinite() || !z.allFinite() || !H.allFinite() ||
        !R.allFinite())
    {
      return Status::NON_FINITE_INPUT;
    }

    const MeasVector<MeasDim> z_pred(h(x_));
    if (!z_pred.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    const MeasVector<MeasDim> y(z_subtract(z, z_pred));
    if (!y.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    const ObservationMatrix<MeasDim> hp = H * P_;
    if (!hp.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    MeasCovariance<MeasDim> s = hp * H.transpose() + R;
    if (!s.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    SymmetrizeInPlace<MeasDim>(s);
    if (!s.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    Eigen::LLT<MeasCovariance<MeasDim>> llt(s);
    if (llt.info() != Eigen::Success)
    {
      return Status::INVALID_INNOVATION_COVARIANCE;
    }

    Scalar nis = static_cast<Scalar>(0);
    if (options.gate_threshold.has_value() || options.diagnostics != nullptr)
    {
      const MeasVector<MeasDim> whitened = llt.matrixL().solve(y);
      nis = whitened.squaredNorm();
      if (!whitened.allFinite() || !std::isfinite(nis))
      {
        return Status::NON_FINITE_RESULT;
      }

      if (options.diagnostics != nullptr)
      {
        options.diagnostics->innovation = y;
        options.diagnostics->nis = nis;
      }
    }

    if (options.gate_threshold.has_value() && !(nis <= *options.gate_threshold))
    {
      return Status::REJECTED_BY_GATE;
    }

    const KalmanGain<MeasDim> k_gain = (llt.solve(hp)).transpose();
    if (!k_gain.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    const StateCovariance i_kh = StateCovariance::Identity() - k_gain * H;
    StateCovariance p_cand =
        i_kh * P_ * i_kh.transpose() + k_gain * R * k_gain.transpose();
    if (!p_cand.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    SymmetrizeInPlace<StateDim>(p_cand);
    if (!p_cand.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    const StateVector state_delta = k_gain * y;
    if (!state_delta.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    const StateVector x_cand(StateOps::Add(x_, state_delta));
    if (!x_cand.allFinite())
    {
      return Status::NON_FINITE_RESULT;
    }

    x_ = x_cand;
    P_ = p_cand;
    return Status::OK;
  }

 private:
  template <int Dim>
  static void SymmetrizeInPlace(Eigen::Matrix<Scalar, Dim, Dim>& matrix)
  {
    constexpr Scalar HALF = static_cast<Scalar>(0.5);
    for (Eigen::Index r = 0; r < Dim; ++r)
    {
      for (Eigen::Index c = 0; c < r; ++c)
      {
        const Scalar avg = HALF * matrix(r, c) + HALF * matrix(c, r);
        matrix(r, c) = avg;
        matrix(c, r) = avg;
      }
    }
  }

  template <int Dim>
  static Eigen::Matrix<Scalar, Dim, Dim> Symmetrize(
      Eigen::Matrix<Scalar, Dim, Dim> matrix)
  {
    SymmetrizeInPlace<Dim>(matrix);
    return matrix;
  }

  StateVector x_;      ///< 当前状态估计向量 / Current state estimate vector.
  StateCovariance P_;  ///< 当前状态估计协方差矩阵 / Current state covariance matrix.
};

}  // namespace LibXR
