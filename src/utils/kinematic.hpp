#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <utility>

#include "Eigen/src/Core/Matrix.h"
#include "Eigen/src/Geometry/Quaternion.h"
#include "inertia.hpp"
#include "libxr_assert.hpp"
#include "transform.hpp"

namespace LibXR
{

using DefaultScalar = LIBXR_DEFAULT_SCALAR;

namespace Kinematic
{
/**
 * @brief 机器人连杆间的旋转关节 / Rotational joint between robot links
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar = DefaultScalar>
class Joint;
template <typename Scalar = DefaultScalar>
class Object;
template <typename Scalar = DefaultScalar>
class EndPoint;
template <typename Scalar = DefaultScalar>
class StartPoint;

template <typename Scalar>
class Joint
{
 public:
  /// @brief 关节参数 / Joint parameters
  typedef struct Param
  {
    Transform<Scalar>
        parent2this;               ///< 父坐标系到当前关节变换 / Parent-to-joint transform
    Transform<Scalar> this2child;  ///< 当前关节到子坐标系变换 / Joint-to-child transform
    Axis<Scalar> axis;             ///< 关节旋转轴 / Rotation axis
    Scalar ik_mult;  ///< 逆运动学步长系数 / Inverse kinematics step multiplier
  } Param;

  /// @brief 关节运行时状态 / Joint runtime state
  typedef struct Runtime
  {
    Eigen::AngleAxis<Scalar> state_angle;   ///< 当前关节角 / Current joint angle
    Eigen::AngleAxis<Scalar> target_angle;  ///< 目标关节角 / Target joint angle

    Eigen::Matrix<Scalar, 3, 3> inertia;  ///< 关节惯性矩阵 / Joint inertia matrix

    Axis<Scalar> state_axis;   ///< 当前关节轴向 / Current axis orientation
    Axis<Scalar> target_axis;  ///< 目标关节轴向 / Target axis orientation

    Transform<Scalar> state;   ///< 当前状态变换 / Current state transform
    Transform<Scalar> target;  ///< 目标状态变换 / Target state transform
  } Runtime;

  Runtime runtime_;  ///< 运行时状态 / Runtime state

  Object<Scalar>* parent = nullptr;  ///< 父物体指针 / Parent object pointer
  Object<Scalar>* child = nullptr;   ///< 子物体指针 / Child object pointer
  Param param_;                      ///< 关节参数 / Joint parameters

  /**
   * @brief 构造并挂接关节 / Construct and attach a joint
   * @pre 拓扑构建与遍历须在同一上下文串行执行；`Joint` 与 `Object` 在树使用期间
   *      须保持地址稳定且存活。
   *      Topology construction and traversal must be serialized; `Joint` and `Object`
   *      must remain alive at stable addresses while the tree is in use.
   */
  Joint(Axis<Scalar> axis, Object<Scalar>* parent, Transform<Scalar>& parent2this,
        Object<Scalar>* child, Transform<Scalar>& this2child)
      : parent(parent), child(child), param_({parent2this, this2child, axis, 1.0})
  {
    runtime_.state_angle = Eigen::AngleAxis<Scalar>(Scalar(0), axis);
    runtime_.target_angle = Eigen::AngleAxis<Scalar>(Scalar(0), axis);
    runtime_.inertia = Eigen::Matrix<Scalar, 3, 3>::Zero();
    parent->AddJoint(*this);
    child->parent = this;
  }

  /// @brief 复制构造脱离拓扑的关节值（`parent`/`child` 置空） / Copy-construct
  /// detached joint (`parent`/`child` null)
  Joint(const Joint& other) : runtime_(other.runtime_), param_(other.param_) {}

  /// @brief 移动构造脱离拓扑的关节值（`parent`/`child` 置空） / Move-construct
  /// detached joint (`parent`/`child` null)
  Joint(Joint&& other) noexcept
      : runtime_(std::move(other.runtime_)), param_(std::move(other.param_))
  {
  }

  /// @brief 复制赋值关节值，保留图边 (`parent`/`child`/`next_`/`attached_`) /
  /// Copy-assign values while preserving graph edges
  Joint& operator=(const Joint& other)
  {
    if (this != &other)
    {
      runtime_ = other.runtime_;
      param_ = other.param_;
    }
    return *this;
  }

  /// @brief 移动赋值关节值，保留图边 (`parent`/`child`/`next_`/`attached_`) /
  /// Move-assign values while preserving graph edges
  Joint& operator=(Joint&& other) noexcept
  {
    if (this != &other)
    {
      runtime_ = std::move(other.runtime_);
      param_ = std::move(other.param_);
    }
    return *this;
  }

  /// @brief 设置当前关节角（弧度，归一化到 [-π, π]） / Set current angle (rad,
  /// wrapped to [-π, π])
  void SetState(Scalar state)
  {
    if (state > LibXR::PI)
    {
      state -= 2 * LibXR::PI;
    }
    if (state < -LibXR::PI)
    {
      state += 2 * LibXR::PI;
    }
    runtime_.state_angle.angle() = state;
    runtime_.state_angle.axis() = param_.axis;
  }

  /// @brief 设置目标关节角（弧度，归一化到 [-π, π]） / Set target angle (rad, wrapped
  /// to [-π, π])
  void SetTarget(Scalar target)
  {
    if (target > LibXR::PI)
    {
      target -= 2 * LibXR::PI;
    }
    if (target < -LibXR::PI)
    {
      target += 2 * LibXR::PI;
    }
    runtime_.target_angle.angle() = target;
    runtime_.target_angle.axis() = param_.axis;
  }

  /// @brief 设置逆运动学步长系数 / Set inverse kinematics step multiplier
  void SetBackwardMult(Scalar mult) { param_.ik_mult = mult; }

 private:
  friend class Object<Scalar>;
  Joint<Scalar>* next_ = nullptr;  ///< 侵入式兄弟关节指针 / Next sibling joint pointer
  bool attached_ = false;          ///< 是否已挂接父链表 / Whether attached to parent list
};

/**
 * @brief 运动学刚体节点（连杆、基座等） / Kinematic rigid-body node (link, base, etc.)
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar>
class Object
{
 public:
  /// @brief 物体惯性参数 / Object inertia parameters
  typedef struct
  {
    Inertia<Scalar> inertia;  ///< 惯性参数 / Inertia parameters
  } Param;

  /// @brief 物体运行时变换状态 / Object runtime transform state
  typedef struct
  {
    Transform<Scalar> state;   ///< 当前状态变换 / Current state transform
    Transform<Scalar> target;  ///< 目标状态变换 / Target state transform
  } Runtime;

  Joint<Scalar>* parent = nullptr;  ///< 父关节指针 / Parent joint pointer

  Param param_;      ///< 物体参数 / Object parameters
  Runtime runtime_;  ///< 运行时状态 / Runtime state

  /// @brief 复制构造脱离拓扑的物体值（`parent` 与子链表置空） / Copy-construct
  /// detached object (`parent` and child list empty)
  Object(const Object& other) : param_(other.param_), runtime_(other.runtime_) {}

  /// @brief 移动构造脱离拓扑的物体值（`parent` 与子链表置空） / Move-construct
  /// detached object (`parent` and child list empty)
  Object(Object&& other) noexcept
      : param_(std::move(other.param_)), runtime_(std::move(other.runtime_))
  {
  }

  /// @brief 复制赋值物体值，保留图边 (`parent`/`joints_head_`) / Copy-assign values
  /// while preserving graph edges
  Object& operator=(const Object& other)
  {
    if (this != &other)
    {
      param_ = other.param_;
      runtime_ = other.runtime_;
    }
    return *this;
  }

  /// @brief 移动赋值物体值，保留图边 (`parent`/`joints_head_`) / Move-assign values
  /// while preserving graph edges
  Object& operator=(Object&& other) noexcept
  {
    if (this != &other)
    {
      param_ = std::move(other.param_);
      runtime_ = std::move(other.runtime_);
    }
    return *this;
  }

  /**
   * @brief 按头插顺序遍历子关节 / Traverse attached joints in prepend order
   * @param func 访问函数 `ErrorCode(Joint<Scalar>*)` / Visitor callable
   * @return 首个非 `OK` 错误码或 `ErrorCode::OK` / First non-`OK` error or
   * `ErrorCode::OK`
   */
  template <typename Func>
  ErrorCode ForeachJoint(Func&& func) const
  {
    for (auto* joint = joints_head_; joint != nullptr; joint = joint->next_)
    {
      if (auto res = func(joint); res != ErrorCode::OK)
      {
        return res;
      }
    }
    return ErrorCode::OK;
  }

  /**
   * @brief 用惯性参数构造物体 / Construct an `Object` with inertia parameters
   * @pre `Object` 在运动学树使用期间须保持地址稳定且存活。
   *      `Object` must remain alive at a stable address while the tree is in use.
   */
  Object(Inertia<Scalar>& inertia) : param_({inertia}) {}

  /// @brief 设置当前位置 / Set current position
  void SetPosition(const Position<Scalar>& pos) { runtime_.state = pos; }

  /// @brief 设置当前姿态四元数 / Set current orientation quaternion
  void SetQuaternion(const Quaternion<Scalar>& quat) { runtime_.state = quat; }

  /// @brief 逆向运动学递推虚接口 / Virtual backward kinematics hook
  virtual void CalcBackward() {}

 private:
  friend class Joint<Scalar>;

  void AddJoint(Joint<Scalar>& joint)
  {
    ASSERT(!joint.attached_ && joint.next_ == nullptr);
    joint.next_ = joints_head_;
    joint.attached_ = true;
    joints_head_ = &joint;
  }

  Joint<Scalar>* joints_head_ =
      nullptr;  ///< 侵入式子关节链表头 / Intrusive child joint list head
};

/**
 * @brief 机器人末端执行器节点，支持雅可比伪逆逆运动学 / Robotic end-effector node
 *        with Jacobian pseudo-inverse IK
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar>
class EndPoint : public Object<Scalar>
{
 private:
  Eigen::Matrix<Scalar, 6, Eigen::Dynamic>* jacobian_matrix_ =
      nullptr;  ///< 雅可比矩阵 / Jacobian matrix
  Eigen::Matrix<Scalar, Eigen::Dynamic, 1>* delta_theta_ =
      nullptr;  ///< 关节角增量 / Joint angle delta
  Eigen::Matrix<Scalar, 6, 1> err_weight_ =
      Eigen::Matrix<Scalar, 6, 1>::Constant(1);  ///< 误差权重 / Error weight
  int joint_num_ = 0;  ///< 末端到基座的关节数 / Joint count from end-effector to base

  Quaternion<Scalar> target_quat_;      ///< 目标四元数 / Target quaternion
  Position<Scalar> target_pos_;         ///< 目标位置 / Target position
  Scalar max_angular_velocity_ = -1.0;  ///< 最大角速度（<0 无限制） / Max angular
                                        ///< velocity (<0 unlimited)
  Scalar max_line_velocity_ = -1.0;     ///< 最大线速度（<0 无限制） / Max linear velocity
                                        ///< (<0 unlimited)

 public:
  using Object<Scalar>::CalcBackward;

  /// @brief 构造末端点 / Construct an `EndPoint`
  EndPoint(Inertia<Scalar>& inertia) : Object<Scalar>(inertia) {}

  /// @brief 复制构造脱离拓扑的末端点（重置 IK 缓存） / Copy-construct detached
  /// `EndPoint` with cleared IK caches
  EndPoint(const EndPoint& other)
      : Object<Scalar>(other),
        err_weight_(other.err_weight_),
        target_quat_(other.target_quat_),
        target_pos_(other.target_pos_),
        max_angular_velocity_(other.max_angular_velocity_),
        max_line_velocity_(other.max_line_velocity_)
  {
  }

  /// @brief 移动构造脱离拓扑的末端点（重置 IK 缓存） / Move-construct detached
  /// `EndPoint` with cleared IK caches
  EndPoint(EndPoint&& other) noexcept
      : Object<Scalar>(std::move(other)),
        err_weight_(std::move(other.err_weight_)),
        target_quat_(std::move(other.target_quat_)),
        target_pos_(std::move(other.target_pos_)),
        max_angular_velocity_(other.max_angular_velocity_),
        max_line_velocity_(other.max_line_velocity_)
  {
  }

  /// @brief 复制赋值目标与权重，保留图边与 IK 缓存 / Copy-assign targets/weights while
  /// preserving graph edges and IK caches
  EndPoint& operator=(const EndPoint& other)
  {
    if (this != &other)
    {
      Object<Scalar>::operator=(other);
      err_weight_ = other.err_weight_;
      target_quat_ = other.target_quat_;
      target_pos_ = other.target_pos_;
      max_angular_velocity_ = other.max_angular_velocity_;
      max_line_velocity_ = other.max_line_velocity_;
    }
    return *this;
  }

  /// @brief 移动赋值目标与权重，保留图边与 IK 缓存 / Move-assign targets/weights while
  /// preserving graph edges and IK caches
  EndPoint& operator=(EndPoint&& other) noexcept
  {
    if (this != &other)
    {
      Object<Scalar>::operator=(std::move(other));
      err_weight_ = std::move(other.err_weight_);
      target_quat_ = std::move(other.target_quat_);
      target_pos_ = std::move(other.target_pos_);
      max_angular_velocity_ = other.max_angular_velocity_;
      max_line_velocity_ = other.max_line_velocity_;
    }
    return *this;
  }

  /// @brief 设置目标四元数 / Set target quaternion
  void SetTargetQuaternion(const Quaternion<Scalar>& quat) { target_quat_ = quat; }

  /// @brief 设置目标位置 / Set target position
  void SetTargetPosition(const Position<Scalar>& pos) { target_pos_ = pos; }

  /// @brief 设置 6 维误差权重 / Set 6D error weights
  void SetErrorWeight(const Eigen::Matrix<Scalar, 6, 1>& weight) { err_weight_ = weight; }

  /// @brief 设置最大角速度（仅当线/角速度上限均 > 0 时启用限幅） / Set max angular
  /// velocity (clamped only when both limits > 0)
  void SetMaxAngularVelocity(Scalar velocity) { max_angular_velocity_ = velocity; }

  /// @brief 获取位置误差 / Get position error
  Eigen::Matrix<Scalar, 3, 1> GetPositionError()
  {
    return target_pos_ - Object<Scalar>::runtime_.target.translation;
  }

  /// @brief 获取姿态四元数误差 / Get orientation quaternion error
  Eigen::Quaternion<Scalar> GetQuaternionError()
  {
    return Object<Scalar>::runtime_.target.rotation / target_quat_;
  }

  /// @brief 设置最大线速度（仅当线/角速度上限均 > 0 时启用限幅） / Set max linear
  /// velocity (clamped only when both limits > 0)
  void SetMaxLineVelocity(Scalar velocity) { max_line_velocity_ = velocity; }

  /**
   * @brief 雅可比伪逆迭代求解逆运动学 / Solve inverse kinematics via Jacobian
   *        pseudo-inverse iteration
   * @param dt 时间步长 / Time step
   * @param max_step 最大迭代步数（须 > 0 才执行迭代） / Maximum iteration steps
   *                 (> 0 to iterate)
   * @param max_err 收敛误差阈值 / Convergence error threshold
   * @param step_size 迭代步长系数 / Iteration step size
   * @return 最终加权 6 维误差向量 / Final weighted 6D error vector
   * @note 首次调用会动态分配雅可比与增量矩阵；仅当线/角速度上限均 > 0 时限幅，
   *       且当前实现将最大角/线速度分别乘 `dt` 用于位置/角度步长。
   *       Allocates Jacobian and delta matrices on first call; clamps only when both
   *       velocity limits > 0, and cross-applies `max_angular_velocity_ * dt` to
   *       position and `max_line_velocity_ * dt` to angle.
   */
  Eigen::Matrix<Scalar, 6, 1> CalcBackward(Scalar dt, int max_step = 10,
                                           Scalar max_err = 1e-3, Scalar step_size = 1.0)
  {
    Eigen::Matrix<Scalar, 6, 1> error;

    /* Initialize */
    if (jacobian_matrix_ == nullptr)
    {
      Object<Scalar>* tmp = this;
      for (int i = 0;; i++)
      {
        if (tmp->parent == nullptr)
        {
          joint_num_ = i;
          break;
        }
        tmp = tmp->parent->parent;
      }

      jacobian_matrix_ = new Eigen::Matrix<Scalar, 6, Eigen::Dynamic>(6, joint_num_);

      delta_theta_ = new Eigen::Matrix<Scalar, Eigen::Dynamic, 1>(joint_num_);
    }

    /* Apply limits */
    Position<Scalar> target_pos = target_pos_;
    Quaternion<Scalar> target_quat = target_quat_;
    if (max_line_velocity_ > 0 && max_angular_velocity_ > 0)
    {
      Scalar max_pos_delta = max_angular_velocity_ * dt;
      Scalar max_angle_delta = max_line_velocity_ * dt;

      Position<Scalar> pos_err =
          Position<Scalar>(target_pos_ - this->runtime_.target.translation);
      Eigen::AngleAxis<Scalar> angle_err(
          Quaternion<Scalar>(target_quat_ / this->runtime_.target.rotation));

      Scalar pos_err_norm = pos_err.norm();

      if (pos_err_norm > max_pos_delta)
      {
        pos_err = (max_pos_delta / pos_err_norm) * pos_err;
        target_pos = this->runtime_.target.translation + pos_err;
      }
      else
      {
        target_pos = target_pos_;
      }

      if (angle_err.angle() > max_angle_delta)
      {
        angle_err.angle() = max_angle_delta;
        target_quat = this->runtime_.target.rotation * angle_err;
      }
      else
      {
        target_quat = target_quat_;
      }
    }

    for (int step = 0; step < max_step; ++step)
    {
      /* Calculate Error */
      error.template head<3>() = target_pos - this->runtime_.target.translation;
      error.template tail<3>() =
          (Eigen::Quaternion<Scalar>(this->runtime_.target.rotation).conjugate() *
           target_quat)
              .vec();

      error = err_weight_.array() * error.array();

      auto err_norm = error.norm();

      if (err_norm < max_err)
      {
        break;
      }

      /* Calculate Jacobian */
      do
      {
        Joint<Scalar>* joint = this->parent;
        for (int joint_index = 0; joint_index < joint_num_; joint_index++)
        {
          /* J = [translation[3], rotation[3]] */
          Eigen::Matrix<Scalar, 6, 1> d_transform;
          d_transform.template head<3>() = joint->runtime_.target_axis.cross(
              this->runtime_.target.translation - joint->runtime_.target.translation);

          d_transform.template tail<3>() = joint->runtime_.target_axis;

          jacobian_matrix_->col(joint_index) = d_transform;

          joint = joint->parent->parent;
        }
      } while (0);

      /* Calculate delta_theta: delta_theta = J^+ * error */
      *delta_theta_ =
          jacobian_matrix_->completeOrthogonalDecomposition().pseudoInverse() * error *
          step_size / std::sqrt(err_norm);

      /* Update Joint Angle */
      do
      {
        Joint<Scalar>* joint = this->parent;

        for (int joint_index = 0; joint_index < joint_num_; joint_index++)
        {
          Eigen::AngleAxis<Scalar> target_angle_axis_delta((*delta_theta_)(joint_index),
                                                           joint->runtime_.target_axis);

          target_angle_axis_delta =
              Quaternion<Scalar>(Eigen::Quaternion<Scalar>(target_angle_axis_delta)) /
              joint->runtime_.target.rotation;

          joint->SetTarget(joint->runtime_.target_angle.angle() +
                           (*delta_theta_)(joint_index)*joint->param_.ik_mult);

          joint = joint->parent->parent;
        }
      } while (0);

      /* Recalculate Forward Kinematics */
      do
      {
        Joint<Scalar>* joint = this->parent;

        for (int joint_index = 0; joint_index < joint_num_; joint_index++)
        {
          if (joint_index == joint_num_ - 1)
          {
            auto start_point = reinterpret_cast<StartPoint<Scalar>*>(joint->parent);
            start_point->CalcTargetForward();
            break;
          }

          joint = joint->parent->parent;
        }
      } while (0);
    }

    return error;
  }
};

/**
 * @brief 运动学链根节点，负责前向运动学、质心与惯性计算 / Kinematic chain root
 *        handling FK, center of mass, and inertia
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar>
class StartPoint : public Object<Scalar>
{
 public:
  CenterOfMass<Scalar> cog;  ///< 系统总质心 / System center of mass

  /// @brief 构造根节点 / Construct a `StartPoint`
  StartPoint(Inertia<Scalar>& inertia) : Object<Scalar>(inertia) {}

  /// @brief 计算当前状态的前向运动学 / Compute forward kinematics for current state
  void CalcForward()
  {
    this->runtime_.target = this->runtime_.state;
    auto fun = [&](Joint<Scalar>* joint) { return ForwardForeachFunLoop(joint, *this); };
    this->ForeachJoint(fun);
  }

  /// @brief 计算目标状态的前向运动学 / Compute forward kinematics for target state
  void CalcTargetForward()
  {
    this->runtime_.target = this->runtime_.state;
    auto fun = [&](Joint<Scalar>* joint)
    { return TargetForwardForeachFunLoop(joint, *this); };
    this->ForeachJoint(fun);
  }

  /// @brief 计算整棵树的等效惯性 / Compute system inertia distribution
  void CalcInertia()
  {
    Joint<Scalar>* res = nullptr;
    auto fun = [&](Joint<Scalar>* joint)
    { return InertiaForeachFunLoopStart(joint, res); };
    this->ForeachJoint(fun);
  }

  /**
   * @brief 计算系统总质心（总质量 <= 0 时写入零质量及根节点位置，避免 0/0 NaN） /
   *        Compute system CoM (writes zero mass and root position when total mass
   *        <= 0)
   */
  void CalcCenterOfMass()
  {
    Scalar total_mass = this->param_.inertia.mass;
    Eigen::Matrix<Scalar, 3, 1> weighted_pos =
        static_cast<const Eigen::Matrix<Scalar, 3, 1>&>(
            this->runtime_.state.translation) *
        this->param_.inertia.mass;
    auto fun = [&](Joint<Scalar>* joint)
    { return CenterOfMassForeachFunLoop(joint, total_mass, weighted_pos); };
    this->ForeachJoint(fun);
    if (total_mass > Scalar(0))
    {
      this->cog =
          CenterOfMass<Scalar>(total_mass, Position<Scalar>(weighted_pos / total_mass));
    }
    else
    {
      this->cog = CenterOfMass<Scalar>(Scalar(0), this->runtime_.state.translation);
    }
  }

  /// @brief 递归累加首层关节惯性 / Recursively accumulate first-level joint inertia
  static ErrorCode InertiaForeachFunLoopStart(Joint<Scalar>* joint, Joint<Scalar>* parent)
  {
    UNUSED(parent);
    joint->runtime_.inertia = joint->child->param_.inertia
                                  .Translate(joint->runtime_.state.translation -
                                             joint->child->runtime_.state.translation)
                                  .Rotate(joint->child->runtime_.state.rotation /
                                          joint->runtime_.state.rotation);

    joint->runtime_.inertia = Inertia<Scalar>::Rotate(
        joint->runtime_.inertia, Eigen::Quaternion<Scalar>(joint->runtime_.state_angle));

    auto fun_loop = [&](Joint<Scalar>* child_joint)
    { return InertiaForeachFunLoop(child_joint, joint); };

    auto fun_start = [&](Joint<Scalar>* child_joint)
    { return InertiaForeachFunLoopStart(child_joint, joint); };

    joint->child->ForeachJoint(fun_loop);
    joint->child->ForeachJoint(fun_start);

    return ErrorCode::OK;
  }

  /// @brief 递归累加子关节惯性 / Recursively accumulate child joint inertia
  static ErrorCode InertiaForeachFunLoop(Joint<Scalar>* joint, Joint<Scalar>* parent)
  {
    auto new_inertia =
        joint->child->param_.inertia
            .Translate(parent->runtime_.state.translation -
                       joint->child->runtime_.state.translation)
            .Rotate(parent->runtime_.state.rotation / joint->runtime_.state.rotation);

    parent->runtime_.inertia = new_inertia + parent->runtime_.inertia;

    auto fun_loop = [&](Joint<Scalar>* child_joint)
    { return InertiaForeachFunLoop(child_joint, joint); };

    joint->child->ForeachJoint(fun_loop);

    return ErrorCode::OK;
  }

  /// @brief 递归计算当前状态前向运动学 / Recursively compute current-state FK
  static ErrorCode ForwardForeachFunLoop(Joint<Scalar>* joint, StartPoint<Scalar>& start)
  {
    Transform<Scalar> t_joint(joint->parent->runtime_.state + joint->param_.parent2this);

    joint->runtime_.state = t_joint;

    Transform<Scalar> t_child(
        joint->runtime_.state.rotation * joint->runtime_.state_angle,
        joint->runtime_.state.translation);

    t_child = t_child + joint->param_.this2child;

    joint->child->runtime_.state = t_child;
    joint->runtime_.state_axis = joint->runtime_.state.rotation * joint->param_.axis;
    joint->runtime_.target_axis = joint->runtime_.state_axis;

    joint->runtime_.target = joint->runtime_.state;
    joint->runtime_.target_angle = joint->runtime_.state_angle;
    joint->child->runtime_.target = joint->child->runtime_.state;

    auto fun = [&](Joint<Scalar>* child_joint)
    { return ForwardForeachFunLoop(child_joint, start); };

    joint->child->ForeachJoint(fun);

    return ErrorCode::OK;
  }

  /// @brief 递归计算目标状态前向运动学 / Recursively compute target-state FK
  static ErrorCode TargetForwardForeachFunLoop(Joint<Scalar>* joint,
                                               StartPoint<Scalar>& start)
  {
    Transform<Scalar> t_joint(joint->parent->runtime_.target + joint->param_.parent2this);

    joint->runtime_.target = t_joint;

    Transform<Scalar> t_child(
        joint->runtime_.target.rotation * joint->runtime_.target_angle,
        joint->runtime_.target.translation);

    t_child = t_child + joint->param_.this2child;
    joint->child->runtime_.target = t_child;

    joint->runtime_.target_axis = joint->runtime_.target.rotation * joint->param_.axis;

    auto fun = [&](Joint<Scalar>* child_joint)
    { return TargetForwardForeachFunLoop(child_joint, start); };

    joint->child->ForeachJoint(fun);

    return ErrorCode::OK;
  }

  /**
   * @brief 累加子树质量与一阶质量矩 / Accumulate subtree mass and first mass moment.
   */
  static ErrorCode CenterOfMassForeachFunLoop(Joint<Scalar>* joint, Scalar& total_mass,
                                              Eigen::Matrix<Scalar, 3, 1>& weighted_pos)
  {
    const Scalar child_mass = joint->child->param_.inertia.mass;
    total_mass += child_mass;
    weighted_pos += static_cast<const Eigen::Matrix<Scalar, 3, 1>&>(
                        joint->child->runtime_.state.translation) *
                    child_mass;

    auto fun = [&](Joint<Scalar>* child_joint)
    { return CenterOfMassForeachFunLoop(child_joint, total_mass, weighted_pos); };

    joint->child->ForeachJoint(fun);

    return ErrorCode::OK;
  }
};

}  // namespace Kinematic

}  // namespace LibXR
