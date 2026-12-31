#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <cmath>

namespace LibXR
{

using DefaultScalar = LIBXR_DEFAULT_SCALAR;

template <typename Scalar = DefaultScalar>
class Position;
template <typename Scalar = DefaultScalar>
class Axis;
template <typename Scalar = DefaultScalar>
class RotationMatrix;
template <typename Scalar = DefaultScalar>
class EulerAngle;
template <typename Scalar = DefaultScalar>
class Quaternion;

/**
 * @brief 三维位置向量，继承自 `Eigen::Matrix<Scalar, 3, 1>` / 3D position vector
 *        inheriting from `Eigen::Matrix<Scalar, 3, 1>`
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar>
class Position : public Eigen::Matrix<Scalar, 3, 1>
{
 public:
  /// @brief 默认构造为 (0, 0, 0) / Default-construct to (0, 0, 0)
  Position() : Eigen::Matrix<Scalar, 3, 1>(0, 0, 0) {}

  /// @brief 按坐标构造 / Construct from (x, y, z) coordinates
  Position(Scalar x, Scalar y, Scalar z) : Eigen::Matrix<Scalar, 3, 1>(x, y, z) {}

  /// @brief 从 Eigen 3x1 向量构造 / Construct from an Eigen 3x1 vector
  Position(const Eigen::Matrix<Scalar, 3, 1>& p) : Eigen::Matrix<Scalar, 3, 1>(p) {}

  /// @brief 拷贝构造 / Copy constructor
  Position(const Position& p) : Eigen::Matrix<Scalar, 3, 1>(p) {}

  /// @brief 从 3 元素数组构造 / Construct from a 3-element array
  template <typename T, std::enable_if_t<std::is_same<T, Scalar>::value ||
                                             std::is_same<T, float>::value ||
                                             std::is_same<T, double>::value,
                                         int> = 0>
  Position(const T (&data)[3]) : Eigen::Matrix<Scalar, 3, 1>(data)
  {
  }

  /// @brief 从 Eigen 3x1 向量赋值 / Assign from an Eigen 3x1 vector
  Position& operator=(const Eigen::Matrix<Scalar, 3, 1>& p)
  {
    this->data()[0] = p[0];
    this->data()[1] = p[1];
    this->data()[2] = p[2];
    return *this;
  }

  /// @brief 拷贝赋值 / Copy assignment
  Position& operator=(const Position& p)
  {
    if (this != &p)
    {
      this->data()[0] = p[0];
      this->data()[1] = p[1];
      this->data()[2] = p[2];
    }

    return *this;
  }

  /// @brief 返回旋转结果 R * p / Return rotated vector R * p
  template <
      typename Rotation,
      std::enable_if_t<std::is_same<Rotation, RotationMatrix<Scalar>>::value ||
                           std::is_same<Rotation, Eigen::Matrix<Scalar, 3, 3>>::value ||
                           std::is_same<Rotation, Quaternion<Scalar>>::value ||
                           std::is_same<Rotation, Eigen::Quaternion<Scalar>>::value,
                       int> = 0>
  Eigen::Matrix<Scalar, 3, 1> operator*(const Rotation& R) const
  {
    return R * (*this);
  }

  /// @brief 原地应用旋转 / Rotate in place
  template <
      typename Rotation,
      std::enable_if_t<std::is_same<Rotation, RotationMatrix<Scalar>>::value ||
                           std::is_same<Rotation, Eigen::Matrix<Scalar, 3, 3>>::value ||
                           std::is_same<Rotation, Quaternion<Scalar>>::value ||
                           std::is_same<Rotation, Eigen::Quaternion<Scalar>>::value,
                       int> = 0>
  const Position& operator*=(const Rotation& R)
  {
    *this = R * (*this);
    return *this;
  }

  /// @brief 逆旋转变换 / Inverse rotation transform
  Eigen::Matrix<Scalar, 3, 1> operator/(const RotationMatrix<Scalar>& R) const
  {
    return (-R) * (*this);
  }

  /// @brief 原地逆四元数旋转 / In-place inverse quaternion rotation
  const Position& operator/=(const Quaternion<Scalar>& q)
  {
    *this = (-q) * (*this);
    return *this;
  }

  /// @brief 原地逆旋转矩阵变换 / In-place inverse rotation matrix transform
  const Position& operator/=(const Eigen::Matrix<Scalar, 3, 3>& R)
  {
    *this = R.transpose() * Eigen::Map<const Eigen::Matrix<Scalar, 3, 1>>(this->data());
    return *this;
  }

  /// @brief 原地逆 Eigen 四元数变换 / In-place inverse Eigen quaternion transform
  const Position& operator/=(const Eigen::Quaternion<Scalar>& q)
  {
    *this = q.conjugate() * Eigen::Map<const Eigen::Matrix<Scalar, 3, 1>>(this->data());
    return *this;
  }

  /// @brief 原地标量缩放 / Scale in place by a scalar
  const Position& operator*=(Scalar s)
  {
    *this = s * (*this);
    return *this;
  }

  /// @brief 原地标量除法 / Divide in place by a scalar
  const Position& operator/=(Scalar s)
  {
    (*this)[0] /= s;
    (*this)[1] /= s;
    (*this)[2] /= s;
    return *this;
  }

  /// @brief 计算从 p 到当前向量的最小弧旋转四元数 / Shortest-arc quaternion from p to
  /// this
  Eigen::Quaternion<Scalar> operator/(const Position<>& p)
  {
    return Eigen::Quaternion<Scalar>::FromTwoVectors(p, *this);
  }
};

/**
 * @brief 三维坐标轴向量，继承自 `Eigen::Matrix<Scalar, 3, 1>` / 3D axis vector
 *        inheriting from `Eigen::Matrix<Scalar, 3, 1>`
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar>
class Axis : public Eigen::Matrix<Scalar, 3, 1>
{
 public:
  /// @brief 默认构造为 (0, 0, 0) / Default-construct to (0, 0, 0)
  Axis() : Eigen::Matrix<Scalar, 3, 1>(0, 0, 0) {}

  /// @brief 按坐标构造 / Construct from (x, y, z)
  Axis(Scalar x, Scalar y, Scalar z) : Eigen::Matrix<Scalar, 3, 1>(x, y, z) {}

  /// @brief 拷贝构造 / Copy constructor
  Axis(const Axis& p) : Eigen::Matrix<Scalar, 3, 1>(p) {}

  /// @brief X 轴单位向量 (1, 0, 0) / Unit X axis (1, 0, 0)
  static Axis X() { return Axis(1., 0., 0.); }

  /// @brief Y 轴单位向量 (0, 1, 0) / Unit Y axis (0, 1, 0)
  static Axis Y() { return Axis(0., 1., 0.); }

  /// @brief Z 轴单位向量 (0, 0, 1) / Unit Z axis (0, 0, 1)
  static Axis Z() { return Axis(0., 0., 1.); }

  /// @brief 从 Eigen 3x1 向量赋值 / Assign from an Eigen 3x1 vector
  Axis<Scalar>& operator=(const Eigen::Matrix<Scalar, 3, 1>& p)
  {
    this->data()[0] = p[0];
    this->data()[1] = p[1];
    this->data()[2] = p[2];
    return *this;
  }

  /// @brief 拷贝赋值 / Copy assignment
  Axis<Scalar>& operator=(const Axis& p)
  {
    if (this != &p)
    {
      this->data()[0] = p[0];
      this->data()[1] = p[1];
      this->data()[2] = p[2];
    }
    return *this;
  }
};

/**
 * @class EulerAngle
 * @brief 表示欧拉角的类，用于描述3D旋转。
 *        Class representing Euler angles for 3D rotation.
 *
 * 三个分量依次为 roll（绕 X 轴）、pitch（绕 Y 轴）和 yaw（绕 Z 轴），单位为弧度。
 * `ToRotationMatrixABC()` 返回 R_A·R_B·R_C，其中 R_X、R_Y、R_Z 是绕对应坐标轴分别转过
 * roll、pitch、yaw 的基本旋转矩阵，例如 `ToRotationMatrixXYZ()` 等于
 * Rx(roll)·Ry(pitch)·Rz(yaw)。作用于列向量时，这相当于先绕 A 轴、再绕转动后的 B 轴、
 * 最后绕转动后的 C 轴的内旋，也相当于依次绕固定的 C、B、A 轴的外旋。默认顺序 ZYX 即
 * 先 yaw、再 pitch、最后 roll 的内旋。`ToQuaternionABC()` 表示同一个旋转；
 * `RotationMatrix` 和 `Quaternion` 的 `ToEulerAngleABC()` 按同一约定求回三个角。
 *
 * The three components are roll (about X), pitch (about Y) and yaw (about Z), in
 * radians. `ToRotationMatrixABC()` returns R_A·R_B·R_C, where R_X, R_Y and R_Z are the
 * elementary rotations by roll, pitch and yaw about the corresponding axes; for example
 * `ToRotationMatrixXYZ()` equals Rx(roll)·Ry(pitch)·Rz(yaw). Applied to column vectors,
 * this is an intrinsic rotation about A, then the rotated B, then the rotated C, which
 * is the same as an extrinsic rotation about the fixed axes C, B and A in that order.
 * The default order ZYX is the intrinsic yaw, pitch, roll sequence. `ToQuaternionABC()`
 * represents the same rotation, and `ToEulerAngleABC()` of `RotationMatrix` and
 * `Quaternion` recovers the angles under the same convention.
 *
 * @tparam Scalar 数据类型，如 float 或 double / Data type, such as float or double.
 */
template <typename Scalar>
class EulerAngle
{
 public:
  Scalar data_[3];  ///< 欧拉角 (roll, pitch, yaw) / Euler angles (roll, pitch, yaw)

  /// @brief 默认构造为零角度 / Default-construct to zero angles
  EulerAngle() : data_{0, 0, 0} {}

  /// @brief 按角度构造 / Construct from (roll, pitch, yaw)
  EulerAngle(Scalar roll, Scalar pitch, Scalar yaw) : data_{roll, pitch, yaw} {}

  /// @brief 从 Eigen 3D 向量构造 / Construct from an Eigen 3D vector
  EulerAngle(const Eigen::Matrix<Scalar, 3, 1>& p) : data_{p.x(), p.y(), p.z()} {}

  /// @brief 拷贝构造 / Copy constructor
  EulerAngle(const EulerAngle& p) : data_{p.data_[0], p.data_[1], p.data_[2]} {}

  Scalar& Roll() noexcept
  {
    return data_[0];
  }  ///< 获取横滚角引用 / Mutable roll reference
  const Scalar& Roll() const noexcept
  {
    return data_[0];
  }  ///< 获取常量横滚角引用 / Const roll reference
  Scalar& Pitch() noexcept
  {
    return data_[1];
  }  ///< 获取俯仰角引用 / Mutable pitch reference
  const Scalar& Pitch() const noexcept
  {
    return data_[1];
  }  ///< 获取常量俯仰角引用 / Const pitch reference
  Scalar& Yaw() noexcept { return data_[2]; }  ///< 获取偏航角引用 / Mutable yaw reference
  const Scalar& Yaw() const noexcept
  {
    return data_[2];
  }  ///< 获取常量偏航角引用 / Const yaw reference

  /// @brief 从 3 元素数组构造 / Construct from a 3-element array
  template <typename T, std::enable_if_t<std::is_same<T, Scalar>::value ||
                                             std::is_same<T, float>::value ||
                                             std::is_same<T, double>::value,
                                         int> = 0>
  EulerAngle(const T (&data)[3]) : data_{data[0], data[1], data[2]}
  {
  }

  /// @brief 转换为 Eigen 3D 向量 / Convert to an Eigen 3D vector
  operator Eigen::Matrix<Scalar, 3, 1>() const
  {
    return Eigen::Map<const Eigen::Matrix<Scalar, 3, 1>>(data_);
  }

  /// @brief 按索引读取分量 / Get component by index
  Scalar operator()(int i) const { return data_[i]; }

  /// @brief 从 Eigen 3D 向量赋值 / Assign from an Eigen 3D vector
  EulerAngle& operator=(const Eigen::Matrix<Scalar, 3, 1>& p)
  {
    data_[0] = p(0);
    data_[1] = p(1);
    data_[2] = p(2);
    return *this;
  }

  /// @brief 拷贝赋值 / Copy assignment
  EulerAngle& operator=(const EulerAngle& p)
  {
    if (this != &p)
    {
      data_[0] = p.data_[0];
      data_[1] = p.data_[1];
      data_[2] = p.data_[2];
    }
    return *this;
  }

  /// @brief 转换为旋转矩阵（默认 ZYX） / Convert to rotation matrix (default ZYX)
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrix() const { return ToRotationMatrixZYX(); }

  /// @brief 按 ZYX 顺序转换为 3x3 旋转矩阵 / Convert to 3x3 rotation matrix (ZYX)
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrixZYX() const
  {
    Scalar ca = std::cos(Yaw()), cb = std::cos(Pitch()), cc = std::cos(Roll());
    Scalar sa = std::sin(Yaw()), sb = std::sin(Pitch()), sc = std::sin(Roll());

    return (Eigen::Matrix<Scalar, 3, 3>() << ca * cb, ca * sb * sc - cc * sa,
            sa * sc + ca * cc * sb, cb * sa, ca * cc + sa * sb * sc,
            cc * sa * sb - ca * sc, -sb, cb * sc, cb * cc)
        .finished();
  }

  /// @brief 按 ZXY 顺序转换为 3x3 旋转矩阵 / Convert to 3x3 rotation matrix (ZXY)
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrixZXY() const
  {
    Scalar ca = std::cos(Yaw()), cb = std::cos(Roll()), cc = std::cos(Pitch());
    Scalar sa = std::sin(Yaw()), sb = std::sin(Roll()), sc = std::sin(Pitch());

    return (Eigen::Matrix<Scalar, 3, 3>() << ca * cc - sa * sb * sc, -cb * sa,
            ca * sc + cc * sa * sb, cc * sa + ca * sb * sc, ca * cb,
            sa * sc - ca * cc * sb, -cb * sc, sb, cb * cc)
        .finished();
  }

  /// @brief 按 YXZ 顺序转换为 3x3 旋转矩阵 / Convert to 3x3 rotation matrix (YXZ)
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrixYXZ() const
  {
    Scalar ca = std::cos(Pitch()), cb = std::cos(Roll()), cc = std::cos(Yaw());
    Scalar sa = std::sin(Pitch()), sb = std::sin(Roll()), sc = std::sin(Yaw());

    return (Eigen::Matrix<Scalar, 3, 3>() << ca * cc + sa * sb * sc,
            cc * sa * sb - ca * sc, cb * sa, cb * sc, cb * cc, -sb,
            ca * sb * sc - cc * sa, sa * sc + ca * cc * sb, ca * cb)
        .finished();
  }

  /// @brief 按 YZX 顺序转换为 3x3 旋转矩阵 / Convert to 3x3 rotation matrix (YZX)
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrixYZX() const
  {
    Scalar ca = std::cos(Pitch()), cb = std::cos(Yaw()), cc = std::cos(Roll());
    Scalar sa = std::sin(Pitch()), sb = std::sin(Yaw()), sc = std::sin(Roll());

    return (Eigen::Matrix<Scalar, 3, 3>() << ca * cb, sa * sc - ca * cc * sb,
            cc * sa + ca * sb * sc, sb, cb * cc, -cb * sc, -cb * sa,
            ca * sc + cc * sa * sb, ca * cc - sa * sb * sc)
        .finished();
  }

  /// @brief 按 XYZ 顺序转换为 3x3 旋转矩阵 / Convert to 3x3 rotation matrix (XYZ)
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrixXYZ() const
  {
    Scalar ca = std::cos(Roll()), cb = std::cos(Pitch()), cc = std::cos(Yaw());
    Scalar sa = std::sin(Roll()), sb = std::sin(Pitch()), sc = std::sin(Yaw());

    return (Eigen::Matrix<Scalar, 3, 3>() << cb * cc, -cb * sc, sb,
            ca * sc + cc * sa * sb, ca * cc - sa * sb * sc, -cb * sa,
            sa * sc - ca * cc * sb, cc * sa + ca * sb * sc, ca * cb)
        .finished();
  }

  /// @brief 按 XZY 顺序转换为 3x3 旋转矩阵 / Convert to 3x3 rotation matrix (XZY)
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrixXZY() const
  {
    Scalar ca = std::cos(Roll()), cb = std::cos(Yaw()), cc = std::cos(Pitch());
    Scalar sa = std::sin(Roll()), sb = std::sin(Yaw()), sc = std::sin(Pitch());

    return (Eigen::Matrix<Scalar, 3, 3>() << cb * cc, -sb, cb * sc,
            sa * sc + ca * cc * sb, ca * cb, ca * sb * sc - cc * sa,
            cc * sa * sb - ca * sc, cb * sa, ca * cc + sa * sb * sc)
        .finished();
  }

  /// @brief 转换为四元数（默认 ZYX） / Convert to quaternion (default ZYX)
  Eigen::Quaternion<Scalar> ToQuaternion() const { return ToQuaternionZYX(); }

  /// @brief 按 XYZ 顺序转换为四元数 / Convert to quaternion (XYZ)
  Eigen::Quaternion<Scalar> ToQuaternionXYZ() const
  {
    return Eigen::Quaternion<Scalar>(ToRotationMatrixXYZ());
  }

  /// @brief 按 XZY 顺序转换为四元数 / Convert to a quaternion (XZY order).
  Eigen::Quaternion<Scalar> ToQuaternionXZY() const
  {
    return Eigen::Quaternion<Scalar>(ToRotationMatrixXZY());
  }

  /// @brief 按 YXZ 顺序转换为四元数 / Convert to a quaternion (YXZ order).
  Eigen::Quaternion<Scalar> ToQuaternionYXZ() const
  {
    return Eigen::Quaternion<Scalar>(ToRotationMatrixYXZ());
  }

  /// @brief 按 YZX 顺序转换为四元数 / Convert to a quaternion (YZX order).
  Eigen::Quaternion<Scalar> ToQuaternionYZX() const
  {
    return Eigen::Quaternion<Scalar>(ToRotationMatrixYZX());
  }

  /// @brief 按 ZXY 顺序转换为四元数 / Convert to a quaternion (ZXY order).
  Eigen::Quaternion<Scalar> ToQuaternionZXY() const
  {
    return Eigen::Quaternion<Scalar>(ToRotationMatrixZXY());
  }

  /// @brief 按 ZYX 顺序转换为四元数 / Convert to a quaternion (ZYX order).
  Eigen::Quaternion<Scalar> ToQuaternionZYX() const
  {
    return Eigen::Quaternion<Scalar>(ToRotationMatrixZYX());
  }
};

/**
 * @brief 3x3 旋转矩阵，继承自 `Eigen::Matrix<Scalar, 3, 3>` / 3x3 rotation matrix
 *        inheriting from `Eigen::Matrix<Scalar, 3, 3>`
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar>
class RotationMatrix : public Eigen::Matrix<Scalar, 3, 3>
{
 public:
  /// @brief 默认构造为单位矩阵 / Default-construct to identity matrix
  RotationMatrix() : Eigen::Matrix<Scalar, 3, 3>()
  {
    (*this) << 1, 0, 0, 0, 1, 0, 0, 0, 1;
  }

  /// @brief 按行主序 9 个元素构造 / Construct from 9 row-major elements
  RotationMatrix(Scalar r00, Scalar r01, Scalar r02, Scalar r10, Scalar r11, Scalar r12,
                 Scalar r20, Scalar r21, Scalar r22)
      : Eigen::Matrix<Scalar, 3, 3>()
  {
    (*this) << r00, r01, r02, r10, r11, r12, r20, r21, r22;
  }

  /// @brief 从 Eigen 3x3 矩阵构造 / Construct from an Eigen 3x3 matrix
  RotationMatrix(const Eigen::Matrix<Scalar, 3, 3>& R) : Eigen::Matrix<Scalar, 3, 3>{R} {}

  /// @brief 从 Eigen 四元数构造 / Construct from an Eigen quaternion
  RotationMatrix(const Eigen::Quaternion<Scalar>& q)
      : Eigen::Matrix<Scalar, 3, 3>{q.toRotationMatrix()}
  {
  }

  /// @brief 从 `Quaternion` 构造 / Construct from a `Quaternion`
  RotationMatrix(const Quaternion<Scalar>& q) { *this = q.ToRotationMatrix(); }

  /// @brief 从 9 元素行主序数组构造 / Construct from a 9-element row-major array
  template <typename T, std::enable_if_t<std::is_same<T, Scalar>::value ||
                                             std::is_same<T, float>::value ||
                                             std::is_same<T, double>::value,
                                         int> = 0>
  RotationMatrix(const T (&data)[9]) : Eigen::Matrix<Scalar, 3, 3>()
  {
    (*this) << data[0], data[1], data[2], data[3], data[4], data[5], data[6], data[7],
        data[8];
  }

  /// @brief 从 3x3 二维数组构造 / Construct from a 3x3 array
  template <typename T, std::enable_if_t<std::is_same<T, Scalar>::value ||
                                             std::is_same<T, float>::value ||
                                             std::is_same<T, double>::value,
                                         int> = 0>
  RotationMatrix(const T (&data)[3][3]) : Eigen::Matrix<Scalar, 3, 3>()
  {
    (*this) << data[0][0], data[0][1], data[0][2], data[1][0], data[1][1], data[1][2],
        data[2][0], data[2][1], data[2][2];
  }

  /// @brief 返回转置（逆旋转） / Return transpose (inverse rotation)
  Eigen::Matrix<Scalar, 3, 3> operator-() const { return this->transpose(); }

  /// @brief 拷贝赋值 / Copy assignment
  RotationMatrix& operator=(const RotationMatrix& R)
  {
    if (this != &R)
    {
      this->data()[0] = R.data()[0];
      this->data()[1] = R.data()[1];
      this->data()[2] = R.data()[2];
      this->data()[3] = R.data()[3];
      this->data()[4] = R.data()[4];
      this->data()[5] = R.data()[5];
      this->data()[6] = R.data()[6];
      this->data()[7] = R.data()[7];
      this->data()[8] = R.data()[8];
    }
    return *this;
  }

  /// @brief 从 Eigen 3x3 矩阵赋值 / Assign from an Eigen 3x3 matrix
  RotationMatrix& operator=(const Eigen::Matrix<Scalar, 3, 3>& R)
  {
    this->data()[0] = R.data()[0];
    this->data()[1] = R.data()[1];
    this->data()[2] = R.data()[2];
    this->data()[3] = R.data()[3];
    this->data()[4] = R.data()[4];
    this->data()[5] = R.data()[5];
    this->data()[6] = R.data()[6];
    this->data()[7] = R.data()[7];
    this->data()[8] = R.data()[8];
    return *this;
  }

  /// @brief 从 Eigen 四元数赋值 / Assign from an Eigen quaternion
  RotationMatrix& operator=(const Eigen::Quaternion<Scalar>& q)
  {
    *this = q.toRotationMatrix();
    return *this;
  }

  /// @brief 从 `Quaternion` 赋值 / Assign from a `Quaternion`
  RotationMatrix& operator=(const Quaternion<Scalar>& q)
  {
    *this = q.ToRotationMatrix();
    return *this;
  }

  /// @brief 旋转 `Position` 向量 / Rotate a `Position` vector
  Position<Scalar> operator*(const Position<Scalar>& p) const
  {
    return Position<Scalar>((*this) * Eigen::Matrix<Scalar, 3, 1>(p));
  }

  /// @brief 旋转 Eigen 3D 向量 / Rotate an Eigen 3D vector
  Eigen::Matrix<Scalar, 3, 1> operator*(const Eigen::Matrix<Scalar, 3, 1>& p) const
  {
    return static_cast<Eigen::Matrix<Scalar, 3, 3>>(*this) * p;
  }

  /// @brief 旋转矩阵乘法 / Rotation matrix multiplication
  RotationMatrix operator*(const RotationMatrix& rhs) const
  {
    const Eigen::Matrix<Scalar, 3, 3>& a =
        static_cast<const Eigen::Matrix<Scalar, 3, 3>&>(*this);
    const Eigen::Matrix<Scalar, 3, 3>& b =
        static_cast<const Eigen::Matrix<Scalar, 3, 3>&>(rhs);
    return RotationMatrix(a * b);
  }

  /// @brief 转换为欧拉角（默认 ZYX） / Convert to Euler angles (default ZYX)
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngle() const { return ToEulerAngleZYX(); }

  /// @brief 按 ZYX 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in ZYX order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleZYX() const
  {
    const Eigen::Matrix<Scalar, 3, 3>& r = (*this);

    Scalar roll = std::atan2(r(2, 1), r(2, 2));
    Scalar yaw = std::atan2(r(1, 0), r(0, 0));
    Scalar pitch = std::asin(-r(2, 0));

    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 XZY 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in XZY order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleXZY() const
  {
    const Eigen::Matrix<Scalar, 3, 3>& r = (*this);

    Scalar roll = std::atan2(r(2, 1), r(1, 1));
    Scalar yaw = std::asin(-r(0, 1));
    Scalar pitch = std::atan2(r(0, 2), r(0, 0));

    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 YZX 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in YZX order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleYZX() const
  {
    const Eigen::Matrix<Scalar, 3, 3>& r = (*this);

    Scalar pitch = std::atan2(-r(2, 0), r(0, 0));
    Scalar yaw = std::asin(r(1, 0));
    Scalar roll = std::atan2(-r(1, 2), r(1, 1));

    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 YXZ 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in YXZ order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleYXZ() const
  {
    const Eigen::Matrix<Scalar, 3, 3>& r = (*this);

    Scalar pitch = std::atan2(r(0, 2), r(2, 2));
    Scalar roll = std::asin(-r(1, 2));
    Scalar yaw = std::atan2(r(1, 0), r(1, 1));

    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 ZXY 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in ZXY order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleZXY() const
  {
    const Eigen::Matrix<Scalar, 3, 3>& r = (*this);

    Scalar roll = std::asin(r(2, 1));
    Scalar yaw = std::atan2(-r(0, 1), r(1, 1));
    Scalar pitch = std::atan2(-r(2, 0), r(2, 2));

    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 XYZ 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in XYZ order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleXYZ() const
  {
    const Eigen::Matrix<Scalar, 3, 3>& r = (*this);

    Scalar yaw = std::atan2(-r(0, 1), r(0, 0));
    Scalar pitch = std::asin(r(0, 2));
    Scalar roll = std::atan2(-r(1, 2), r(2, 2));

    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }
};

/**
 * @brief 四元数，继承自 `Eigen::Quaternion<Scalar>` / Quaternion inheriting from
 *        `Eigen::Quaternion<Scalar>`
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar>
class Quaternion : public Eigen::Quaternion<Scalar>
{
 public:
  /// @brief 默认构造为单位四元数 / Default-construct to identity quaternion
  Quaternion() : Eigen::Quaternion<Scalar>(1, 0, 0, 0) {}

  /// @brief 按分量 (w, x, y, z) 构造 / Construct from (w, x, y, z)
  Quaternion(Scalar w, Scalar x, Scalar y, Scalar z)
      : Eigen::Quaternion<Scalar>(w, x, y, z)
  {
  }

  /// @brief 拷贝构造 / Copy constructor
  Quaternion(const Eigen::Quaternion<Scalar>& q) : Eigen::Quaternion<Scalar>(q) {}

  /// @brief 从旋转矩阵构造 / Construct from a `RotationMatrix`
  Quaternion(const RotationMatrix<Scalar>& R)
      : Eigen::Quaternion<Scalar>(
            Eigen::Quaternion<Scalar>(static_cast<Eigen::Matrix<Scalar, 3, 3>>(R)))
  {
  }

  /// @brief 从 3x3 旋转矩阵构造 / Construct from a 3x3 rotation matrix
  Quaternion(const Eigen::Matrix<Scalar, 3, 3> R)
      : Eigen::Quaternion<Scalar>(
            Eigen::Quaternion<Scalar>(static_cast<Eigen::Matrix<Scalar, 3, 3>>(R)))
  {
  }

  /// @brief 从 4 元素数组 (w, x, y, z) 构造 / Construct from a 4-element (w, x, y, z)
  /// array
  template <typename T, std::enable_if_t<std::is_same<T, Scalar>::value ||
                                             std::is_same<T, float>::value ||
                                             std::is_same<T, double>::value,
                                         int> = 0>
  Quaternion(const T (&data)[4])
      : Eigen::Quaternion<Scalar>(
            static_cast<Scalar>(data[0]), static_cast<Scalar>(data[1]),
            static_cast<Scalar>(data[2]), static_cast<Scalar>(data[3]))
  {
  }

  /// @brief 按索引读取分量 (0: x, 1: y, 2: z, 3: w) / Get component (0:x, 1:y, 2:z, 3:w)
  Scalar operator()(int i) const
  {
    switch (i)
    {
      case 3:
        return this->w();
      case 0:
        return this->x();
      case 1:
        return this->y();
      case 2:
        return this->z();
      default:
        return 0;
    }
  }

  /// @brief 从 Eigen 四元数赋值 / Assign from an Eigen quaternion
  Quaternion& operator=(const Eigen::Quaternion<Scalar>& q)
  {
    *this = Quaternion(q);
    return *this;
  }

  /// @brief 取共轭四元数 / Conjugate quaternion
  Quaternion operator-() const { return Quaternion((*this).conjugate()); }

  /// @brief 四元数逐分量加法 / Component-wise addition
  Quaternion operator+(const Quaternion& q) const
  {
    return Quaternion(this->w() + q.w(), this->x() + q.x(), this->y() + q.y(),
                      this->z() + q.z());
  }

  /// @brief 与 Eigen 四元数逐分量加法 / Component-wise addition with Eigen quaternion
  Quaternion operator+(const Eigen::Quaternion<Scalar>& q) const
  {
    return Quaternion(this->w() + q.w(), this->x() + q.x(), this->y() + q.y(),
                      this->z() + q.z());
  }

  /// @brief 四元数逐分量减法 / Component-wise subtraction
  Quaternion operator-(const Quaternion& q) const
  {
    return Quaternion(this->w() - q.w(), this->x() - q.x(), this->y() - q.y(),
                      this->z() - q.z());
  }

  /// @brief 与 Eigen 四元数逐分量减法 / Component-wise subtraction with Eigen quaternion
  Quaternion operator-(const Eigen::Quaternion<Scalar>& q) const
  {
    return Quaternion(this->w() - q.w(), this->x() - q.x(), this->y() - q.y(),
                      this->z() - q.z());
  }

  /// @brief 四元数乘法 / Quaternion multiplication
  Quaternion operator*(const Quaternion& q) const
  {
    return Eigen::Quaternion<Scalar>(*this) * Eigen::Quaternion<Scalar>(q);
  }

  /// @brief 与 Eigen 四元数相乘 / Multiply by an Eigen quaternion
  Quaternion operator*(const Eigen::Quaternion<Scalar>& q) const
  {
    return Eigen::Quaternion<Scalar>(*this) * q;
  }

  /// @brief 四元数除法（右乘共轭） / Quaternion division (multiply by conjugate)
  Quaternion operator/(const Quaternion& q) const { return (*this) * (-q); }

  /// @brief 与 Eigen 四元数除法（右乘共轭） / Divide by Eigen quaternion conjugate
  Quaternion operator/(const Eigen::Quaternion<Scalar>& q) const
  {
    return Eigen::Quaternion<Scalar>(*this) * q.conjugate();
  }

  /// @brief 复合逐分量加法 / Compound component-wise addition
  template <typename Q,
            std::enable_if_t<std::is_same<Q, Quaternion>::value ||
                                 std::is_same<Q, Eigen::Quaternion<Scalar>>::value,
                             int> = 0>
  const Quaternion& operator+=(const Q& q)
  {
    *this = *this + q;
    return *this;
  }

  /// @brief 复合逐分量减法 / Compound component-wise subtraction
  template <typename Q,
            std::enable_if_t<std::is_same<Q, Quaternion>::value ||
                                 std::is_same<Q, Eigen::Quaternion<Scalar>>::value,
                             int> = 0>
  const Quaternion& operator-=(const Q& q)
  {
    *this = *this - q;
    return *this;
  }

  /// @brief 旋转 `Position` 向量 / Rotate a `Position` vector
  Position<Scalar> operator*(const Position<Scalar>& p) const
  {
    return Eigen::Quaternion<Scalar>(*this) * Eigen::Matrix<Scalar, 3, 1>(p);
  }

  /// @brief 转换为欧拉角（默认 ZYX） / Convert to Euler angles (default ZYX)
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngle() const { return ToEulerAngleZYX(); }

  /// @brief 按 YZX 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in YZX order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleYZX() const
  {
    Scalar roll = std::atan2(2 * this->w() * this->x() - 2 * this->y() * this->z(),
                             1 - 2 * (this->x() * this->x() + this->z() * this->z()));
    Scalar pitch = std::atan2(2 * this->w() * this->y() - 2 * this->x() * this->z(),
                              1 - 2 * (this->y() * this->y() + this->z() * this->z()));
    Scalar yaw = std::asin(2 * (this->w() * this->z() + this->x() * this->y()));
    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 ZYX 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in ZYX order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleZYX() const
  {
    Scalar yaw = std::atan2(2 * (this->w() * this->z() + this->x() * this->y()),
                            1 - 2 * (this->z() * this->z() + this->y() * this->y()));
    Scalar pitch = std::asin(2 * (this->w() * this->y() - this->x() * this->z()));
    Scalar roll = std::atan2(2 * (this->w() * this->x() + this->y() * this->z()),
                             1 - 2 * (this->y() * this->y() + this->x() * this->x()));
    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 YXZ 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in YXZ order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleYXZ() const
  {
    Scalar roll = std::asin(2 * (this->w() * this->x() - this->y() * this->z()));
    Scalar yaw = std::atan2(2 * (this->w() * this->z() + this->x() * this->y()),
                            1 - 2 * (this->z() * this->z() + this->x() * this->x()));
    Scalar pitch = std::atan2(2 * (this->x() * this->z() + this->w() * this->y()),
                              1 - 2 * (this->y() * this->y() + this->x() * this->x()));
    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 ZXY 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in ZXY order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleZXY() const
  {
    Scalar pitch = std::atan2(-2 * (this->x() * this->z() - this->w() * this->y()),
                              1 - 2 * (this->y() * this->y() + this->x() * this->x()));
    Scalar roll = std::asin(2 * (this->w() * this->x() + this->y() * this->z()));
    Scalar yaw = std::atan2(-2 * (this->x() * this->y() - this->w() * this->z()),
                            1 - 2 * (this->z() * this->z() + this->x() * this->x()));
    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 XZY 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in XZY order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleXZY() const
  {
    Scalar pitch = std::atan2(2 * (this->w() * this->y() + this->x() * this->z()),
                              1 - 2 * (this->z() * this->z() + this->y() * this->y()));
    Scalar yaw = std::asin(2 * (this->w() * this->z() - this->x() * this->y()));
    Scalar roll = std::atan2(2 * (this->w() * this->x() + this->y() * this->z()),
                             1 - 2 * (this->z() * this->z() + this->x() * this->x()));
    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 按 XYZ 顺序转换为欧拉角 `(roll, pitch, yaw)` / Convert to Euler angles
  /// `(roll, pitch, yaw)` in XYZ order.
  Eigen::Matrix<Scalar, 3, 1> ToEulerAngleXYZ() const
  {
    Scalar yaw = std::atan2(-2 * (this->x() * this->y() - this->w() * this->z()),
                            1 - 2 * (this->z() * this->z() + this->y() * this->y()));
    Scalar pitch = std::asin(2 * (this->w() * this->y() + this->x() * this->z()));
    Scalar roll = std::atan2(-2 * (this->y() * this->z() - this->w() * this->x()),
                             1 - 2 * (this->y() * this->y() + this->x() * this->x()));
    return Eigen::Matrix<Scalar, 3, 1>(roll, pitch, yaw);
  }

  /// @brief 转换为 3x3 旋转矩阵 / Convert to a 3x3 rotation matrix
  Eigen::Matrix<Scalar, 3, 3> ToRotationMatrix() const
  {
    return Eigen::Matrix<Scalar, 3, 3>(*this);
  }
};

/**
 * @brief 三维刚体变换（旋转 + 平移） / 3D rigid-body transform (rotation + translation)
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar = DefaultScalar>
class Transform
{
 public:
  Quaternion<Scalar> rotation;   ///< 旋转四元数 / Rotation quaternion
  Position<Scalar> translation;  ///< 平移向量 / Translation vector

  /// @brief 默认构造为单位变换 / Default-construct to identity transform
  Transform() = default;

  /// @brief 按旋转与平移构造 / Construct from rotation and translation
  Transform(const Quaternion<Scalar>& rotation, const Position<Scalar>& translation)
      : rotation(rotation), translation(translation)
  {
  }

  /// @brief 设置旋转四元数 / Assign rotation quaternion
  Transform& operator=(const Quaternion<Scalar>& q)
  {
    rotation = q;
    return *this;
  }

  /// @brief 从轴角设置旋转 / Assign rotation from axis-angle
  Transform& operator=(const Eigen::AngleAxis<Scalar>& a)
  {
    rotation = Eigen::Quaternion<Scalar>(a);
    return *this;
  }

  /// @brief 设置平移向量 / Assign translation vector
  Transform& operator=(const Position<Scalar>& p)
  {
    translation = p;
    return *this;
  }

  /// @brief 组合两个刚体变换 / Compose two transforms
  Transform operator+(const Transform& t) const
  {
    return Transform(Eigen::Quaternion<Scalar>(rotation * t.rotation),
                     Eigen::Matrix<Scalar, 3, 1>(translation + rotation * t.translation));
  }

  /// @brief 计算相对变换 / Compute relative transform
  Transform operator-(const Transform& t) const
  {
    return Transform(rotation / t.rotation,
                     Eigen::Matrix<Scalar, 3, 1>(translation - t.translation));
  }
};

}  // namespace LibXR
