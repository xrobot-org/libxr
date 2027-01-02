#pragma once

#include <Eigen/Core>
#include <Eigen/Dense>
#include <type_traits>

#include "libxr_mem.hpp"
#include "transform.hpp"

namespace LibXR
{

using DefaultScalar = LIBXR_DEFAULT_SCALAR;

/**
 * @brief 刚体质量与 3x3 惯性张量 / Rigid-body mass and 3x3 inertia tensor
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar = DefaultScalar>
class Inertia
{
 public:
  Scalar data[9];  ///< 3x3 惯性张量（列主序存储） / 3x3 inertia tensor (column-major)
  Scalar mass;     ///< 质量 / Mass

  /// @brief 从质量与 9 元素数组构造 / Construct from mass and 9-element array
  template <typename T, std::enable_if_t<std::is_same<T, Scalar>::value ||
                                             std::is_same<T, float>::value ||
                                             std::is_same<T, double>::value,
                                         int> = 0>
  explicit Inertia(Scalar m, const T (&values)[9]) : mass(m)
  {
    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        data[i * 3 + j] = static_cast<Scalar>(values[i * 3 + j]);
      }
    }
  }

  /// @brief 从质量与 3x3 二维数组构造 / Construct from mass and 3x3 array
  template <typename T, std::enable_if_t<std::is_same<T, Scalar>::value ||
                                             std::is_same<T, float>::value ||
                                             std::is_same<T, double>::value,
                                         int> = 0>
  explicit Inertia(Scalar m, const T (&matrix)[3][3]) : mass(m)
  {
    for (int i = 0; i < 3; i++)
    {
      for (int j = 0; j < 3; j++)
      {
        data[i * 3 + j] = static_cast<Scalar>(matrix[i][j]);
      }
    }
  }

  /// @brief 默认构造（零质量与零张量） / Default-construct to zero mass and tensor
  Inertia() : mass(0) { Memory::FastSet(data, 0, sizeof(data)); }

  /// @brief 从质量与 6 元素对称张量 (xx, yy, zz, xy, yz, xz) 构造 / Construct from mass
  /// and 6-element symmetric tensor
  template <typename T,
            std::enable_if_t<
                std::is_same<T, float>::value || std::is_same<T, double>::value, int> = 0>
  explicit Inertia(Scalar m, const T (&arr)[6])
      : data{arr[0],  -arr[3], -arr[5], -arr[3], arr[1],
             -arr[4], -arr[5], -arr[4], arr[2]},
        mass(m)
  {
  }

  /// @brief 从质量与主/交叉惯性矩构造 / Construct from mass and tensor components
  Inertia(Scalar m, Scalar xx, Scalar yy, Scalar zz, Scalar xy, Scalar yz, Scalar xz)
      : data{xx, -xy, -xz, -xy, yy, -yz, -xz, -yz, zz}, mass(m)
  {
  }

  /// @brief 从质量与 Eigen 3x3 矩阵构造 / Construct from mass and Eigen 3x3 matrix
  Inertia(Scalar m, const Eigen::Matrix<Scalar, 3, 3>& R) : mass(m)
  {
    data[0] = R.data()[0];
    data[1] = R.data()[1];
    data[2] = R.data()[2];
    data[3] = R.data()[3];
    data[4] = R.data()[4];
    data[5] = R.data()[5];
    data[6] = R.data()[6];
    data[7] = R.data()[7];
    data[8] = R.data()[8];
  }

  /// @brief 转换为 Eigen 3x3 矩阵 / Convert to Eigen 3x3 matrix
  operator Eigen::Matrix<Scalar, 3, 3>() const
  {
    return Eigen::Map<const Eigen::Matrix<Scalar, 3, 3>>(data);
  }

  /// @brief 按行列索引读取元素 / Read element at (i, j)
  Scalar operator()(int i, int j) const { return data[i + j * 3]; }

  /// @brief 与另一 3x3 矩阵相加 / Add another 3x3 matrix
  Eigen::Matrix<Scalar, 3, 3> operator+(const Eigen::Matrix<Scalar, 3, 3>& R) const
  {
    return Eigen::Map<const Eigen::Matrix<Scalar, 3, 3>>(data) + R;
  }

  /// @brief 平行轴定理平移惯性张量 / Translate inertia tensor via parallel-axis theorem
  Inertia Translate(const Eigen::Matrix<Scalar, 3, 1>& p) const
  {
    Scalar dx = p(0), dy = p(1), dz = p(2);
    Eigen::Matrix<Scalar, 3, 3> translation_matrix;
    translation_matrix << dy * dy + dz * dz, -dx * dy, -dx * dz, -dx * dy,
        dx * dx + dz * dz, -dy * dz, -dx * dz, -dy * dz, dx * dx + dy * dy;

    return Inertia(mass, Eigen::Map<const Eigen::Matrix<Scalar, 3, 3>>(data) +
                             mass * translation_matrix);
  }

  /// @brief 用 3x3 旋转矩阵旋转惯性张量 / Rotate inertia tensor by 3x3 matrix
  Inertia Rotate(const Eigen::Matrix<Scalar, 3, 3>& R) const
  {
    return Inertia(
        mass, R * Eigen::Map<const Eigen::Matrix<Scalar, 3, 3>>(data) * R.transpose());
  }

  /// @brief 用 `RotationMatrix` 旋转惯性张量 / Rotate inertia tensor by `RotationMatrix`
  Inertia Rotate(const RotationMatrix<Scalar>& R) const
  {
    return Rotate(Eigen::Map<const Eigen::Matrix<Scalar, 3, 3>>(R.data()));
  }

  /// @brief 用 Eigen 四元数旋转惯性张量 / Rotate inertia tensor by Eigen quaternion
  Inertia Rotate(const Eigen::Quaternion<Scalar>& q) const
  {
    return Inertia(
        mass, q * Eigen::Map<const Eigen::Matrix<Scalar, 3, 3>>(data) * q.conjugate());
  }

  /// @brief 用四元数旋转 3x3 矩阵 / Rotate a 3x3 matrix by quaternion
  static Eigen::Matrix<Scalar, 3, 3> Rotate(const Eigen::Matrix<Scalar, 3, 3>& R,
                                            const Eigen::Quaternion<Scalar>& q)
  {
    return q * R * q.conjugate();
  }

  /// @brief 用 `Quaternion` 旋转惯性张量 / Rotate inertia tensor by `Quaternion`
  Inertia Rotate(const Quaternion<Scalar>& q) const
  {
    return Rotate(Eigen::Quaternion<Scalar>(q));
  }
};

/**
 * @brief 刚体质心与质量 / Center of mass and mass
 * @tparam Scalar 数值类型 / Numeric type
 */
template <typename Scalar = DefaultScalar>
class CenterOfMass
{
 public:
  Eigen::Matrix<Scalar, 3, 1> position;  ///< 质心位置 / Center of mass position
  Scalar mass;                           ///< 质量 / Mass

  /// @brief 默认构造为原点零质量 / Default-construct to origin with zero mass
  CenterOfMass() : position(0., 0., 0.), mass(0.) {}

  /// @brief 按质量与 `Position` 构造 / Construct from mass and `Position`
  CenterOfMass(Scalar m, const LibXR::Position<Scalar>& p) : position(p), mass(m) {}

  /// @brief 按质量与 Eigen 3D 向量构造 / Construct from mass and Eigen 3D vector
  CenterOfMass(Scalar m, const Eigen::Matrix<Scalar, 3, 1>& p) : position(p), mass(m) {}

  /// @brief 从惯性与变换构造 / Construct from `Inertia` and `Transform`
  CenterOfMass(const Inertia<Scalar>& m, const Transform<Scalar>& p)
      : position(p.translation), mass(m.mass)
  {
  }

  /// @brief 合并两个质心 / Combine two centers of mass
  CenterOfMass operator+(const CenterOfMass& m) const
  {
    Scalar new_mass = mass + m.mass;
    return CenterOfMass(
        new_mass,
        Position<Scalar>((position(0) * mass + m.position(0) * m.mass) / new_mass,
                         (position(1) * mass + m.position(1) * m.mass) / new_mass,
                         (position(2) * mass + m.position(2) * m.mass) / new_mass));
  }

  /**
   * @brief 质心累加运算符 / Accumulation operator for center of mass.
   * @param m 另一个质心对象 / Another center of mass object.
   * @return 当前对象的引用 / Reference to the current object.
   */
  CenterOfMass& operator+=(const CenterOfMass& m)
  {
    *this = *this + m;
    return *this;
  }
};

}  // namespace LibXR
