/**
 * @file test_transform.cpp
 * @brief 坐标与旋转类型测试 / Position and rotation type tests.
 *
 * 检查数组构造、位置运算、旋转往返、六种欧拉角顺序转换以及四元数与 Eigen 类型的互操作。
 * Check array construction, position arithmetic, rotation round trips, six Euler angle
 * order conversions and Eigen quaternion interoperability.
 */

#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"
#include "transform.hpp"

namespace
{
struct TransformTestState
{
  LibXR::Position<> pos{1., 8., 0.3};
  LibXR::Position<> pos_new{};
  LibXR::EulerAngle<> eulr{LibXR::PI / 12, LibXR::PI / 6, LibXR::PI / 4};
  LibXR::EulerAngle<> eulr_new{};
  LibXR::RotationMatrix<> rot{};
  LibXR::RotationMatrix<> rot_new{};
  LibXR::Quaternion<> quat{};
  LibXR::Quaternion<> quat_new{};
  double quat_wxyz[4] = {0.1, 0.2, 0.3, 0.4};
  double rot_row_major[9] = {1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0};
  double rot_row_major_2d[3][3] = {{1.0, 0.0, 0.0}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}};
};

void RunTransformConstructionTests()
{
  TransformTestState state{};
  auto& pos = state.pos;
  auto& pos_new = state.pos_new;
  auto& eulr = state.eulr;
  auto& rot = state.rot;
  auto& rot_new = state.rot_new;
  auto& quat = state.quat;
  auto& quat_new = state.quat_new;
  LibXR::Quaternion quat_from_array(state.quat_wxyz);
  TEST_ASSERT(Equal(quat_from_array.w(), state.quat_wxyz[0]) &&
              Equal(quat_from_array.x(), state.quat_wxyz[1]) &&
              Equal(quat_from_array.y(), state.quat_wxyz[2]) &&
              Equal(quat_from_array.z(), state.quat_wxyz[3]));
  TEST_ASSERT(Equal(quat_from_array(0), state.quat_wxyz[1]) &&
              Equal(quat_from_array(1), state.quat_wxyz[2]) &&
              Equal(quat_from_array(2), state.quat_wxyz[3]) &&
              Equal(quat_from_array(3), state.quat_wxyz[0]));

  LibXR::RotationMatrix rot_from_array(state.rot_row_major);
  LibXR::RotationMatrix rot_from_2d_array(state.rot_row_major_2d);
  TEST_ASSERT(Equal(rot_from_array(0, 0), 1.0) && Equal(rot_from_array(0, 1), 0.0) &&
              Equal(rot_from_array(0, 2), 0.0) && Equal(rot_from_array(1, 0), 0.0) &&
              Equal(rot_from_array(1, 1), 0.0) && Equal(rot_from_array(1, 2), -1.0) &&
              Equal(rot_from_array(2, 0), 0.0) && Equal(rot_from_array(2, 1), 1.0) &&
              Equal(rot_from_array(2, 2), 0.0));
  TEST_ASSERT(Equal(rot_from_2d_array(0, 0), rot_from_array(0, 0)) &&
              Equal(rot_from_2d_array(0, 1), rot_from_array(0, 1)) &&
              Equal(rot_from_2d_array(0, 2), rot_from_array(0, 2)) &&
              Equal(rot_from_2d_array(1, 0), rot_from_array(1, 0)) &&
              Equal(rot_from_2d_array(1, 1), rot_from_array(1, 1)) &&
              Equal(rot_from_2d_array(1, 2), rot_from_array(1, 2)) &&
              Equal(rot_from_2d_array(2, 0), rot_from_array(2, 0)) &&
              Equal(rot_from_2d_array(2, 1), rot_from_array(2, 1)) &&
              Equal(rot_from_2d_array(2, 2), rot_from_array(2, 2)));

  /* Position */
  rot = eulr.ToRotationMatrix();
  quat = LibXR::Quaternion(rot);

  pos_new = pos * quat;
  quat_new = pos_new / pos;
  rot_new = quat_new.ToRotationMatrix();
  pos_new = pos_new / rot_new;
  TEST_ASSERT(Equal(pos_new(0), pos(0)) && Equal(pos_new(1), pos(1)) &&
              Equal(pos_new(2), pos(2)));

  pos_new /= quat;
  pos_new *= rot;
  TEST_ASSERT(Equal(pos_new(0), pos(0)) && Equal(pos_new(1), pos(1)) &&
              Equal(pos_new(2), pos(2)));

  pos_new = (pos - pos_new) * 2.;
  pos_new *= 2;
  pos_new /= 4;
  TEST_ASSERT(Equal(pos_new(0), 0.) && Equal(pos_new(1), 0.) && Equal(pos_new(2), 0.));

  pos_new = pos + pos_new;
  TEST_ASSERT(Equal(pos_new(0), pos(0)) && Equal(pos_new(1), pos(1)) &&
              Equal(pos_new(2), pos(2)));

  pos_new -= pos;

  TEST_ASSERT(Equal(pos_new(0), 0.) && Equal(pos_new(1), 0.) && Equal(pos_new(2), 0.));

  pos_new += pos;
  TEST_ASSERT(Equal(pos_new(0), pos(0)) && Equal(pos_new(1), pos(1)) &&
              Equal(pos_new(2), pos(2)));
}

void RunTransformRotationInteropTests()
{
  TransformTestState state{};
  auto& quat = state.quat;
  auto& quat_new = state.quat_new;
  auto& rot_new = state.rot_new;
  quat = state.eulr.ToQuaternion();
  state.eulr_new = Eigen::Vector3d(0.1, -0.2, 0.3);
  TEST_ASSERT(Equal(state.eulr_new.Roll(), 0.1) && Equal(state.eulr_new.Pitch(), -0.2) &&
              Equal(state.eulr_new.Yaw(), 0.3));

  /* Rotation */
  quat_new = quat;
  quat_new = quat - quat_new;
  quat_new = quat + quat_new;
  TEST_ASSERT(Equal(quat_new(0), quat(0)) && Equal(quat_new(1), quat(1)) &&
              Equal(quat_new(2), quat(2)) && Equal(quat_new(3), quat(3)));

  Eigen::Quaternion<double> eigen_quat =
      LibXR::EulerAngle<double>(LibXR::PI / 8, -LibXR::PI / 9, LibXR::PI / 7)
          .ToQuaternion();
  LibXR::RotationMatrix rot_from_eigen_quat(eigen_quat);
  rot_new = eigen_quat;
  const Eigen::Matrix3d eigen_rot = eigen_quat.toRotationMatrix();
  TEST_ASSERT(Equal(rot_from_eigen_quat(0, 0), eigen_rot(0, 0)) &&
              Equal(rot_from_eigen_quat(0, 1), eigen_rot(0, 1)) &&
              Equal(rot_from_eigen_quat(0, 2), eigen_rot(0, 2)) &&
              Equal(rot_from_eigen_quat(1, 0), eigen_rot(1, 0)) &&
              Equal(rot_from_eigen_quat(1, 1), eigen_rot(1, 1)) &&
              Equal(rot_from_eigen_quat(1, 2), eigen_rot(1, 2)) &&
              Equal(rot_from_eigen_quat(2, 0), eigen_rot(2, 0)) &&
              Equal(rot_from_eigen_quat(2, 1), eigen_rot(2, 1)) &&
              Equal(rot_from_eigen_quat(2, 2), eigen_rot(2, 2)));
  TEST_ASSERT(
      Equal(rot_new(0, 0), eigen_rot(0, 0)) && Equal(rot_new(0, 1), eigen_rot(0, 1)) &&
      Equal(rot_new(0, 2), eigen_rot(0, 2)) && Equal(rot_new(1, 0), eigen_rot(1, 0)) &&
      Equal(rot_new(1, 1), eigen_rot(1, 1)) && Equal(rot_new(1, 2), eigen_rot(1, 2)) &&
      Equal(rot_new(2, 0), eigen_rot(2, 0)) && Equal(rot_new(2, 1), eigen_rot(2, 1)) &&
      Equal(rot_new(2, 2), eigen_rot(2, 2)));
  quat_new = quat / eigen_quat;
  Eigen::Quaternion<double> eigen_div =
      Eigen::Quaternion<double>(quat) * eigen_quat.conjugate();
  TEST_ASSERT(Equal(quat_new.w(), eigen_div.w()) && Equal(quat_new.x(), eigen_div.x()) &&
              Equal(quat_new.y(), eigen_div.y()) && Equal(quat_new.z(), eigen_div.z()));
}

void RunTransformEulerOrderTests()
{
  TransformTestState state{};
  auto& eulr = state.eulr;

  auto eq_eulr = [](const LibXR::EulerAngle<>& a, const LibXR::EulerAngle<>& b)
  { return Equal(a(0), b(0)) && Equal(a(1), b(1)) && Equal(a(2), b(2)); };

#define CHECK_ORDER(ORD, M00, M01, M02, M10, M11, M12, M20, M21, M22)                   \
  do                                                                                    \
  {                                                                                     \
    LibXR::RotationMatrix<> r(eulr.ToRotationMatrix##ORD());                            \
    const double exp_m[3][3] = {{M00, M01, M02}, {M10, M11, M12}, {M20, M21, M22}};     \
    for (int i = 0; i < 3; ++i)                                                         \
      for (int j = 0; j < 3; ++j) TEST_ASSERT(Equal(r(i, j), exp_m[i][j]));             \
    TEST_ASSERT(eq_eulr(r.ToEulerAngle##ORD(), eulr));                                  \
    LibXR::Quaternion<> q(r), q2(eulr.ToQuaternion##ORD());                             \
    TEST_ASSERT(Equal(q2.w(), q.w()) && Equal(q2.x(), q.x()) && Equal(q2.y(), q.y()) && \
                Equal(q2.z(), q.z()));                                                  \
    auto rn = q.ToRotationMatrix();                                                     \
    for (int i = 0; i < 3; ++i)                                                         \
      for (int j = 0; j < 3; ++j) TEST_ASSERT(Equal(rn(i, j), r(i, j)));                \
    TEST_ASSERT(eq_eulr(q.ToEulerAngle##ORD(), eulr));                                  \
  } while (0)

  CHECK_ORDER(ZYX, 0.6123725, -0.5915064, 0.5245190, 0.6123725, 0.7745190, 0.1584937,
              -0.5000000, 0.2241439, 0.8365163);
  CHECK_ORDER(ZXY, 0.5208661, -0.6830127, 0.5120471, 0.7038788, 0.6830127, 0.1950597,
              -0.4829629, 0.2588190, 0.8365163);
  CHECK_ORDER(YXZ, 0.7038788, -0.5208661, 0.4829629, 0.6830127, 0.6830127, -0.2588190,
              -0.1950597, 0.5120471, 0.8365163);
  CHECK_ORDER(XYZ, 0.6123725, -0.6123725, 0.5000000, 0.7745190, 0.5915064, -0.2241439,
              -0.1584937, 0.5245190, 0.8365163);
  CHECK_ORDER(XZY, 0.6123725, -0.7071068, 0.3535534, 0.7209159, 0.6830127, 0.1173625,
              -0.3244693, 0.1830127, 0.9280227);
  CHECK_ORDER(YZX, 0.6123725, -0.4620968, 0.6414565, 0.7071068, 0.6830127, -0.1830127,
              -0.3535534, 0.5656502, 0.7450100);
#undef CHECK_ORDER

  for (const LibXR::EulerAngle<> a :
       {LibXR::EulerAngle<>{0.3, -0.5, 1.1}, LibXR::EulerAngle<>{-0.7, 0.2, -1.3},
        LibXR::EulerAngle<>{1.2, 0.9, -0.4}})
  {
#define CHECK_RT(ORD)                                                                 \
  TEST_ASSERT(                                                                        \
      eq_eulr(LibXR::RotationMatrix<>(a.ToRotationMatrix##ORD()).ToEulerAngle##ORD(), \
              a) &&                                                                   \
      eq_eulr(LibXR::Quaternion<>(a.ToQuaternion##ORD()).ToEulerAngle##ORD(), a))
    CHECK_RT(ZYX);
    CHECK_RT(ZXY);
    CHECK_RT(YXZ);
    CHECK_RT(XYZ);
    CHECK_RT(XZY);
    CHECK_RT(YZX);
#undef CHECK_RT
  }
}
}  // namespace

void test_transform()
{
  RunTransformConstructionTests();
  RunTransformRotationInteropTests();
  RunTransformEulerOrderTests();
}
