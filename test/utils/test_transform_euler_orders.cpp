/**
 * @file test_transform_euler_orders.cpp
 * @brief 六种欧拉角顺序转换测试 / Conversion tests for all six Euler angle orders.
 */

#include "test_assert.hpp"
#include "transform_test_common.hpp"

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
