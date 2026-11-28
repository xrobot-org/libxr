/**
 * @file test_kinematic.cpp
 * @brief 双关节运动学求解测试 / Two-joint kinematics test.
 *
 * 建立双关节模型并求解目标位姿，检查末端的位置误差和四元数误差。
 * Build a two-joint model, solve for a target pose and check endpoint position and
 * quaternion errors.
 */

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
LibXR::Inertia<LibXR::DefaultScalar> MakeInertia(double mass)
{
  return LibXR::Inertia<LibXR::DefaultScalar>(mass, 0.1, 0.1, 0.1, 0., 0., 0.);
}

LibXR::Transform<LibXR::DefaultScalar> MakeTranslation(double x, double y, double z)
{
  return LibXR::Transform<LibXR::DefaultScalar>(LibXR::Quaternion(1., 0., 0., 0.),
                                                LibXR::Position(x, y, z));
}

void ResetRoot(LibXR::Kinematic::StartPoint<LibXR::DefaultScalar>& root, double z = 0.)
{
  root.SetPosition(LibXR::Position(0., 0., z));
  root.SetQuaternion(LibXR::Quaternion(1., 0., 0., 0.));
}

// 二级串联 + 兄弟分支质心聚合，以及零质量节点/全零质量树质心回归。
void TestTreeCenterOfMass()
{
  using namespace LibXR;

  auto i2 = MakeInertia(2.0);
  auto i3 = MakeInertia(3.0);
  auto i5 = MakeInertia(5.0);
  auto t0 = MakeTranslation(0., 0., 0.);
  auto t_s2j1 = MakeTranslation(0., 0., 0.5);
  auto t_100 = MakeTranslation(1., 0., 0.);
  auto t_050 = MakeTranslation(0.5, 0., 0.);
  auto t_020 = MakeTranslation(0., 2., 0.);
  auto t_010 = MakeTranslation(0., 1., 0.);

  Kinematic::StartPoint start(i2);
  Kinematic::Object mid(i3);
  Kinematic::EndPoint end(i5);
  Kinematic::EndPoint branch(i2);
  ResetRoot(start, 1.);

  Kinematic::Joint j1(Axis<>::Y(), &start, t_s2j1, &mid, t_100);
  Kinematic::Joint j2(Axis<>::Y(), &mid, t_100, &end, t_050);
  Kinematic::Joint jb(Axis<>::Y(), &start, t_020, &branch, t_010);
  j1.SetState(0.);
  j2.SetState(0.);
  jb.SetState(0.);

  start.CalcForward();
  start.CalcCenterOfMass();
  TEST_ASSERT(equal(start.cog.mass, 12.0));
  TEST_ASSERT(equal(start.cog.position(0), 15.5 / 12.0));
  TEST_ASSERT(equal(start.cog.position(1), 6.0 / 12.0));
  TEST_ASSERT(equal(start.cog.position(2), 16.0 / 12.0));

  Inertia zero_inertia;
  auto i4 = MakeInertia(4.0);
  Kinematic::StartPoint z_root(zero_inertia);
  Kinematic::Object z_mid(zero_inertia);
  Kinematic::EndPoint z_leaf(i4);
  ResetRoot(z_root, 1.);

  Kinematic::Joint zj1(Axis<>::Z(), &z_root, t_100, &z_mid, t0);
  Kinematic::Joint zj2(Axis<>::Z(), &z_mid, t_020, &z_leaf, t0);
  zj1.SetState(0.);
  zj2.SetState(0.);

  z_root.CalcForward();
  z_root.CalcCenterOfMass();
  TEST_ASSERT(std::isfinite(z_root.cog.position(0)) &&
              std::isfinite(z_root.cog.position(1)) &&
              std::isfinite(z_root.cog.position(2)));
  TEST_ASSERT(equal(z_root.cog.mass, 4.0));
  TEST_ASSERT(equal(z_root.cog.position(0), 1.0));
  TEST_ASSERT(equal(z_root.cog.position(1), 2.0));
  TEST_ASSERT(equal(z_root.cog.position(2), 1.0));

  z_leaf.param_.inertia = zero_inertia;
  z_root.CalcCenterOfMass();
  TEST_ASSERT(std::isfinite(z_root.cog.position(0)) &&
              std::isfinite(z_root.cog.position(1)) &&
              std::isfinite(z_root.cog.position(2)));
  TEST_ASSERT(equal(z_root.cog.mass, 0.0));
  TEST_ASSERT(equal(z_root.cog.position(2), 1.0));
}

// 兄弟关节、祖先后代链及 Object 拷贝/移动赋值保留原图边且不成环。
void TestGraphEdgePreservingAssignments()
{
  using namespace LibXR;

  auto i1 = MakeInertia(1.0);
  auto i2 = MakeInertia(2.0);
  auto i3 = MakeInertia(3.0);
  auto ta = MakeTranslation(1., 0., 0.);
  auto tb = MakeTranslation(0., 2., 0.);
  auto t0 = MakeTranslation(0., 0., 0.);

  Kinematic::StartPoint root(i1);
  Kinematic::EndPoint child_a(i2);
  Kinematic::EndPoint child_b(i3);
  ResetRoot(root);

  Kinematic::Joint joint_a(Axis<>::Z(), &root, ta, &child_a, t0);
  Kinematic::Joint joint_b(Axis<>::Z(), &root, tb, &child_b, t0);
  joint_a.SetState(0.);
  joint_b.SetState(0.);
  root.CalcForward();

  joint_a = joint_b;
  TEST_ASSERT(joint_a.parent == &root && joint_a.child == &child_a);
  size_t visited = 0U;
  root.ForeachJoint(
      [&](Kinematic::Joint<DefaultScalar>*)
      {
        ++visited;
        TEST_ASSERT(visited <= 2U);
        return ErrorCode::OK;
      });
  TEST_ASSERT(visited == 2U);
  root.CalcForward();
  root.CalcCenterOfMass();
  TEST_ASSERT(equal(root.cog.mass, 6.0));
  TEST_ASSERT(equal(root.cog.position(0), 0.0));
  TEST_ASSERT(equal(root.cog.position(1), 10.0 / 6.0));
  TEST_ASSERT(equal(root.cog.position(2), 0.0));

  Kinematic::StartPoint c_root(i1);
  Kinematic::Object c_mid(i2);
  Kinematic::EndPoint c_leaf(i3);
  ResetRoot(c_root);

  Kinematic::Joint j1(Axis<>::Z(), &c_root, ta, &c_mid, t0);
  Kinematic::Joint j2(Axis<>::Z(), &c_mid, tb, &c_leaf, t0);
  j1.SetState(0.);
  j2.SetState(0.);
  c_root.CalcForward();

  j2 = j1;
  TEST_ASSERT(j2.parent == &c_mid && j2.child == &c_leaf);
  c_root.CalcForward();
  c_root.CalcCenterOfMass();
  TEST_ASSERT(equal(c_root.cog.mass, 6.0));
  TEST_ASSERT(equal(c_root.cog.position(0), (2.0 * 1.0 + 3.0 * 2.0) / 6.0));
  TEST_ASSERT(equal(c_root.cog.position(1), 0.0));

  Kinematic::Joint detached_j(j1);
  TEST_ASSERT(detached_j.parent == nullptr && detached_j.child == nullptr);
  j2 = std::move(detached_j);
  TEST_ASSERT(j2.parent == &c_mid && j2.child == &c_leaf);

  Kinematic::Object detached_o(c_mid);
  TEST_ASSERT(detached_o.parent == nullptr);
  size_t detached_children = 0U;
  detached_o.ForeachJoint(
      [&](Kinematic::Joint<DefaultScalar>*)
      {
        ++detached_children;
        return ErrorCode::OK;
      });
  TEST_ASSERT(detached_children == 0U);

  c_mid = c_root;
  TEST_ASSERT(c_mid.parent == &j1);
  c_root.CalcForward();
  c_root.CalcCenterOfMass();
  TEST_ASSERT(std::isfinite(c_root.cog.position(0)));
  TEST_ASSERT(equal(c_root.cog.mass, 5.0));
}

// 不同关节数 EndPoint 之间的拷贝/移动构造与赋值不得跨拓扑共享或错用 IK 缓存
// （isfinite 仅验证未解引用空指针/未产生 NaN，不代表 IK 求解收敛精度）。
void TestEndpointIkCacheIsolation()
{
  using namespace LibXR;

  auto i1 = MakeInertia(1.0);
  auto i2 = MakeInertia(2.0);
  auto i3 = MakeInertia(3.0);
  auto ta = MakeTranslation(1., 0., 0.);
  auto t0 = MakeTranslation(0., 0., 0.);
  auto run_ik_step = [](Kinematic::EndPoint<DefaultScalar>& ep, double x, double y)
  {
    ep.SetTargetPosition(Position(x, y, 0.));
    ep.SetTargetQuaternion(Quaternion(1., 0., 0., 0.));
    auto err = ep.CalcBackward(0.1, 3, 1e-4, 0.5);
    TEST_ASSERT(std::isfinite(err.norm()));
  };

  Kinematic::StartPoint root2(i1);
  Kinematic::Object mid2(i2);
  Kinematic::EndPoint ep2(i3);
  ResetRoot(root2);
  Kinematic::Joint j2a(Axis<>::Z(), &root2, ta, &mid2, t0);
  Kinematic::Joint j2b(Axis<>::Z(), &mid2, ta, &ep2, t0);
  j2a.SetState(0.);
  j2b.SetState(0.);
  root2.CalcForward();
  run_ik_step(ep2, 1.5, 0.5);

  Kinematic::StartPoint root1(i1);
  Kinematic::EndPoint ep1(i3);
  ResetRoot(root1);
  Kinematic::Joint j1a(Axis<>::Z(), &root1, ta, &ep1, t0);
  j1a.SetState(0.);
  root1.CalcForward();

  // 2 关节 -> 1 关节，再反向 1 关节 -> 2 关节赋值。
  ep1 = ep2;
  TEST_ASSERT(ep1.parent == &j1a);
  run_ik_step(ep1, 0.5, 0.8);

  ep2 = ep1;
  TEST_ASSERT(ep2.parent == &j2b);
  run_ik_step(ep2, 1.2, 0.9);

  // 脱离拓扑拷贝/移动构造后挂接到新的单关节链，再移动赋值回 ep1。
  auto attach_single_and_step =
      [&](Kinematic::EndPoint<DefaultScalar>& ep, double x, double y)
  {
    TEST_ASSERT(ep.parent == nullptr);
    Kinematic::StartPoint r(i1);
    ResetRoot(r);
    Kinematic::Joint j(Axis<>::Z(), &r, ta, &ep, t0);
    j.SetState(0.);
    r.CalcForward();
    run_ik_step(ep, x, y);
  };

  Kinematic::EndPoint ep_copy(ep2);
  attach_single_and_step(ep_copy, 0.6, 0.7);

  Kinematic::EndPoint ep_moved(std::move(ep2));
  attach_single_and_step(ep_moved, 0.8, 0.4);

  ep1 = std::move(ep_moved);
  TEST_ASSERT(ep1.parent == &j1a);
  run_ik_step(ep1, 0.7, 0.7);
}
}  // namespace

void test_kinematic()
{
  LibXR::Inertia inertia_endpoint(1.0, 0.1, 0.1, 0.1, 0., 0., 0.);
  LibXR::Inertia inertia_midpoint(1.0, 0.1, 0.1, 0.1, 0., 0., 0.);
  LibXR::Inertia inertia_startpoint(1000., 100., 100., 100., 0., 0., 0.);

  LibXR::Position pos_startpoint(0., 0., 1.);
  LibXR::Quaternion quat_startpoint = LibXR::EulerAngle(0., 0., 0.).ToQuaternion();

  LibXR::Position pos_startpoint2joint(0., 0.0, 0.5);
  LibXR::Position pos_joint2midpoint(1.0, 0.0, 0.0);
  LibXR::Position pos_midpoint2joint(1.0, 0.0, 0.0);
  LibXR::Position pos_joint2endpoint(0.5, 0.0, 0.0);

  LibXR::Quaternion quat_startpoint2joint(1., 0., 0., 0.);
  LibXR::Quaternion quat_joint2midpoint(1., 0., 0., 0.);
  LibXR::Quaternion quat_midpoint2joint(1., 0., 0., 0.);
  LibXR::Quaternion quat_joint2endpoint(1., 0., 0., 0.);

  LibXR::Transform t_startpoint2joint(quat_startpoint2joint, pos_startpoint2joint);
  LibXR::Transform t_joint2midpoint(quat_joint2midpoint, pos_joint2midpoint);
  LibXR::Transform t_midpoint2joint(quat_midpoint2joint, pos_midpoint2joint);
  LibXR::Transform t_joint2endpoint(quat_joint2endpoint, pos_joint2endpoint);

  LibXR::Kinematic::EndPoint object_endpoint(inertia_endpoint);
  LibXR::Kinematic::Object object_midpoint(inertia_midpoint);
  LibXR::Kinematic::StartPoint object_startpoint(inertia_startpoint);

  object_startpoint.SetPosition(pos_startpoint);
  object_startpoint.SetQuaternion(quat_startpoint);

  LibXR::Kinematic::Joint joint_midpoint(LibXR::Axis<>::Y(), &object_startpoint,
                                         t_startpoint2joint, &object_midpoint,
                                         t_joint2midpoint);

  LibXR::Kinematic::Joint joint_endpoint(LibXR::Axis<>::Y(), &object_midpoint,
                                         t_midpoint2joint, &object_endpoint,
                                         t_joint2endpoint);

  joint_endpoint.SetState(0.);
  joint_midpoint.SetState(LibXR::PI / 2);

  LibXR::Quaternion target_quat(0.7071068, 0., -0.7071068, 0.);
  LibXR::Position target_pos(0., 0., 4.);

  object_endpoint.SetTargetQuaternion(target_quat);
  object_endpoint.SetTargetPosition(target_pos);

  object_startpoint.CalcForward();
  object_startpoint.CalcInertia();

  object_endpoint.CalcBackward(0, 1000, 0.01, 0.1);

  auto error_pos = object_endpoint.GetPositionError();
  auto error_quat = object_endpoint.GetQuaternionError();

  TEST_ASSERT(error_pos.norm() < 1e-3);
  TEST_ASSERT(std::abs(error_quat.x()) < 1e-2 && std::abs(error_quat.y()) < 1e-2 &&
              std::abs(error_quat.z()) < 1e-2 && std::abs(error_quat.w() - 1.0) < 1e-2);

  TestTreeCenterOfMass();
  TestGraphEdgePreservingAssignments();
  TestEndpointIkCacheIsolation();
}
