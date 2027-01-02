/**
 * @file test_kinematic.cpp
 * @brief 双关节运动学求解测试 / Two-joint kinematics test.
 */

#include "inertia.hpp"
#include "kinematic.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"
#include "transform.hpp"

namespace
{
LibXR::Inertia<LibXR::DefaultScalar> MakeInertia(double mass)
{
  return LibXR::Inertia<LibXR::DefaultScalar>(mass, 0.1, 0.1, 0.1, 0., 0., 0.);
}
LibXR::Transform<LibXR::DefaultScalar> MakeT(double x, double y, double z)
{
  return LibXR::Transform<LibXR::DefaultScalar>(LibXR::Quaternion(1., 0., 0., 0.),
                                                LibXR::Position(x, y, z));
}
void ResetRoot(LibXR::Kinematic::StartPoint<LibXR::DefaultScalar>& root, double z = 0.)
{
  root.SetPosition(LibXR::Position(0., 0., z));
  root.SetQuaternion(LibXR::Quaternion(1., 0., 0., 0.));
}

void TestTreeCenterOfMass()
{
  using namespace LibXR;
  auto i2 = MakeInertia(2.0), i3 = MakeInertia(3.0), i5 = MakeInertia(5.0),
       i4 = MakeInertia(4.0);
  auto t0 = MakeT(0., 0., 0.), ts = MakeT(0., 0., 0.5), t1 = MakeT(1., 0., 0.),
       th = MakeT(0.5, 0., 0.), t2y = MakeT(0., 2., 0.), t1y = MakeT(0., 1., 0.);

  Kinematic::StartPoint start(i2);
  Kinematic::Object mid(i3);
  Kinematic::EndPoint end(i5), branch(i2);
  ResetRoot(start, 1.);
  Kinematic::Joint j1(Axis<>::Y(), &start, ts, &mid, t1),
      j2(Axis<>::Y(), &mid, t1, &end, th), jb(Axis<>::Y(), &start, t2y, &branch, t1y);
  j1.SetState(0.);
  j2.SetState(0.);
  jb.SetState(0.);
  start.CalcForward();
  start.CalcCenterOfMass();
  TEST_ASSERT(Equal(start.cog.mass, 12.0) && Equal(start.cog.position(0), 15.5 / 12.0) &&
              Equal(start.cog.position(1), 6.0 / 12.0) &&
              Equal(start.cog.position(2), 16.0 / 12.0));

  Inertia zero;
  Kinematic::StartPoint zr(zero);
  Kinematic::Object zm(zero);
  Kinematic::EndPoint zl(i4);
  ResetRoot(zr, 1.);
  Kinematic::Joint zj1(Axis<>::Z(), &zr, t1, &zm, t0),
      zj2(Axis<>::Z(), &zm, t2y, &zl, t0);
  zj1.SetState(0.);
  zj2.SetState(0.);
  zr.CalcForward();
  zr.CalcCenterOfMass();
  TEST_ASSERT(std::isfinite(zr.cog.position(0)) && std::isfinite(zr.cog.position(1)) &&
              std::isfinite(zr.cog.position(2)) && Equal(zr.cog.mass, 4.0) &&
              Equal(zr.cog.position(0), 1.0) && Equal(zr.cog.position(1), 2.0) &&
              Equal(zr.cog.position(2), 1.0));
  zl.param_.inertia = zero;
  zr.CalcCenterOfMass();
  TEST_ASSERT(std::isfinite(zr.cog.position(0)) && std::isfinite(zr.cog.position(1)) &&
              std::isfinite(zr.cog.position(2)) && Equal(zr.cog.mass, 0.0) &&
              Equal(zr.cog.position(2), 1.0));
}

void TestGraphEdgePreservingAssignments()
{
  using namespace LibXR;
  auto i1 = MakeInertia(1.0), i2 = MakeInertia(2.0), i3 = MakeInertia(3.0);
  auto ta = MakeT(1., 0., 0.), tb = MakeT(0., 2., 0.), t0 = MakeT(0., 0., 0.);

  Kinematic::StartPoint root(i1);
  Kinematic::EndPoint ca(i2), cb(i3);
  ResetRoot(root);
  Kinematic::Joint ja(Axis<>::Z(), &root, ta, &ca, t0),
      jb(Axis<>::Z(), &root, tb, &cb, t0);
  ja.SetState(0.);
  jb.SetState(0.);
  root.CalcForward();
  ja = jb;
  size_t visited = 0U;
  root.ForeachJoint(
      [&](Kinematic::Joint<DefaultScalar>*)
      {
        ++visited;
        TEST_ASSERT(visited <= 2U);
        return ErrorCode::OK;
      });
  root.CalcForward();
  root.CalcCenterOfMass();
  TEST_ASSERT(ja.parent == &root && ja.child == &ca && visited == 2U &&
              Equal(root.cog.mass, 6.0) && Equal(root.cog.position(0), 0.0) &&
              Equal(root.cog.position(1), 10.0 / 6.0) &&
              Equal(root.cog.position(2), 0.0));

  Kinematic::StartPoint cr(i1);
  Kinematic::Object cm(i2);
  Kinematic::EndPoint cl(i3);
  ResetRoot(cr);
  Kinematic::Joint j1(Axis<>::Z(), &cr, ta, &cm, t0), j2(Axis<>::Z(), &cm, tb, &cl, t0);
  j1.SetState(0.);
  j2.SetState(0.);
  cr.CalcForward();
  j2 = j1;
  cr.CalcForward();
  cr.CalcCenterOfMass();
  TEST_ASSERT(j2.parent == &cm && j2.child == &cl && Equal(cr.cog.mass, 6.0) &&
              Equal(cr.cog.position(0), (2.0 * 1.0 + 3.0 * 2.0) / 6.0) &&
              Equal(cr.cog.position(1), 0.0));

  Kinematic::Joint detached_j(j1);
  TEST_ASSERT(detached_j.parent == nullptr && detached_j.child == nullptr);
  j2 = std::move(detached_j);
  TEST_ASSERT(j2.parent == &cm && j2.child == &cl);

  Kinematic::Object detached_o(cm);
  size_t dc = 0U;
  detached_o.ForeachJoint(
      [&](Kinematic::Joint<DefaultScalar>*)
      {
        ++dc;
        return ErrorCode::OK;
      });
  TEST_ASSERT(detached_o.parent == nullptr && dc == 0U);
  cm = cr;
  cr.CalcForward();
  cr.CalcCenterOfMass();
  TEST_ASSERT(cm.parent == &j1 && std::isfinite(cr.cog.position(0)) &&
              Equal(cr.cog.mass, 5.0));
}

void TestEndpointIkCacheIsolation()
{
  using namespace LibXR;
  auto i1 = MakeInertia(1.0), i2 = MakeInertia(2.0), i3 = MakeInertia(3.0);
  auto ta = MakeT(1., 0., 0.), t0 = MakeT(0., 0., 0.);
  auto step_ik = [](Kinematic::EndPoint<DefaultScalar>& ep, double x, double y)
  {
    ep.SetTargetPosition(Position(x, y, 0.));
    ep.SetTargetQuaternion(Quaternion(1., 0., 0., 0.));
    TEST_ASSERT(std::isfinite(ep.CalcBackward(0.1, 3, 1e-4, 0.5).norm()));
  };

  Kinematic::StartPoint root2(i1), root1(i1);
  Kinematic::Object mid2(i2);
  Kinematic::EndPoint ep2(i3), ep1(i3);
  ResetRoot(root2);
  ResetRoot(root1);
  Kinematic::Joint j2a(Axis<>::Z(), &root2, ta, &mid2, t0),
      j2b(Axis<>::Z(), &mid2, ta, &ep2, t0), j1a(Axis<>::Z(), &root1, ta, &ep1, t0);
  j2a.SetState(0.);
  j2b.SetState(0.);
  j1a.SetState(0.);
  root2.CalcForward();
  root1.CalcForward();
  step_ik(ep2, 1.5, 0.5);

  ep1 = ep2;
  TEST_ASSERT(ep1.parent == &j1a);
  step_ik(ep1, 0.5, 0.8);
  ep2 = ep1;
  TEST_ASSERT(ep2.parent == &j2b);
  step_ik(ep2, 1.2, 0.9);

  auto attach_and_step = [&](Kinematic::EndPoint<DefaultScalar>& ep, double x, double y)
  {
    TEST_ASSERT(ep.parent == nullptr);
    Kinematic::StartPoint r(i1);
    ResetRoot(r);
    Kinematic::Joint j(Axis<>::Z(), &r, ta, &ep, t0);
    j.SetState(0.);
    r.CalcForward();
    step_ik(ep, x, y);
  };
  Kinematic::EndPoint ep_copy(ep2), ep_moved(std::move(ep2));
  attach_and_step(ep_copy, 0.6, 0.7);
  attach_and_step(ep_moved, 0.8, 0.4);
  ep1 = std::move(ep_moved);
  TEST_ASSERT(ep1.parent == &j1a);
  step_ik(ep1, 0.7, 0.7);
}
void TestEndpointVelocityClamp()
{
  using namespace LibXR;
  auto i1 = MakeInertia(1.0), i2 = MakeInertia(1.0);
  auto t_base = MakeT(0., 0., 0.5), t_link = MakeT(1., 0., 0.), t_ee = MakeT(0.5, 0., 0.);
  Kinematic::StartPoint root(i1);
  Kinematic::Object mid(i2);
  Kinematic::EndPoint ep(i2);
  ResetRoot(root, 0.);
  Kinematic::Joint j1(Axis<>::Y(), &root, t_base, &mid, t_link);
  Kinematic::Joint j2(Axis<>::Y(), &mid, t_link, &ep, t_ee);
  j1.SetState(0.2);
  j2.SetState(0.3);
  root.CalcForward();

  const Position start_pos = ep.runtime_.target.translation;
  const Quaternion start_quat = ep.runtime_.target.rotation;
  const Position far_pos(start_pos(0) + 1.0, start_pos(1), start_pos(2));
  const Eigen::AngleAxis<DefaultScalar> far_rot(1.0, Axis<>::Y());
  const Quaternion far_quat = start_quat * far_rot;

  // Tight linear limit (0.05) with loose angular limit (10.0) over dt=0.1 ->
  // max_pos=0.005
  ep.SetTargetPosition(far_pos);
  ep.SetTargetQuaternion(far_quat);
  ep.SetMaxLineVelocity(0.05);
  ep.SetMaxAngularVelocity(10.0);
  ep.SetErrorWeight(Eigen::Matrix<DefaultScalar, 6, 1>(1, 1, 1, 1, 1, 1));
  const auto err_lin = ep.CalcBackward(0.1, 1, 1e-6, 1.0);
  TEST_ASSERT(std::abs(err_lin.head<3>().norm() - 0.005) < 1e-4 &&
              err_lin.tail<3>().norm() > 0.2);

  // Tight angular limit (0.05) with loose linear limit (10.0) over dt=0.1 ->
  // max_ang=0.005
  root.CalcForward();
  ep.SetTargetPosition(far_pos);
  ep.SetTargetQuaternion(far_quat);
  ep.SetMaxLineVelocity(10.0);
  ep.SetMaxAngularVelocity(0.05);
  const auto err_ang = ep.CalcBackward(0.1, 1, 1e-6, 1.0);
  TEST_ASSERT(err_ang.head<3>().norm() > 0.5 &&
              std::abs(err_ang.tail<3>().norm() - std::sin(0.005 * 0.5)) < 1e-4);
}
}  // namespace

void test_kinematic()
{
  auto ie = MakeInertia(1.0), im = MakeInertia(1.0),
       is = LibXR::Inertia(1000., 100., 100., 100., 0., 0., 0.);
  LibXR::Kinematic::EndPoint ep(ie);
  LibXR::Kinematic::Object mid(im);
  LibXR::Kinematic::StartPoint sp(is);
  ResetRoot(sp, 1.);

  auto t_sp_m = MakeT(0., 0., 0.5), t_m_sp = MakeT(1., 0., 0.),
       t_m_ep = MakeT(1., 0., 0.), t_ep_m = MakeT(0.5, 0., 0.);
  LibXR::Kinematic::Joint jm(LibXR::Axis<>::Y(), &sp, t_sp_m, &mid, t_m_sp);
  LibXR::Kinematic::Joint je(LibXR::Axis<>::Y(), &mid, t_m_ep, &ep, t_ep_m);
  je.SetState(0.);
  jm.SetState(LibXR::PI / 2);

  ep.SetTargetQuaternion(LibXR::Quaternion(0.7071068, 0., -0.7071068, 0.));
  ep.SetTargetPosition(LibXR::Position(0., 0., 4.));
  sp.CalcForward();
  sp.CalcInertia();
  ep.CalcBackward(0, 1000, 0.01, 0.1);

  auto eq = ep.GetQuaternionError();
  TEST_ASSERT(ep.GetPositionError().norm() < 1e-3 && std::abs(eq.x()) < 1e-2 &&
              std::abs(eq.y()) < 1e-2 && std::abs(eq.z()) < 1e-2 &&
              std::abs(eq.w() - 1.0) < 1e-2);

  TestTreeCenterOfMass();
  TestGraphEdgePreservingAssignments();
  TestEndpointIkCacheIsolation();
  TestEndpointVelocityClamp();
}
