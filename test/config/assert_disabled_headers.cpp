/**
 * @file assert_disabled_headers.cpp
 * @brief 公共头文件在产品断言关闭时的编译检查。 /
 * Compile check for public headers with product assertions disabled.
 *
 * 实例化对象池和共享 Topic，供严格告警构建检查未使用变量等问题。
 * Instantiates pools and shared topics for strict warning checks.
 */

#include "cdc_to_uart.hpp"
#include "ekf.hpp"
#include "libxr.hpp"
#include "linux_shared_topic.hpp"
#include "object_pool.hpp"

#if defined(LIBXR_DEV_ASSERT_BUILD) || defined(LIBXR_DEBUG_BUILD)
#error "This target checks public headers with product assertions disabled."
#endif

template <typename Pool>
void ExercisePool()
{
  Pool pool(4);
  typename Pool::Handle handle;
  (void)pool.Acquire(handle);
  typename Pool::Handle moved = std::move(handle);
  typename Pool::ConstHandle reader = std::move(moved);
  typename Pool::ConstHandle reader_copy(reader);
  reader = reader_copy;
  reader.Reset();
  reader_copy.Reset();
  handle.Reset();
}

void TestAssertDisabledHeaders()
{
  ExercisePool<LibXR::ObjectPool<uint32_t>>();

  using Filter = LibXR::EKF<2, double>;
  const Filter::StateVector x0 = Filter::StateVector::Zero();
  const Filter::StateCovariance p0 = Filter::StateCovariance::Identity();
  const Filter::TransitionMatrix f_mat = Filter::TransitionMatrix::Identity();
  const Filter::MeasVector<1> z = Filter::MeasVector<1>::Zero();
  const Filter::ObservationMatrix<1> h_mat = Filter::ObservationMatrix<1>::Constant(1.0);
  const Filter::MeasCovariance<1> r_mat = Filter::MeasCovariance<1>::Identity();

  Filter ekf(x0, p0);
  (void)ekf.Predict(f_mat, p0);
  (void)ekf.Update(z, h_mat, r_mat);
  (void)ekf.Reset(x0, p0);
  (void)ekf.GetState();
  (void)ekf.GetCovariance();
}

template class LibXR::LinuxSharedTopic<uint32_t>;
