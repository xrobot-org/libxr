#include "async_request.hpp"

#include <atomic>

#include "read_port.hpp"

namespace LibXR
{
namespace
{
// 外部取消域分发函数，避免 src/core 反向依赖 src/driver。
// External cancel-domain handler keeping src/core free of src/driver includes.
using ExternalCancelFun = void (*)(void*, uint32_t, CancelReason, bool) noexcept;
constinit std::atomic<ExternalCancelFun> external_cancel_fun{nullptr};
}  // namespace

void AsyncRequest::RegisterExternalCancel(CancelBackendFun fun) noexcept
{
  external_cancel_fun.store(fun, std::memory_order_release);
}

void AsyncRequest::Cancel(CancelReason reason, bool in_isr) const noexcept
{
  if (target_ == nullptr)
  {
    return;
  }
  const uint32_t gen = word_ & GEN_MASK;
  if (gen == 0U)
  {
    return;
  }
  const Kind kind = static_cast<Kind>(word_ >> KIND_SHIFT);
  switch (kind)
  {
    case Kind::READ_PORT:
      static_cast<ReadPort*>(target_)->CancelByGen(gen, reason, in_isr);
      return;
    case Kind::EXTERNAL:
    {
      const CancelBackendFun fun = external_cancel_fun.load(std::memory_order_acquire);
      if (fun != nullptr)
      {
        fun(target_, gen, reason, in_isr);
      }
      return;
    }
  }
}

}  // namespace LibXR
