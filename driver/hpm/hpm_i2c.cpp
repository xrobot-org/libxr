#include "hpm_i2c.hpp"

#include <cstdint>
#include <cstring>

#include "libxr_mem.hpp"
#include "timebase.hpp"

using namespace LibXR;

namespace
{

constexpr uint16_t SHARED_MAX_7_BIT_ADDRESS = 0x7FU;
constexpr uint16_t SHARED_MAX_10_BIT_ADDRESS = 0x3FFU;

uint16_t ResolveHpmI2cMaxSlaveAddress(HPMI2C::AddressMode mode)
{
  return mode == HPMI2C::AddressMode::ADDR_10BIT ? SHARED_MAX_10_BIT_ADDRESS
                                                 : SHARED_MAX_7_BIT_ADDRESS;
}

ErrorCode ValidateHpmI2cSlaveAddress(HPMI2C::AddressMode mode, uint16_t slave_addr)
{
  return (slave_addr <= ResolveHpmI2cMaxSlaveAddress(mode)) ? ErrorCode::OK
                                                            : ErrorCode::ARG_ERR;
}

}  // namespace

uint16_t HPMI2C::GetMaxSlaveAddress(AddressMode mode)
{
  return ResolveHpmI2cMaxSlaveAddress(mode);
}

ErrorCode HPMI2C::ValidateSlaveAddress(uint16_t slave_addr) const
{
  return ValidateHpmI2cSlaveAddress(address_mode_, slave_addr);
}

ErrorCode HPMI2C::SetWaitPolicy(WaitPolicy policy)
{
  if (policy.addr_hit_timeout_us == 0U || policy.stop_timeout_us == 0U ||
      policy.bus_idle_timeout_us == 0U || policy.transfer_timeout_us == 0U)
  {
    return ErrorCode::ARG_ERR;
  }

  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }

  wait_policy_ = policy;
  return ErrorCode::OK;
}

#if LIBXR_HPM_I2C_SUPPORTED

#if __has_include("hpm_interrupt.h")
#include "hpm_interrupt.h"
#define LIBXR_HPM_I2C_HAS_INTERRUPT 1
#else
#define LIBXR_HPM_I2C_HAS_INTERRUPT 0
#endif

#if __has_include("hpm_l1c_drv.h")
#include "hpm_l1c_drv.h"
#define LIBXR_HPM_I2C_HAS_L1C 1
#else
#define LIBXR_HPM_I2C_HAS_L1C 0
#endif

#if defined(__GNUC__) || defined(__clang__)
/**
 * @brief 可选等待放松钩子，工程可提供强定义以在 I2C 忙等路径中让出 CPU /
 * Optional wait relaxation hook; projects may provide a strong definition to yield
 * CPU time inside I2C busy-wait paths.
 */
extern "C" void libxr_hpm_i2c_wait_relax_hook(void) __attribute__((weak));
#define LIBXR_HPM_I2C_HAS_WAIT_RELAX_HOOK 1
#else
#define LIBXR_HPM_I2C_HAS_WAIT_RELAX_HOOK 0
#endif

#include "hpm_i2c_platform.hpp"

namespace
{

// Core blocking flags and timeout policy shared by polling and async setup paths.
constexpr uint16_t I2C_FLAG_READ = I2C_RD;
constexpr uint16_t I2C_FLAG_ADDR_10_BIT = I2C_ADDR_10BIT;
constexpr uint16_t I2C_FLAG_NO_START = I2C_NO_START;
constexpr uint16_t I2C_FLAG_NO_ADDRESS = I2C_NO_ADDRESS;
constexpr uint16_t I2C_FLAG_NO_STOP = I2C_NO_STOP;
constexpr uint16_t I2C_FLAG_WRITE_CHECK_ACK = I2C_WRITE_CHECK_ACK;
constexpr uint32_t MIN_ASYNC_TIMEOUT_MS = 20U;

uint32_t ComputeAsyncTimeoutMs(uint32_t wire_bytes, uint32_t scl_hz)
{
  const uint64_t rate = (scl_hz == 0U) ? 100000ULL : static_cast<uint64_t>(scl_hz);
  const uint64_t transfer_ms =
      (9000ULL * static_cast<uint64_t>(wire_bytes) + rate - 1ULL) / rate;
  const uint64_t total_ms = transfer_ms + static_cast<uint64_t>(MIN_ASYNC_TIMEOUT_MS);
  return static_cast<uint32_t>(
      total_ms > static_cast<uint64_t>(DriverAsyncCondition::MAX_WAIT_MS)
          ? DriverAsyncCondition::MAX_WAIT_MS
          : total_ms);
}

uint32_t ReadNowMs()
{
  return Timebase::IsReady() ? static_cast<uint32_t>(Timebase::GetMilliseconds()) : 0U;
}

// DMA manager state and ISR instance slots stay in this TU to avoid build-system
// churn; platform resource resolution lives in hpm_i2c_platform.hpp.
static_assert(sizeof(uintptr_t) <= sizeof(uint32_t),
              "HPM I2C DMA helper assumes a 32-bit address space.");

uint32_t ToHpmI2cDmaAddress(const volatile void* addr)
{
  return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(addr));
}

#if defined(HPM_I2C7)
constexpr size_t HPM_I2C_INSTANCE_COUNT = 8U;
#elif defined(HPM_I2C6)
constexpr size_t HPM_I2C_INSTANCE_COUNT = 7U;
#elif defined(HPM_I2C5)
constexpr size_t HPM_I2C_INSTANCE_COUNT = 6U;
#elif defined(HPM_I2C4)
constexpr size_t HPM_I2C_INSTANCE_COUNT = 5U;
#else
constexpr size_t HPM_I2C_INSTANCE_COUNT = 4U;
#endif
HPMI2C* hpm_i2c_instance_map[HPM_I2C_INSTANCE_COUNT] = {};

using HPMI2CPlatform::INVALID_DMA_SOURCE;
using HPMI2CPlatform::ResolveI2cDmaSource;
using HPMI2CPlatform::ResolveI2cIndex;
using HPMI2CPlatform::ResolveI2cIrq;

class HPMI2CIrqGuard
{
 public:
  HPMI2CIrqGuard()
#if LIBXR_HPM_I2C_HAS_INTERRUPT
      : irq_state_(disable_global_irq(CSR_MSTATUS_MIE_MASK) & CSR_MSTATUS_MIE_MASK)
  {
    std::atomic_signal_fence(std::memory_order_acq_rel);
  }
#else
      : irq_state_(0U)
  {
  }
#endif

  ~HPMI2CIrqGuard()
  {
#if LIBXR_HPM_I2C_HAS_INTERRUPT
    std::atomic_signal_fence(std::memory_order_acq_rel);
    restore_global_irq(irq_state_);
#else
    (void)irq_state_;
#endif
  }

  HPMI2CIrqGuard(const HPMI2CIrqGuard&) = delete;
  HPMI2CIrqGuard& operator=(const HPMI2CIrqGuard&) = delete;

 private:
  uint32_t irq_state_;
};

uint32_t GetPlicIrqPriority(uint32_t irq)
{
#if defined(HPM_PLIC)
  constexpr size_t PLIC_PRIORITY_COUNT =
      sizeof(HPM_PLIC->PRIORITY) / sizeof(HPM_PLIC->PRIORITY[0]);
  if (irq >= 1U && static_cast<size_t>(irq - 1U) < PLIC_PRIORITY_COUNT)
  {
    return HPM_PLIC->PRIORITY[irq - 1U];
  }
#else
  UNUSED(irq);
#endif
  return 0U;
}

#if LIBXR_HPM_I2C_HAS_L1C
static bool ResolveDCacheRange(const void* addr, uint32_t size, uint32_t& start,
                               uint32_t& aligned_size)
{
  if (addr == nullptr || size == 0U)
  {
    start = 0U;
    aligned_size = 0U;
    return false;
  }

  const uint64_t line_size = HPM_L1C_CACHELINE_SIZE;
  const uint64_t address = ToHpmI2cDmaAddress(addr);
  const uint64_t end = address + static_cast<uint64_t>(size);
  constexpr uint64_t ADDRESS_SPACE_SIZE = static_cast<uint64_t>(UINT32_MAX) + 1ULL;
  if (end > ADDRESS_SPACE_SIZE)
  {
    start = 0U;
    aligned_size = 0U;
    return false;
  }

  const uint64_t aligned_start = address - (address % line_size);
  const uint64_t aligned_end = ((end + line_size - 1U) / line_size) * line_size;
  const uint64_t range_size = aligned_end - aligned_start;
  if (aligned_end > ADDRESS_SPACE_SIZE || range_size > UINT32_MAX)
  {
    start = 0U;
    aligned_size = 0U;
    return false;
  }

  start = static_cast<uint32_t>(aligned_start);
  aligned_size = static_cast<uint32_t>(range_size);
  return aligned_size > 0U;
}

static void RunDCacheCctlRange(uint8_t cmd, const void* addr, uint32_t size)
{
  if (addr == nullptr || size == 0U || !l1c_dc_is_enabled())
  {
    return;
  }

  uint32_t start = 0U;
  uint32_t aligned_size = 0U;
  if (!ResolveDCacheRange(addr, size, start, aligned_size))
  {
    return;
  }

  std::atomic_signal_fence(std::memory_order_seq_cst);
  // Save and restore CSR_MCCTLBEGINADDR per cache line inside an IRQ guard because
  // hpm_sdk's default l1c_dc_* loops are non-reentrant across ISR preemption.
  for (uint32_t cur = start, remaining = aligned_size; remaining > 0U;
       cur += HPM_L1C_CACHELINE_SIZE, remaining -= HPM_L1C_CACHELINE_SIZE)
  {
    HPMI2CIrqGuard irq_guard;
    const uint32_t saved_cctl = l1c_cctl_get_address();
    l1c_cctl_address(cur);
    l1c_cctl_cmd(cmd);
    l1c_cctl_address(saved_cctl);
  }
  std::atomic_signal_fence(std::memory_order_seq_cst);
}
#endif

static void FlushDCacheIfNeeded(const void* addr, uint32_t size)
{
#if LIBXR_HPM_I2C_HAS_L1C
  RunDCacheCctlRange(static_cast<uint8_t>(HPM_L1C_CCTL_CMD_L1D_VA_WB), addr, size);
#else
  UNUSED(addr);
  UNUSED(size);
#endif
}

static void InvalidateDCacheIfNeeded(const void* addr, uint32_t size)
{
#if LIBXR_HPM_I2C_HAS_L1C
  RunDCacheCctlRange(static_cast<uint8_t>(HPM_L1C_CCTL_CMD_L1D_VA_INVAL), addr, size);
#else
  UNUSED(addr);
  UNUSED(size);
#endif
}

void I2cWaitRelax()
{
#if LIBXR_HPM_I2C_HAS_WAIT_RELAX_HOOK
  if (libxr_hpm_i2c_wait_relax_hook != nullptr)
  {
    libxr_hpm_i2c_wait_relax_hook();
    return;
  }
#endif
  __asm volatile("nop");
}

uint32_t GetI2cWaitTicksPerUs()
{
  static uint32_t ticks_per_us = 0U;
  if (ticks_per_us == 0U)
  {
    ticks_per_us = clock_get_core_clock_ticks_per_us();
  }
  return ticks_per_us;
}

uint64_t GetI2cWaitTimeoutTicks(uint64_t timeout_us)
{
  const uint64_t ticks_per_us = GetI2cWaitTicksPerUs();
  if (ticks_per_us != 0U && timeout_us > (UINT64_MAX / ticks_per_us))
  {
    return UINT64_MAX;
  }
  return ticks_per_us * timeout_us;
}

uint64_t GetI2cWaitCycle() { return hpm_csr_get_core_cycle(); }

template <typename Predicate>
bool WaitUntil(const Predicate& predicate, uint64_t timeout_us)
{
  const uint64_t start = GetI2cWaitCycle();
  const uint64_t timeout_ticks = GetI2cWaitTimeoutTicks(timeout_us);
  while (!predicate())
  {
    if ((GetI2cWaitCycle() - start) > timeout_ticks)
    {
      return false;
    }
    I2cWaitRelax();
  }
  return true;
}

bool WaitForBusIdle(I2C_Type* i2c, uint64_t timeout_us)
{
  return WaitUntil([i2c]()
                   { return (i2c_get_status(i2c) & I2C_STATUS_BUSBUSY_MASK) == 0U; },
                   timeout_us);
}

void IssueStopAndWait(I2C_Type* i2c, const HPMI2C::WaitPolicy& policy)
{
  if (i2c == nullptr)
  {
    return;
  }

  i2c_clear_status(i2c, I2C_STATUS_CMPL_MASK);
  i2c->CTRL = I2C_CTRL_PHASE_STOP_MASK;
  i2c_master_issue_data_transmission(i2c);
  (void)WaitUntil(
      [i2c]()
      {
        const uint32_t status = i2c_get_status(i2c);
        return ((status & I2C_STATUS_CMPL_MASK) != 0U) ||
               ((status & I2C_STATUS_BUSBUSY_MASK) == 0U);
      },
      policy.stop_timeout_us);
  i2c_clear_status(
      i2c, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK | I2C_STATUS_BYTETRANS_MASK);
  i2c_clear_fifo(i2c);
}

hpm_stat_t DoManualTransferWithFlagsImpl(I2C_Type* i2c, uint16_t slave_addr, RawData data,
                                         uint16_t flags, const HPMI2C::WaitPolicy& policy)
{
  if (i2c == nullptr || data.addr_ == nullptr || data.size_ == 0U)
  {
    return status_invalid_argument;
  }

  i2c_enable_10bit_address_mode(i2c, (flags & I2C_ADDR_10BIT) != 0U);
  i2c_clear_status(
      i2c, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK | I2C_STATUS_BYTETRANS_MASK);
  i2c_clear_fifo(i2c);
  i2c_master_set_slave_address(i2c, slave_addr);

  if ((flags & I2C_RD) != 0U)
  {
    i2c_set_direction(i2c, I2C_DIR_MASTER_READ);
  }
  else
  {
    i2c_set_direction(i2c, I2C_DIR_MASTER_WRITE);
  }

  if ((flags & I2C_NO_START) != 0U)
  {
    i2c_master_disable_start_phase(i2c);
  }
  else
  {
    i2c_master_enable_start_phase(i2c);
  }

  if ((flags & I2C_NO_ADDRESS) != 0U)
  {
    i2c_master_disable_addr_phase(i2c);
  }
  else
  {
    i2c_master_enable_addr_phase(i2c);
  }

  if ((flags & I2C_NO_STOP) != 0U)
  {
    i2c_master_disable_stop_phase(i2c);
  }
  else
  {
    i2c_master_enable_stop_phase(i2c);
  }

  i2c_master_enable_data_phase(i2c);
  i2c_set_data_count(i2c, static_cast<uint32_t>(data.size_));
  const uint32_t saved_inten = i2c->INTEN;
  i2c->INTEN = saved_inten | I2C_EVENT_BYTE_RECEIVED;
  i2c_master_issue_data_transmission(i2c);

  hpm_stat_t raw_status = status_success;
  auto* bytes = static_cast<uint8_t*>(data.addr_);
  uint32_t left = static_cast<uint32_t>(data.size_);

  if ((flags & I2C_NO_ADDRESS) == 0U)
  {
    const bool addr_hit = WaitUntil(
        [i2c]() { return (i2c_get_status(i2c) & I2C_STATUS_ADDRHIT_MASK) != 0U; },
        policy.addr_hit_timeout_us);
    if (!addr_hit)
    {
      raw_status = status_i2c_no_addr_hit;
    }
    else
    {
      i2c_clear_status(i2c, I2C_STATUS_ADDRHIT_MASK);
    }
  }

  if (raw_status == status_success && (flags & I2C_RD) != 0U)
  {
    while (left > 0U)
    {
      const bool ready = WaitUntil(
          [i2c]() { return (i2c_get_status(i2c) & I2C_STATUS_FIFOEMPTY_MASK) == 0U; },
          policy.transfer_timeout_us);
      if (!ready)
      {
        raw_status = status_timeout;
        break;
      }

      *(bytes++) = i2c_read_byte(i2c);
      left--;
      if (left == 0U)
      {
        i2c_respond_Nack(i2c);
      }
      else if ((flags & I2C_NO_READ_ACK) == 0U)
      {
        i2c_respond_ack(i2c);
      }
    }
  }
  else if (raw_status == status_success)
  {
    while (left > 0U)
    {
      if ((flags & I2C_WRITE_CHECK_ACK) != 0U)
      {
        i2c_write_byte(i2c, *(bytes++));
        left--;

        const bool ready = WaitUntil(
            [i2c]() { return (i2c_get_status(i2c) & I2C_STATUS_BYTETRANS_MASK) != 0U; },
            policy.transfer_timeout_us);
        if (!ready)
        {
          raw_status = status_timeout;
          break;
        }

        const uint32_t status = i2c_get_status(i2c);
        i2c_clear_status(i2c, I2C_STATUS_BYTETRANS_MASK);
        if (!I2C_STATUS_ACK_GET(status))
        {
          raw_status = status_i2c_no_ack;
          break;
        }
      }
      else
      {
        const bool ready = WaitUntil(
            [i2c]() { return (i2c_get_status(i2c) & I2C_STATUS_FIFOFULL_MASK) == 0U; },
            policy.transfer_timeout_us);
        if (!ready)
        {
          raw_status = status_timeout;
          break;
        }

        i2c_write_byte(i2c, *(bytes++));
        left--;
      }
    }
  }

  if (raw_status == status_success)
  {
    const bool complete =
        WaitUntil([i2c]() { return (i2c_get_status(i2c) & I2C_STATUS_CMPL_MASK) != 0U; },
                  policy.transfer_timeout_us);
    if (!complete)
    {
      raw_status = status_timeout;
    }
    else
    {
      i2c_clear_status(i2c, I2C_STATUS_CMPL_MASK);
      if (i2c_get_data_count(i2c) != 0U)
      {
        raw_status = status_i2c_transmit_not_completed;
      }
    }
  }

  if (raw_status != status_success)
  {
    IssueStopAndWait(i2c, policy);
    i2c_clear_status(
        i2c, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK | I2C_STATUS_BYTETRANS_MASK);
    i2c_master_disable_data_phase(i2c);
    i2c_master_disable_addr_phase(i2c);
    i2c_master_disable_start_phase(i2c);
    i2c_master_disable_stop_phase(i2c);
  }

  i2c->INTEN = saved_inten;
  return raw_status;
}

}  // namespace

#if LIBXR_HPM_I2C_HAS_INTERRUPT
extern "C" void libxr_hpm_i2c_process_interrupt(I2C_Type* ptr)
{
  const int32_t index = ResolveI2cIndex(ptr);
  if (index < 0 || static_cast<size_t>(index) >= HPM_I2C_INSTANCE_COUNT)
  {
    return;
  }

  HPMI2C* instance = nullptr;
  {
    HPMI2CIrqGuard irq_guard;
    instance = hpm_i2c_instance_map[index];
  }
  if (instance != nullptr)
  {
    instance->HandleAsyncInterrupt(true);
  }
}

#if defined(IRQn_I2C0) && defined(HPM_I2C0)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C0, libxr_hpm_i2c0_isr)
void libxr_hpm_i2c0_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C0); }
#endif
#if defined(IRQn_I2C1) && defined(HPM_I2C1)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C1, libxr_hpm_i2c1_isr)
void libxr_hpm_i2c1_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C1); }
#endif
#if defined(IRQn_I2C2) && defined(HPM_I2C2)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C2, libxr_hpm_i2c2_isr)
void libxr_hpm_i2c2_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C2); }
#endif
#if defined(IRQn_I2C3) && defined(HPM_I2C3)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C3, libxr_hpm_i2c3_isr)
void libxr_hpm_i2c3_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C3); }
#endif
#if defined(IRQn_I2C4) && defined(HPM_I2C4)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C4, libxr_hpm_i2c4_isr)
void libxr_hpm_i2c4_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C4); }
#endif
#if defined(IRQn_I2C5) && defined(HPM_I2C5)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C5, libxr_hpm_i2c5_isr)
void libxr_hpm_i2c5_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C5); }
#endif
#if defined(IRQn_I2C6) && defined(HPM_I2C6)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C6, libxr_hpm_i2c6_isr)
void libxr_hpm_i2c6_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C6); }
#endif
#if defined(IRQn_I2C7) && defined(HPM_I2C7)
SDK_DECLARE_EXT_ISR_M(IRQn_I2C7, libxr_hpm_i2c7_isr)
void libxr_hpm_i2c7_isr(void) { libxr_hpm_i2c_process_interrupt(HPM_I2C7); }
#endif
#else
extern "C" void libxr_hpm_i2c_process_interrupt(I2C_Type* ptr) { UNUSED(ptr); }
#endif

HPMI2C::HPMI2C(I2C_Type* i2c, clock_name_t clock, RawData dma_buff,
               I2C::Configuration config, uint32_t irq_priority, bool enable_dma)
    : i2c_(i2c),
      clock_(clock),
      irq_priority_(irq_priority),
      current_config_(config),
      async_timeout_cond_(OnTimeoutCheck, OnTimeoutDone, this),
      dma_enabled_(enable_dma),
      dma_buff_(dma_buff)
{
  REQUIRE(i2c_ != nullptr);
  REQUIRE(irq_priority_ >= 1U);
#if defined(HPM_PLIC) && defined(PLIC_INFO_MAX_PRIORITY_GET)
  REQUIRE(irq_priority_ <= PLIC_INFO_MAX_PRIORITY_GET(HPM_PLIC->INFO));
#endif
  if (dma_enabled_)
  {
    ASSERT(dma_buff_.addr_ != nullptr && dma_buff_.size_ > 0U);
#if LIBXR_HPM_I2C_HAS_L1C
    ASSERT((ToHpmI2cDmaAddress(dma_buff_.addr_) % HPM_L1C_CACHELINE_SIZE) == 0U);
    ASSERT((dma_buff_.size_ % HPM_L1C_CACHELINE_SIZE) == 0U);
#endif
  }

  // Shared dma_mgr init must run in thread context, before any async request.
  if (dma_enabled_)
  {
    HPMDmaManager::EnsureInitialized();
  }

  clock_add_to_group(clock_, 0);
  source_clock_hz_ = clock_get_frequency(clock_);

  REQUIRE(source_clock_hz_ != 0);
  const ErrorCode ans = SetConfig(config);
  REQUIRE(ans == ErrorCode::OK);
  if (dma_enabled_)
  {
    (void)EnsureAsyncDmaReady();
  }
  (void)EnsureAsyncI2cIrqRegistered();
}

ErrorCode HPMI2C::SetAddressMode(AddressMode mode)
{
  if (i2c_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  if (address_mode_ == mode && configured_)
  {
    return ErrorCode::OK;
  }

  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }
  DisableAsyncI2cIrq();
  StopAsyncDma();
  IssueStopAndWait(i2c_, wait_policy_);
  (void)WaitForBusIdle(i2c_, wait_policy_.bus_idle_timeout_us);

  const AddressMode previous_mode = address_mode_;
  address_mode_ = mode;
  const ErrorCode ans = ApplyConfig(current_config_);
  (void)WaitForBusIdle(i2c_, wait_policy_.bus_idle_timeout_us);
  if (ans != ErrorCode::OK)
  {
    address_mode_ = previous_mode;
    if (configured_)
    {
      (void)ApplyConfig(current_config_);
    }
  }
  return ans;
}

ErrorCode HPMI2C::ConvertStatus(hpm_stat_t status)
{
  switch (status)
  {
    case status_success:
      return ErrorCode::OK;
    case status_timeout:
      return ErrorCode::TIMEOUT;
    case status_invalid_argument:
      return ErrorCode::ARG_ERR;
    case status_i2c_bus_busy:
      return ErrorCode::BUSY;
    case status_i2c_not_supported:
      return ErrorCode::NOT_SUPPORT;
    case status_i2c_no_ack:
    case status_i2c_no_addr_hit:
      return ErrorCode::NO_RESPONSE;
    case status_i2c_invalid_data:
      return ErrorCode::CHECK_ERR;
    case status_i2c_transmit_not_completed:
      return ErrorCode::FAILED;
    default:
      return ErrorCode::FAILED;
  }
}

ErrorCode HPMI2C::ResolveMode(uint32_t clock_speed, i2c_mode_t& mode)
{
  if (clock_speed == 100000UL)
  {
    mode = i2c_mode_normal;
  }
  else if (clock_speed == 400000UL)
  {
    mode = i2c_mode_fast;
  }
  else if (clock_speed == 1000000UL)
  {
    mode = i2c_mode_fast_plus;
  }
  else if (clock_speed == 0)
  {
    return ErrorCode::ARG_ERR;
  }
  else
  {
    return ErrorCode::NOT_SUPPORT;
  }

  return ErrorCode::OK;
}

ErrorCode HPMI2C::ConvertDmaStatus(hpm_stat_t status)
{
  switch (status)
  {
    case status_success:
      return ErrorCode::OK;
    case status_invalid_argument:
      return ErrorCode::ARG_ERR;
    case status_dma_mgr_no_resource:
      return ErrorCode::FULL;
    default:
      return ErrorCode::FAILED;
  }
}

i2c_seq_transfer_opt_t HPMI2C::ConvertSequenceFrame(SequenceFrame frame)
{
  switch (frame)
  {
    case SequenceFrame::FIRST:
      return i2c_frist_frame;
    case SequenceFrame::NEXT:
      return i2c_next_frame;
    case SequenceFrame::LAST:
    default:
      return i2c_last_frame;
  }
}

uint16_t HPMI2C::BuildTransferFlags(uint16_t flags) const
{
  return (address_mode_ == AddressMode::ADDR_10BIT) ? (flags | I2C_FLAG_ADDR_10_BIT)
                                                    : flags;
}

ErrorCode HPMI2C::EnsureClockReady()
{
  if (i2c_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  // Runtime reconfiguration must use the current clock, not the constructor's cache.
  clock_add_to_group(clock_, 0);
  source_clock_hz_ = clock_get_frequency(clock_);
  if (source_clock_hz_ == 0)
  {
    return ErrorCode::INIT_ERR;
  }

  return ErrorCode::OK;
}

ErrorCode HPMI2C::EnsureControllerReady()
{
  if (i2c_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  if (configured_)
  {
    return ErrorCode::OK;
  }

  return ApplyConfig(current_config_);
}

ErrorCode HPMI2C::ApplyConfig(const Configuration& config)
{
  if (i2c_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  i2c_mode_t mode = i2c_mode_normal;
  ErrorCode ans = ResolveMode(config.clock_speed, mode);
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  ans = EnsureClockReady();
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  i2c_config_t i2c_config{};
  i2c_config.i2c_mode = mode;
  i2c_config.is_10bit_addressing = (address_mode_ == AddressMode::ADDR_10BIT);

  const uint32_t previous_setup = i2c_->SETUP;
  const uint32_t previous_tpm = i2c_->TPM;
  const uint32_t previous_interrupts = i2c_->INTEN;
  ans = ConvertStatus(i2c_init_master(i2c_, source_clock_hz_, &i2c_config));
  if (ans == ErrorCode::OK)
  {
    current_config_ = config;
    configured_ = true;
  }
  else if (configured_)
  {
    // The SDK resets the controller before validating its timing configuration.
    // Restore the previous idle configuration without reissuing a transaction.
    i2c_->TPM = previous_tpm;
    i2c_->SETUP = previous_setup;
    i2c_->INTEN = previous_interrupts;
  }

  return ans;
}

bool HPMI2C::ShouldRecover(hpm_stat_t status)
{
  switch (status)
  {
    case status_timeout:
    case status_i2c_bus_busy:
    case status_i2c_no_ack:
    case status_i2c_no_addr_hit:
      return true;
    default:
      return false;
  }
}

void HPMI2C::RecoverController()
{
  if (i2c_ == nullptr)
  {
    return;
  }

  IssueStopAndWait(i2c_, wait_policy_);
  (void)WaitForBusIdle(i2c_, wait_policy_.bus_idle_timeout_us);
  TryRecoverBusLines();
  i2c_reset(i2c_);
  if (configured_)
  {
    (void)ApplyConfig(current_config_);
  }
  (void)WaitForBusIdle(i2c_, wait_policy_.bus_idle_timeout_us);
}

void HPMI2C::RecoverControllerInIsr()
{
  if (i2c_ == nullptr)
  {
    return;
  }

  i2c_clear_status(i2c_, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK |
                             I2C_STATUS_BYTETRANS_MASK | I2C_STATUS_ARBLOSE_MASK);
  i2c_clear_fifo(i2c_);
  i2c_reset(i2c_);
  if (configured_)
  {
    (void)ApplyConfig(current_config_);
  }
}

void HPMI2C::TryRecoverBusLines()
{
  if (i2c_ == nullptr)
  {
    return;
  }

#if defined(HPM_IP_FEATURE_I2C_SUPPORT_RESET) && (HPM_IP_FEATURE_I2C_SUPPORT_RESET == 1)
  if (i2c_get_line_scl_status(i2c_) && !i2c_get_line_sda_status(i2c_))
  {
    i2c_gen_reset_signal(i2c_, 9);
  }
#endif
}

uint32_t HPMI2C::ToSystemAddress(const void* addr)
{
  return core_local_mem_to_sys_address(HPM_CORE0, ToHpmI2cDmaAddress(addr));
}

ErrorCode HPMI2C::StartAsyncReadDma(void* dst, uint32_t size)
{
  if (i2c_ == nullptr || dst == nullptr || size == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
  ErrorCode ans = EnsureAsyncDmaReady();
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  InvalidateDCacheIfNeeded(dst, size);

  hpm_stat_t status =
      dma_mgr_set_chn_dst_addr(&async_dma_resource_, ToSystemAddress(dst));
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status =
      dma_mgr_set_chn_dst_work_mode(&async_dma_resource_, DMA_MGR_HANDSHAKE_MODE_NORMAL);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_dst_addr_ctrl(&async_dma_resource_,
                                         DMA_MGR_ADDRESS_CONTROL_INCREMENT);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status =
      dma_mgr_set_chn_src_addr(&async_dma_resource_, ToHpmI2cDmaAddress(&i2c_->DATA));
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_src_work_mode(&async_dma_resource_,
                                         DMA_MGR_HANDSHAKE_MODE_HANDSHAKE);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status =
      dma_mgr_set_chn_src_addr_ctrl(&async_dma_resource_, DMA_MGR_ADDRESS_CONTROL_FIXED);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_src_width(&async_dma_resource_, DMA_MGR_TRANSFER_WIDTH_BYTE);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_dst_width(&async_dma_resource_, DMA_MGR_TRANSFER_WIDTH_BYTE);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_transize(&async_dma_resource_, size);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }

  i2c_dma_enable(i2c_);
  dma_clear_transfer_status(async_dma_resource_.base, async_dma_resource_.channel);
  status = dma_mgr_enable_channel(&async_dma_resource_);
  if (status != status_success)
  {
    i2c_dma_disable(i2c_);
    return ConvertDmaStatus(status);
  }
  return ErrorCode::OK;
}

ErrorCode HPMI2C::StartAsyncWriteDma(const void* src, uint32_t size)
{
  if (i2c_ == nullptr || src == nullptr || size == 0U)
  {
    return ErrorCode::ARG_ERR;
  }
  ErrorCode ans = EnsureAsyncDmaReady();
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  FlushDCacheIfNeeded(src, size);

  hpm_stat_t status =
      dma_mgr_set_chn_src_addr(&async_dma_resource_, ToSystemAddress(src));
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status =
      dma_mgr_set_chn_src_work_mode(&async_dma_resource_, DMA_MGR_HANDSHAKE_MODE_NORMAL);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_src_addr_ctrl(&async_dma_resource_,
                                         DMA_MGR_ADDRESS_CONTROL_INCREMENT);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status =
      dma_mgr_set_chn_dst_addr(&async_dma_resource_, ToHpmI2cDmaAddress(&i2c_->DATA));
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_dst_work_mode(&async_dma_resource_,
                                         DMA_MGR_HANDSHAKE_MODE_HANDSHAKE);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status =
      dma_mgr_set_chn_dst_addr_ctrl(&async_dma_resource_, DMA_MGR_ADDRESS_CONTROL_FIXED);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_src_width(&async_dma_resource_, DMA_MGR_TRANSFER_WIDTH_BYTE);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_dst_width(&async_dma_resource_, DMA_MGR_TRANSFER_WIDTH_BYTE);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_set_chn_transize(&async_dma_resource_, size);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }

  i2c_dma_enable(i2c_);
  dma_clear_transfer_status(async_dma_resource_.base, async_dma_resource_.channel);
  status = dma_mgr_enable_channel(&async_dma_resource_);
  if (status != status_success)
  {
    i2c_dma_disable(i2c_);
    return ConvertDmaStatus(status);
  }
  return ErrorCode::OK;
}

void HPMI2C::StopAsyncDma()
{
  if (async_dma_ready_)
  {
    (void)dma_mgr_disable_channel(&async_dma_resource_);
    dma_clear_transfer_status(async_dma_resource_.base, async_dma_resource_.channel);
  }
  if (i2c_ != nullptr)
  {
    i2c_dma_disable(i2c_);
  }
}

void HPMI2C::AsyncCompletionStateMachine::Reset(AsyncTransferContext& ctx)
{
  ctx.final_status.store(status_success, std::memory_order_release);
  ctx.should_recover.store(0U, std::memory_order_release);
  ctx.dma_done.store(0U, std::memory_order_release);
  ctx.cmpl_done.store(0U, std::memory_order_release);
}

void HPMI2C::AsyncCompletionStateMachine::MarkDmaDone(AsyncTransferContext& ctx)
{
  ctx.dma_done.store(1U, std::memory_order_release);
}

void HPMI2C::AsyncCompletionStateMachine::MarkI2cDone(AsyncTransferContext& ctx,
                                                      hpm_stat_t status, bool recover)
{
  // A later normal I2C completion must not erase an earlier DMA/startup error.
  if (status != status_success)
  {
    MarkFailure(ctx, status, recover);
  }
  ctx.cmpl_done.store(1U, std::memory_order_release);
}

void HPMI2C::AsyncCompletionStateMachine::MarkFailure(AsyncTransferContext& ctx,
                                                      hpm_stat_t status, bool recover)
{
  if (recover)
  {
    ctx.should_recover.store(1U, std::memory_order_release);
  }
  hpm_stat_t expected = status_success;
  ctx.final_status.compare_exchange_strong(expected, status, std::memory_order_acq_rel,
                                           std::memory_order_acquire);
}

void HPMI2C::AsyncCompletionStateMachine::SetFinalStatus(AsyncTransferContext& ctx,
                                                         hpm_stat_t status)
{
  ctx.final_status.store(status, std::memory_order_release);
}

bool HPMI2C::AsyncCompletionStateMachine::DmaDone(const AsyncTransferContext& ctx)
{
  return ctx.dma_done.load(std::memory_order_acquire) != 0U;
}

bool HPMI2C::AsyncCompletionStateMachine::Ready(const AsyncTransferContext& ctx)
{
  return DmaDone(ctx) && (ctx.cmpl_done.load(std::memory_order_acquire) != 0U);
}

hpm_stat_t HPMI2C::AsyncCompletionStateMachine::FinalStatus(
    const AsyncTransferContext& ctx)
{
  return ctx.final_status.load(std::memory_order_acquire);
}

bool HPMI2C::AsyncCompletionStateMachine::ShouldRecover(const AsyncTransferContext& ctx)
{
  return ctx.should_recover.load(std::memory_order_acquire) != 0U;
}

void HPMI2C::ClearAsyncContext()
{
  async_ctx_.kind = AsyncTransferKind::NONE;
  async_ctx_.slave_addr = 0U;
  async_ctx_.tx_segs[0] = nullptr;
  async_ctx_.tx_segs[1] = nullptr;
  async_ctx_.tx_lens[0] = 0U;
  async_ctx_.tx_lens[1] = 0U;
  async_ctx_.tx_seg_idx = 0U;
  async_ctx_.tx_seg_off = 0U;
  async_ctx_.read_data = {nullptr, 0};
  async_ctx_.rx_received = 0U;
  async_ctx_.completion = {};
  async_ctx_.write_phase = false;
  async_ctx_.use_dma = false;
  AsyncCompletionStateMachine::Reset(async_ctx_);
}

void HPMI2C::ResetAsyncState()
{
  ClearAsyncContext();
  async_busy_.store(0U, std::memory_order_release);
  async_completion_claim_.store(0U, std::memory_order_release);
}

bool HPMI2C::TryAbortAsyncStart(uint32_t transfer_gen, bool stop_dma, bool disable_irq,
                                bool recover_controller)
{
  bool claimed = false;
  {
    HPMI2CIrqGuard irq_guard;
    if (!AsyncTransferActive() || async_generation_ != transfer_gen ||
        !TryClaimAsyncCompletion())
    {
      return false;
    }
    claimed = true;
    DisarmAsyncWatchdogLocked();
    async_dma_gen_ = 0U;
    if (stop_dma)
    {
      StopAsyncDma();
    }
    if (disable_irq)
    {
      DisableAsyncI2cIrq();
    }
    async_ctx_.kind = AsyncTransferKind::NONE;
    if (!recover_controller)
    {
      ReleaseAsyncBus();
      ResetAsyncState();
    }
  }

  if (claimed && recover_controller)
  {
    RecoverController();
    HPMI2CIrqGuard irq_guard;
    ResetAsyncState();
  }
  return claimed;
}

HPMI2C::PendingAsyncCompletion HPMI2C::CompleteAsyncTransferLocked(ErrorCode ans)
{
  PendingAsyncCompletion pending{};
  if (!AsyncTransferActive() || async_ctx_.kind == AsyncTransferKind::NONE ||
      !TryClaimAsyncCompletion())
  {
    return pending;
  }
  DisarmAsyncWatchdogLocked();
  async_dma_gen_ = 0U;
  DisableAsyncI2cIrq();
  StopAsyncDma();
  ReleaseAsyncBus();

  pending.claimed = true;
  pending.should_recover =
      (ans != ErrorCode::OK) && AsyncCompletionStateMachine::ShouldRecover(async_ctx_);
  pending.copy_dma_rx = (ans == ErrorCode::OK) && !pending.should_recover &&
                        async_ctx_.use_dma && !async_ctx_.write_phase &&
                        (async_ctx_.kind == AsyncTransferKind::READ ||
                         async_ctx_.kind == AsyncTransferKind::WRITE_READ) &&
                        async_ctx_.read_data.size_ > 0U;
  pending.read_data = pending.copy_dma_rx ? async_ctx_.read_data : RawData{nullptr, 0U};
  pending.ans = ans;
  pending.completion = async_ctx_.completion;
  async_ctx_.kind = AsyncTransferKind::NONE;
  if (!pending.should_recover && !pending.copy_dma_rx)
  {
    ResetAsyncState();
  }
  return pending;
}

void HPMI2C::FinishPendingCompletion(PendingAsyncCompletion& pending, bool in_isr)
{
  if (!pending.claimed)
  {
    return;
  }
  if (pending.should_recover)
  {
    if (in_isr)
    {
      RecoverControllerInIsr();
    }
    else
    {
      RecoverController();
    }
    HPMI2CIrqGuard irq_guard;
    ResetAsyncState();
  }
  else if (pending.copy_dma_rx)
  {
    if (pending.read_data.size_ > 0U)
    {
      InvalidateDCacheIfNeeded(dma_buff_.addr_,
                               static_cast<uint32_t>(pending.read_data.size_));
      if (pending.read_data.addr_ != dma_buff_.addr_)
      {
        Memory::FastCopy(pending.read_data.addr_, dma_buff_.addr_,
                         pending.read_data.size_);
      }
    }
    HPMI2CIrqGuard irq_guard;
    ResetAsyncState();
  }
  pending.completion.Run(in_isr, pending.ans);
}

void HPMI2C::CompleteAsyncTransfer(bool in_isr, ErrorCode ans)
{
  PendingAsyncCompletion pending{};
  {
    HPMI2CIrqGuard irq_guard;
    pending = CompleteAsyncTransferLocked(ans);
  }
  FinishPendingCompletion(pending, in_isr);
}

bool HPMI2C::HasMoreTxBytesLocked() const
{
  uint8_t idx = async_ctx_.tx_seg_idx;
  size_t off = async_ctx_.tx_seg_off;
  while (idx < 2U && off >= async_ctx_.tx_lens[idx])
  {
    ++idx;
    off = 0U;
  }
  return idx < 2U;
}

void HPMI2C::FillTxFifoLocked()
{
  constexpr uint32_t MAX_TX_FILL = 16U;
  for (uint32_t step = 0U; step < MAX_TX_FILL && !i2c_fifo_is_full(i2c_); ++step)
  {
    while (async_ctx_.tx_seg_idx < 2U &&
           async_ctx_.tx_seg_off >= async_ctx_.tx_lens[async_ctx_.tx_seg_idx])
    {
      ++async_ctx_.tx_seg_idx;
      async_ctx_.tx_seg_off = 0U;
    }
    if (async_ctx_.tx_seg_idx >= 2U)
    {
      break;
    }
    i2c_write_byte(i2c_,
                   async_ctx_.tx_segs[async_ctx_.tx_seg_idx][async_ctx_.tx_seg_off++]);
  }
}

void HPMI2C::DrainRxFifoLocked()
{
  constexpr uint32_t MAX_RX_DRAIN = 16U;
  auto* dst = static_cast<uint8_t*>(async_ctx_.read_data.addr_);
  for (uint32_t step = 0U; step < MAX_RX_DRAIN && !i2c_fifo_is_empty(i2c_) &&
                           async_ctx_.rx_received < async_ctx_.read_data.size_;
       ++step)
  {
    dst[async_ctx_.rx_received++] = i2c_read_byte(i2c_);
  }
}

ErrorCode HPMI2C::StartAsyncTransfer(uint16_t slave_addr, ConstRawData prefix,
                                     ConstRawData write_data, RawData read_data,
                                     bool read, Callback callback, bool in_isr)
{
  const size_t tx_total = prefix.size_ + write_data.size_;
  const size_t rx_len = read ? read_data.size_ : 0U;
  if (tx_total == 0U && rx_len == 0U)
  {
    return FinishOperation(callback, in_isr, ErrorCode::OK);
  }
  if (tx_total > I2C_SOC_TRANSFER_COUNT_MAX || rx_len > I2C_SOC_TRANSFER_COUNT_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  if (rx_len > 0U && dma_enabled_ && rx_len > dma_buff_.size_)
  {
    return ErrorCode::SIZE_ERR;
  }

  ErrorCode ans = EnsureControllerReady();
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  if (dma_enabled_ && !async_dma_ready_)
  {
    if (in_isr)
    {
      return ErrorCode::NOT_SUPPORT;
    }
    ans = EnsureAsyncDmaReady();
    if (ans != ErrorCode::OK)
    {
      return ans;
    }
  }

  uint32_t transfer_gen = 0U;
  {
    HPMI2CIrqGuard irq_guard;
    if (AsyncTransferActive() || (i2c_get_status(i2c_) & I2C_STATUS_BUSBUSY_MASK) != 0U)
    {
      return ErrorCode::BUSY;
    }
    transfer_gen = NextAsyncGenerationLocked();
    async_dma_gen_ = 0U;
    async_busy_.store(1U, std::memory_order_release);
    i2c_disable_irq(i2c_, I2C_EVENT_ALL_MASK);
    i2c_clear_status(
        i2c_, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK | I2C_STATUS_ARBLOSE_MASK);
    i2c_clear_fifo(i2c_);
    i2c_dma_disable(i2c_);
  }

  ClearAsyncContext();
  const bool has_tx = (tx_total > 0U);
  const bool has_rx = (rx_len > 0U);
  if (has_tx && has_rx)
  {
    async_ctx_.kind = AsyncTransferKind::WRITE_READ;
  }
  else if (has_rx)
  {
    async_ctx_.kind = AsyncTransferKind::READ;
  }
  else
  {
    async_ctx_.kind = AsyncTransferKind::WRITE;
  }
  async_ctx_.slave_addr = slave_addr;
  async_ctx_.tx_segs[0] = static_cast<const uint8_t*>(prefix.addr_);
  async_ctx_.tx_lens[0] = prefix.size_;
  async_ctx_.tx_segs[1] = static_cast<const uint8_t*>(write_data.addr_);
  async_ctx_.tx_lens[1] = write_data.size_;
  async_ctx_.tx_seg_idx = 0U;
  async_ctx_.tx_seg_off = 0U;
  async_ctx_.read_data = has_rx ? read_data : RawData{nullptr, 0U};
  async_ctx_.rx_received = 0U;
  async_ctx_.completion = callback;
  async_ctx_.write_phase = has_tx && has_rx;
  async_completion_claim_.store(0U, std::memory_order_release);

  const void* dma_tx_src = nullptr;
  if (has_tx && dma_enabled_ && async_dma_ready_)
  {
    if (prefix.size_ > 0U && write_data.size_ == 0U)
    {
      dma_tx_src = prefix.addr_;
    }
    else if (prefix.size_ == 0U && write_data.size_ > 0U)
    {
      dma_tx_src = write_data.addr_;
    }
    else if (dma_buff_.addr_ != nullptr && tx_total <= dma_buff_.size_)
    {
      if (prefix.size_ > 0U)
      {
        Memory::FastCopy(dma_buff_.addr_, prefix.addr_, prefix.size_);
      }
      if (write_data.size_ > 0U)
      {
        Memory::FastCopy(static_cast<uint8_t*>(dma_buff_.addr_) + prefix.size_,
                         write_data.addr_, write_data.size_);
      }
      dma_tx_src = dma_buff_.addr_;
    }
  }

  if (address_mode_ == AddressMode::ADDR_10BIT)
  {
    i2c_->SETUP |= I2C_SETUP_ADDRESSING_MASK;
  }
  else
  {
    i2c_->SETUP &= ~I2C_SETUP_ADDRESSING_MASK;
  }
  i2c_master_set_slave_address(i2c_, slave_addr);
  i2c_master_enable_start_phase(i2c_);
  i2c_master_enable_addr_phase(i2c_);
  i2c_master_enable_data_phase(i2c_);

  uint32_t irq_events = 0U;
  if (has_tx)
  {
    async_ctx_.use_dma = (dma_tx_src != nullptr);
    i2c_set_direction(i2c_, I2C_DIR_MASTER_WRITE);
    if (has_rx)
    {
      i2c_master_disable_stop_phase(i2c_);
    }
    else
    {
      i2c_master_enable_stop_phase(i2c_);
    }
    i2c_set_data_count(i2c_, static_cast<uint32_t>(tx_total));
    if (async_ctx_.use_dma)
    {
      {
        HPMI2CIrqGuard irq_guard;
        async_dma_gen_ = transfer_gen;
      }
      ans = StartAsyncWriteDma(dma_tx_src, static_cast<uint32_t>(tx_total));
      if (ans != ErrorCode::OK)
      {
        if (TryAbortAsyncStart(transfer_gen, false, false, false))
        {
          return ans;
        }
        return ErrorCode::OK;
      }
    }
    else
    {
      FillTxFifoLocked();
      if (HasMoreTxBytesLocked())
      {
        irq_events |= I2C_EVENT_FIFO_EMPTY;
      }
    }
  }
  else
  {
    async_ctx_.use_dma = (dma_enabled_ && async_dma_ready_);
    i2c_set_direction(i2c_, I2C_DIR_MASTER_READ);
    i2c_master_enable_stop_phase(i2c_);
    i2c_set_data_count(i2c_, static_cast<uint32_t>(rx_len));
    if (async_ctx_.use_dma)
    {
      {
        HPMI2CIrqGuard irq_guard;
        async_dma_gen_ = transfer_gen;
      }
      ans = StartAsyncReadDma(dma_buff_.addr_, static_cast<uint32_t>(rx_len));
      if (ans != ErrorCode::OK)
      {
        if (TryAbortAsyncStart(transfer_gen, false, false, false))
        {
          return ans;
        }
        return ErrorCode::OK;
      }
    }
    else
    {
      irq_events |= I2C_EVENT_FIFO_HALF | I2C_EVENT_FIFO_FULL;
    }
  }

  ans = EnableAsyncI2cIrq(irq_events);
  if (ans != ErrorCode::OK)
  {
    AsyncCompletionStateMachine::MarkFailure(async_ctx_, status_fail, true);
    (void)TryAbortAsyncStart(transfer_gen, async_ctx_.use_dma, false, false);
    return ErrorCode::NOT_SUPPORT;
  }

  const uint32_t total_frames = (has_tx ? (1U + static_cast<uint32_t>(tx_total)) : 0U) +
                                (has_rx ? (1U + static_cast<uint32_t>(rx_len)) : 0U);
  const uint32_t timeout_ms =
      ComputeAsyncTimeoutMs(total_frames, current_config_.clock_speed);
  {
    HPMI2CIrqGuard irq_guard;
    if (AsyncTransferActive() && async_generation_ == transfer_gen)
    {
      i2c_master_issue_data_transmission(i2c_);
      ArmAsyncWatchdogLocked(transfer_gen, timeout_ms);
    }
  }
  return ErrorCode::OK;
}

ErrorCode HPMI2C::EnsureAsyncDmaReady()
{
  if (async_dma_ready_)
  {
    HPMI2CIrqGuard irq_guard;
    if (async_dma_resource_.irq_num >= 1)
    {
      const uint32_t current_dma_priority =
          GetPlicIrqPriority(static_cast<uint32_t>(async_dma_resource_.irq_num));
      if (current_dma_priority < irq_priority_)
      {
        const hpm_stat_t status =
            dma_mgr_enable_dma_irq_with_priority(&async_dma_resource_, irq_priority_);
        if (status != status_success)
        {
          return ConvertDmaStatus(status);
        }
      }
    }
    return ErrorCode::OK;
  }

  if (i2c_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }

  async_dma_source_ = ResolveI2cDmaSource(i2c_);
  if (async_dma_source_ == INVALID_DMA_SOURCE)
  {
    return ErrorCode::NOT_SUPPORT;
  }

  // dma_mgr was initialized once by the constructor.
  hpm_stat_t status = dma_mgr_request_resource(&async_dma_resource_);
  if (status != status_success)
  {
    return ConvertDmaStatus(status);
  }

  dma_mgr_chn_conf_t cfg{};
  dma_mgr_get_default_chn_config(&cfg);
  cfg.src_width = DMA_MGR_TRANSFER_WIDTH_BYTE;
  cfg.dst_width = DMA_MGR_TRANSFER_WIDTH_BYTE;
  cfg.en_dmamux = true;
  cfg.dmamux_src = async_dma_source_;
  cfg.interrupt_mask = DMA_MGR_INTERRUPT_MASK_ALL;
  status = dma_mgr_setup_channel(&async_dma_resource_, &cfg);
  if (status != status_success)
  {
    (void)dma_mgr_release_resource(&async_dma_resource_);
    async_dma_resource_ = {nullptr, 0U, -1};
    return ConvertDmaStatus(status);
  }

  status = dma_mgr_install_chn_tc_callback(&async_dma_resource_, &HPMI2C::OnDmaTcCallback,
                                           this);
  if (status != status_success)
  {
    (void)dma_mgr_release_resource(&async_dma_resource_);
    async_dma_resource_ = {nullptr, 0U, -1};
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_install_chn_error_callback(&async_dma_resource_,
                                              &HPMI2C::OnDmaErrorCallback, this);
  if (status != status_success)
  {
    (void)dma_mgr_release_resource(&async_dma_resource_);
    async_dma_resource_ = {nullptr, 0U, -1};
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_install_chn_abort_callback(&async_dma_resource_,
                                              &HPMI2C::OnDmaAbortCallback, this);
  if (status != status_success)
  {
    (void)dma_mgr_release_resource(&async_dma_resource_);
    async_dma_resource_ = {nullptr, 0U, -1};
    return ConvertDmaStatus(status);
  }
  status = dma_mgr_enable_chn_irq(&async_dma_resource_, DMA_MGR_INTERRUPT_MASK_TC |
                                                            DMA_MGR_INTERRUPT_MASK_ERROR |
                                                            DMA_MGR_INTERRUPT_MASK_ABORT);
  if (status != status_success)
  {
    (void)dma_mgr_release_resource(&async_dma_resource_);
    async_dma_resource_ = {nullptr, 0U, -1};
    return ConvertDmaStatus(status);
  }
  {
    HPMI2CIrqGuard irq_guard;
    uint32_t target_dma_priority = irq_priority_;
    if (async_dma_resource_.irq_num >= 1)
    {
      const uint32_t current_dma_priority =
          GetPlicIrqPriority(static_cast<uint32_t>(async_dma_resource_.irq_num));
      if (current_dma_priority > target_dma_priority)
      {
        target_dma_priority = current_dma_priority;
      }
    }
    status =
        dma_mgr_enable_dma_irq_with_priority(&async_dma_resource_, target_dma_priority);
  }
  if (status != status_success)
  {
    (void)dma_mgr_release_resource(&async_dma_resource_);
    async_dma_resource_ = {nullptr, 0U, -1};
    return ConvertDmaStatus(status);
  }

  async_dma_ready_ = true;
  return ErrorCode::OK;
}

void HPMI2C::ReleaseAsyncBus()
{
  if (i2c_ == nullptr)
  {
    return;
  }

  i2c_clear_status(i2c_, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK);
  i2c_master_disable_data_phase(i2c_);
  i2c_master_disable_addr_phase(i2c_);
  i2c_master_disable_start_phase(i2c_);
  i2c_master_disable_stop_phase(i2c_);
  i2c_master_issue_data_transmission(i2c_);
}

uint32_t HPMI2C::NextAsyncGenerationLocked()
{
  do
  {
    ++async_generation_;
  } while (async_generation_ == 0U || async_generation_ == watchdog_armed_gen_ ||
           async_generation_ == watchdog_timeout_gen_);
  return async_generation_;
}

void HPMI2C::ArmAsyncWatchdogLocked(uint32_t transfer_gen, uint32_t timeout_ms)
{
  watchdog_running_gen_ = transfer_gen;
  watchdog_budget_ms_ = timeout_ms;
  watchdog_start_ms_ = ReadNowMs();
  if (watchdog_armed_gen_ == 0U)
  {
    watchdog_armed_gen_ = transfer_gen;
    (void)async_timeout_cond_.Start(0U, timeout_ms);
  }
}

void HPMI2C::DisarmAsyncWatchdogLocked()
{
  watchdog_running_gen_ = 0U;
  watchdog_timeout_gen_ = 0U;
}

bool HPMI2C::OnTimeoutCheck(void* arg)
{
  auto* self = static_cast<HPMI2C*>(arg);
  if (self == nullptr)
  {
    return true;
  }
  HPMI2CIrqGuard irq_guard;
  return self->watchdog_running_gen_ != self->watchdog_armed_gen_;
}

void HPMI2C::OnTimeoutDone(void* arg, ErrorCode result)
{
  auto* self = static_cast<HPMI2C*>(arg);
  if (self == nullptr)
  {
    return;
  }

  bool pend_irq = false;
  int32_t target_irq = -1;
  {
    HPMI2CIrqGuard irq_guard;
    const uint32_t finished_gen = self->watchdog_armed_gen_;
    self->watchdog_armed_gen_ = 0U;

    if (result == ErrorCode::TIMEOUT && finished_gen != 0U &&
        self->watchdog_running_gen_ == finished_gen)
    {
      self->watchdog_timeout_gen_ = finished_gen;
      target_irq = self->async_irq_;
      pend_irq = target_irq >= 1;
    }
    else if (self->watchdog_running_gen_ != 0U)
    {
      const uint32_t elapsed_ms = ReadNowMs() - self->watchdog_start_ms_;
      if (elapsed_ms >= self->watchdog_budget_ms_)
      {
        self->watchdog_timeout_gen_ = self->watchdog_running_gen_;
        target_irq = self->async_irq_;
        pend_irq = target_irq >= 1;
      }
      else
      {
        self->watchdog_armed_gen_ = self->watchdog_running_gen_;
        (void)self->async_timeout_cond_.Start(0U, self->watchdog_budget_ms_ - elapsed_ms);
      }
    }
  }

  if (pend_irq)
  {
    std::atomic_signal_fence(std::memory_order_seq_cst);
#if defined(__riscv)
    __asm volatile("fence iorw, iorw" ::: "memory");
#endif
#if LIBXR_HPM_I2C_HAS_INTERRUPT && defined(HPM_PLIC_BASE)
    __plic_set_irq_pending(HPM_PLIC_BASE, static_cast<uint32_t>(target_irq));
#else
    UNUSED(target_irq);
#endif
  }
}

ErrorCode HPMI2C::EnsureAsyncI2cIrqRegistered()
{
#if !LIBXR_HPM_I2C_HAS_INTERRUPT
  return ErrorCode::NOT_SUPPORT;
#else
  const int32_t irq = ResolveI2cIrq(i2c_);
  const int32_t index = ResolveI2cIndex(i2c_);
  if (irq < 0 || index < 0 || static_cast<size_t>(index) >= HPM_I2C_INSTANCE_COUNT)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  {
    HPMI2CIrqGuard irq_guard;
    if (hpm_i2c_instance_map[index] != nullptr && hpm_i2c_instance_map[index] != this)
    {
      return ErrorCode::NOT_SUPPORT;
    }
    hpm_i2c_instance_map[index] = this;
    async_irq_ = irq;
  }
  intc_m_enable_irq_with_priority(static_cast<uint32_t>(irq), irq_priority_);
  return ErrorCode::OK;
#endif
}

ErrorCode HPMI2C::EnableAsyncI2cIrq(uint32_t event_mask)
{
#if !LIBXR_HPM_I2C_HAS_INTERRUPT
  UNUSED(event_mask);
  return ErrorCode::NOT_SUPPORT;
#else
  const ErrorCode reg_ans = EnsureAsyncI2cIrqRegistered();
  if (reg_ans != ErrorCode::OK)
  {
    return reg_ans;
  }
  i2c_clear_status(
      i2c_, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK | I2C_STATUS_ARBLOSE_MASK);
  i2c_enable_irq(
      i2c_, I2C_EVENT_TRANSACTION_COMPLETE | I2C_EVENT_LOSS_ARBITRATION | event_mask);
  return ErrorCode::OK;
#endif
}

void HPMI2C::DisableAsyncI2cIrq()
{
#if LIBXR_HPM_I2C_HAS_INTERRUPT
  if (i2c_ != nullptr)
  {
    // Keep the PLIC route and source enabled across complete; gate peripheral IE only.
    i2c_disable_irq(i2c_, I2C_EVENT_ALL_MASK);
  }
#endif
}

void HPMI2C::HandleAsyncInterrupt(bool in_isr)
{
  PendingAsyncCompletion pending{};
  {
    HPMI2CIrqGuard irq_guard;
    if (!AsyncTransferActive() || async_ctx_.kind == AsyncTransferKind::NONE ||
        i2c_ == nullptr)
    {
      return;
    }

    const uint32_t status = i2c_get_status(i2c_);
    if ((status & I2C_STATUS_ARBLOSE_MASK) != 0U)
    {
      i2c_clear_status(i2c_, I2C_STATUS_ARBLOSE_MASK);
      AsyncCompletionStateMachine::MarkI2cDone(async_ctx_, status_timeout, true);
      pending = CompleteAsyncTransferLocked(ErrorCode::TIMEOUT);
    }
    else
    {
      if (!async_ctx_.use_dma)
      {
        if (async_ctx_.kind == AsyncTransferKind::WRITE || async_ctx_.write_phase)
        {
          FillTxFifoLocked();
          if (!HasMoreTxBytesLocked())
          {
            i2c_disable_irq(i2c_, I2C_EVENT_FIFO_EMPTY);
          }
        }
        else if (async_ctx_.kind == AsyncTransferKind::READ ||
                 async_ctx_.kind == AsyncTransferKind::WRITE_READ)
        {
          DrainRxFifoLocked();
        }
      }

      if ((status & I2C_STATUS_CMPL_MASK) != 0U)
      {
        const uint32_t remaining = i2c_get_data_count(i2c_);
        if (async_ctx_.write_phase)
        {
          i2c_clear_status(i2c_, I2C_STATUS_CMPL_MASK);
          if ((status & I2C_STATUS_ADDRHIT_MASK) == 0U || !I2C_STATUS_ACK_GET(status) ||
              (!async_ctx_.use_dma && HasMoreTxBytesLocked()) || remaining != 0U)
          {
            hpm_stat_t err_stat = status_i2c_transmit_not_completed;
            if ((status & I2C_STATUS_ADDRHIT_MASK) == 0U)
            {
              err_stat = status_i2c_no_addr_hit;
            }
            else if (!I2C_STATUS_ACK_GET(status))
            {
              err_stat = status_i2c_no_ack;
            }
            AsyncCompletionStateMachine::MarkI2cDone(async_ctx_, err_stat, true);
            pending = CompleteAsyncTransferLocked(ConvertStatus(err_stat));
          }
          else if (watchdog_timeout_gen_ != 0U &&
                   watchdog_timeout_gen_ == watchdog_running_gen_)
          {
            watchdog_timeout_gen_ = 0U;
            AsyncCompletionStateMachine::MarkFailure(async_ctx_, status_timeout, true);
            pending = CompleteAsyncTransferLocked(ErrorCode::TIMEOUT);
          }
          else
          {
            StopAsyncDma();
            async_dma_gen_ = 0U;
            i2c_disable_irq(i2c_, I2C_EVENT_ALL_MASK);
            i2c_clear_status(i2c_, I2C_STATUS_CMPL_MASK | I2C_STATUS_ADDRHIT_MASK |
                                       I2C_STATUS_ARBLOSE_MASK);
            i2c_clear_fifo(i2c_);
            async_ctx_.write_phase = false;
            async_ctx_.rx_received = 0U;
            async_ctx_.use_dma = dma_enabled_ && async_dma_ready_;
            AsyncCompletionStateMachine::Reset(async_ctx_);

            if (address_mode_ == AddressMode::ADDR_10BIT)
            {
              i2c_->SETUP |= I2C_SETUP_ADDRESSING_MASK;
            }
            else
            {
              i2c_->SETUP &= ~I2C_SETUP_ADDRESSING_MASK;
            }
            i2c_master_set_slave_address(i2c_, async_ctx_.slave_addr);
            i2c_set_direction(i2c_, I2C_DIR_MASTER_READ);
            i2c_master_enable_start_phase(i2c_);
            i2c_master_enable_addr_phase(i2c_);
            i2c_master_enable_stop_phase(i2c_);
            i2c_master_enable_data_phase(i2c_);
            i2c_set_data_count(i2c_, static_cast<uint32_t>(async_ctx_.read_data.size_));
            i2c_dma_disable(i2c_);

            if (async_ctx_.use_dma)
            {
              async_dma_gen_ = async_generation_;
              const ErrorCode dma_ans = StartAsyncReadDma(
                  dma_buff_.addr_, static_cast<uint32_t>(async_ctx_.read_data.size_));
              if (dma_ans != ErrorCode::OK)
              {
                AsyncCompletionStateMachine::MarkFailure(async_ctx_, status_fail, true);
                pending = CompleteAsyncTransferLocked(dma_ans);
              }
              else
              {
                i2c_enable_irq(
                    i2c_, I2C_EVENT_TRANSACTION_COMPLETE | I2C_EVENT_LOSS_ARBITRATION);
                i2c_master_issue_data_transmission(i2c_);
              }
            }
            else
            {
              i2c_enable_irq(i2c_, I2C_EVENT_FIFO_HALF | I2C_EVENT_FIFO_FULL |
                                       I2C_EVENT_TRANSACTION_COMPLETE |
                                       I2C_EVENT_LOSS_ARBITRATION);
              i2c_master_issue_data_transmission(i2c_);
            }
          }
        }
        else
        {
          i2c_clear_status(i2c_, I2C_STATUS_CMPL_MASK);
          if ((status & I2C_STATUS_ADDRHIT_MASK) == 0U)
          {
            // Address phase NACK: no data/DMA TC will follow, so complete and abort.
            AsyncCompletionStateMachine::MarkI2cDone(async_ctx_, status_i2c_no_addr_hit,
                                                     true);
            pending = CompleteAsyncTransferLocked(ErrorCode::NO_RESPONSE);
          }
          else if (async_ctx_.kind == AsyncTransferKind::WRITE &&
                   (!I2C_STATUS_ACK_GET(status) ||
                    (!async_ctx_.use_dma && HasMoreTxBytesLocked()) || remaining != 0U))
          {
            const hpm_stat_t err_stat = !I2C_STATUS_ACK_GET(status)
                                            ? status_i2c_no_ack
                                            : status_i2c_transmit_not_completed;
            AsyncCompletionStateMachine::MarkI2cDone(async_ctx_, err_stat, true);
            pending = CompleteAsyncTransferLocked(ConvertStatus(err_stat));
          }
          else if ((async_ctx_.kind == AsyncTransferKind::READ ||
                    async_ctx_.kind == AsyncTransferKind::WRITE_READ) &&
                   (!async_ctx_.use_dma
                        ? (DrainRxFifoLocked(),
                           async_ctx_.rx_received != async_ctx_.read_data.size_ ||
                               remaining != 0U)
                        : (remaining != 0U)))
          {
            AsyncCompletionStateMachine::MarkI2cDone(
                async_ctx_, status_i2c_transmit_not_completed, true);
            pending = CompleteAsyncTransferLocked(ErrorCode::FAILED);
          }
          else if (!async_ctx_.use_dma)
          {
            AsyncCompletionStateMachine::MarkI2cDone(async_ctx_, status_success, false);
            pending = CompleteAsyncTransferLocked(ErrorCode::OK);
          }
          else
          {
            AsyncCompletionStateMachine::MarkI2cDone(async_ctx_, status_success, false);
            pending = MaybeCompleteAsyncTransferLocked();
          }
        }
      }
      else if (async_ctx_.use_dma)
      {
        pending = MaybeCompleteAsyncTransferLocked();
      }
    }

    if (!pending.claimed && AsyncTransferActive() && watchdog_timeout_gen_ != 0U &&
        watchdog_timeout_gen_ == watchdog_running_gen_)
    {
      watchdog_timeout_gen_ = 0U;
      AsyncCompletionStateMachine::MarkFailure(async_ctx_, status_timeout, true);
      pending = CompleteAsyncTransferLocked(ErrorCode::TIMEOUT);
    }
  }
  FinishPendingCompletion(pending, in_isr);
}

HPMI2C::PendingAsyncCompletion HPMI2C::MaybeCompleteAsyncTransferLocked()
{
  if (!AsyncTransferActive() || !async_ctx_.use_dma ||
      !AsyncCompletionStateMachine::Ready(async_ctx_))
  {
    return {};
  }

  hpm_stat_t final_status = AsyncCompletionStateMachine::FinalStatus(async_ctx_);
  if (final_status == status_success && i2c_get_data_count(i2c_) != 0U)
  {
    final_status = status_i2c_transmit_not_completed;
    AsyncCompletionStateMachine::SetFinalStatus(async_ctx_, final_status);
  }
  return CompleteAsyncTransferLocked(ConvertStatus(final_status));
}

bool HPMI2C::TryClaimAsyncCompletion()
{
  uint32_t expected = 0U;
  return async_completion_claim_.compare_exchange_strong(
      expected, 1U, std::memory_order_acq_rel, std::memory_order_acquire);
}

void HPMI2C::OnDmaTcCallback(DMA_Type* base, uint32_t channel, void* cb_data_ptr)
{
  UNUSED(base);
  UNUSED(channel);
  auto* self = static_cast<HPMI2C*>(cb_data_ptr);
  if (self == nullptr)
  {
    return;
  }

  PendingAsyncCompletion pending{};
  {
    HPMI2CIrqGuard irq_guard;
    if (!self->AsyncTransferActive() || self->async_dma_gen_ == 0U ||
        self->async_dma_gen_ != self->async_generation_)
    {
      return;
    }
    AsyncCompletionStateMachine::MarkDmaDone(self->async_ctx_);
    pending = self->MaybeCompleteAsyncTransferLocked();
  }
  self->FinishPendingCompletion(pending, true);
}

void HPMI2C::OnDmaErrorCallback(DMA_Type* base, uint32_t channel, void* cb_data_ptr)
{
  UNUSED(base);
  UNUSED(channel);
  auto* self = static_cast<HPMI2C*>(cb_data_ptr);
  if (self == nullptr)
  {
    return;
  }

  PendingAsyncCompletion pending{};
  {
    HPMI2CIrqGuard irq_guard;
    if (!self->AsyncTransferActive() || self->async_dma_gen_ == 0U ||
        self->async_dma_gen_ != self->async_generation_ ||
        AsyncCompletionStateMachine::DmaDone(self->async_ctx_))
    {
      return;
    }
    AsyncCompletionStateMachine::MarkFailure(self->async_ctx_, status_fail, true);
    pending = self->CompleteAsyncTransferLocked(ErrorCode::FAILED);
  }
  self->FinishPendingCompletion(pending, true);
}

void HPMI2C::OnDmaAbortCallback(DMA_Type* base, uint32_t channel, void* cb_data_ptr)
{
  UNUSED(base);
  UNUSED(channel);
  auto* self = static_cast<HPMI2C*>(cb_data_ptr);
  if (self == nullptr)
  {
    return;
  }

  PendingAsyncCompletion pending{};
  {
    HPMI2CIrqGuard irq_guard;
    if (!self->AsyncTransferActive() || self->async_dma_gen_ == 0U ||
        self->async_dma_gen_ != self->async_generation_ ||
        AsyncCompletionStateMachine::DmaDone(self->async_ctx_))
    {
      return;
    }
    AsyncCompletionStateMachine::MarkFailure(self->async_ctx_, status_fail, true);
    pending = self->CompleteAsyncTransferLocked(ErrorCode::FAILED);
  }
  self->FinishPendingCompletion(pending, true);
}

ErrorCode HPMI2C::ValidateTransferArgs(uint16_t slave_addr, RawData data,
                                       bool allow_zero_size) const
{
  if (data.size_ == 0)
  {
    return allow_zero_size ? ErrorCode::OK : ErrorCode::ARG_ERR;
  }
  if (data.addr_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }
  if (data.size_ > I2C_SOC_TRANSFER_COUNT_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  return ValidateSlaveAddress(slave_addr);
}

ErrorCode HPMI2C::ValidateTransferArgs(uint16_t slave_addr, ConstRawData data,
                                       bool allow_zero_size) const
{
  if (data.size_ == 0)
  {
    return allow_zero_size ? ErrorCode::OK : ErrorCode::ARG_ERR;
  }
  if (data.addr_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }
  if (data.size_ > I2C_SOC_TRANSFER_COUNT_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  return ValidateSlaveAddress(slave_addr);
}

ErrorCode HPMI2C::SetConfig(Configuration config)
{
  if (i2c_ == nullptr)
  {
    return ErrorCode::PTR_NULL;
  }
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }
  if ((i2c_get_status(i2c_) & I2C_STATUS_BUSBUSY_MASK) != 0U)
  {
    return ErrorCode::BUSY;
  }

  return ApplyConfig(config);
}

ErrorCode HPMI2C::Read(uint16_t slave_addr, RawData read_data, Callback callback,
                       bool in_isr)
{
  if (read_data.size_ > 0U && read_data.addr_ == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }
  if (read_data.size_ > I2C_SOC_TRANSFER_COUNT_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  const ErrorCode addr_ans = ValidateSlaveAddress(slave_addr);
  if (addr_ans != ErrorCode::OK)
  {
    return addr_ans;
  }
  if (read_data.size_ == 0U)
  {
    return FinishOperation(callback, in_isr, ErrorCode::OK);
  }
  return StartAsyncTransfer(slave_addr, {}, {}, read_data, true, callback, in_isr);
}

ErrorCode HPMI2C::DoSequenceWrite(uint16_t slave_addr, ConstRawData write_data,
                                  SequenceFrame frame, bool check_ack)
{
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }

  ErrorCode ans = EnsureControllerReady();
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  hpm_stat_t status;
  if (address_mode_ == AddressMode::ADDR_10BIT)
  {
    uint16_t flags = I2C_FLAG_WRITE_CHECK_ACK;
    if (!check_ack)
    {
      flags = 0U;
    }
    switch (frame)
    {
      case SequenceFrame::FIRST:
        flags |= 0U;
        flags |= I2C_FLAG_ADDR_10_BIT;
        flags |= I2C_FLAG_NO_STOP;
        break;
      case SequenceFrame::NEXT:
        flags |= I2C_FLAG_ADDR_10_BIT | I2C_NO_START | I2C_NO_ADDRESS | I2C_FLAG_NO_STOP;
        break;
      case SequenceFrame::LAST:
      default:
        flags |= I2C_FLAG_ADDR_10_BIT | I2C_NO_START | I2C_NO_ADDRESS;
        break;
    }
    const hpm_stat_t raw_status = DoManualTransferWithFlags(
        slave_addr, RawData(const_cast<void*>(write_data.addr_), write_data.size_),
        flags);
    status = raw_status;
  }
  else
  {
    status = i2c_master_seq_transmit_check_ack(
        i2c_, slave_addr,
        const_cast<uint8_t*>(static_cast<const uint8_t*>(write_data.addr_)),
        static_cast<uint32_t>(write_data.size_), ConvertSequenceFrame(frame), check_ack);
  }

  ans = ConvertStatus(status);
  if (ShouldRecover(status))
  {
    RecoverController();
  }
  return ans;
}

ErrorCode HPMI2C::DoSequenceRead(uint16_t slave_addr, RawData read_data,
                                 SequenceFrame frame)
{
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }

  ErrorCode ans = EnsureControllerReady();
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  hpm_stat_t status;
  if (address_mode_ == AddressMode::ADDR_10BIT)
  {
    uint16_t flags = I2C_FLAG_READ | I2C_FLAG_ADDR_10_BIT;
    switch (frame)
    {
      case SequenceFrame::FIRST:
        flags |= I2C_FLAG_NO_STOP;
        break;
      case SequenceFrame::NEXT:
        flags |= I2C_NO_START | I2C_NO_ADDRESS | I2C_FLAG_NO_STOP;
        break;
      case SequenceFrame::LAST:
      default:
        flags |= I2C_NO_START | I2C_NO_ADDRESS;
        break;
    }
    status = DoManualTransferWithFlags(slave_addr, read_data, flags);
  }
  else
  {
    status = i2c_master_seq_receive(
        i2c_, slave_addr, static_cast<uint8_t*>(read_data.addr_),
        static_cast<uint32_t>(read_data.size_), ConvertSequenceFrame(frame));
  }

  ans = ConvertStatus(status);
  if (ShouldRecover(status))
  {
    RecoverController();
  }
  return ans;
}

ErrorCode HPMI2C::DoTransferWithFlags(uint16_t slave_addr, RawData data, uint16_t flags)
{
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }

  ErrorCode ans = EnsureControllerReady();
  if (ans != ErrorCode::OK)
  {
    return ans;
  }

  const uint16_t final_flags = BuildTransferFlags(flags);
  const hpm_stat_t status = DoManualTransferWithFlags(slave_addr, data, final_flags);
  ans = ConvertStatus(status);
  if (ShouldRecover(status))
  {
    RecoverController();
  }
  return ans;
}

hpm_stat_t HPMI2C::DoManualTransferWithFlags(uint16_t slave_addr, RawData data,
                                             uint16_t flags)
{
  if (AsyncTransferActive())
  {
    return status_i2c_bus_busy;
  }

  return DoManualTransferWithFlagsImpl(i2c_, slave_addr, data, flags, wait_policy_);
}

ErrorCode HPMI2C::SequenceWrite(uint16_t slave_addr, ConstRawData write_data,
                                SequenceFrame frame, bool check_ack, Callback callback,
                                bool in_isr)
{
  const ErrorCode arg_ans = ValidateTransferArgs(slave_addr, write_data, false);
  if (arg_ans != ErrorCode::OK)
  {
    return arg_ans;
  }
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }
  return FinishOperation(callback, in_isr,
                         DoSequenceWrite(slave_addr, write_data, frame, check_ack));
}

ErrorCode HPMI2C::SequenceRead(uint16_t slave_addr, RawData read_data,
                               SequenceFrame frame, Callback callback, bool in_isr)
{
  const ErrorCode arg_ans = ValidateTransferArgs(slave_addr, read_data, false);
  if (arg_ans != ErrorCode::OK)
  {
    return arg_ans;
  }
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }
  return FinishOperation(callback, in_isr, DoSequenceRead(slave_addr, read_data, frame));
}

ErrorCode HPMI2C::TransferWithFlags(uint16_t slave_addr, RawData data, uint16_t flags,
                                    Callback callback, bool in_isr)
{
  const ErrorCode arg_ans = ValidateTransferArgs(slave_addr, data, false);
  if (arg_ans != ErrorCode::OK)
  {
    return arg_ans;
  }
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }
  return FinishOperation(callback, in_isr, DoTransferWithFlags(slave_addr, data, flags));
}

ErrorCode HPMI2C::TransferWithFlags(uint16_t slave_addr, ConstRawData data,
                                    uint16_t flags, Callback callback, bool in_isr)
{
  const ErrorCode arg_ans = ValidateTransferArgs(slave_addr, data, false);
  if (arg_ans != ErrorCode::OK)
  {
    return arg_ans;
  }
  if (AsyncTransferActive())
  {
    return ErrorCode::BUSY;
  }
  return FinishOperation(
      callback, in_isr,
      DoTransferWithFlags(slave_addr, RawData(const_cast<void*>(data.addr_), data.size_),
                          static_cast<uint16_t>(flags & ~I2C_FLAG_READ)));
}

ErrorCode HPMI2C::Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData write_data,
                        Callback callback, bool in_isr)
{
  if ((prefix.size_ > 0U && prefix.addr_ == nullptr) ||
      (write_data.size_ > 0U && write_data.addr_ == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (prefix.size_ > I2C_SOC_TRANSFER_COUNT_MAX ||
      write_data.size_ > (I2C_SOC_TRANSFER_COUNT_MAX - prefix.size_))
  {
    return ErrorCode::SIZE_ERR;
  }
  const ErrorCode addr_ans = ValidateSlaveAddress(slave_addr);
  if (addr_ans != ErrorCode::OK)
  {
    return addr_ans;
  }
  if (prefix.size_ == 0U && write_data.size_ == 0U)
  {
    return FinishOperation(callback, in_isr, ErrorCode::OK);
  }
  return StartAsyncTransfer(slave_addr, prefix, write_data, {}, false, callback, in_isr);
}

ErrorCode HPMI2C::WriteRead(uint16_t slave_addr, ConstRawData write_data,
                            RawData read_data, Callback callback, bool in_isr)
{
  if ((write_data.size_ > 0U && write_data.addr_ == nullptr) ||
      (read_data.size_ > 0U && read_data.addr_ == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  if (write_data.size_ > I2C_SOC_TRANSFER_COUNT_MAX ||
      read_data.size_ > I2C_SOC_TRANSFER_COUNT_MAX)
  {
    return ErrorCode::SIZE_ERR;
  }
  const ErrorCode addr_ans = ValidateSlaveAddress(slave_addr);
  if (addr_ans != ErrorCode::OK)
  {
    return addr_ans;
  }
  if (write_data.size_ == 0U && read_data.size_ == 0U)
  {
    return FinishOperation(callback, in_isr, ErrorCode::OK);
  }
  return StartAsyncTransfer(slave_addr, write_data, {}, read_data, true, callback,
                            in_isr);
}

#else

extern "C" void libxr_hpm_i2c_process_interrupt(LibXRHpmI2cType* ptr) { UNUSED(ptr); }

HPMI2C::HPMI2C(LibXRHpmI2cType* i2c, clock_name_t clock, RawData dma_buff,
               I2C::Configuration config, uint32_t irq_priority, bool enable_dma)
    : i2c_(i2c),
      clock_(clock),
      irq_priority_(irq_priority),
      current_config_(config),
      async_timeout_cond_(OnTimeoutCheck, OnTimeoutDone, this),
      dma_enabled_(enable_dma),
      dma_buff_(dma_buff)
{
  REQUIRE(irq_priority_ >= 1U);
#if defined(HPM_PLIC) && defined(PLIC_INFO_MAX_PRIORITY_GET)
  REQUIRE(irq_priority_ <= PLIC_INFO_MAX_PRIORITY_GET(HPM_PLIC->INFO));
#endif
  (void)i2c_;
  (void)clock_;
}

bool HPMI2C::OnTimeoutCheck(void* arg)
{
  UNUSED(arg);
  return true;
}

void HPMI2C::OnTimeoutDone(void* arg, ErrorCode result)
{
  UNUSED(arg);
  UNUSED(result);
}

ErrorCode HPMI2C::EnsureAsyncI2cIrqRegistered() { return ErrorCode::NOT_SUPPORT; }

ErrorCode HPMI2C::SetAddressMode(AddressMode mode)
{
  address_mode_ = mode;
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::ConvertStatus(hpm_stat_t status)
{
  UNUSED(status);
  return ErrorCode::NOT_SUPPORT;
}

uint16_t HPMI2C::BuildTransferFlags(uint16_t flags) const { return flags; }

ErrorCode HPMI2C::DoSequenceWrite(uint16_t slave_addr, ConstRawData write_data,
                                  SequenceFrame frame, bool check_ack)
{
  UNUSED(slave_addr);
  UNUSED(write_data);
  UNUSED(frame);
  UNUSED(check_ack);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::DoSequenceRead(uint16_t slave_addr, RawData read_data,
                                 SequenceFrame frame)
{
  UNUSED(slave_addr);
  UNUSED(read_data);
  UNUSED(frame);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::DoTransferWithFlags(uint16_t slave_addr, RawData data, uint16_t flags)
{
  UNUSED(slave_addr);
  UNUSED(data);
  UNUSED(flags);
  return ErrorCode::NOT_SUPPORT;
}

hpm_stat_t HPMI2C::DoManualTransferWithFlags(uint16_t slave_addr, RawData data,
                                             uint16_t flags)
{
  UNUSED(slave_addr);
  UNUSED(data);
  UNUSED(flags);
  return status_fail;
}

ErrorCode HPMI2C::EnsureClockReady() { return ErrorCode::NOT_SUPPORT; }

ErrorCode HPMI2C::EnsureControllerReady() { return ErrorCode::NOT_SUPPORT; }

ErrorCode HPMI2C::ApplyConfig(const Configuration& config)
{
  current_config_ = config;
  configured_ = false;
  return ErrorCode::NOT_SUPPORT;
}

bool HPMI2C::ShouldRecover(hpm_stat_t status)
{
  UNUSED(status);
  return false;
}

void HPMI2C::RecoverController() {}

void HPMI2C::RecoverControllerInIsr() {}

void HPMI2C::TryRecoverBusLines() {}

ErrorCode HPMI2C::SetConfig(Configuration config)
{
  current_config_ = config;
  configured_ = false;
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::Read(uint16_t slave_addr, RawData read_data, Callback callback,
                       bool in_isr)
{
  UNUSED(slave_addr);
  UNUSED(read_data);
  UNUSED(callback);
  UNUSED(in_isr);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData write_data,
                        Callback callback, bool in_isr)
{
  UNUSED(slave_addr);
  UNUSED(prefix);
  UNUSED(write_data);
  UNUSED(callback);
  UNUSED(in_isr);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::WriteRead(uint16_t slave_addr, ConstRawData write_data,
                            RawData read_data, Callback callback, bool in_isr)
{
  UNUSED(slave_addr);
  UNUSED(write_data);
  UNUSED(read_data);
  UNUSED(callback);
  UNUSED(in_isr);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::SequenceWrite(uint16_t slave_addr, ConstRawData write_data,
                                SequenceFrame frame, bool check_ack, Callback callback,
                                bool in_isr)
{
  UNUSED(slave_addr);
  UNUSED(write_data);
  UNUSED(frame);
  UNUSED(check_ack);
  UNUSED(callback);
  UNUSED(in_isr);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::SequenceRead(uint16_t slave_addr, RawData read_data,
                               SequenceFrame frame, Callback callback, bool in_isr)
{
  UNUSED(slave_addr);
  UNUSED(read_data);
  UNUSED(frame);
  UNUSED(callback);
  UNUSED(in_isr);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::TransferWithFlags(uint16_t slave_addr, RawData data, uint16_t flags,
                                    Callback callback, bool in_isr)
{
  UNUSED(slave_addr);
  UNUSED(data);
  UNUSED(flags);
  UNUSED(callback);
  UNUSED(in_isr);
  return ErrorCode::NOT_SUPPORT;
}

ErrorCode HPMI2C::TransferWithFlags(uint16_t slave_addr, ConstRawData data,
                                    uint16_t flags, Callback callback, bool in_isr)
{
  UNUSED(slave_addr);
  UNUSED(data);
  UNUSED(flags);
  UNUSED(callback);
  UNUSED(in_isr);
  return ErrorCode::NOT_SUPPORT;
}

#endif
