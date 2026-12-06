/**
 * @file test_hpm_i2c_irq_preemption.cpp
 * @brief Regression test for HPMI2C DMA/I2C IRQ priority monotonicity and preemption.
 */

#include <atomic>
#include <cstdint>
#include <cstring>

#include "hpm_i2c.hpp"
#include "libxr.hpp"
#include "test_assert.hpp"

// Global HPM peripheral/PLIC stub instances referenced by hpm_stubs/hpm_soc.h.
I2C_Type g_stub_hpm_i2c0{};
I2C_Type g_stub_hpm_i2c1{};
DMA_Type g_stub_hpm_hdma{};
PLIC_Type g_stub_hpm_plic{};

namespace
{

bool g_mie_enabled = true;
bool g_pending_i2c0_irq = false;
bool g_inject_arblose_on_disable_irq = false;
void (*g_on_mie_disable_hook)() = nullptr;
void (*g_on_mie_restore_hook)() = nullptr;
hpm_stat_t (*g_on_start_dma_write_hook)(I2C_Type*, uint16_t, uint32_t) = nullptr;

dma_resource_t* g_active_dma_resource = nullptr;
dma_mgr_chn_cb_t g_tc_cb = nullptr;
void* g_tc_ctx = nullptr;
dma_mgr_chn_cb_t g_err_cb = nullptr;
void* g_err_ctx = nullptr;
dma_mgr_chn_cb_t g_abort_cb = nullptr;
void* g_abort_ctx = nullptr;
bool g_dma_channel_enabled = false;
uint32_t g_dma_enable_irq_calls = 0U;

void ResetStubHardware()
{
  g_stub_hpm_i2c0 = I2C_Type{};
  g_stub_hpm_i2c1 = I2C_Type{};
  g_stub_hpm_hdma = DMA_Type{};
  g_stub_hpm_plic = PLIC_Type{};
  g_stub_hpm_plic.INFO = (31U << 16);
  g_mie_enabled = true;
  g_pending_i2c0_irq = false;
  g_inject_arblose_on_disable_irq = false;
  g_on_mie_disable_hook = nullptr;
  g_on_mie_restore_hook = nullptr;
  g_on_start_dma_write_hook = nullptr;
  g_active_dma_resource = nullptr;
  g_tc_cb = nullptr;
  g_tc_ctx = nullptr;
  g_err_cb = nullptr;
  g_err_ctx = nullptr;
  g_abort_cb = nullptr;
  g_abort_ctx = nullptr;
  g_dma_channel_enabled = false;
  g_dma_enable_irq_calls = 0U;
}

}  // namespace

extern "C" void libxr_hpm_i2c_wait_relax_hook(void) {}

uint32_t disable_global_irq(uint32_t mask)
{
  (void)mask;
  const uint32_t prev = g_mie_enabled ? CSR_MSTATUS_MIE_MASK : 0U;
  g_mie_enabled = false;
  if (g_on_mie_disable_hook != nullptr)
  {
    auto hook = g_on_mie_disable_hook;
    g_on_mie_disable_hook = nullptr;
    g_on_mie_restore_hook = nullptr;
    g_on_start_dma_write_hook = nullptr;
    hook();
  }
  return prev;
}

void restore_global_irq(uint32_t state)
{
  g_mie_enabled = (state & CSR_MSTATUS_MIE_MASK) != 0U;
  if (g_mie_enabled && g_on_mie_restore_hook != nullptr)
  {
    auto hook = g_on_mie_restore_hook;
    g_on_mie_restore_hook = nullptr;
    g_on_start_dma_write_hook = nullptr;
    hook();
  }
  if (g_mie_enabled && g_pending_i2c0_irq)
  {
    g_pending_i2c0_irq = false;
    libxr_hpm_i2c_process_interrupt(HPM_I2C0);
  }
}

void intc_m_enable_irq_with_priority(uint32_t irq, uint32_t priority)
{
  intc_set_irq_priority(irq, priority);
}

void intc_m_disable_irq(uint32_t irq) { (void)irq; }

void dma_mgr_init(void) {}

hpm_stat_t dma_mgr_request_resource(dma_resource_t* resource)
{
  if (resource == nullptr)
  {
    return status_invalid_argument;
  }
  resource->base = HPM_HDMA;
  resource->channel = 0U;
  resource->irq_num = IRQn_HDMA;
  g_active_dma_resource = resource;
  return status_success;
}

hpm_stat_t dma_mgr_release_resource(const dma_resource_t* resource)
{
  (void)resource;
  return status_success;
}

void dma_mgr_get_default_chn_config(dma_mgr_chn_conf_t* config)
{
  if (config != nullptr)
  {
    std::memset(config, 0, sizeof(*config));
  }
}

hpm_stat_t dma_mgr_setup_channel(const dma_resource_t* resource,
                                 const dma_mgr_chn_conf_t* config)
{
  (void)resource;
  (void)config;
  return status_success;
}

hpm_stat_t dma_mgr_install_chn_tc_callback(const dma_resource_t* resource,
                                           dma_mgr_chn_cb_t cb, void* cb_data_ptr)
{
  (void)resource;
  g_tc_cb = cb;
  g_tc_ctx = cb_data_ptr;
  return status_success;
}

hpm_stat_t dma_mgr_install_chn_error_callback(const dma_resource_t* resource,
                                              dma_mgr_chn_cb_t cb, void* cb_data_ptr)
{
  (void)resource;
  g_err_cb = cb;
  g_err_ctx = cb_data_ptr;
  return status_success;
}

hpm_stat_t dma_mgr_install_chn_abort_callback(const dma_resource_t* resource,
                                              dma_mgr_chn_cb_t cb, void* cb_data_ptr)
{
  (void)resource;
  g_abort_cb = cb;
  g_abort_ctx = cb_data_ptr;
  return status_success;
}

hpm_stat_t dma_mgr_enable_chn_irq(const dma_resource_t* resource, uint32_t irq_mask)
{
  (void)resource;
  (void)irq_mask;
  return status_success;
}

hpm_stat_t dma_mgr_enable_dma_irq_with_priority(const dma_resource_t* resource,
                                                uint32_t priority)
{
  if (resource == nullptr || resource->irq_num < 1)
  {
    return status_invalid_argument;
  }
  ++g_dma_enable_irq_calls;
  intc_set_irq_priority(static_cast<uint32_t>(resource->irq_num), priority);
  return status_success;
}

hpm_stat_t dma_mgr_enable_channel(const dma_resource_t* resource)
{
  (void)resource;
  g_dma_channel_enabled = true;
  return status_success;
}

hpm_stat_t dma_mgr_disable_channel(const dma_resource_t* resource)
{
  (void)resource;
  g_dma_channel_enabled = false;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_src_addr(const dma_resource_t* resource, uint32_t addr)
{
  (void)resource;
  (void)addr;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_dst_addr(const dma_resource_t* resource, uint32_t addr)
{
  (void)resource;
  (void)addr;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_src_work_mode(const dma_resource_t* resource, uint32_t mode)
{
  (void)resource;
  (void)mode;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_dst_work_mode(const dma_resource_t* resource, uint32_t mode)
{
  (void)resource;
  (void)mode;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_src_addr_ctrl(const dma_resource_t* resource, uint32_t ctrl)
{
  (void)resource;
  (void)ctrl;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_dst_addr_ctrl(const dma_resource_t* resource, uint32_t ctrl)
{
  (void)resource;
  (void)ctrl;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_src_width(const dma_resource_t* resource, uint32_t width)
{
  (void)resource;
  (void)width;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_dst_width(const dma_resource_t* resource, uint32_t width)
{
  (void)resource;
  (void)width;
  return status_success;
}

hpm_stat_t dma_mgr_set_chn_transize(const dma_resource_t* resource, uint32_t size)
{
  (void)resource;
  (void)size;
  return status_success;
}

void dma_clear_transfer_status(DMA_Type* base, uint32_t channel)
{
  if (base != nullptr && channel < 8U)
  {
    base->channel_status[channel] = 0U;
  }
}

hpm_stat_t i2c_master_start_dma_write(I2C_Type* ptr, uint16_t addr, uint32_t size)
{
  if (ptr != nullptr)
  {
    ptr->DATA_COUNT = size;
  }
  if (g_on_start_dma_write_hook != nullptr)
  {
    auto hook = g_on_start_dma_write_hook;
    g_on_start_dma_write_hook = nullptr;
    return hook(ptr, addr, size);
  }
  return status_success;
}

namespace LibXR
{

struct HPMI2CIrqTestAccess
{
  static bool AsyncBusy(const HPMI2C& dev) { return dev.AsyncTransferActive(); }
  static bool DmaDone(const HPMI2C& dev)
  {
    return HPMI2C::AsyncCompletionStateMachine::DmaDone(dev.async_ctx_);
  }
  static bool CmplDone(const HPMI2C& dev)
  {
    return dev.async_ctx_.cmpl_done.load(std::memory_order_acquire);
  }
  static void TriggerDmaTc(HPMI2C& dev) { HPMI2C::OnDmaTcCallback(HPM_HDMA, 0U, &dev); }
  static void TriggerDmaErr(HPMI2C& dev)
  {
    HPMI2C::OnDmaErrorCallback(HPM_HDMA, 0U, &dev);
  }
  static void TriggerDmaAbort(HPMI2C& dev)
  {
    HPMI2C::OnDmaAbortCallback(HPM_HDMA, 0U, &dev);
  }
  static void TriggerI2cIrq(HPMI2C& dev) { libxr_hpm_i2c_process_interrupt(dev.i2c_); }
};

}  // namespace LibXR

namespace
{

using namespace LibXR;

struct ChainContext
{
  HPMI2C* i2c = nullptr;
  uint8_t* tx_b_buf = nullptr;
  WriteOperation op_b{};
  int a_calls = 0;
  ErrorCode a_result = ErrorCode::OK;
  ErrorCode b_submit_result = ErrorCode::FAILED;
  bool b_dma_done_at_submit = true;
  bool b_cmpl_done_at_submit = true;
  int b_calls = 0;
  ErrorCode b_result = ErrorCode::FAILED;
};

void OnTxAComplete(bool in_isr, ChainContext* ctx, ErrorCode status)
{
  (void)in_isr;
  ++ctx->a_calls;
  ctx->a_result = status;
  // Submit transaction B directly from A's completion callback.
  ctx->b_submit_result = ctx->i2c->Write(0x50U, {ctx->tx_b_buf, 4U}, ctx->op_b);
  ctx->b_dma_done_at_submit = HPMI2CIrqTestAccess::DmaDone(*ctx->i2c);
  ctx->b_cmpl_done_at_submit = HPMI2CIrqTestAccess::CmplDone(*ctx->i2c);
}

void OnTxBComplete(bool in_isr, ChainContext* ctx, ErrorCode status)
{
  (void)in_isr;
  ++ctx->b_calls;
  ctx->b_result = status;
}

void TestPlicDmaPriorityMonotonicity()
{
  ResetStubHardware();

  uint8_t buf[4] = {1U, 2U, 3U, 4U};
  I2C::Configuration cfg{400000U};
  HPMI2C i2c0(HPM_I2C0, clock_i2c0, cfg, 2U);
  HPMI2C i2c1(HPM_I2C1, clock_i2c1, cfg, 1U);

  std::atomic<WriteOperation::OperationPollingStatus> poll0{
      WriteOperation::OperationPollingStatus::READY};
  WriteOperation op0(poll0);
  TEST_ASSERT(i2c0.Write(0x50U, {buf, sizeof(buf)}, op0) == ErrorCode::OK);
  TEST_ASSERT(HPM_PLIC->PRIORITY[IRQn_I2C0 - 1U] == 2U);
  TEST_ASSERT(HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] == 2U);

  // Lower-priority HPMI2C instance must not downgrade shared HDMA IRQ priority.
  std::atomic<WriteOperation::OperationPollingStatus> poll1{
      WriteOperation::OperationPollingStatus::READY};
  WriteOperation op1(poll1);
  TEST_ASSERT(i2c1.Write(0x50U, {buf, sizeof(buf)}, op1) == ErrorCode::OK);
  TEST_ASSERT(HPM_PLIC->PRIORITY[IRQn_I2C1 - 1U] == 1U);
  TEST_ASSERT(HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] == 2U);

  // Complete both transfers cleanly.
  HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);
  HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
  HPM_I2C0->DATA_COUNT = 0U;
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);
  TEST_ASSERT(poll0.load() == WriteOperation::OperationPollingStatus::DONE);

  HPMI2CIrqTestAccess::TriggerDmaTc(i2c1);
  HPM_I2C1->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
  HPM_I2C1->DATA_COUNT = 0U;
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c1);
  TEST_ASSERT(poll1.load() == WriteOperation::OperationPollingStatus::DONE);

  // Simulate external caller lowering HDMA priority to 1U; next async op restores >= 2U.
  HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] = 1U;
  poll0.store(WriteOperation::OperationPollingStatus::READY);
  TEST_ASSERT(i2c0.Write(0x50U, {buf, sizeof(buf)}, op0) == ErrorCode::OK);
  TEST_ASSERT(HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] == 2U);

  HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);
  HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
  HPM_I2C0->DATA_COUNT = 0U;
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);

  // Pre-existing higher priority (5U) stays >= 5U.
  ResetStubHardware();
  HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] = 5U;
  HPMI2C i2c0_hi(HPM_I2C0, clock_i2c0, cfg, 3U);
  poll0.store(WriteOperation::OperationPollingStatus::READY);
  TEST_ASSERT(i2c0_hi.Write(0x50U, {buf, sizeof(buf)}, op0) == ErrorCode::OK);
  TEST_ASSERT(HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] == 5U);
  HPMI2CIrqTestAccess::TriggerDmaTc(i2c0_hi);
  HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
  HPM_I2C0->DATA_COUNT = 0U;
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0_hi);
  TEST_ASSERT(poll0.load() == WriteOperation::OperationPollingStatus::DONE);
}

void InjectArbloseInsideCriticalSection()
{
  // While OnDmaTcCallback holds HPMI2CIrqGuard (MIE == false), make ARBLOSE pending.
  TEST_ASSERT(!g_mie_enabled);
  HPM_I2C0->STATUS = I2C_STATUS_ARBLOSE_MASK;
  g_pending_i2c0_irq = true;
}

void TestArblosePreemptionDuringDmaTc()
{
  ResetStubHardware();

  uint8_t buf_a[4] = {0xAAU, 0xBBU, 0xCCU, 0xDDU};
  uint8_t buf_b[4] = {0x11U, 0x22U, 0x33U, 0x44U};
  HPMI2C i2c0(HPM_I2C0, clock_i2c0, {400000U}, 2U);

  ChainContext ctx{};
  ctx.i2c = &i2c0;
  ctx.tx_b_buf = buf_b;
  auto cb_a = WriteOperation::Callback::Create(OnTxAComplete, &ctx);
  auto cb_b = WriteOperation::Callback::Create(OnTxBComplete, &ctx);
  WriteOperation op_a(cb_a);
  ctx.op_b = WriteOperation(cb_b);

  TEST_ASSERT(i2c0.Write(0x50U, {buf_a, sizeof(buf_a)}, op_a) == ErrorCode::OK);
  TEST_ASSERT(HPMI2CIrqTestAccess::AsyncBusy(i2c0));

  // Entering OnDmaTcCallback must disable MIE before AsyncTransferActive/MarkDmaDone,
  // deferring the pending ARBLOSE ISR until HPMI2CIrqGuard exits.
  g_on_mie_disable_hook = InjectArbloseInsideCriticalSection;
  HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);

  TEST_ASSERT(g_mie_enabled);
  TEST_ASSERT(!g_pending_i2c0_irq);
  TEST_ASSERT(ctx.a_calls == 1);
  TEST_ASSERT(ctx.a_result == ErrorCode::TIMEOUT);
  TEST_ASSERT(ctx.b_submit_result == ErrorCode::OK);
  TEST_ASSERT(HPMI2CIrqTestAccess::AsyncBusy(i2c0));
  // Key GPT Court R1 regression assertion: B's dma_done and cmpl_done must stay false!
  TEST_ASSERT(!ctx.b_dma_done_at_submit);
  TEST_ASSERT(!ctx.b_cmpl_done_at_submit);
  TEST_ASSERT(!HPMI2CIrqTestAccess::DmaDone(i2c0));
  TEST_ASSERT(!HPMI2CIrqTestAccess::CmplDone(i2c0));
  TEST_ASSERT(ctx.b_calls == 0);

  // Now finish B normally and verify OK completion.
  HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);
  TEST_ASSERT(HPMI2CIrqTestAccess::DmaDone(i2c0));
  TEST_ASSERT(ctx.b_calls == 0);
  HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
  HPM_I2C0->DATA_COUNT = 0U;
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);
  TEST_ASSERT(ctx.b_calls == 1);
  TEST_ASSERT(ctx.b_result == ErrorCode::OK);
  TEST_ASSERT(!HPMI2CIrqTestAccess::AsyncBusy(i2c0));
}

void TestSymmetricDmaErrorPreemptionBeforeI2cIsr()
{
  ResetStubHardware();

  uint8_t buf_a[4] = {1U, 2U, 3U, 4U};
  uint8_t buf_b[4] = {5U, 6U, 7U, 8U};
  HPMI2C i2c0(HPM_I2C0, clock_i2c0, {400000U}, 1U);

  ChainContext ctx{};
  ctx.i2c = &i2c0;
  ctx.tx_b_buf = buf_b;
  auto cb_a = WriteOperation::Callback::Create(OnTxAComplete, &ctx);
  auto cb_b = WriteOperation::Callback::Create(OnTxBComplete, &ctx);
  WriteOperation op_a(cb_a);
  ctx.op_b = WriteOperation(cb_b);

  TEST_ASSERT(i2c0.Write(0x50U, {buf_a, sizeof(buf_a)}, op_a) == ErrorCode::OK);

  // DMA error fails A, clears I2C status, and A's callback immediately starts B.
  HPMI2CIrqTestAccess::TriggerDmaErr(i2c0);
  TEST_ASSERT(ctx.a_calls == 1);
  TEST_ASSERT(ctx.a_result == ErrorCode::FAILED);
  TEST_ASSERT(ctx.b_submit_result == ErrorCode::OK);
  TEST_ASSERT(!HPMI2CIrqTestAccess::DmaDone(i2c0));
  TEST_ASSERT(!HPMI2CIrqTestAccess::CmplDone(i2c0));

  // Delayed I2C ISR for A runs on cleared B hardware state; must not corrupt B.
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);
  TEST_ASSERT(HPMI2CIrqTestAccess::AsyncBusy(i2c0));
  TEST_ASSERT(!HPMI2CIrqTestAccess::CmplDone(i2c0));
  TEST_ASSERT(ctx.b_calls == 0);

  // Complete B normally.
  HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);
  HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
  HPM_I2C0->DATA_COUNT = 0U;
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);
  TEST_ASSERT(ctx.b_calls == 1);
  TEST_ASSERT(ctx.b_result == ErrorCode::OK);
}

void TestPostDmaDoneErrorAbortIgnored()
{
  ResetStubHardware();

  uint8_t buf[4] = {9U, 8U, 7U, 6U};
  HPMI2C i2c0(HPM_I2C0, clock_i2c0, {400000U}, 1U);
  std::atomic<WriteOperation::OperationPollingStatus> poll{
      WriteOperation::OperationPollingStatus::READY};
  WriteOperation op(poll);

  TEST_ASSERT(i2c0.Write(0x50U, {buf, sizeof(buf)}, op) == ErrorCode::OK);
  HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);
  TEST_ASSERT(HPMI2CIrqTestAccess::DmaDone(i2c0));

  HPMI2CIrqTestAccess::TriggerDmaErr(i2c0);
  HPMI2CIrqTestAccess::TriggerDmaAbort(i2c0);
  TEST_ASSERT(HPMI2CIrqTestAccess::AsyncBusy(i2c0));
  TEST_ASSERT(poll.load() == WriteOperation::OperationPollingStatus::RUNNING);

  HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
  HPM_I2C0->DATA_COUNT = 0U;
  HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);
  TEST_ASSERT(poll.load() == WriteOperation::OperationPollingStatus::DONE);
}

void TestCIsrEntryPreemptedByDmaError()
{
  // Subcase A: DMA Error preempts libxr_hpm_i2c_process_interrupt right after snapshot,
  // clears g_hpm_i2c_instance_map[0] = nullptr, and completes A without chaining B.
  {
    ResetStubHardware();
    HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] = 5U;

    uint8_t buf[4] = {1U, 2U, 3U, 4U};
    HPMI2C i2c0(HPM_I2C0, clock_i2c0, {400000U}, 1U);

    struct SingleCtx
    {
      int calls = 0;
      ErrorCode result = ErrorCode::OK;
    } single_ctx{};

    auto on_complete = [](bool in_isr, SingleCtx* ctx, ErrorCode status)
    {
      (void)in_isr;
      ++ctx->calls;
      ctx->result = status;
    };
    auto cb = WriteOperation::Callback::Create(on_complete, &single_ctx);
    WriteOperation op(cb);

    TEST_ASSERT(i2c0.Write(0x50U, {buf, sizeof(buf)}, op) == ErrorCode::OK);

    static HPMI2C* s_preempt_dev = nullptr;
    s_preempt_dev = &i2c0;
    g_on_mie_restore_hook = []() { HPMI2CIrqTestAccess::TriggerDmaErr(*s_preempt_dev); };

    HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
    HPM_I2C0->DATA_COUNT = 0U;
    libxr_hpm_i2c_process_interrupt(HPM_I2C0);

    TEST_ASSERT(g_mie_enabled);
    TEST_ASSERT(single_ctx.calls == 1);
    TEST_ASSERT(single_ctx.result == ErrorCode::FAILED);
    TEST_ASSERT(!HPMI2CIrqTestAccess::AsyncBusy(i2c0));
  }

  // Subcase B: DMA Error preempts libxr_hpm_i2c_process_interrupt right after snapshot
  // and A's callback immediately submits B; resuming C ISR must not corrupt B.
  {
    ResetStubHardware();
    HPM_PLIC->PRIORITY[IRQn_HDMA - 1U] = 5U;

    uint8_t buf_a[4] = {1U, 2U, 3U, 4U};
    uint8_t buf_b[4] = {5U, 6U, 7U, 8U};
    HPMI2C i2c0(HPM_I2C0, clock_i2c0, {400000U}, 1U);

    ChainContext ctx{};
    ctx.i2c = &i2c0;
    ctx.tx_b_buf = buf_b;
    auto cb_a = WriteOperation::Callback::Create(OnTxAComplete, &ctx);
    auto cb_b = WriteOperation::Callback::Create(OnTxBComplete, &ctx);
    WriteOperation op_a(cb_a);
    ctx.op_b = WriteOperation(cb_b);

    TEST_ASSERT(i2c0.Write(0x50U, {buf_a, sizeof(buf_a)}, op_a) == ErrorCode::OK);

    static HPMI2C* s_preempt_dev = nullptr;
    s_preempt_dev = &i2c0;
    g_on_mie_restore_hook = []() { HPMI2CIrqTestAccess::TriggerDmaErr(*s_preempt_dev); };

    libxr_hpm_i2c_process_interrupt(HPM_I2C0);

    TEST_ASSERT(ctx.a_calls == 1);
    TEST_ASSERT(ctx.a_result == ErrorCode::FAILED);
    TEST_ASSERT(ctx.b_submit_result == ErrorCode::OK);
    TEST_ASSERT(HPMI2CIrqTestAccess::AsyncBusy(i2c0));
    TEST_ASSERT(!HPMI2CIrqTestAccess::DmaDone(i2c0));
    TEST_ASSERT(!HPMI2CIrqTestAccess::CmplDone(i2c0));
    TEST_ASSERT(ctx.b_calls == 0);

    HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);
    HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
    HPM_I2C0->DATA_COUNT = 0U;
    HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);
    TEST_ASSERT(ctx.b_calls == 1);
    TEST_ASSERT(ctx.b_result == ErrorCode::OK);
    TEST_ASSERT(!HPMI2CIrqTestAccess::AsyncBusy(i2c0));
  }
}

void TestStartFailurePreemptedByIsr()
{
  // (a) ISR completes A (short write hits NACK -> CMPL=1, ACK=0) and chains B while
  // i2c_master_start_dma_write is still in flight and subsequently returns no_addr_hit.
  // StartWriteAsync must recognize completion ownership was claimed, leave B intact,
  // avoid a second op_a notification, and return ErrorCode::OK.
  {
    ResetStubHardware();

    uint8_t buf_a[4] = {1U, 2U, 3U, 4U};
    uint8_t buf_b[4] = {5U, 6U, 7U, 8U};
    HPMI2C i2c0(HPM_I2C0, clock_i2c0, {400000U}, 1U);

    ChainContext ctx{};
    ctx.i2c = &i2c0;
    ctx.tx_b_buf = buf_b;
    auto cb_a = WriteOperation::Callback::Create(OnTxAComplete, &ctx);
    auto cb_b = WriteOperation::Callback::Create(OnTxBComplete, &ctx);
    WriteOperation op_a(cb_a);
    ctx.op_b = WriteOperation(cb_b);

    static HPMI2C* s_start_dev = nullptr;
    s_start_dev = &i2c0;
    g_on_start_dma_write_hook = [](I2C_Type* ptr, uint16_t addr,
                                   uint32_t size) -> hpm_stat_t
    {
      (void)ptr;
      (void)addr;
      (void)size;
      HPMI2CIrqTestAccess::TriggerDmaTc(*s_start_dev);
      HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK;
      HPM_I2C0->DATA_COUNT = 0U;
      HPMI2CIrqTestAccess::TriggerI2cIrq(*s_start_dev);
      return status_i2c_no_addr_hit;
    };

    TEST_ASSERT(i2c0.Write(0x50U, {buf_a, sizeof(buf_a)}, op_a) == ErrorCode::OK);
    TEST_ASSERT(ctx.a_calls == 1);
    TEST_ASSERT(ctx.a_result == ErrorCode::NO_RESPONSE);
    TEST_ASSERT(ctx.b_submit_result == ErrorCode::OK);
    TEST_ASSERT(HPMI2CIrqTestAccess::AsyncBusy(i2c0));
    TEST_ASSERT(!HPMI2CIrqTestAccess::DmaDone(i2c0));
    TEST_ASSERT(!HPMI2CIrqTestAccess::CmplDone(i2c0));
    TEST_ASSERT(ctx.b_calls == 0);

    HPMI2CIrqTestAccess::TriggerDmaTc(i2c0);
    HPM_I2C0->STATUS = I2C_STATUS_CMPL_MASK | I2C_STATUS_ACK_MASK;
    HPM_I2C0->DATA_COUNT = 0U;
    HPMI2CIrqTestAccess::TriggerI2cIrq(i2c0);
    TEST_ASSERT(ctx.b_calls == 1);
    TEST_ASSERT(ctx.b_result == ErrorCode::OK);
    TEST_ASSERT(!HPMI2CIrqTestAccess::AsyncBusy(i2c0));
  }

  // (b) Non-preempted start failure: TryAbortAsyncStart claims cleanup, returns
  // ErrorCode::NO_RESPONSE, and outer Write notifies op exactly once.
  {
    ResetStubHardware();

    uint8_t buf[4] = {9U, 8U, 7U, 6U};
    HPMI2C i2c0(HPM_I2C0, clock_i2c0, {400000U}, 1U);

    struct SingleCtx
    {
      int calls = 0;
      ErrorCode result = ErrorCode::OK;
    } single_ctx{};

    auto on_complete = [](bool in_isr, SingleCtx* ctx, ErrorCode status)
    {
      (void)in_isr;
      ++ctx->calls;
      ctx->result = status;
    };
    auto cb = WriteOperation::Callback::Create(on_complete, &single_ctx);
    WriteOperation op(cb);

    g_on_start_dma_write_hook = [](I2C_Type* ptr, uint16_t addr,
                                   uint32_t size) -> hpm_stat_t
    {
      (void)ptr;
      (void)addr;
      (void)size;
      return status_i2c_no_addr_hit;
    };

    TEST_ASSERT(i2c0.Write(0x50U, {buf, sizeof(buf)}, op) == ErrorCode::NO_RESPONSE);
    TEST_ASSERT(single_ctx.calls == 1);
    TEST_ASSERT(single_ctx.result == ErrorCode::NO_RESPONSE);
    TEST_ASSERT(!HPMI2CIrqTestAccess::AsyncBusy(i2c0));
  }
}

}  // namespace

int main()
{
  LibXR::PlatformInit();
  TestPlicDmaPriorityMonotonicity();
  TestArblosePreemptionDuringDmaTc();
  TestSymmetricDmaErrorPreemptionBeforeI2cIsr();
  TestPostDmaDoneErrorAbortIgnored();
  TestCIsrEntryPreemptedByDmaError();
  TestStartFailurePreemptedByIsr();
  return 0;
}
