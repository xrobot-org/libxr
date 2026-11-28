#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include "stm32_can.hpp"
#include "test_assert.hpp"

extern "C"
{
  CAN_TypeDef g_stm32_can1_regs{};
  CAN_TypeDef g_stm32_can2_regs{};
}

namespace
{
struct BxCanStubState
{
  std::mutex mtx;
  uint32_t mailbox_mask = 0U;  // bit 0..2 occupied
  bool force_next_add_fail = false;
  bool started = false;
  uint32_t deactivate_calls = 0U;
  uint32_t stop_calls = 0U;
  uint32_t start_calls = 0U;
  uint32_t activate_calls = 0U;
  uint32_t reset_error_calls = 0U;
  std::function<void()> on_stop_hook;
  std::function<void()> on_zero_tsr_hook;
  std::atomic<uint32_t> active_add_calls{0U};
  std::vector<uint32_t> transmitted_ids;

  void UpdateTsr(CAN_TypeDef* regs) const
  {
    uint32_t tsr = 0U;
    if (started)
    {
      if ((mailbox_mask & 1U) == 0U)
      {
        tsr |= CAN_TSR_TME0;
      }
      if ((mailbox_mask & 2U) == 0U)
      {
        tsr |= CAN_TSR_TME1;
      }
      if ((mailbox_mask & 4U) == 0U)
      {
        tsr |= CAN_TSR_TME2;
      }
      if (force_next_add_fail)
      {
        tsr |= CAN_TSR_TME0;
      }
    }
    regs->TSR = tsr;
  }

  void Reset(CAN_TypeDef* regs)
  {
    std::lock_guard<std::mutex> lk(mtx);
    mailbox_mask = 0U;
    force_next_add_fail = false;
    started = false;
    deactivate_calls = 0U;
    stop_calls = 0U;
    start_calls = 0U;
    activate_calls = 0U;
    reset_error_calls = 0U;
    on_stop_hook = nullptr;
    on_zero_tsr_hook = nullptr;
    regs->TSR.on_zero_read.store(nullptr, std::memory_order_relaxed);
    active_add_calls.store(0U, std::memory_order_relaxed);
    transmitted_ids.clear();
    UpdateTsr(regs);
  }
};

BxCanStubState g_bxcan_state;

void DispatchBxCanZeroTsrHook()
{
  std::function<void()> hook;
  {
    std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
    hook = std::move(g_bxcan_state.on_zero_tsr_hook);
  }
  if (hook)
  {
    hook();
  }
}
}  // namespace

extern "C"
{
  HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*)
  {
    return HAL_OK;
  }

  HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* hcan)
  {
    std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
    ++g_bxcan_state.start_calls;
    g_bxcan_state.started = true;
    g_bxcan_state.mailbox_mask = 0U;
    g_bxcan_state.force_next_add_fail = false;
    g_bxcan_state.UpdateTsr(hcan->Instance);
    return HAL_OK;
  }

  HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* hcan)
  {
    std::function<void()> hook;
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      ++g_bxcan_state.stop_calls;
      g_bxcan_state.started = false;
      g_bxcan_state.UpdateTsr(hcan->Instance);
      hook = std::move(g_bxcan_state.on_stop_hook);
    }
    if (hook)
    {
      hook();
    }
    return HAL_OK;
  }

  HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*, uint32_t)
  {
    std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
    ++g_bxcan_state.activate_calls;
    return HAL_OK;
  }

  HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef*, uint32_t)
  {
    std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
    ++g_bxcan_state.deactivate_calls;
    return HAL_OK;
  }

  HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef* hcan,
                                         const CAN_TxHeaderTypeDef* pHeader,
                                         const uint8_t[], uint32_t* pTxMailbox)
  {
    const uint32_t prev =
        g_bxcan_state.active_add_calls.fetch_add(1U, std::memory_order_acq_rel);
    TEST_ASSERT(prev == 0U);

    HAL_StatusTypeDef res = HAL_ERROR;
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      if (!g_bxcan_state.started || g_bxcan_state.force_next_add_fail)
      {
        g_bxcan_state.force_next_add_fail = false;
        g_bxcan_state.UpdateTsr(hcan->Instance);
        res = HAL_ERROR;
      }
      else
      {
        for (uint32_t mb = 0U; mb < 3U; ++mb)
        {
          if ((g_bxcan_state.mailbox_mask & (1U << mb)) == 0U)
          {
            g_bxcan_state.mailbox_mask |= (1U << mb);
            *pTxMailbox = (1U << mb);
            g_bxcan_state.transmitted_ids.push_back(
                pHeader->IDE == CAN_ID_EXT ? pHeader->ExtId : pHeader->StdId);
            g_bxcan_state.UpdateTsr(hcan->Instance);
            res = HAL_OK;
            break;
          }
        }
      }
    }

    const uint32_t after =
        g_bxcan_state.active_add_calls.fetch_sub(1U, std::memory_order_acq_rel);
    TEST_ASSERT(after == 1U);
    return res;
  }

  HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, uint32_t,
                                         CAN_RxHeaderTypeDef*, uint8_t[])
  {
    return HAL_ERROR;
  }

  HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef*)
  {
    std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
    ++g_bxcan_state.reset_error_calls;
    return HAL_OK;
  }

  uint32_t HAL_RCC_GetPCLK1Freq(void) { return 42000000U; }
}

void RunStm32CanProdTests()
{
  using namespace LibXR;

  g_stm32_can1_regs = {};
  g_bxcan_state.Reset(CAN1);
  CAN_HandleTypeDef hcan{CAN1};
  STM32CAN can(&hcan, 4U);

  auto make_pack = [](uint32_t id)
  {
    CAN::ClassicPack p{};
    p.id = id;
    p.type = CAN::Type::STANDARD;
    p.dlc = 4U;
    return p;
  };

  // 1. 填满 3 个硬件邮箱，触发 retry 槽与软件队列 FULL，再通过真实邮箱完成回调排空。
  // Saturate 3 HW mailboxes, capture retry slot, hit FULL, then drain via real HAL IRQ
  // callbacks.
  TEST_ASSERT(can.AddMessage(make_pack(0x10U)) == ErrorCode::OK);
  TEST_ASSERT(can.AddMessage(make_pack(0x11U)) == ErrorCode::OK);
  TEST_ASSERT(can.AddMessage(make_pack(0x12U)) == ErrorCode::OK);
  TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 3U);

  {
    std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
    g_bxcan_state.force_next_add_fail = true;
    g_bxcan_state.UpdateTsr(CAN1);
  }
  TEST_ASSERT(can.AddMessage(make_pack(0x13U)) == ErrorCode::OK);
  TEST_ASSERT(can.tx_retry_valid_);
  TEST_ASSERT(can.tx_retry_pack_.id == 0x13U);

  TEST_ASSERT(can.AddMessage(make_pack(0x14U)) == ErrorCode::OK);
  TEST_ASSERT(can.AddMessage(make_pack(0x15U)) == ErrorCode::OK);
  TEST_ASSERT(can.AddMessage(make_pack(0x16U)) == ErrorCode::OK);
  TEST_ASSERT(can.AddMessage(make_pack(0x17U)) == ErrorCode::OK);
  TEST_ASSERT(can.AddMessage(make_pack(0x18U)) == ErrorCode::FULL);

  for (uint32_t i = 0U; i < 6U; ++i)
  {
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.mailbox_mask &= ~(1U << (i % 3U));
      g_bxcan_state.UpdateTsr(CAN1);
    }
    if ((i % 3U) == 0U)
    {
      HAL_CAN_TxMailbox0CompleteCallback(&hcan);
    }
    else if ((i % 3U) == 1U)
    {
      HAL_CAN_TxMailbox1CompleteCallback(&hcan);
    }
    else
    {
      HAL_CAN_TxMailbox2CompleteCallback(&hcan);
    }
  }

  TEST_ASSERT(!can.tx_retry_valid_);
  TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 8U);
  for (uint32_t i = 0U; i < 8U; ++i)
  {
    TEST_ASSERT(g_bxcan_state.transmitted_ids[i] == 0x10U + i);
  }

  // 1b. 验证 SetConfig 纯参数 ARG_ERR（含 uint32_t 加法回绕）在关中断/Stop 之前返回：
  // 零 HAL 调用、零 MCR/BTR 写入，且控制器保持运行状态。
  // Pure-parameter ARG_ERR (including overflow) returns before Deactivate/Stop/MCR write.
  {
    const uint32_t init_mcr = 0U;
    const uint32_t init_btr =
        ((3U - 1U) << CAN_BTR_BRP_Pos) | ((10U - 1U) << CAN_BTR_TS1_Pos) |
        ((3U - 1U) << CAN_BTR_TS2_Pos) | ((1U - 1U) << CAN_BTR_SJW_Pos);
    CAN1->MCR = init_mcr;
    CAN1->BTR = init_btr;

    auto assert_arg_err_untouched = [&](const CAN::Configuration& bad)
    {
      const uint32_t d0 = g_bxcan_state.deactivate_calls;
      const uint32_t st0 = g_bxcan_state.stop_calls;
      const uint32_t sr0 = g_bxcan_state.start_calls;
      const uint32_t a0 = g_bxcan_state.activate_calls;
      TEST_ASSERT(can.SetConfig(bad) == ErrorCode::ARG_ERR);
      TEST_ASSERT(g_bxcan_state.started);
      TEST_ASSERT(g_bxcan_state.deactivate_calls == d0);
      TEST_ASSERT(g_bxcan_state.stop_calls == st0);
      TEST_ASSERT(g_bxcan_state.start_calls == sr0);
      TEST_ASSERT(g_bxcan_state.activate_calls == a0);
      TEST_ASSERT(CAN1->MCR == init_mcr);
      TEST_ASSERT(CAN1->BTR == init_btr);
    };

    CAN::Configuration bad{};
    bad.mode.one_shot = true;
    bad.bit_timing.brp = 1025U;
    assert_arg_err_untouched(bad);

    bad = {};
    bad.mode.one_shot = true;
    bad.bit_timing.prop_seg = UINT32_MAX;
    bad.bit_timing.phase_seg1 = 2U;
    assert_arg_err_untouched(bad);

    bad = {};
    bad.bit_timing.prop_seg = 10U;
    bad.bit_timing.phase_seg1 = 8U;
    assert_arg_err_untouched(bad);

    bad = {};
    bad.bit_timing.phase_seg2 = 9U;
    assert_arg_err_untouched(bad);

    bad = {};
    bad.bit_timing.sjw = 5U;
    assert_arg_err_untouched(bad);

    bad = {};
    bad.bit_timing.phase_seg2 = 2U;
    bad.bit_timing.sjw = 3U;
    assert_arg_err_untouched(bad);
  }

  // 2. 停机重配 SetConfig() 恢复：无新 AddMessage() 与完成回调时须自动续发滞留帧。
  // SetConfig() recovery resumes stranded retry + queued frames with zero new AddMessage.
  {
    std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
    g_bxcan_state.transmitted_ids.clear();
    g_bxcan_state.mailbox_mask = 0x7U;
    g_bxcan_state.force_next_add_fail = true;
    g_bxcan_state.UpdateTsr(CAN1);
  }
  TEST_ASSERT(can.AddMessage(make_pack(0x20U)) == ErrorCode::OK);
  TEST_ASSERT(can.tx_retry_valid_);
  TEST_ASSERT(can.AddMessage(make_pack(0x21U)) == ErrorCode::OK);
  TEST_ASSERT(g_bxcan_state.transmitted_ids.empty());

  CAN::Configuration cfg{};
  cfg.bit_timing.brp = 3U;
  cfg.bit_timing.prop_seg = 4U;
  cfg.bit_timing.phase_seg1 = 6U;
  cfg.bit_timing.phase_seg2 = 3U;
  cfg.bit_timing.sjw = 1U;
  TEST_ASSERT(can.SetConfig(cfg) == ErrorCode::OK);
  TEST_ASSERT(!can.tx_retry_valid_);
  TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 2U);
  TEST_ASSERT(g_bxcan_state.transmitted_ids[0] == 0x20U);
  TEST_ASSERT(g_bxcan_state.transmitted_ids[1] == 0x21U);

  // 2b. 停机窗口确定性注入：在 HAL_CAN_Stop 期间入队，SetConfig() 结束后自动续发。
  // Stop-window deterministic injection inside HAL_CAN_Stop.
  {
    uint32_t stop_hook_ran = 0U;
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.transmitted_ids.clear();
      g_bxcan_state.mailbox_mask = 0U;
      g_bxcan_state.UpdateTsr(CAN1);
      g_bxcan_state.on_stop_hook = [&]
      {
        ++stop_hook_ran;
        TEST_ASSERT(can.AddMessage(make_pack(0x25U)) == ErrorCode::OK);
        TEST_ASSERT(g_bxcan_state.transmitted_ids.empty());
      };
    }
    TEST_ASSERT(can.SetConfig(cfg) == ErrorCode::OK);
    TEST_ASSERT(stop_hook_ran == 1U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 1U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids[0] == 0x25U);
  }

  // 2c. Owner 退出窗口确定性注入：第 3 个邮箱填满后，TxService 读到 TSR==0 准备退出循环
  // 瞬间释放邮箱并触发重入 AddMessage + TxMailbox0CompleteCallback；须由
  // SerializedService 退出前重检 PENDING 续发第 4 帧。 Owner-exit-window deterministic
  // injection via TSR==0 read hook.
  {
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.transmitted_ids.clear();
      g_bxcan_state.mailbox_mask = 0U;
      g_bxcan_state.UpdateTsr(CAN1);
    }
    TEST_ASSERT(can.AddMessage(make_pack(0x60U)) == ErrorCode::OK);
    TEST_ASSERT(can.AddMessage(make_pack(0x61U)) == ErrorCode::OK);
    TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 2U);

    uint32_t exit_hook_ran = 0U;
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.on_zero_tsr_hook = [&]
      {
        ++exit_hook_ran;
        {
          std::lock_guard<std::mutex> inner(g_bxcan_state.mtx);
          TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 3U);
          g_bxcan_state.mailbox_mask &= ~1U;
          g_bxcan_state.UpdateTsr(CAN1);
        }
        TEST_ASSERT(can.AddMessage(make_pack(0x63U)) == ErrorCode::OK);
        HAL_CAN_TxMailbox0CompleteCallback(&hcan);
        {
          std::lock_guard<std::mutex> inner(g_bxcan_state.mtx);
          TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 3U);
        }
      };
    }
    CAN1->TSR.on_zero_read.store(&DispatchBxCanZeroTsrHook, std::memory_order_release);

    TEST_ASSERT(can.AddMessage(make_pack(0x62U)) == ErrorCode::OK);
    TEST_ASSERT(exit_hook_ran == 1U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 4U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids[0] == 0x60U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids[1] == 0x61U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids[2] == 0x62U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids[3] == 0x63U);
  }

  // 2d. 发送邮箱错误（one_shot ALST / TERR）回调续发验证：
  // HAL_CAN_IRQHandler 清除 RQCPx 后仅触发 HAL_CAN_ErrorCallback 而非
  // TxMailbox*CompleteCallback；须按 ProcessErrorInterrupt -> HAL_CAN_ResetError ->
  // TxService 顺序续发 retry 槽与软件队列中的挂起帧。
  // TX mailbox error callback resume (ALST/TERR): HAL_CAN_ErrorCallback must dispatch
  // error callback, reset HAL error, then resume stranded retry + queued frames.
  {
    struct ErrorCbProbe
    {
      uint32_t calls = 0U;
      uint32_t reset_calls_during_cb = 0U;
      size_t tx_size_during_cb = 0U;
      uint32_t last_error_id = 0U;
    } probe{};

    auto err_cb = CAN::Callback::Create(
        [](bool in_isr, ErrorCbProbe* p, const CAN::ClassicPack& pack)
        {
          TEST_ASSERT(in_isr);
          TEST_ASSERT(pack.type == CAN::Type::ERROR);
          ++p->calls;
          p->last_error_id = pack.id;
          std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
          p->reset_calls_during_cb = g_bxcan_state.reset_error_calls;
          p->tx_size_during_cb = g_bxcan_state.transmitted_ids.size();
        },
        &probe);
    can.Register(err_cb, CAN::Type::ERROR, CAN::FilterMode::ID_MASK, 0U, 0U);

    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.transmitted_ids.clear();
      g_bxcan_state.mailbox_mask = 0U;
      g_bxcan_state.reset_error_calls = 0U;
      g_bxcan_state.UpdateTsr(CAN1);
    }
    TEST_ASSERT(can.AddMessage(make_pack(0x80U)) == ErrorCode::OK);
    TEST_ASSERT(can.AddMessage(make_pack(0x81U)) == ErrorCode::OK);
    TEST_ASSERT(can.AddMessage(make_pack(0x82U)) == ErrorCode::OK);
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.force_next_add_fail = true;
      g_bxcan_state.UpdateTsr(CAN1);
    }
    TEST_ASSERT(can.AddMessage(make_pack(0x83U)) == ErrorCode::OK);  // retry slot
    TEST_ASSERT(can.AddMessage(make_pack(0x84U)) == ErrorCode::OK);  // software queue
    TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 3U);

    // 模拟邮箱 0 因 ALST/TERR 腾空，仅进入 HAL_CAN_ErrorCallback。
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.mailbox_mask &= ~1U;
      CAN1->ESR = (0x03U << 4);  // ACK error LEC
      g_bxcan_state.UpdateTsr(CAN1);
    }
    HAL_CAN_ErrorCallback(&hcan);
    TEST_ASSERT(probe.calls == 1U);
    TEST_ASSERT(probe.last_error_id ==
                static_cast<uint32_t>(CAN::ErrorID::CAN_ERROR_ID_ACK));
    TEST_ASSERT(probe.reset_calls_during_cb == 0U);
    TEST_ASSERT(probe.tx_size_during_cb == 3U);
    TEST_ASSERT(g_bxcan_state.reset_error_calls == 1U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 4U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids[3] == 0x83U);

    // 模拟邮箱 1 再次因错误腾空，续发软件队列中的 0x84U。
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.mailbox_mask &= ~2U;
      g_bxcan_state.UpdateTsr(CAN1);
    }
    HAL_CAN_ErrorCallback(&hcan);
    TEST_ASSERT(probe.calls == 2U);
    TEST_ASSERT(g_bxcan_state.reset_error_calls == 2U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == 5U);
    TEST_ASSERT(g_bxcan_state.transmitted_ids[4] == 0x84U);
  }

  // 3. 多线程并发 AddMessage() 与 HAL_CAN_TxMailbox*CompleteCallback 交错。
  // Multi-thread stress: concurrent AddMessage() vs TX mailbox completion callbacks.
  {
    {
      std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
      g_bxcan_state.transmitted_ids.clear();
      g_bxcan_state.mailbox_mask = 0U;
      g_bxcan_state.UpdateTsr(CAN1);
    }

    constexpr uint32_t TOTAL = 250U;
    std::atomic<uint32_t> prod_done{0U};
    std::thread irq_thread(
        [&]
        {
          uint32_t mb = 0U;
          for (;;)
          {
            bool freed = false;
            {
              std::lock_guard<std::mutex> lk(g_bxcan_state.mtx);
              if ((g_bxcan_state.mailbox_mask & (1U << mb)) != 0U)
              {
                g_bxcan_state.mailbox_mask &= ~(1U << mb);
                g_bxcan_state.UpdateTsr(CAN1);
                freed = true;
              }
              else if (prod_done.load(std::memory_order_acquire) != 0U &&
                       g_bxcan_state.transmitted_ids.size() >= TOTAL)
              {
                break;
              }
            }
            if (freed)
            {
              if (mb == 0U)
              {
                HAL_CAN_TxMailbox0CompleteCallback(&hcan);
              }
              else if (mb == 1U)
              {
                HAL_CAN_TxMailbox1CompleteCallback(&hcan);
              }
              else
              {
                HAL_CAN_TxMailbox2CompleteCallback(&hcan);
              }
            }
            else
            {
              std::this_thread::yield();
            }
            mb = (mb + 1U) % 3U;
          }
        });

    for (uint32_t i = 0U; i < TOTAL; ++i)
    {
      while (can.AddMessage(make_pack(0x100U + i)) == ErrorCode::FULL)
      {
        std::this_thread::yield();
      }
    }
    prod_done.store(1U, std::memory_order_release);
    irq_thread.join();

    TEST_ASSERT(g_bxcan_state.transmitted_ids.size() == TOTAL);
    for (uint32_t i = 0U; i < TOTAL; ++i)
    {
      TEST_ASSERT(g_bxcan_state.transmitted_ids[i] == 0x100U + i);
    }
  }
}
