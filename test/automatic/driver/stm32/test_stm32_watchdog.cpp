/**
 * @file test_stm32_watchdog.cpp
 * @brief STM32Watchdog 延迟提交、重复 Start 与中段故障恢复回归测试 /
 *        STM32Watchdog deferred commit, duplicate Start, and mid-op failure regression
 * tests.
 */

#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "stm32_watchdog.hpp"

#define CHECK(expr)                                                                 \
  do                                                                                \
  {                                                                                 \
    if (!(expr))                                                                    \
    {                                                                               \
      std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #expr); \
      std::abort();                                                                 \
    }                                                                               \
  } while (false)

IWDG_TypeDef g_mock_iwdg = {};
uint32_t g_mock_primask = 0;

static int g_init_calls = 0;
static int g_refresh_calls = 0;
static HAL_StatusTypeDef g_next_init_status = HAL_OK;
static LibXR::STM32Watchdog* g_reentrant_wdg = nullptr;
static LibXR::ErrorCode g_reentrant_feed_rc = LibXR::ErrorCode::OK;
static LibXR::ErrorCode g_reentrant_start_rc = LibXR::ErrorCode::OK;

static uint32_t g_reentrant_feed_interval_at_busy = 0;

extern "C"
{
  void libxr_fatal_error(const char*, uint32_t, bool) { CHECK(false); }
  void libxr_fatal_error_and_print(const char*, uint32_t, bool) { CHECK(false); }

  HAL_StatusTypeDef HAL_IWDG_Init(IWDG_HandleTypeDef* hiwdg)
  {
    ++g_init_calls;
    hiwdg->Instance->PR = hiwdg->Init.Prescaler;
    hiwdg->Instance->RLR = hiwdg->Init.Reload;
    if (g_reentrant_wdg != nullptr)
    {
      LibXR::STM32Watchdog* w = g_reentrant_wdg;
      g_reentrant_wdg = nullptr;
      g_reentrant_feed_rc = w->Feed();
      g_reentrant_feed_interval_at_busy = w->auto_feed_interval_ms;
      g_reentrant_start_rc = w->Start();
    }
    return g_next_init_status;
  }

  HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef*)
  {
    ++g_refresh_calls;
    return HAL_OK;
  }
}

namespace LibXR
{
void Thread::Sleep(uint32_t) {}
}  // namespace LibXR

int main()
{
  // 1) 正常构造 + Start()，然后通过 SetConfig() 挂起缩窗更新。
  // 1) Normal construct + Start(), then stage a shorter window via SetConfig().
  IWDG_HandleTypeDef hiwdg{};
  LibXR::STM32Watchdog wdg(&hiwdg, 3000U, 1000U, 32000U);
  CHECK(g_init_calls == 1);
  CHECK(wdg.timeout_ms_ == 3000U);
  CHECK(wdg.auto_feed_interval_ms == 1000U);
  const uint32_t orig_pr = hiwdg.Instance->PR;
  const uint32_t orig_rlr = hiwdg.Instance->RLR;

  CHECK(wdg.SetConfig({100U, 50U}) == LibXR::ErrorCode::OK);
  CHECK(g_init_calls == 1);
  CHECK(wdg.timeout_ms_ == 3000U);
  CHECK(wdg.auto_feed_interval_ms == 1000U);
  CHECK(hiwdg.Instance->PR == orig_pr);
  CHECK(hiwdg.Instance->RLR == orig_rlr);

  // 2) 重复 Start() 不得调用 HAL_IWDG_Init()，也不得在自动线程休眠期间通过 Feed()
  // 提前缩窗。 2) Duplicate Start() must neither call HAL_IWDG_Init() nor call Feed()
  // early.
  CHECK(wdg.Start() == LibXR::ErrorCode::OK);
  CHECK(g_init_calls == 1);
  CHECK(g_refresh_calls == 0);
  CHECK(wdg.timeout_ms_ == 3000U);
  CHECK(wdg.auto_feed_interval_ms == 1000U);
  CHECK(hiwdg.Instance->PR == orig_pr);

  // 3) SR 更新忙位未清零时，Feed() 仅喂狗保活，保持挂起待下次重试。
  // 3) When SR update bits are busy, Feed() refreshes only and keeps pending staged.
  hiwdg.Instance->SR = IWDG_SR_PVU;
  CHECK(wdg.Feed() == LibXR::ErrorCode::OK);
  CHECK(g_init_calls == 1);
  CHECK(g_refresh_calls == 1);
  CHECK(wdg.timeout_ms_ == 3000U);

  // 4) SR 清零但 HAL_IWDG_Init 超时：刷新保活、钳位更短喂狗周期、保留挂起。
  // 4) SR clears but HAL_IWDG_Init times out: refresh, clamp feed_ms, keep pending.
  hiwdg.Instance->SR = 0U;
  g_next_init_status = HAL_TIMEOUT;
  CHECK(wdg.Feed() == LibXR::ErrorCode::FAILED);
  CHECK(g_init_calls == 2);
  CHECK(g_refresh_calls == 2);
  CHECK(wdg.auto_feed_interval_ms == 50U);

  // 5) 并发重入 Feed() 时若存在更短挂起配置，应先钳位 auto_feed_interval_ms 并返回
  // BUSY。 5) Re-entrant Feed() clamps auto_feed_interval_ms to shorter pending feed_ms
  // and returns BUSY.
  g_next_init_status = HAL_OK;
  CHECK(wdg.SetConfig({80U, 20U}) == LibXR::ErrorCode::OK);
  g_reentrant_wdg = &wdg;
  CHECK(wdg.Feed() == LibXR::ErrorCode::OK);
  CHECK(g_reentrant_feed_rc == LibXR::ErrorCode::BUSY);
  CHECK(g_reentrant_feed_interval_at_busy == 20U);
  CHECK(g_reentrant_start_rc == LibXR::ErrorCode::OK);
  CHECK(g_init_calls == 3);
  CHECK(wdg.timeout_ms_ == 80U);
  CHECK(wdg.auto_feed_interval_ms == 20U);

  // 6) 首次 Start() 遇到 HAL_TIMEOUT 也必须置 started_=true，避免后续重复 Start() 重试。
  // 6) Initial Start() returning HAL_TIMEOUT still sets started_=true so retry Start() is
  // a no-op.
  g_init_calls = 0;
  g_refresh_calls = 0;
  g_next_init_status = HAL_TIMEOUT;
  IWDG_HandleTypeDef hiwdg2{};
  LibXR::STM32Watchdog wdg2(&hiwdg2, 1000U, 250U, 32000U);
  CHECK(g_init_calls == 1);
  CHECK(g_refresh_calls == 1);
  CHECK(wdg2.Start() == LibXR::ErrorCode::OK);
  CHECK(g_init_calls == 1);

  return 0;
}
