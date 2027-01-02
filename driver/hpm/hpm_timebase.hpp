#pragma once

#include "hpm_clock_drv.h"
#include "hpm_mchtmr_drv.h"
#include "hpm_soc.h"
#include "timebase.hpp"

namespace LibXR
{

/**
 * @class HPMTimebase
 * @brief HPM MCHTMR 时间基准实现 / HPM MCHTMR timebase implementation.
 * @note 裸机（system/none）须由板级调用 `DriverAsyncCondition::RegisterTickSource()`
 *       并每毫秒调用 `OnTick()`；RTOS 由系统层提供节拍。
 *       Bare-metal (`system/none`) must call `DriverAsyncCondition::RegisterTickSource()`
 *       and `OnTick()` every ms; RTOS builds provide ticks via the system layer.
 */
class HPMTimebase : public Timebase
{
 public:
  /**
   * @brief 构造 HPM 时间基对象 / Construct an HPM timebase object.
   * @param timer MCHTMR 外设基地址 / MCHTMR base address.
   * @param clock 定时器时钟源 / Clock source used by the timer.
   */
  HPMTimebase(MCHTMR_Type* timer = HPM_MCHTMR, clock_name_t clock = clock_mchtmr0);
};

}  // namespace LibXR
