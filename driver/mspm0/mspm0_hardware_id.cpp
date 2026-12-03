#include "mspm0_hardware_id.hpp"

#include "ti_msp_dl_config.h"

namespace LibXR
{

MSPM0HardwareID::MSPM0HardwareID() noexcept
{
  uint32_t trace_id = 0U;

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();

#if defined(__MSPM0GX51X_TRIM_CACHE__)
  if (!DL_FactoryRegion_isTrimTableInSram())
  {
    const bool on_hsclk =
        ((DL_SYSCTL_getClockStatus() & SYSCTL_CLKSTATUS_HSCLKMUX_MASK) ==
         DL_SYSCTL_CLK_STATUS_MCLK_SOURCE_HSCLK);
    const bool ws_ge_2 =
        (DL_SYSCTL_getFlashWaitState() != DL_SYSCTL_FLASH_WAIT_STATE_0) &&
        (DL_SYSCTL_getFlashWaitState() != DL_SYSCTL_FLASH_WAIT_STATE_1);
    if (on_hsclk && ws_ge_2)
    {
      __set_PRIMASK(primask);
      return;
    }
    DL_FactoryRegion_initTrimTable();
  }
  trace_id = FACTORYVALUE->TRACEID;
#else
  const uint32_t ctl_backup = DL_CORE_getInstructionConfig();
  DL_CORE_configInstruction(DL_CORE_PREFETCH_ENABLED, DL_CORE_CACHE_DISABLED,
                            DL_CORE_LITERAL_CACHE_ENABLED);
#if defined(SYSCTL_SHUTDNSTORE0_DATA_MASK)
  (void)SYSCTL->SOCLOCK.SHUTDNSTORE0;
#endif
  trace_id = FACTORYREGION->TRACEID;
  CPUSS->CTL = ctl_backup;
#endif

  __set_PRIMASK(primask);

  if (trace_id != 0U)
  {
    Assign(&trace_id, sizeof(trace_id));
  }
}

}  // namespace LibXR
