#include "hpm_hardware_id.hpp"

#include "hpm_otp_drv.h"
#include "hpm_soc.h"

namespace LibXR
{

HPMHardwareID::HPMHardwareID() noexcept
{
#if defined(OTP_TABLE_UUID_OFFSET) && defined(OTP_TABLE_UUID_BIT_LENGTH)
  constexpr uint32_t WORD_COUNT = OTP_TABLE_UUID_BIT_LENGTH / 32U;
  static_assert(WORD_COUNT > 0U && (WORD_COUNT * sizeof(uint32_t)) <= MAX_SIZE,
                "HPM OTP UUID length exceeds HardwareID::MAX_SIZE.");
  uint32_t words[WORD_COUNT]{};
  bool any_nonzero = false;
  for (uint32_t i = 0U; i < WORD_COUNT; ++i)
  {
    words[i] = otp_read_from_shadow(OTP_TABLE_UUID_OFFSET + i);
    if (words[i] != 0U)
    {
      any_nonzero = true;
    }
  }
  if (any_nonzero)
  {
    Assign(words, sizeof(words));
  }
#endif
}

}  // namespace LibXR
