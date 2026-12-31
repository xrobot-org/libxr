#pragma once

/**
 * @file class_lifecycle_test_common.hpp
 * @brief USB 设备类测试共用生命周期与辅助函数 / Shared lifecycle and helper utilities
 *        for USB device-class tests
 */

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <vector>

#include "fake_usb.hpp"
#include "test_assert.hpp"

namespace UsbClassTest
{
using namespace FakeUsbTest;

inline Bytes Pattern(size_t size, uint8_t seed, uint8_t step = 7U)
{
  Bytes bytes(size);
  for (size_t i = 0; i < size; ++i)
  {
    bytes[i] = static_cast<uint8_t>(seed + i * step);
  }
  return bytes;
}

inline uint16_t Le16(const Bytes& b, size_t at)
{
  return static_cast<uint16_t>(b[at] | (b[at + 1U] << 8U));
}

inline void RefusedAll(FakeUsb& dev, FakeHw& hw,
                       std::initializer_list<SetupPacket> setups)
{
  for (const SetupPacket& setup : setups)
  {
    Refused(dev, hw, setup);
  }
}

/// 验证全速/高速配置描述符、字符串描述符与未配置拒绝，再完成绑定 / Check FS/HS config,
/// string descriptor, unconfigured refusal, then bind
inline Bytes CheckDescriptorBasics(FakeUsb& dev, FakeHw& hw, size_t cfg_len,
                                   uint8_t num_itfs, uint8_t str_idx, size_t str_chars)
{
  dev.Init(false);
  dev.Reset(Speed::FULL);
  const Bytes fs = GetDescriptor(dev, hw, 2U, 0U, 255U);
  TEST_ASSERT(fs.size() == cfg_len && fs[2] == cfg_len && fs[4] == num_itfs);
  const Bytes hs = GetDescriptor(dev, hw, 7U, 0U, 255U);
  TEST_ASSERT(hs.size() == cfg_len && hs[1] == 7U);
  const Bytes name = GetDescriptor(dev, hw, 3U, str_idx, 255U, 0x0409U);
  TEST_ASSERT(name.size() == 2U + 2U * str_chars && name[2] == 'X');
  SetAddress(dev, hw);
  SetConfiguration(dev, hw, 1U);
  return fs;
}

/// 触发四种在途解绑之一：0=配置0, 1=复位, 2=重设配置1, 3=Deinit / Trigger one of four
/// in-flight unbind paths: 0=cfg0, 1=reset, 2=re-set cfg1, 3=Deinit
inline void TriggerUnbind(FakeUsb& dev, FakeHw& hw, int how)
{
  switch (how)
  {
    case 0:
      SetConfiguration(dev, hw, 0U);
      break;
    case 1:
      dev.Reset();
      break;
    case 2:
      SetConfiguration(dev, hw, 1U);
      break;
    default:
      dev.Deinit(false);
      break;
  }
}

/// 在非重设配置1的解绑后恢复到已配置状态 / Restore configured state after non-rebind
/// unbind (how != 2)
inline void RebindAfterUnbind(FakeUsb& dev, FakeHw& hw, int how)
{
  if (how == 2)
  {
    return;
  }
  if (how == 3)
  {
    dev.Init(false);
  }
  if (how != 0)
  {
    dev.Reset();
    SetAddress(dev, hw, 7U);
  }
  SetConfiguration(dev, hw, 1U);
}

}  // namespace UsbClassTest
