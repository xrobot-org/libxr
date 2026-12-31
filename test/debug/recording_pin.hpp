/**
 * @file recording_pin.hpp
 * @brief Debug GPIO 测试共用的记录引脚桩类 / Shared recording GPIO stub for debug tests
 */

#pragma once

#include <vector>

#include "gpio.hpp"

namespace LibXRDebugTest
{

class RecordingPin : public LibXR::GPIO
{
 public:
  RecordingPin() = default;
  explicit RecordingPin(bool initial_level) : level(initial_level) {}

  bool Read() override { return level; }

  void Write(bool value) override
  {
    level = value;
    writes.push_back(value);
  }

  LibXR::ErrorCode EnableInterrupt() override { return LibXR::ErrorCode::OK; }
  LibXR::ErrorCode DisableInterrupt() override { return LibXR::ErrorCode::OK; }

  LibXR::ErrorCode SetConfig(Configuration cfg) override
  {
    last_cfg = cfg;
    ++cfg_calls;
    return LibXR::ErrorCode::OK;
  }

  bool level = false;
  Configuration last_cfg{};
  unsigned cfg_calls = 0u;
  std::vector<bool> writes;
};

}  // namespace LibXRDebugTest
