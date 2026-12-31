/**
 * @file test_hardware_id.cpp
 * @brief HardwareID value semantics, Linux parser, and USB UID copy lifetime tests.
 */

#include <cstring>
#include <new>
#include <type_traits>

#include "desc_str.hpp"
#include "hardware_id.hpp"
#include "linux_hardware_id.hpp"
#include "test_assert.hpp"

namespace
{
constexpr auto TEST_LANG_PACK = LibXR::USB::DescriptorStrings::MakeLanguagePack(
    LibXR::USB::DescriptorStrings::Language::EN_US, "XRobot", "HardwareIDTest", "XR-");

void CheckCoreValueSemantics()
{
  static_assert(std::is_trivially_copyable_v<LibXR::HardwareID> &&
                std::is_trivially_destructible_v<LibXR::HardwareID> &&
                !std::is_convertible_v<LibXR::HardwareID, LibXR::ConstRawData> &&
                !std::is_convertible_v<LibXR::HardwareID, LibXR::RawData> &&
                !std::is_convertible_v<LibXR::LinuxHardwareID, LibXR::ConstRawData> &&
                !std::is_constructible_v<LibXR::ConstRawData, const LibXR::HardwareID&> &&
                sizeof(LibXR::HardwareID) <= 20U);

  LibXR::HardwareID empty_id;
  const uint8_t src12[12] = {0x10U, 0x21U, 0x32U, 0x43U, 0x54U, 0x65U,
                             0x76U, 0x87U, 0x98U, 0xA9U, 0xBAU, 0xCBU};
  const uint8_t src16[16] = {0x01U, 0x23U, 0x45U, 0x67U, 0x89U, 0xABU, 0xCDU, 0xEFU,
                             0xFEU, 0xDCU, 0xBAU, 0x98U, 0x76U, 0x54U, 0x32U, 0x10U};
  uint8_t oversized[17]{};
  std::memset(oversized, 0x5AU, sizeof(oversized));
  LibXR::HardwareID id12(LibXR::ConstRawData{src12, 12U}),
      id16(LibXR::ConstRawData{src16, 16U}), over_id(LibXR::ConstRawData{oversized, 17U}),
      null_nonempty(LibXR::ConstRawData{nullptr, 4U}), copy_id(id12);
  TEST_ASSERT(empty_id.Empty() && empty_id.Size() == 0U &&
              empty_id.Data().addr_ == nullptr && !id12.Empty() && id12.Size() == 12U &&
              id12.Data().addr_ != src12 &&
              std::memcmp(id12.Data().addr_, src12, 12U) == 0 && !id16.Empty() &&
              id16.Size() == 16U && std::memcmp(id16.Data().addr_, src16, 16U) == 0 &&
              over_id.Empty() && over_id.Data().addr_ == nullptr &&
              null_nonempty.Empty() && null_nonempty.Data().addr_ == nullptr &&
              copy_id.Size() == 12U && copy_id.Data().addr_ != id12.Data().addr_ &&
              std::memcmp(copy_id.Data().addr_, src12, 12U) == 0);
  copy_id = copy_id;
  TEST_ASSERT(copy_id.Size() == 12U &&
              std::memcmp(copy_id.Data().addr_, src12, 12U) == 0);
  copy_id = empty_id;
  TEST_ASSERT(copy_id.Empty());
}

void CheckLinuxMachineIdParser()
{
  uint8_t out[16]{};
  const char* valid_raw = "0123456789abcdefABCDEF0123456789";
  for (auto [s, len] : {std::pair{"0123456789abcdefABCDEF0123456789\n", size_t{33U}},
                        std::pair{valid_raw, size_t{32U}},
                        std::pair{"0123456789abcdefABCDEF0123456789\r\n", size_t{34U}}})
  {
    std::memset(out, 0, sizeof(out));
    TEST_ASSERT(LibXR::LinuxHardwareID::ParseMachineIdHex(s, len, out) &&
                out[0] == 0x01U && out[7] == 0xEFU && out[8] == 0xABU &&
                out[15] == 0x89U);
  }
  for (auto [s, len] : {std::pair{"00000000000000000000000000000000\n", size_t{33U}},
                        std::pair{"uninitialized\n", size_t{14U}},
                        std::pair{"0123456789abcdefABCDEF0123456789x\n", size_t{34U}},
                        std::pair{"0123456789abcdefABCDEF0123456789\n0\n", size_t{35U}},
                        std::pair{"0123456789abcdefABCDEF012345678g\n", size_t{33U}}})
  {
    std::memset(out, 0xA5U, sizeof(out));
    TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(s, len, out));
    for (uint8_t b : out)
    {
      TEST_ASSERT(b == 0xA5U);
    }
  }
  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(nullptr, 32U, out) &&
              !LibXR::LinuxHardwareID::ParseMachineIdHex(valid_raw, 32U, nullptr));
  LibXR::LinuxHardwareID live_id;
  TEST_ASSERT(live_id.Empty() ||
              (live_id.Size() == 16U && live_id.Data().addr_ != nullptr));
}

void CheckUsbUidCopyLifetime()
{
  const uint8_t uid_bytes[4] = {0x12U, 0xABU, 0x00U, 0xEFU};
  alignas(LibXR::USB::DescriptorStrings)
      uint8_t storage[sizeof(LibXR::USB::DescriptorStrings)]{};
  LibXR::USB::DescriptorStrings* strings = nullptr;
  {
    LibXR::HardwareID temp_id(LibXR::ConstRawData{uid_bytes, sizeof(uid_bytes)});
    const auto raw = temp_id.Data();
    strings = new (storage) LibXR::USB::DescriptorStrings(
        {&TEST_LANG_PACK}, static_cast<const uint8_t*>(raw.addr_), raw.size_);
    const uint8_t clobber[4] = {0xFFU, 0xFFU, 0xFFU, 0xFFU};
    temp_id = LibXR::HardwareID(LibXR::ConstRawData{clobber, sizeof(clobber)});
    TEST_ASSERT(temp_id.Size() == sizeof(clobber));
  }
  TEST_ASSERT(
      strings->GenerateString(
          LibXR::USB::DescriptorStrings::Index::SERIAL_NUMBER_STRING,
          static_cast<uint16_t>(LibXR::USB::DescriptorStrings::Language::EN_US)) ==
      LibXR::ErrorCode::OK);
  const auto desc = strings->GetData();
  const auto* buf = static_cast<const uint8_t*>(desc.addr_);
  TEST_ASSERT(desc.size_ == 24U && buf[0] == 24U && buf[1] == 0x03U);
  const char expected[] = "XR-12AB00EF";
  for (size_t i = 0U; i < 11U; ++i)
  {
    TEST_ASSERT(buf[2U + i * 2U] == static_cast<uint8_t>(expected[i]) &&
                buf[2U + i * 2U + 1U] == 0x00U);
  }
}
}  // namespace

void test_hardware_id()
{
  CheckCoreValueSemantics();
  CheckLinuxMachineIdParser();
  CheckUsbUidCopyLifetime();
}
