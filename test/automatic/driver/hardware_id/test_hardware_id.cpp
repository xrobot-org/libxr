/**
 * @file test_hardware_id.cpp
 * @brief HardwareID 值语义、Linux 解析及 USB UID 复制生命周期测试 /
 *        Tests for HardwareID value semantics, Linux parser, and USB UID copy lifetime.
 *
 * 验证 HardwareID 无隐式转换、固定 16 字节按值拷贝及超长复位，验证 LinuxHardwareID 的
 * machine-id 严格解析边界，并确认 DescriptorStrings 构造后释放或覆写源 UID 缓冲区仍能
 * 正确生成序列号描述符。
 * Verifies HardwareID value semantics (non-convertible to ConstRawData, 16-byte cap,
 * copy/move safety), strict LinuxHardwareID machine-id hex parsing, and DescriptorStrings
 * UID lifetime decoupling when the source buffer or temporary is destroyed.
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

constexpr auto kTestLangPack = LibXR::USB::DescriptorStrings::MakeLanguagePack(
    LibXR::USB::DescriptorStrings::Language::EN_US, "XRobot", "HardwareIDTest", "XR-");

void CheckCoreValueSemantics()
{
  static_assert(std::is_trivially_copyable_v<LibXR::HardwareID>);
  static_assert(std::is_trivially_destructible_v<LibXR::HardwareID>);
  static_assert(!std::is_convertible_v<LibXR::HardwareID, LibXR::ConstRawData>);
  static_assert(!std::is_convertible_v<LibXR::HardwareID, LibXR::RawData>);
  static_assert(!std::is_convertible_v<LibXR::LinuxHardwareID, LibXR::ConstRawData>);
  static_assert(!std::is_constructible_v<LibXR::ConstRawData, const LibXR::HardwareID&>);
  static_assert(sizeof(LibXR::HardwareID) <= 20U);

  LibXR::HardwareID empty_id;
  TEST_ASSERT(empty_id.Empty());
  TEST_ASSERT(empty_id.Size() == 0U);
  TEST_ASSERT(empty_id.Data().addr_ == nullptr);
  TEST_ASSERT(empty_id.Data().size_ == 0U);

  const uint8_t src12[12] = {0x10U, 0x21U, 0x32U, 0x43U, 0x54U, 0x65U,
                             0x76U, 0x87U, 0x98U, 0xA9U, 0xBAU, 0xCBU};
  LibXR::HardwareID id12(LibXR::ConstRawData{src12, sizeof(src12)});
  TEST_ASSERT(!id12.Empty());
  TEST_ASSERT(id12.Size() == sizeof(src12));
  TEST_ASSERT(id12.Data().addr_ != nullptr && id12.Data().addr_ != src12);
  TEST_ASSERT(std::memcmp(id12.Data().addr_, src12, sizeof(src12)) == 0);

  const uint8_t src16[16] = {0x01U, 0x23U, 0x45U, 0x67U, 0x89U, 0xABU, 0xCDU, 0xEFU,
                             0xFEU, 0xDCU, 0xBAU, 0x98U, 0x76U, 0x54U, 0x32U, 0x10U};
  LibXR::HardwareID id16(LibXR::ConstRawData{src16, sizeof(src16)});
  TEST_ASSERT(!id16.Empty());
  TEST_ASSERT(id16.Size() == 16U);
  TEST_ASSERT(std::memcmp(id16.Data().addr_, src16, sizeof(src16)) == 0);

  // 超过 16 字节或空指针均置为空，不得持有外部悬空指针
  // Oversized (>16 B) or null input must reset to empty without holding external pointers
  uint8_t oversized[17]{};
  std::memset(oversized, 0x5AU, sizeof(oversized));
  LibXR::HardwareID over_id(LibXR::ConstRawData{oversized, sizeof(oversized)});
  TEST_ASSERT(over_id.Empty());
  TEST_ASSERT(over_id.Size() == 0U);
  TEST_ASSERT(over_id.Data().addr_ == nullptr);

  LibXR::HardwareID null_nonempty(LibXR::ConstRawData{nullptr, 4U});
  TEST_ASSERT(null_nonempty.Empty());
  TEST_ASSERT(null_nonempty.Data().addr_ == nullptr);

  LibXR::HardwareID copy_id(id12);
  TEST_ASSERT(copy_id.Size() == 12U);
  TEST_ASSERT(copy_id.Data().addr_ != id12.Data().addr_);
  TEST_ASSERT(std::memcmp(copy_id.Data().addr_, src12, sizeof(src12)) == 0);

  copy_id = copy_id;  // 自赋值保持完好 / self-assignment intact
  TEST_ASSERT(copy_id.Size() == 12U);
  TEST_ASSERT(std::memcmp(copy_id.Data().addr_, src12, sizeof(src12)) == 0);

  copy_id = empty_id;
  TEST_ASSERT(copy_id.Empty());
}

void CheckLinuxMachineIdParser()
{
  uint8_t out[16]{};

  const char* kValidNl = "0123456789abcdefABCDEF0123456789\n";
  TEST_ASSERT(LibXR::LinuxHardwareID::ParseMachineIdHex(kValidNl, 33U, out));
  TEST_ASSERT(out[0] == 0x01U && out[7] == 0xEFU && out[8] == 0xABU && out[15] == 0x89U);

  const char* kValidRaw = "0123456789abcdefABCDEF0123456789";
  TEST_ASSERT(LibXR::LinuxHardwareID::ParseMachineIdHex(kValidRaw, 32U, out));

  const char* kValidCrlf = "0123456789abcdefABCDEF0123456789\r\n";
  TEST_ASSERT(LibXR::LinuxHardwareID::ParseMachineIdHex(kValidCrlf, 34U, out));

  const char* kAllZero = "00000000000000000000000000000000\n";
  std::memset(out, 0xA5U, sizeof(out));
  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(kAllZero, 33U, out));
  for (uint8_t b : out)
  {
    TEST_ASSERT(b == 0xA5U);
  }

  const char* kUninit = "uninitialized\n";
  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(kUninit, 14U, out));

  const char* kTrailingGarbage = "0123456789abcdefABCDEF0123456789x\n";
  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(kTrailingGarbage, 34U, out));

  const char* kMultiLine = "0123456789abcdefABCDEF0123456789\n0\n";
  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(kMultiLine, 35U, out));

  const char* kBadHex = "0123456789abcdefABCDEF012345678g\n";
  std::memset(out, 0xA5U, sizeof(out));
  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(kBadHex, 33U, out));
  for (uint8_t b : out)
  {
    TEST_ASSERT(b == 0xA5U);
  }

  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(nullptr, 32U, out));
  TEST_ASSERT(!LibXR::LinuxHardwareID::ParseMachineIdHex(kValidRaw, 32U, nullptr));

  LibXR::LinuxHardwareID live_id;
  if (!live_id.Empty())
  {
    TEST_ASSERT(live_id.Size() == 16U);
    TEST_ASSERT(live_id.Data().addr_ != nullptr);
  }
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
        {&kTestLangPack}, static_cast<const uint8_t*>(raw.addr_), raw.size_);

    // 在构造之后立即覆写栈上临时对象并离开作用域
    // Clobber the source HardwareID immediately after construction and leave scope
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
  // "XR-" (3 chars = 6 B) + 4 UID bytes (8 hex chars = 16 B) + 2 B header = 24 B
  TEST_ASSERT(desc.size_ == 24U);
  TEST_ASSERT(buf[0] == 24U && buf[1] == 0x03U);

  const char expected[] = "XR-12AB00EF";
  for (size_t i = 0U; i < 11U; ++i)
  {
    TEST_ASSERT(buf[2U + i * 2U] == static_cast<uint8_t>(expected[i]));
    TEST_ASSERT(buf[2U + i * 2U + 1U] == 0x00U);
  }
}

}  // namespace

void test_hardware_id()
{
  CheckCoreValueSemantics();
  CheckLinuxMachineIdParser();
  CheckUsbUidCopyLifetime();
}
