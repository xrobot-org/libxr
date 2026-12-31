/**
 * @file test_usb_core_contracts.cpp
 * @brief USB 核心构造前置契约负向测试 / USB core construction contract REQUIRE tests
 */

#include <sys/wait.h>
#include <unistd.h>

#include <cstdio>
#include <type_traits>

#include "desc_cfg.hpp"
#include "desc_str.hpp"
#include "device_class.hpp"
#include "device_composition.hpp"
#include "ep_pool.hpp"
#include "test_assert.hpp"
#include "usb_service.hpp"
#include "winusb_msos20.hpp"

namespace
{
template <typename T>
constexpr bool NCM = !std::is_copy_constructible_v<T> && !std::is_move_constructible_v<T>;
static_assert(NCM<LibXR::USB::DeviceFeatureBuildContext> &&
              NCM<LibXR::USB::DeviceFeatureCollector>);

using namespace LibXR;
using namespace LibXR::USB;
constexpr auto PACK = DescriptorStrings::MakeLanguagePack(
    DescriptorStrings::Language::EN_US, "M", "P", "S");
#define XR_R4(x) x, x, x, x
#define XR_R16(x) XR_R4(x), XR_R4(x), XR_R4(x), XR_R4(x)
#define XR_R64(x) XR_R16(x), XR_R16(x), XR_R16(x), XR_R16(x)
#define XR_R127(x) \
  XR_R64(x), XR_R16(x), XR_R16(x), XR_R16(x), XR_R4(x), XR_R4(x), XR_R4(x), x, x, x
#define XR_R255(x) XR_R64(x), XR_R64(x), XR_R127(x)
#define XR_R256(x) XR_R64(x), XR_R64(x), XR_R64(x), XR_R64(x)

class StubSvc final : public DeviceService
{
 protected:
  void ServiceHardware(bool) override {}
  void MaskInterrupt() override {}
  void UnmaskInterrupt() override {}
};
class GuidClass final : public DeviceClass
{
 protected:
  size_t GetInterfaceCount() const override { return 1U; }
  bool HasIAD() const override { return false; }
  size_t GetMaxConfigSize() const override { return 9U; }
  ErrorCode WriteDescriptors(const EndpointPool&, Speed, uint8_t,
                             ConstRawData& b) override
  {
    return (b = {nullptr, 0U}, ErrorCode::OK);
  }
  ErrorCode BindEndpoints(EndpointPool&, uint8_t, bool) override { return ErrorCode::OK; }
  void UnbindEndpoints(EndpointPool&, bool) override {}
  void CollectDeviceFeatures(const DeviceFeatureCollector& c) const override
  {
    WinUsbMsOs20::ContributeInterfaceGuid(c, "{12345678-1234-1234-1234-1234567890AB}");
  }
};
template <size_t N>
class StubItem final : public ConfigDescriptorItem
{
 public:
  void BindEndpoints(EndpointPool&, uint8_t, bool) override {}
  void UnbindEndpoints(EndpointPool&, bool) override {}
  size_t GetMaxConfigSize() override { return N; }
  size_t GetInterfaceCount() override { return 1U; }
  bool HasIAD() override { return false; }
};
}  // namespace

void test_usb_core_contracts()
{
  StubItem<16U> s1;
  StubItem<32U> s2;
  TEST_ASSERT(!ConfigDescriptor::CalcMaxConfigSize({}) &&
              ConfigDescriptor::CalcMaxConfigSize({{}}) ==
                  sizeof(ConfigDescriptorItem::Header) &&
              ConfigDescriptor::CalcMaxConfigSize({{&s1, nullptr}, {&s1, &s2}}) ==
                  sizeof(ConfigDescriptorItem::Header) + 48U);
  for (int id = 0; id < 6; ++id)
  {
    std::fflush(nullptr);
    const pid_t child = fork();
    TEST_ASSERT(child >= 0);
    if (child == 0)
    {
      auto cb =
          Assert::FatalCallback::Create([](bool isr, int, const char* f, uint32_t l)
                                        { _exit((!isr && !f && l == 0U) ? 43 : 44); }, 0);
      Assert::RegisterFatalErrorCallback(cb);
      EndpointPool p;
      StubSvc s;
      GuidClass a, b;
      const std::initializer_list<DeviceClass*> empty = {}, pair = {&a, &b};
      volatile char f = 'A';
      char nn[2] = {f, f};
      if (id == 0)
        DeviceComposition(p, s, {&PACK}, {});
      else if (id == 1)
        DeviceComposition(p, s, {&PACK}, {{nullptr}});
      else if (id == 2)
        DeviceComposition(p, s, {&PACK}, {XR_R256(empty)});
      else if (id == 3)
        DescriptorStrings({XR_R127(&PACK)});
      else if (id == 4)
        DescriptorStrings::MakeLanguagePack(DescriptorStrings::Language::EN_US, nn, "P",
                                            "S");
      else
        DeviceComposition(p, s, {&PACK}, {XR_R255(pair)});
      _exit(0);
    }
    int st = 0;
    TEST_ASSERT(waitpid(child, &st, 0) == child && WIFEXITED(st) &&
                WEXITSTATUS(st) == 43);
  }
}
