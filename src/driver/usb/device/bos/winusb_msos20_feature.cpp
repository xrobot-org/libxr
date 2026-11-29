#include "device_class.hpp"
#include "winusb_msos20.hpp"

namespace LibXR::USB::WinUsbMsOs20
{

namespace
{

using Property = DeviceInterfaceGuidsRegProperty<GUID_MULTI_SZ_UTF16_BYTES>;
using ConfigHeader = MsOs20SubsetHeaderConfiguration;
using FunctionHeader = MsOs20SubsetHeaderFunction;

constexpr size_t FEATURES_SIZE = sizeof(MsOs20FeatureCompatibleId) + sizeof(Property);

struct MeasureState
{
  size_t count = 0U;
  size_t subset_total = sizeof(MsOs20SetHeader);
  uint8_t last_config = 0U;
  bool has_entry = false;
};

struct EmitState
{
  uint8_t* out = nullptr;
  size_t total = 0U;
  size_t offset = sizeof(MsOs20SetHeader);
  size_t config_offset = 0U;
  size_t expected_count = 0U;
  size_t emitted = 0U;
  uint8_t last_config = 0U;
  bool has_entry = false;
  bool device_level = false;
};

void CopyBytes(uint8_t* out, size_t total, size_t& offset, const void* source,
               size_t length)
{
  REQUIRE(length <= total - offset);
  LibXR::Memory::FastCopy(out + offset, source, length);
  offset += length;
}

void CloseSubsetLength(uint8_t* out, size_t offset, size_t header_offset,
                       size_t header_size)
{
  const auto length = static_cast<uint16_t>(offset - header_offset);
  LibXR::Memory::FastCopy(out + header_offset + header_size - sizeof(length), &length,
                          sizeof(length));
}

void MeasureVisitor(const DeviceFeatureEntry& entry, void* user_data)
{
  if (entry.payload == nullptr)
  {
    return;
  }
  auto* state = static_cast<MeasureState*>(user_data);
  const bool new_config =
      !state->has_entry || entry.configuration_index != state->last_config;
  const size_t entry_bytes =
      (new_config ? sizeof(ConfigHeader) : 0U) + sizeof(FunctionHeader) + FEATURES_SIZE;
  REQUIRE(entry_bytes <= UINT16_MAX - state->subset_total);
  state->subset_total += entry_bytes;
  state->last_config = entry.configuration_index;
  state->has_entry = true;
  ++state->count;
}

void EmitVisitor(const DeviceFeatureEntry& entry, void* user_data)
{
  if (entry.payload == nullptr)
  {
    return;
  }
  auto* state = static_cast<EmitState*>(user_data);
  REQUIRE(state->emitted < state->expected_count);

  const auto* guid = static_cast<const char*>(entry.payload);
  MsOs20FeatureCompatibleId compat;
  Property property;
  property.Init(guid);

  if (state->device_level)
  {
    CopyBytes(state->out, state->total, state->offset, &compat, sizeof(compat));
    CopyBytes(state->out, state->total, state->offset, &property, sizeof(property));
    ++state->emitted;
    return;
  }

  if (!state->has_entry || entry.configuration_index != state->last_config)
  {
    if (state->has_entry)
    {
      CloseSubsetLength(state->out, state->offset, state->config_offset,
                        sizeof(ConfigHeader));
    }
    state->config_offset = state->offset;
    ConfigHeader config;
    config.bConfigurationValue = entry.configuration_index;
    CopyBytes(state->out, state->total, state->offset, &config, sizeof(config));
    state->last_config = entry.configuration_index;
    state->has_entry = true;
  }

  const size_t function_offset = state->offset;
  FunctionHeader function;
  function.bFirstInterface = entry.first_interface;
  CopyBytes(state->out, state->total, state->offset, &function, sizeof(function));
  CopyBytes(state->out, state->total, state->offset, &compat, sizeof(compat));
  CopyBytes(state->out, state->total, state->offset, &property, sizeof(property));
  CloseSubsetLength(state->out, state->offset, function_offset, sizeof(FunctionHeader));
  ++state->emitted;
}

/**
 * @brief 两遍流式构建 MS OS 2.0 描述符集（零瞬态堆/栈缓冲分配）
 *        Two-pass streaming builder for MS OS 2.0 descriptor set (zero transient buffer)
 */
BosCapability* BuildWinUsbFeature(const DeviceFeatureBuildContext& context)
{
  MeasureState measure{};
  context.ForEachEntry(&MeasureVisitor, &measure);
  REQUIRE(measure.count > 0U);

  const bool device_level =
      !context.IsComposite() && context.ConfigCount() == 1U && measure.count == 1U;
  const size_t total =
      device_level ? (sizeof(MsOs20SetHeader) + FEATURES_SIZE) : measure.subset_total;
  REQUIRE(total <= UINT16_MAX);

  auto* out = new uint8_t[total];
  MsOs20SetHeader set;
  set.wTotalLength = static_cast<uint16_t>(total);
  LibXR::Memory::FastCopy(out, &set, sizeof(set));

  EmitState emit{};
  emit.out = out;
  emit.total = total;
  emit.expected_count = measure.count;
  emit.device_level = device_level;
  context.ForEachEntry(&EmitVisitor, &emit);

  if (!device_level && emit.has_entry)
  {
    CloseSubsetLength(emit.out, emit.offset, emit.config_offset, sizeof(ConfigHeader));
  }
  REQUIRE(emit.emitted == measure.count && emit.offset == total);

  return new MsOs20BosCapability(ConstRawData{out, total});
}

}  // namespace

void ContributeInterfaceGuid(const LibXR::USB::DeviceFeatureCollector& collector,
                             const char* guid)
{
  if (guid != nullptr && guid[0] != '\0')
  {
    collector.Add(&BuildWinUsbFeature, guid);
  }
}

}  // namespace LibXR::USB::WinUsbMsOs20
