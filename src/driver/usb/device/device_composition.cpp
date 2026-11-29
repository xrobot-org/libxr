#include "device_composition.hpp"

#include <limits>

#include "libxr_mem.hpp"

using namespace LibXR::USB;
using LibXR::ConstRawData;
using LibXR::ErrorCode;
using LibXR::RawData;
using LibXR::USB::BosCapability;
using LibXR::USB::BosManager;
using LibXR::USB::CFG_SELF_POWERED;
using LibXR::USB::DescriptorStrings;
using LibXR::USB::DeviceDescriptor;
using LibXR::USB::Speed;

namespace
{

using ConfigList = std::initializer_list<const std::initializer_list<DeviceClass*>>;

// 接口字符串号从序列号之后开始 / Interface string indices start after the serial number
constexpr uint8_t FIRST_INTERFACE_STRING =
    static_cast<uint8_t>(DescriptorStrings::Index::SERIAL_NUMBER_STRING) + 1U;

// 构造前校验配置数非零、不溢出 uint8_t 且所有类指针非空 / Validate non-empty,
// uint8_t-bounded configs and non-null class pointers before member initialization
size_t CheckedConfigCount(const ConfigList& configs)
{
  REQUIRE(configs.size() > 0U && configs.size() <= UINT8_MAX);
  for (const auto& group : configs)
  {
    for (DeviceClass* item : group)
    {
      REQUIRE(item != nullptr);
    }
  }
  return configs.size();
}

/// 所有配置中的类指针总数（去重前）/ Number of class pointers over all configurations
/// (before deduplication)
size_t ClassSlots(const ConfigList& configs)
{
  size_t total = 0;
  for (const auto& group : configs)
  {
    total += group.size();
  }
  return total;
}

constexpr uint32_t FNV_OFFSET_BASIS = 2166136261U;
constexpr uint32_t FNV_PRIME = 16777619U;

uint32_t MixFeatureEntry(uint32_t hash, const DeviceFeatureEntry& entry,
                         DeviceFeatureBuilder builder)
{
  uint8_t bytes[2U + sizeof(builder) + sizeof(entry.payload)];
  bytes[0] = entry.configuration_index;
  bytes[1] = entry.first_interface;
  LibXR::Memory::FastCopy(bytes + 2U, &builder, sizeof(builder));
  LibXR::Memory::FastCopy(bytes + 2U + sizeof(builder), &entry.payload,
                          sizeof(entry.payload));
  for (uint8_t byte : bytes)
  {
    hash ^= byte;
    hash *= FNV_PRIME;
  }
  return hash;
}

struct BuildReplayGuard
{
  const DeviceComposition* self = nullptr;
  size_t expected_count = 0U;
  uint32_t expected_fingerprint = FNV_OFFSET_BASIS;
  mutable bool streaming = false;
};

}  // namespace

DeviceComposition::DeviceComposition(
    EndpointPool& pool, DeviceService& service,
    const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
    ConstRawData uid, uint8_t bm_attributes, uint8_t max_power)
    : pool_(pool),
      configs_(new Config[CheckedConfigCount(configs)]),
      config_count_(static_cast<uint8_t>(configs.size())),
      classes_(new DeviceClass*[ClassSlots(configs)]),
      bm_attributes_(bm_attributes),
      max_power_(max_power),
      strings_(languages, static_cast<const uint8_t*>(uid.addr_), uid.size_)
{
  // 整理配置表和去重的类表；给每个类写入服务指针。
  // Build the configuration tables and the deduplicated class table; give every class
  // its service pointer.
  size_t largest = 0;
  size_t config_index = 0;
  for (const auto& group : configs)
  {
    Config& config = configs_[config_index++];
    config.classes = new DeviceClass*[group.size()];
    config.count = group.size();
    composite_ = composite_ || group.size() > 1U;
    size_t size = sizeof(DeviceClass::Header);
    size_t config_interfaces = 0U;
    size_t n = 0;
    for (DeviceClass* item : group)
    {
      config.classes[n++] = item;
      const size_t max_size = item->GetMaxConfigSize();
      size = (max_size >= UINT16_MAX - size) ? UINT16_MAX : (size + max_size);
      const size_t itf_count = item->GetInterfaceCount();
      REQUIRE(itf_count <= UINT8_MAX - config_interfaces);
      config_interfaces += itf_count;
      composite_ = composite_ || item->HasIAD();
      bool known = false;
      for (size_t i = 0; i < class_count_; ++i)
      {
        known = known || classes_[i] == item;
      }
      if (!known)
      {
        item->service_ = &service;
        classes_[class_count_++] = item;
      }
    }
    largest = (size > largest) ? size : largest;
  }
  config_buffer_ = {new uint8_t[largest], largest};

  RegisterInterfaceStrings();
  CollectAndBuildFeatures();
  BuildBos();
}

DeviceComposition::FeatureWalkResult DeviceComposition::ForEachFeatureEmission(
    FeatureEmissionCallback callback, void* user_data) const
{
  struct EmitCtx
  {
    FeatureEmissionCallback callback = nullptr;
    void* user_data = nullptr;
    DeviceFeatureEntry entry{};
    FeatureWalkResult result{0U, FNV_OFFSET_BASIS};
  } ctx{callback, user_data, {}, {0U, FNV_OFFSET_BASIS}};

  auto emit = [](void* raw_ctx, DeviceFeatureBuilder builder, const void* payload)
  {
    auto* state = static_cast<EmitCtx*>(raw_ctx);
    state->entry.payload = payload;
    const size_t index = state->result.count++;
    state->result.fingerprint =
        MixFeatureEntry(state->result.fingerprint, state->entry, builder);
    if (state->callback != nullptr)
    {
      state->callback(state->entry, builder, index, state->user_data);
    }
  };

  const DeviceFeatureCollector collector(emit, &ctx);
  for (size_t c = 0; c < config_count_; ++c)
  {
    ctx.entry.configuration_index = static_cast<uint8_t>(c);
    size_t first_interface = 0U;
    for (size_t i = 0; i < configs_[c].count; ++i)
    {
      ctx.entry.first_interface = static_cast<uint8_t>(first_interface);
      DeviceClass* item = configs_[c].classes[i];
      item->CollectDeviceFeatures(collector);
      first_interface += item->GetInterfaceCount();
    }
  }
  return ctx.result;
}

bool DeviceComposition::IsFirstFeatureOccurrence(size_t target_index,
                                                 const FeatureWalkResult& expected,
                                                 DeviceFeatureBuilder& out_builder) const
{
  out_builder = nullptr;

  struct PickState
  {
    size_t target_index = 0U;
    DeviceFeatureBuilder builder = nullptr;
  } pick{target_index, nullptr};

  const FeatureWalkResult pick_walk = ForEachFeatureEmission(
      [](const DeviceFeatureEntry&, DeviceFeatureBuilder builder, size_t index,
         void* raw_state)
      {
        auto* s = static_cast<PickState*>(raw_state);
        if (index == s->target_index)
        {
          s->builder = builder;
        }
      },
      &pick);

  REQUIRE(pick_walk.count == expected.count &&
          pick_walk.fingerprint == expected.fingerprint && pick.builder != nullptr);
  out_builder = pick.builder;

  if (target_index == 0U)
  {
    return true;
  }

  struct SeenState
  {
    size_t target_index = 0U;
    DeviceFeatureBuilder target = nullptr;
    bool seen = false;
  } seen{target_index, out_builder, false};

  const FeatureWalkResult seen_walk = ForEachFeatureEmission(
      [](const DeviceFeatureEntry&, DeviceFeatureBuilder builder, size_t index,
         void* raw_state)
      {
        auto* s = static_cast<SeenState*>(raw_state);
        if (index < s->target_index && builder == s->target)
        {
          s->seen = true;
        }
      },
      &seen);

  REQUIRE(seen_walk.count == expected.count &&
          seen_walk.fingerprint == expected.fingerprint);
  return !seen.seen;
}

void DeviceComposition::StreamFeatureEntries(
    const void* owner, DeviceFeatureBuilder target,
    DeviceFeatureBuildContext::EntryVisitor visitor, void* user_data)
{
  const auto* guard = static_cast<const BuildReplayGuard*>(owner);
  REQUIRE(guard != nullptr && guard->self != nullptr && !guard->streaming);

  struct StreamState
  {
    DeviceFeatureBuilder target = nullptr;
    DeviceFeatureBuildContext::EntryVisitor visitor = nullptr;
    void* user_data = nullptr;
  } state{target, visitor, user_data};

  guard->streaming = true;
  const FeatureWalkResult walk = guard->self->ForEachFeatureEmission(
      [](const DeviceFeatureEntry& entry, DeviceFeatureBuilder builder, size_t,
         void* raw_state)
      {
        auto* s = static_cast<StreamState*>(raw_state);
        if (builder == s->target)
        {
          s->visitor(entry, s->user_data);
        }
      },
      &state);
  guard->streaming = false;

  REQUIRE(walk.count == guard->expected_count &&
          walk.fingerprint == guard->expected_fingerprint);
}

void DeviceComposition::CollectAndBuildFeatures()
{
  const FeatureWalkResult expected = ForEachFeatureEmission(nullptr, nullptr);
  if (expected.count == 0U)
  {
    return;
  }

  size_t unique_builders = 0U;
  for (size_t idx = 0U; idx < expected.count; ++idx)
  {
    DeviceFeatureBuilder builder = nullptr;
    if (IsFirstFeatureOccurrence(idx, expected, builder))
    {
      ++unique_builders;
    }
  }
  REQUIRE(unique_builders > 0U);

  feature_cap_count_ = unique_builders;
  feature_caps_ = new BosCapability*[feature_cap_count_]();

  const BuildReplayGuard guard{this, expected.count, expected.fingerprint, false};
  size_t built = 0U;
  for (size_t idx = 0U; idx < expected.count; ++idx)
  {
    DeviceFeatureBuilder builder = nullptr;
    if (IsFirstFeatureOccurrence(idx, expected, builder))
    {
      REQUIRE(built < feature_cap_count_);
      const DeviceFeatureBuildContext ctx(&DeviceComposition::StreamFeatureEntries,
                                          &guard, builder, config_count_, composite_);
      feature_caps_[built++] = builder(ctx);
    }
  }
  REQUIRE(built == feature_cap_count_);
}

void DeviceComposition::BuildBos()
{
  size_t bos_cap_count = 0U;
  size_t bos_bytes = LibXR::USB::BOS_HEADER_SIZE + LibXR::USB::USB2_EXT_CAP_SIZE;

  for (size_t i = 0U; i < feature_cap_count_; ++i)
  {
    if (BosCapability* cap = feature_caps_[i])
    {
      const size_t cap_size = cap->GetMaxCapabilityDescriptorSize();
      REQUIRE(cap_size <= std::numeric_limits<size_t>::max() - bos_bytes);
      bos_bytes += cap_size;
      ++bos_cap_count;
    }
  }

  for (size_t i = 0U; i < class_count_; ++i)
  {
    for (size_t j = 0U; j < classes_[i]->GetBosCapabilityCount(); ++j)
    {
      if (BosCapability* cap = classes_[i]->GetBosCapability(j))
      {
        const size_t cap_size = cap->GetMaxCapabilityDescriptorSize();
        REQUIRE(cap_size <= std::numeric_limits<size_t>::max() - bos_bytes);
        bos_bytes += cap_size;
        ++bos_cap_count;
      }
    }
  }

  if (bos_cap_count == 0U)
  {
    return;
  }

  bos_.Allocate(bos_bytes, bos_cap_count);
  for (size_t i = 0U; i < feature_cap_count_; ++i)
  {
    if (BosCapability* cap = feature_caps_[i])
    {
      const bool added = bos_.AddCapability(cap);
      REQUIRE(added);
    }
  }
  for (size_t i = 0U; i < class_count_; ++i)
  {
    for (size_t j = 0U; j < classes_[i]->GetBosCapabilityCount(); ++j)
    {
      if (BosCapability* cap = classes_[i]->GetBosCapability(j))
      {
        const bool added = bos_.AddCapability(cap);
        REQUIRE(added);
      }
    }
  }
}

ErrorCode DeviceComposition::SetConfiguration(uint8_t value, Speed speed, bool in_isr)
{
  if (value > config_count_)
  {
    return ErrorCode::ARG_ERR;
  }
  Unbind(in_isr);
  if (value == 0U)
  {
    return ErrorCode::OK;
  }
  const Config& config = configs_[value - 1U];
  size_t total_size = sizeof(DeviceClass::Header);
  uint8_t first_interface = 0;
  size_t bound = 0;
  ErrorCode result = ErrorCode::OK;
  for (size_t i = 0; i < config.count && result == ErrorCode::OK; ++i)
  {
    DeviceClass* item = config.classes[i];
    ConstRawData block{nullptr, 0};
    result = item->WriteDescriptors(pool_, speed, first_interface, block);
    if (result != ErrorCode::OK)
    {
      break;
    }
    const size_t itf_count = item->GetInterfaceCount();
    if ((block.size_ != 0U && block.addr_ == nullptr) ||
        block.size_ > item->GetMaxConfigSize() ||
        block.size_ > config_buffer_.size_ - total_size ||
        itf_count > static_cast<size_t>(UINT8_MAX) - first_interface)
    {
      result = ErrorCode::FAILED;
      break;
    }
    total_size += block.size_;
    result = item->BindEndpoints(pool_, first_interface, in_isr);
    bound = i + 1U;
    first_interface = static_cast<uint8_t>(first_interface + itf_count);
  }
  if (result != ErrorCode::OK)
  {
    // 失败的类也解绑：它的 Unbind 撤销自己做了一半的绑定。
    // The failing class is unbound too: its Unbind undoes its half-done bind.
    for (size_t i = 0; i < bound; ++i)
    {
      config.classes[i]->UnbindEndpoints(pool_, in_isr);
    }
    return result;
  }
  configuration_ = value;
  return ErrorCode::OK;
}

ErrorCode DeviceComposition::WriteConfigDescriptor(uint8_t index, Speed speed,
                                                   RawData& data)
{
  if (index >= config_count_)
  {
    return ErrorCode::ARG_ERR;
  }
  const Config& config = configs_[index];
  auto* buffer = static_cast<uint8_t*>(config_buffer_.addr_);
  size_t offset = sizeof(DeviceClass::Header);
  uint8_t first_interface = 0;
  for (size_t i = 0; i < config.count; ++i)
  {
    DeviceClass* item = config.classes[i];
    ConstRawData block{nullptr, 0};
    const ErrorCode result = item->WriteDescriptors(pool_, speed, first_interface, block);
    if (result != ErrorCode::OK)
    {
      return result;
    }
    if ((block.size_ != 0U && block.addr_ == nullptr) ||
        block.size_ > item->GetMaxConfigSize() ||
        block.size_ > config_buffer_.size_ - offset)
    {
      return ErrorCode::FAILED;
    }
    LibXR::Memory::FastCopy(buffer + offset, block.addr_, block.size_);
    offset += block.size_;
    const size_t interface_count = item->GetInterfaceCount();
    if (interface_count > static_cast<size_t>(UINT8_MAX) - first_interface)
    {
      return ErrorCode::FAILED;
    }
    first_interface = static_cast<uint8_t>(first_interface + interface_count);
  }
  if (offset > UINT16_MAX)
  {
    return ErrorCode::FAILED;
  }
  DeviceClass::Header header{};
  header.bLength = sizeof(DeviceClass::Header);
  header.bDescriptorType =
      static_cast<uint8_t>(LibXR::USB::DescriptorType::CONFIGURATION);
  header.wTotalLength = static_cast<uint16_t>(offset);
  header.bNumInterfaces = first_interface;
  header.bConfigurationValue = static_cast<uint8_t>(index + 1U);
  header.iConfiguration = 0U;
  header.bmAttributes = bm_attributes_;
  header.bMaxPower = max_power_;
  LibXR::Memory::FastCopy(buffer, &header, sizeof(header));
  data = {buffer, offset};
  return ErrorCode::OK;
}

ErrorCode DeviceComposition::GetStringDescriptor(uint8_t index, uint16_t lang,
                                                 ConstRawData& data)
{
  if (index == 0U)
  {
    data = strings_.GetLangIDData();
    return ErrorCode::OK;
  }
  if (index >= FIRST_INTERFACE_STRING)
  {
    // 接口字符串与内建字符串用同一个语言检查。
    // Interface strings pass the same language check as the built-in ones.
    if (!strings_.HasLanguage(lang))
    {
      return ErrorCode::NOT_FOUND;
    }
    return GenerateInterfaceString(index, data);
  }
  const ErrorCode result =
      strings_.GenerateString(static_cast<DescriptorStrings::Index>(index), lang);
  if (result != ErrorCode::OK)
  {
    return result;
  }
  data = strings_.GetData();
  return ErrorCode::OK;
}

DeviceClass* DeviceComposition::FindClassByInterface(uint8_t itf) const
{
  if (configuration_ == 0U)
  {
    return nullptr;
  }
  const Config& config = configs_[configuration_ - 1U];
  size_t first = 0;
  for (size_t i = 0; i < config.count; ++i)
  {
    first += config.classes[i]->GetInterfaceCount();
    if (itf < first)
    {
      return config.classes[i];
    }
  }
  return nullptr;
}

DeviceClass* DeviceComposition::FindClassByEndpoint(uint8_t ep_addr) const
{
  if (configuration_ == 0U)
  {
    return nullptr;
  }
  const Config& config = configs_[configuration_ - 1U];
  for (size_t i = 0; i < config.count; ++i)
  {
    if (config.classes[i]->OwnsEndpoint(ep_addr))
    {
      return config.classes[i];
    }
  }
  return nullptr;
}

uint16_t DeviceComposition::DeviceStatus() const
{
  return ((bm_attributes_ & CFG_SELF_POWERED) != 0U) ? 1U : 0U;
}

size_t DeviceComposition::ControlReceiveCapacity() const
{
  size_t capacity = 64U;
  for (size_t i = 0; i < class_count_; ++i)
  {
    const size_t wanted = classes_[i]->GetControlReceiveCapacity();
    capacity = (wanted > capacity) ? wanted : capacity;
  }
  return capacity;
}

ErrorCode DeviceComposition::WriteDeviceDescriptor(DeviceDescriptor& descriptor)
{
  // 只有一个配置、一个类、一个接口、没有 IAD 的设备才由类改写。
  // Only a device with one configuration, one class, one interface and no IAD lets
  // its class rewrite the descriptor.
  if (config_count_ != 1U || composite_ || configs_[0].count != 1U ||
      configs_[0].classes[0]->GetInterfaceCount() != 1U)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  return configs_[0].classes[0]->WriteDeviceDescriptor(descriptor);
}

void DeviceComposition::ServiceClasses(bool in_isr)
{
  for (size_t i = 0; i < class_count_; ++i)
  {
    if (classes_[i]->service_pending_.exchange(0U, std::memory_order_acq_rel) != 0U)
    {
      classes_[i]->OnService(in_isr);
    }
  }
}

void DeviceComposition::StartOfFrame(bool in_isr, uint16_t frame, uint8_t microframe)
{
  if (configuration_ == 0U)
  {
    return;
  }
  const Config& config = configs_[configuration_ - 1U];
  for (size_t i = 0; i < config.count; ++i)
  {
    config.classes[i]->OnStartOfFrame(in_isr, frame, microframe);
  }
}

void DeviceComposition::Unbind(bool in_isr)
{
  if (configuration_ == 0U)
  {
    return;
  }
  const Config& config = configs_[configuration_ - 1U];
  // 先记为未配置：解绑期间的回调看到的已是未配置。
  // Record unconfigured first: callbacks during the unbind already see it.
  configuration_ = 0U;
  for (size_t i = 0; i < config.count; ++i)
  {
    config.classes[i]->UnbindEndpoints(pool_, in_isr);
  }
}

void DeviceComposition::RegisterInterfaceStrings()
{
  size_t longest = 0;
  for (size_t c = 0; c < class_count_; ++c)
  {
    for (size_t i = 0; i < classes_[c]->GetInterfaceCount(); ++i)
    {
      if (const char* text = classes_[c]->GetInterfaceString(i))
      {
        ++interface_string_count_;
        const size_t length = DescriptorStrings::CalcUTF16LELen(text);
        longest = (length > longest) ? length : longest;
      }
    }
  }
  if (interface_string_count_ == 0U)
  {
    return;
  }
  REQUIRE(interface_string_count_ <= 256U - FIRST_INTERFACE_STRING &&
          longest <= DescriptorStrings::MAX_DESCRIPTOR_BYTES - 2U);
  interface_strings_ = new const char*[interface_string_count_]();
  string_buffer_ = {new uint8_t[longest + 2U], longest + 2U};

  size_t n = 0;
  for (size_t c = 0; c < class_count_; ++c)
  {
    DeviceClass* item = classes_[c];
    for (size_t i = 0; i < item->GetInterfaceCount(); ++i)
    {
      if (const char* text = item->GetInterfaceString(i))
      {
        if (item->interface_string_base_ == 0U)
        {
          item->interface_string_base_ = static_cast<uint8_t>(FIRST_INTERFACE_STRING + n);
        }
        REQUIRE(n < interface_string_count_);
        interface_strings_[n++] = text;
      }
    }
  }
  REQUIRE(n == interface_string_count_);
}

ErrorCode DeviceComposition::GenerateInterfaceString(uint8_t index, ConstRawData& data)
{
  const size_t n = static_cast<size_t>(index - FIRST_INTERFACE_STRING);
  if (n >= interface_string_count_ || string_buffer_.size_ < 2U)
  {
    return ErrorCode::NOT_FOUND;
  }
  auto* buffer = static_cast<uint8_t*>(string_buffer_.addr_);
  const char* text = interface_strings_[n];
  size_t written = 0U;
  if (!DescriptorStrings::EncodeUtf16Le(text, buffer + 2U, string_buffer_.size_ - 2U,
                                        written) ||
      written > DescriptorStrings::MAX_DESCRIPTOR_BYTES - 2U)
  {
    return ErrorCode::FAILED;
  }
  const size_t length = written + 2U;
  buffer[0] = static_cast<uint8_t>(length);
  buffer[1] = static_cast<uint8_t>(LibXR::USB::DescriptorType::STRING);
  data = {buffer, length};
  return ErrorCode::OK;
}
