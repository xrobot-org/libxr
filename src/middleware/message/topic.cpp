#include "topic.hpp"

#include <atomic>
#include <cstring>
#include <type_traits>

#include "crc.hpp"
#include "libxr_def.hpp"
#include "mutex.hpp"

using namespace LibXR;

namespace
{
consteval uint32_t ComputeDomainCrc32(const char* name)
{
  uint32_t crc = 0xFFFFFFFFU;
  for (size_t i = 0; name[i] != '\0'; ++i)
  {
    crc = CRC32::tab_[(crc ^ static_cast<uint8_t>(name[i])) & 0xFFU] ^ (crc >> 8);
  }
  return crc;
}

constinit Topic::DomainNode default_domain_node{ComputeDomainCrc32("libxr_def_domain")};
constinit std::atomic<Topic::DomainNode*> domains_{&default_domain_node};

static_assert(std::is_trivially_destructible_v<Topic::DomainNode>);
static_assert(std::is_trivially_destructible_v<decltype(default_domain_node)>);
static_assert(std::is_trivially_destructible_v<decltype(domains_)>);

Topic::DomainNode* FindOrAddDomainNode(const char* name)
{
  const uint32_t crc32 = CRC32::Calculate(name, strlen(name));
  return LockFreeList::FindOrAddFromHead<Topic::DomainNode>(
      domains_, static_cast<Topic::DomainNode*>(nullptr),
      [crc32](const Topic::DomainNode& node) { return node.key == crc32; },
      [crc32]() { return new Topic::DomainNode(crc32); },
      [](Topic::DomainNode* node) { delete node; });
}
}  // namespace

Topic::Block::Block(TypeID::ID type_id, uint32_t size, uint32_t alignment,
                    uint32_t key_crc32, bool multi_publisher)
    : payload_type_id(type_id),
      mutex(multi_publisher ? new Mutex() : nullptr),
      busy(multi_publisher ? LockState::USE_MUTEX : LockState::UNLOCKED),
      payload_size(size),
      payload_alignment(alignment),
      crc32(key_crc32)
{
}

Topic::Block::~Block() { delete mutex; }

void Topic::Lock(Topic::TopicHandle topic)
{
  if (topic->mutex)
  {
    topic->mutex->Lock();
  }
  else
  {
    LockState expected = LockState::UNLOCKED;
    if (!topic->busy.compare_exchange_strong(expected, LockState::LOCKED))
    {
      // 非 mutex topic 禁止并发发布
      ASSERT(false);
      return;
    }
  }
}

void Topic::Unlock(Topic::TopicHandle topic)
{
  if (topic->mutex)
  {
    topic->mutex->Unlock();
  }
  else
  {
    topic->busy.store(LockState::UNLOCKED, std::memory_order_release);
  }
}

void Topic::LockFromCallback(Topic::TopicHandle topic)
{
  if (topic->mutex)
  {
    ASSERT(false);
  }
  else
  {
    LockState expected = LockState::UNLOCKED;
    if (!topic->busy.compare_exchange_strong(expected, LockState::LOCKED))
    {
      // 回调发布路径要求外围先串行化
      ASSERT(false);
      return;
    }
  }
}

void Topic::UnlockFromCallback(Topic::TopicHandle topic)
{
  if (topic->mutex)
  {
    ASSERT(false);
  }
  else
  {
    topic->busy.store(LockState::UNLOCKED, std::memory_order_release);
  }
}

Topic::Domain::Domain(const char* name)
{
  ASSERT(name != nullptr);
  node_ = FindOrAddDomainNode(name);
}

Topic::Topic() {}

Topic::Topic(const char* name, TypeID::ID payload_type_id, size_t payload_size,
             size_t payload_alignment, Domain* domain, bool multi_publisher)
{
  ASSERT(name != nullptr);
  ASSERT(payload_type_id != nullptr);
  ASSERT(payload_size != 0);
  ASSERT(payload_alignment != 0);
  ASSERT((payload_alignment & (payload_alignment - 1)) == 0);
  if constexpr (sizeof(size_t) > sizeof(uint32_t))
  {
    REQUIRE(payload_size <= UINT32_MAX);
    REQUIRE(payload_alignment <= UINT32_MAX);
  }

  DomainNode* const domain_node =
      (domain != nullptr) ? domain->node_ : &default_domain_node;
  ASSERT(domain_node != nullptr);

  const uint32_t crc32 = CRC32::Calculate(name, strlen(name));

  auto* const winner = LockFreeList::FindOrAddFromHead<Block>(
      domain_node->topics_head_, static_cast<LockFreeList::BaseNode*>(nullptr),
      [crc32](const Block& block) { return block.crc32 == crc32; },
      [=]()
      {
        return new Block(payload_type_id, static_cast<uint32_t>(payload_size),
                         static_cast<uint32_t>(payload_alignment), crc32,
                         multi_publisher);
      },
      [](Block* node) { delete node; });

  RequireTypeContract(winner, payload_type_id, payload_size, payload_alignment);

  if (multi_publisher)
  {
    RequireMultiPublisher(winner);
  }

  block_ = winner;
}

Topic::Topic(TopicHandle topic) : block_(topic) {}

void Topic::RequireTypeContract(TopicHandle topic, TypeID::ID payload_type_id,
                                size_t payload_size, size_t payload_alignment)
{
  REQUIRE(topic->payload_type_id == payload_type_id &&
          topic->payload_size == payload_size &&
          topic->payload_alignment == payload_alignment);
}

void Topic::RequireCallbackType(TopicHandle topic, TypeID::ID payload_type_id)
{
  REQUIRE(topic->payload_type_id == payload_type_id);
}

void Topic::RequireMultiPublisher(TopicHandle topic) { REQUIRE(topic->mutex != nullptr); }

Topic::TopicHandle Topic::Find(const char* name, Domain* domain)
{
  ASSERT(name != nullptr);

  DomainNode* const domain_node =
      (domain != nullptr) ? domain->node_ : &default_domain_node;
  if (domain_node == nullptr)
  {
    return nullptr;
  }

  const uint32_t crc32 = CRC32::Calculate(name, strlen(name));

  return LockFreeList::FindFromHead<Block>(
      domain_node->topics_head_, static_cast<LockFreeList::BaseNode*>(nullptr),
      [crc32](const Block& block) { return block.crc32 == crc32; });
}

Topic::TopicHandle Topic::WaitTopic(const char* name, uint32_t timeout, Domain* domain)
{
  const uint32_t start_time = Thread::GetTime();
  TopicHandle topic = nullptr;
  do
  {
    topic = Find(name, domain);
    if (topic == nullptr)
    {
      if (timeout != UINT32_MAX &&
          static_cast<uint32_t>(Thread::GetTime() - start_time) >= timeout)
      {
        return nullptr;
      }
      Thread::Sleep(1);
    }
  } while (topic == nullptr);

  return topic;
}

uint32_t Topic::GetKey() const { return block_ != nullptr ? block_->crc32 : 0; }
