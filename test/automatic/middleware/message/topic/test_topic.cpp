/**
 * @file test_topic.cpp
 * @brief Topic 发布与订阅测试 / Topic publication and subscription tests.
 *
 * 检查不同订阅方式收到的数据、时间戳和 ISR 标记，可变回调，以及初始化期类型契约冲突在所有
 * 构建类型中都是致命错误。
 * Check subscriber data, timestamps and ISR flags, mutable callbacks, and that init-time
 * type contract conflicts are fatal in every build type.
 */

#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <limits>

#include "crc.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "middleware/message/message_test_payloads.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{

uint64_t TimestampUs(const LibXR::MicrosecondTimestamp& timestamp)
{
  return static_cast<uint64_t>(timestamp);
}

void TestTopicSubscriberDispatch()
{
  // 同一次发布送给不同种类的订阅者，检查数据、时间戳和回调收到的 ISR 标记。
  // Send one publication to different subscriber types and check data, timestamps and
  // callback ISR flags.
  TEST_ASSERT(LibXR::Topic::Find("missing_default_topic") == nullptr);

  static_assert(static_cast<uint8_t>(LibXR::Topic::SuberType::SYNC) == 0U);
  static_assert(static_cast<uint8_t>(LibXR::Topic::SuberType::ASYNC) == 1U);
  static_assert(static_cast<uint8_t>(LibXR::Topic::SuberType::CALLBACK) == 3U);

  auto domain = LibXR::Topic::Domain("message_topic_domain");
  auto topic = LibXR::Topic::CreateTopic<double>("message_topic_tp", &domain);
  static double msg[4];
  auto async_suber = LibXR::Topic::ASyncSubscriber<double>(topic);

  static bool cb_in_isr = false;
  static LibXR::MicrosecondTimestamp cb_timestamp;
  static LibXR::MicrosecondTimestamp view_cb_timestamp;
  static double view_cb_value = 0.0;
  static LibXR::MicrosecondTimestamp raw_view_timestamp;
  static LibXR::MicrosecondTimestamp raw_arg_timestamp;
  static double raw_view_value = 0.0;
  static double raw_arg_value = 0.0;
  static double raw_mutable_arg_value = 0.0;
  static size_t raw_view_size = 0;
  static size_t raw_arg_size = 0;
  static size_t raw_mutable_arg_size = 0;

  auto msg_cb = LibXR::Topic::Callback::Create(
      [](bool in_isr, void*, LibXR::MicrosecondTimestamp timestamp, double& data)
      {
        cb_in_isr = in_isr;
        cb_timestamp = timestamp;
        msg[3] = data;
      },
      reinterpret_cast<void*>(0));
  topic.RegisterCallback(msg_cb);

  auto view_cb = LibXR::Topic::Callback::Create(
      [](bool, void*, const LibXR::Topic::MessageView<double>& message)
      {
        view_cb_timestamp = message.timestamp;
        TEST_ASSERT(message.data != nullptr);
        view_cb_value = *message.data;
      },
      reinterpret_cast<void*>(0));
  topic.RegisterCallback(view_cb);

  auto raw_view_cb = LibXR::Topic::Callback::Create(
      [](bool, void*, const LibXR::Topic::RawMessageView& message)
      {
        raw_view_timestamp = message.timestamp;
        raw_view_size = message.payload.size_;
        TEST_ASSERT(message.payload.addr_ != nullptr);
        raw_view_value = *static_cast<const double*>(message.payload.addr_);
      },
      reinterpret_cast<void*>(0));
  topic.RegisterCallback(raw_view_cb);

  auto raw_arg_cb = LibXR::Topic::Callback::Create(
      [](bool, void*, LibXR::MicrosecondTimestamp timestamp,
         const LibXR::ConstRawData& data)
      {
        raw_arg_timestamp = timestamp;
        raw_arg_size = data.size_;
        TEST_ASSERT(data.addr_ != nullptr);
        raw_arg_value = *static_cast<const double*>(data.addr_);
      },
      reinterpret_cast<void*>(0));
  topic.RegisterCallback(raw_arg_cb);

  auto raw_mutable_arg_cb = LibXR::Topic::Callback::Create(
      [](bool, void*, LibXR::ConstRawData& data)
      {
        raw_mutable_arg_size = data.size_;
        TEST_ASSERT(data.addr_ != nullptr);
        raw_mutable_arg_value = *static_cast<const double*>(data.addr_);
      },
      reinterpret_cast<void*>(0));
  topic.RegisterCallback(raw_mutable_arg_cb);

  TEST_ASSERT(!async_suber.Available());

  msg[0] = 16.16;
  const LibXR::MicrosecondTimestamp timestamp0(1001);
  async_suber.StartWaiting();
  topic.Publish(msg[0], timestamp0);
  TEST_ASSERT(async_suber.Available());
  TEST_ASSERT(async_suber.GetData() == msg[0]);
  TEST_ASSERT(TimestampUs(async_suber.GetTimestamp()) == TimestampUs(timestamp0));
  TEST_ASSERT(!async_suber.Available());
  TEST_ASSERT(msg[3] == msg[0]);
  TEST_ASSERT(TimestampUs(cb_timestamp) == TimestampUs(timestamp0));
  TEST_ASSERT(view_cb_value == msg[0]);
  TEST_ASSERT(TimestampUs(view_cb_timestamp) == TimestampUs(timestamp0));
  TEST_ASSERT(raw_view_value == msg[0]);
  TEST_ASSERT(raw_view_size == sizeof(double));
  TEST_ASSERT(TimestampUs(raw_view_timestamp) == TimestampUs(timestamp0));
  TEST_ASSERT(raw_arg_value == msg[0]);
  TEST_ASSERT(raw_arg_size == sizeof(double));
  TEST_ASSERT(TimestampUs(raw_arg_timestamp) == TimestampUs(timestamp0));
  TEST_ASSERT(raw_mutable_arg_value == msg[0]);
  TEST_ASSERT(raw_mutable_arg_size == sizeof(double));
  TEST_ASSERT(!cb_in_isr);

  auto byte_stable_topic =
      LibXR::Topic::CreateTopic<ByteStablePayload>("byte_stable_tp", &domain);
  static LibXR::MicrosecondTimestamp byte_stable_view_timestamp;
  static float byte_stable_view_value = 0.0f;
  auto byte_stable_cb = LibXR::Topic::Callback::Create(
      [](bool, void*, const LibXR::Topic::MessageView<ByteStablePayload>& message)
      {
        byte_stable_view_timestamp = message.timestamp;
        TEST_ASSERT(message.data != nullptr);
        byte_stable_view_value = message.data->data[2];
      },
      reinterpret_cast<void*>(0));
  byte_stable_topic.RegisterCallback(byte_stable_cb);
  ByteStablePayload byte_stable_tx{1.0f, 2.0f, 3.0f, 4.0f};
  const LibXR::MicrosecondTimestamp byte_stable_timestamp(1501);
  byte_stable_topic.Publish(byte_stable_tx, byte_stable_timestamp);
  TEST_ASSERT(byte_stable_view_value == byte_stable_tx.data[2]);
  TEST_ASSERT(TimestampUs(byte_stable_view_timestamp) ==
              TimestampUs(byte_stable_timestamp));

  msg[0] = 32.32;
  msg[3] = -1.0f;
  const LibXR::MicrosecondTimestamp timestamp1(2002);
  async_suber.StartWaiting();
  topic.PublishFromCallback(msg[0], timestamp1, true);
  TEST_ASSERT(async_suber.Available());
  TEST_ASSERT(async_suber.GetData() == msg[0]);
  TEST_ASSERT(TimestampUs(async_suber.GetTimestamp()) == TimestampUs(timestamp1));
  TEST_ASSERT(msg[3] == msg[0]);
  TEST_ASSERT(TimestampUs(cb_timestamp) == TimestampUs(timestamp1));
  TEST_ASSERT(cb_in_isr);
  TEST_ASSERT(view_cb_value == msg[0]);
  TEST_ASSERT(TimestampUs(view_cb_timestamp) == TimestampUs(timestamp1));
  TEST_ASSERT(raw_view_value == msg[0]);
  TEST_ASSERT(raw_view_size == sizeof(double));
  TEST_ASSERT(TimestampUs(raw_view_timestamp) == TimestampUs(timestamp1));
  TEST_ASSERT(raw_arg_value == msg[0]);
  TEST_ASSERT(raw_arg_size == sizeof(double));
  TEST_ASSERT(TimestampUs(raw_arg_timestamp) == TimestampUs(timestamp1));
  TEST_ASSERT(raw_mutable_arg_value == msg[0]);
  TEST_ASSERT(raw_mutable_arg_size == sizeof(double));
}

void TestTopicMutation()
{
  // 可变回调修改调用者的数据。
  // A mutable callback changes caller data.
  auto domain = LibXR::Topic::Domain("message_topic_mutation_domain");

  auto mutable_topic = LibXR::Topic::CreateTopic<int>("mutable_payload_tp", &domain);
  auto mutable_cb = LibXR::Topic::Callback::Create(
      [](bool, void*, int& data) { data = 5678; }, reinterpret_cast<void*>(0));
  mutable_topic.RegisterCallback(mutable_cb);
  int mutable_payload = 1234;
  mutable_topic.Publish(mutable_payload, LibXR::MicrosecondTimestamp(7037));
  TEST_ASSERT(mutable_payload == 5678);
  TEST_ASSERT(mutable_topic.GetKey() ==
              LibXR::CRC32::Calculate("mutable_payload_tp", 18));

  // 四参时间戳回调必须保留 const BoundArg& 语义：仅允许 const
  // 拷贝与移动、禁用非常量拷贝的类型仍可绑定。 Four-arg timestamp callback preserves
  // const BoundArg& semantics: a bound type with Arg(Arg&) = delete and valid Arg(const
  // Arg&) / Arg(Arg&&) must still compile and run.
  struct ConstCopyOnlyBound
  {
    ConstCopyOnlyBound() = default;
    ConstCopyOnlyBound(const ConstCopyOnlyBound&) = default;
    ConstCopyOnlyBound(ConstCopyOnlyBound&&) = default;
    ConstCopyOnlyBound(ConstCopyOnlyBound&) = delete;
    int tag = 77;
  };
  static int const_bound_tag = 0;
  static LibXR::MicrosecondTimestamp const_bound_ts(0);
  auto ts_const_cb = LibXR::Topic::Callback::Create(
      [](bool, ConstCopyOnlyBound arg, LibXR::MicrosecondTimestamp ts, int& payload)
      {
        const_bound_tag = arg.tag + payload;
        const_bound_ts = ts;
      },
      ConstCopyOnlyBound{});
  mutable_topic.RegisterCallback(ts_const_cb);
  int const_test_payload = 23;
  mutable_topic.Publish(const_test_payload, LibXR::MicrosecondTimestamp(8080));
  TEST_ASSERT(const_bound_tag == 100);
  TEST_ASSERT(TimestampUs(const_bound_ts) == 8080);
}

void TestConcurrentDomainAndTopicRegistration()
{
  constexpr uint32_t THREADS = 4U;

  // 1) 多线程并发首次创建互异域与互异 topic，全部唯一生成并可被 Find 查到。
  // 1) Concurrent first-time creation of distinct domains and topics across threads.
  std::atomic<uint32_t> ready_distinct{0U};
  std::atomic<uint32_t> start_distinct{0U};
  LibXR::Topic::DomainNode* distinct_doms[THREADS]{};
  LibXR::Topic::TopicHandle distinct_topics[THREADS]{};

  struct DistinctCtx
  {
    uint32_t idx;
    std::atomic<uint32_t>* ready;
    std::atomic<uint32_t>* start;
    LibXR::Topic::DomainNode** out_dom;
    LibXR::Topic::TopicHandle* out_topic;
  };

  DistinctCtx distinct_ctxs[THREADS]{};
  LibXR::Thread distinct_workers[THREADS];
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    distinct_ctxs[i] = DistinctCtx{i, &ready_distinct, &start_distinct, &distinct_doms[i],
                                   &distinct_topics[i]};
    distinct_workers[i].Create<DistinctCtx*>(
        &distinct_ctxs[i],
        [](DistinctCtx* c)
        {
          const char* dom_names[] = {
              "message_topic_distinct_dom_0",
              "message_topic_distinct_dom_1",
              "message_topic_distinct_dom_2",
              "message_topic_distinct_dom_3",
          };
          const char* tp_names[] = {
              "message_topic_distinct_tp_0",
              "message_topic_distinct_tp_1",
              "message_topic_distinct_tp_2",
              "message_topic_distinct_tp_3",
          };
          c->ready->fetch_add(1U, std::memory_order_release);
          while (c->start->load(std::memory_order_acquire) == 0U)
          {
            LibXR::Thread::Yield();
          }
          auto d = LibXR::Topic::Domain(dom_names[c->idx]);
          *c->out_dom = d.node_;
          *c->out_topic = LibXR::Topic::CreateTopic<int>(tp_names[c->idx], &d, true);
        },
        "tp_dist", 4096, LibXR::Thread::Priority::MEDIUM);
  }

  while (ready_distinct.load(std::memory_order_acquire) != THREADS)
  {
    LibXR::Thread::Yield();
  }
  start_distinct.store(1U, std::memory_order_release);
  for (auto& w : distinct_workers)
  {
    TEST_ASSERT(w.Join() == LibXR::ErrorCode::OK);
  }

  const char* dom_names[] = {
      "message_topic_distinct_dom_0",
      "message_topic_distinct_dom_1",
      "message_topic_distinct_dom_2",
      "message_topic_distinct_dom_3",
  };
  const char* tp_names[] = {
      "message_topic_distinct_tp_0",
      "message_topic_distinct_tp_1",
      "message_topic_distinct_tp_2",
      "message_topic_distinct_tp_3",
  };
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    TEST_ASSERT(distinct_doms[i] != nullptr);
    TEST_ASSERT(distinct_topics[i] != nullptr);
    auto d = LibXR::Topic::Domain(dom_names[i]);
    TEST_ASSERT(d.node_ == distinct_doms[i]);
    TEST_ASSERT(LibXR::Topic::Find(tp_names[i], &d) == distinct_topics[i]);
    for (uint32_t j = i + 1U; j < THREADS; ++j)
    {
      TEST_ASSERT(distinct_doms[i] != distinct_doms[j]);
      TEST_ASSERT(distinct_topics[i] != distinct_topics[j]);
    }
  }

  // 2) 主线程预建共享域与 topic 后，多线程并发复用 Domain/CreateTopic/Find。
  // 2) Pre-create shared domain/topic, then reuse them concurrently across threads.
  auto shared_domain = LibXR::Topic::Domain("message_topic_shared_dom");
  LibXR::Topic::TopicHandle shared_topic =
      LibXR::Topic::CreateTopic<int>("message_topic_shared_tp", &shared_domain, true);
  TEST_ASSERT(shared_domain.node_ != nullptr);
  TEST_ASSERT(shared_topic != nullptr);

  std::atomic<uint32_t> ready_shared{0U};
  std::atomic<uint32_t> start_shared{0U};
  LibXR::Topic::DomainNode* domain_nodes[THREADS]{};
  LibXR::Topic::TopicHandle handles[THREADS]{};
  LibXR::Topic::TopicHandle found[THREADS]{};

  struct SharedCtx
  {
    std::atomic<uint32_t>* ready;
    std::atomic<uint32_t>* start;
    LibXR::Topic::DomainNode** out_dom;
    LibXR::Topic::TopicHandle* out_topic;
    LibXR::Topic::TopicHandle* out_found;
  };

  SharedCtx shared_ctxs[THREADS]{};
  LibXR::Thread shared_workers[THREADS];
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    shared_ctxs[i] =
        SharedCtx{&ready_shared, &start_shared, &domain_nodes[i], &handles[i], &found[i]};
    shared_workers[i].Create<SharedCtx*>(
        &shared_ctxs[i],
        [](SharedCtx* c)
        {
          c->ready->fetch_add(1U, std::memory_order_release);
          while (c->start->load(std::memory_order_acquire) == 0U)
          {
            LibXR::Thread::Yield();
          }
          auto d = LibXR::Topic::Domain("message_topic_shared_dom");
          *c->out_dom = d.node_;
          *c->out_topic =
              LibXR::Topic::CreateTopic<int>("message_topic_shared_tp", &d, true);
          *c->out_found = LibXR::Topic::Find("message_topic_shared_tp", &d);
        },
        "tp_reuse", 4096, LibXR::Thread::Priority::MEDIUM);
  }

  while (ready_shared.load(std::memory_order_acquire) != THREADS)
  {
    LibXR::Thread::Yield();
  }
  start_shared.store(1U, std::memory_order_release);
  for (auto& w : shared_workers)
  {
    TEST_ASSERT(w.Join() == LibXR::ErrorCode::OK);
  }
  for (uint32_t i = 0; i < THREADS; ++i)
  {
    TEST_ASSERT(domain_nodes[i] == shared_domain.node_);
    TEST_ASSERT(handles[i] == shared_topic);
    TEST_ASSERT(found[i] == shared_topic);
  }
}

constexpr int TOPIC_FATAL_EXIT = 42;

template <typename Func>
void ExpectTopicFatal(bool expect_fatal, Func&& func)
{
  // 在子进程里执行一次初始化操作。致命错误回调以固定退出码结束；这里的检查是
  // REQUIRE，失败时不带位置。
  // Run one init operation in a child. The fatal callback exits with a fixed code; the
  // checks here are REQUIREs, which carry no location when they fail.
  std::fflush(nullptr);
  pid_t child = fork();
  TEST_ASSERT(child >= 0);

  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool, int code, const char*, uint32_t) { _exit(code); }, TOPIC_FATAL_EXIT);
    LibXR::Assert::RegisterFatalErrorCallback(cb);
    func();
    _exit(0);
  }

  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child);
  TEST_ASSERT(WIFEXITED(status));
  TEST_ASSERT(WEXITSTATUS(status) == (expect_fatal ? TOPIC_FATAL_EXIT : 0));
}

}  // namespace

void test_message_topic()
{
  TestTopicSubscriberDispatch();
  TestTopicMutation();
  TestConcurrentDomainAndTopicRegistration();
}

void test_message_topic_contract()
{
  // 默认域在编译期静态初始化且对无参 Find 与显式 Domain("libxr_def_domain") 立即共享
  // 同一静态域节点。
  // The static default domain shares the exact same DomainNode immediately between
  // implicit default lookups and explicit Domain("libxr_def_domain").
  TEST_ASSERT(LibXR::Topic::Find("def_vis_early_tp") == nullptr);
  auto explicit_def = LibXR::Topic::Domain("libxr_def_domain");
  TEST_ASSERT(
      explicit_def.node_->key ==
      LibXR::CRC32::Calculate("libxr_def_domain", sizeof("libxr_def_domain") - 1));
  auto early_tp = LibXR::Topic::CreateTopic<int>("def_vis_early_tp", &explicit_def);
  TEST_ASSERT(LibXR::Topic::Find("def_vis_early_tp", &explicit_def) ==
              static_cast<LibXR::Topic::TopicHandle>(early_tp));
  TEST_ASSERT(LibXR::Topic::Find("def_vis_early_tp") ==
              static_cast<LibXR::Topic::TopicHandle>(early_tp));
  // 同名 topic 的类型或发布者约定冲突，以及订阅者和回调的类型不符，在 Debug 和 Release
  // 中都进入致命错误。
  // Type or publisher conflicts on an existing name, and subscriber or callback type
  // mismatches, are fatal in both Debug and Release.
  static_assert(sizeof(int64_t) == sizeof(double) && alignof(int64_t) == alignof(double));

  auto domain = LibXR::Topic::Domain("message_topic_contract_domain");
  auto topic = LibXR::Topic::CreateTopic<double>("contract_tp", &domain);

  // int64_t 与 double 字节数和对齐相同，类型不同也是致命错误。
  // int64_t and double share size and alignment; the type difference is still fatal.
  ExpectTopicFatal(
      false, [&] { (void)LibXR::Topic::FindOrCreate<double>("contract_tp", &domain); });
  ExpectTopicFatal(
      true, [&] { (void)LibXR::Topic::CreateTopic<float>("contract_tp", &domain); });
  ExpectTopicFatal(
      true, [&] { (void)LibXR::Topic::FindOrCreate<int64_t>("contract_tp", &domain); });
  ExpectTopicFatal(true,
                   [&]
                   {
                     static float value = 0.0f;
                     LibXR::Topic::SyncSubscriber<float> suber(topic, value);
                     UNUSED(suber);
                   });
  ExpectTopicFatal(true,
                   [&]
                   {
                     auto cb = LibXR::Topic::Callback::Create([](bool, void*, float&) {},
                                                              reinterpret_cast<void*>(0));
                     topic.RegisterCallback(cb);
                   });
  ExpectTopicFatal(
      true,
      [&] { (void)LibXR::Topic::CreateTopic<double>("contract_tp", &domain, true); });
  ExpectTopicFatal(
      true,
      [&] { (void)LibXR::Topic::FindOrCreate<double>("contract_tp", &domain, true); });
  ExpectTopicFatal(true,
                   [&]
                   {
                     LibXR::Topic::Server server(LibXR::Topic::PACK_BASE_SIZE);
                     UNUSED(server);
                   });
  ExpectTopicFatal(true,
                   [&]
                   {
                     LibXR::Topic::Server server(std::numeric_limits<size_t>::max() -
                                                 LibXR::CACHE_LINE_SIZE);
                     UNUSED(server);
                   });
  ExpectTopicFatal(
      true,
      [&]
      {
        auto domain2 = LibXR::Topic::Domain("message_topic_crc_collide_dom2");
        auto tp1 = LibXR::Topic::CreateTopic<double>("crc_collide_name", &domain);
        auto tp2 = LibXR::Topic::CreateTopic<double>("crc_collide_name", &domain2);
        LibXR::Topic::Server srv(128);
        srv.Register(tp1);
        srv.Register(tp2);
      });
}
