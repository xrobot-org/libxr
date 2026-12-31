/**
 * @file test_topic.cpp
 * @brief Topic 发布与订阅测试 / Topic publication and subscription tests.
 */

#include <sys/wait.h>
#include <unistd.h>

#include <cstdint>
#include <latch>
#include <limits>
#include <thread>

#include "crc.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "message_test_payloads.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{

uint64_t TimestampUs(const LibXR::MicrosecondTimestamp& ts)
{
  return static_cast<uint64_t>(ts);
}

void TestTopicSubscriberDispatch()
{
  TEST_ASSERT(LibXR::Topic::Find("missing_default_topic") == nullptr);
  static_assert(static_cast<uint8_t>(LibXR::Topic::SuberType::SYNC) == 0U &&
                static_cast<uint8_t>(LibXR::Topic::SuberType::ASYNC) == 1U &&
                static_cast<uint8_t>(LibXR::Topic::SuberType::CALLBACK) == 3U);

  auto domain = LibXR::Topic::Domain("message_topic_domain");
  auto topic = LibXR::Topic::CreateTopic<double>("message_topic_tp", &domain);
  auto async_suber = LibXR::Topic::ASyncSubscriber<double>(topic);
  struct DispatchState
  {
    bool isr = false;
    double cb = 0, view = 0, rv = 0, ra = 0, rm = 0;
    size_t rv_sz = 0, ra_sz = 0, rm_sz = 0;
    LibXR::MicrosecondTimestamp cb_ts, view_ts, rv_ts, ra_ts;
  } s;
  auto reg = [&](auto fn)
  {
    auto cb = LibXR::Topic::Callback::Create(fn, &s);
    topic.RegisterCallback(cb);
  };
  reg(
      [](bool isr, DispatchState* st, LibXR::MicrosecondTimestamp ts, double& d)
      {
        st->isr = isr;
        st->cb_ts = ts;
        st->cb = d;
      });
  reg(
      [](bool, DispatchState* st, const LibXR::Topic::MessageView<double>& m)
      {
        st->view_ts = m.timestamp;
        st->view = *m.data;
      });
  reg(
      [](bool, DispatchState* st, const LibXR::Topic::RawMessageView& m)
      {
        st->rv_ts = m.timestamp;
        st->rv_sz = m.payload.size_;
        st->rv = *static_cast<const double*>(m.payload.addr_);
      });
  reg(
      [](bool, DispatchState* st, LibXR::MicrosecondTimestamp ts,
         const LibXR::ConstRawData& d)
      {
        st->ra_ts = ts;
        st->ra_sz = d.size_;
        st->ra = *static_cast<const double*>(d.addr_);
      });
  reg(
      [](bool, DispatchState* st, LibXR::ConstRawData& d)
      {
        st->rm_sz = d.size_;
        st->rm = *static_cast<const double*>(d.addr_);
      });
  TEST_ASSERT(!async_suber.Available());

  for (bool from_cb : {false, true})
  {
    double val = from_cb ? 32.32 : 16.16;
    const uint64_t ts_us = from_cb ? 2002ULL : 1001ULL;
    const LibXR::MicrosecondTimestamp ts(ts_us);
    s.cb = -1.0;
    async_suber.StartWaiting();
    if (from_cb)
    {
      topic.PublishFromCallback(val, ts, true);
    }
    else
    {
      topic.Publish(val, ts);
    }
    TEST_ASSERT(
        async_suber.Available() && async_suber.GetData() == val &&
        TimestampUs(async_suber.GetTimestamp()) == ts_us && !async_suber.Available() &&
        s.cb == val && TimestampUs(s.cb_ts) == ts_us && s.isr == from_cb &&
        s.view == val && TimestampUs(s.view_ts) == ts_us && s.rv == val &&
        s.rv_sz == sizeof(double) && TimestampUs(s.rv_ts) == ts_us && s.ra == val &&
        s.ra_sz == sizeof(double) && TimestampUs(s.ra_ts) == ts_us && s.rm == val &&
        s.rm_sz == sizeof(double));
  }

  struct BsCtx
  {
    LibXR::MicrosecondTimestamp ts;
    float v = 0.0f;
  } bs_ctx;
  auto bs_tp = LibXR::Topic::CreateTopic<ByteStablePayload>("byte_stable_tp", &domain);
  auto bs_cb = LibXR::Topic::Callback::Create(
      [](bool, BsCtx* c, const LibXR::Topic::MessageView<ByteStablePayload>& m)
      {
        c->ts = m.timestamp;
        c->v = m.data->data[2];
      },
      &bs_ctx);
  bs_tp.RegisterCallback(bs_cb);
  ByteStablePayload bs_tx{1.0f, 2.0f, 3.0f, 4.0f};
  bs_tp.Publish(bs_tx, LibXR::MicrosecondTimestamp(1501));
  TEST_ASSERT(bs_ctx.v == bs_tx.data[2] && TimestampUs(bs_ctx.ts) == 1501);
}

void TestTopicMutation()
{
  auto domain = LibXR::Topic::Domain("message_topic_mutation_domain");
  auto topic = LibXR::Topic::CreateTopic<int>("mutable_payload_tp", &domain);
  auto mut_cb = LibXR::Topic::Callback::Create([](bool, void*, int& d) { d = 5678; },
                                               static_cast<void*>(nullptr));
  topic.RegisterCallback(mut_cb);
  int payload = 1234;
  topic.Publish(payload, LibXR::MicrosecondTimestamp(7037));
  TEST_ASSERT(payload == 5678 &&
              topic.GetKey() == LibXR::CRC32::Calculate("mutable_payload_tp", 18));

  struct ConstCopyOnlyBound
  {
    ConstCopyOnlyBound() = default;
    ConstCopyOnlyBound(const ConstCopyOnlyBound&) = default;
    ConstCopyOnlyBound(ConstCopyOnlyBound&) = delete;
    int tag = 77;
  };
  static int const_tag = 0;
  static LibXR::MicrosecondTimestamp const_ts(0);
  auto ts_cb = LibXR::Topic::Callback::Create(
      [](bool, ConstCopyOnlyBound arg, LibXR::MicrosecondTimestamp ts, int& p)
      {
        const_tag = arg.tag + p;
        const_ts = ts;
      },
      ConstCopyOnlyBound{});
  topic.RegisterCallback(ts_cb);
  int cp = 23;
  topic.Publish(cp, LibXR::MicrosecondTimestamp(8080));
  TEST_ASSERT(const_tag == 100 && TimestampUs(const_ts) == 8080);
}

template <typename Fn>
void RunSyncWorkers(uint32_t count, Fn fn)
{
  std::latch gate(static_cast<std::ptrdiff_t>(count));
  std::thread workers[4];
  for (uint32_t i = 0; i < count; ++i)
  {
    workers[i] = std::thread(
        [&, i]()
        {
          gate.arrive_and_wait();
          fn(i);
        });
  }
  for (uint32_t i = 0; i < count; ++i)
  {
    workers[i].join();
  }
}

void TestConcurrentDomainAndTopicRegistration()
{
  constexpr uint32_t N = 4U;
  static constexpr const char* DOMS[N] = {"mtd_0", "mtd_1", "mtd_2", "mtd_3"};
  static constexpr const char* TPS[N] = {"mtt_0", "mtt_1", "mtt_2", "mtt_3"};

  LibXR::Topic::DomainNode* d_doms[N]{};
  LibXR::Topic::TopicHandle d_tps[N]{};
  RunSyncWorkers(N,
                 [&](uint32_t i)
                 {
                   auto d = LibXR::Topic::Domain(DOMS[i]);
                   d_doms[i] = d.node_;
                   d_tps[i] = LibXR::Topic::CreateTopic<int>(TPS[i], &d, true);
                 });
  for (uint32_t i = 0; i < N; ++i)
  {
    auto d = LibXR::Topic::Domain(DOMS[i]);
    TEST_ASSERT(d_doms[i] != nullptr && d_tps[i] != nullptr && d_doms[i] == d.node_ &&
                LibXR::Topic::Find(TPS[i], &d) == d_tps[i]);
    for (uint32_t j = 0; j < i; ++j)
    {
      TEST_ASSERT(d_doms[i] != d_doms[j] && d_tps[i] != d_tps[j]);
    }
  }

  auto sdom = LibXR::Topic::Domain("message_topic_shared_dom");
  auto stp = LibXR::Topic::CreateTopic<int>("message_topic_shared_tp", &sdom, true);
  TEST_ASSERT(sdom.node_ != nullptr && stp != nullptr);
  RunSyncWorkers(N,
                 [&](uint32_t)
                 {
                   auto d = LibXR::Topic::Domain("message_topic_shared_dom");
                   TEST_ASSERT(d.node_ == sdom.node_ &&
                               LibXR::Topic::CreateTopic<int>("message_topic_shared_tp",
                                                              &d, true) == stp &&
                               LibXR::Topic::Find("message_topic_shared_tp", &d) == stp);
                 });
}

template <typename Func>
void ExpectTopicFatal(bool expect_fatal, Func&& func)
{
  std::fflush(nullptr);
  pid_t child = fork();
  TEST_ASSERT(child >= 0);
  if (child == 0)
  {
    auto cb = LibXR::Assert::FatalCallback::Create(
        [](bool, int code, const char*, uint32_t) { _exit(code); }, 42);
    LibXR::Assert::RegisterFatalErrorCallback(cb);
    func();
    _exit(0);
  }
  int status = 0;
  TEST_ASSERT(waitpid(child, &status, 0) == child && WIFEXITED(status) &&
              WEXITSTATUS(status) == (expect_fatal ? 42 : 0));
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
  TEST_ASSERT(LibXR::Topic::Find("def_vis_early_tp") == nullptr);
  auto explicit_def = LibXR::Topic::Domain("libxr_def_domain");
  TEST_ASSERT(
      explicit_def.node_->key ==
      LibXR::CRC32::Calculate("libxr_def_domain", sizeof("libxr_def_domain") - 1));
  auto early_tp = LibXR::Topic::CreateTopic<int>("def_vis_early_tp", &explicit_def);
  TEST_ASSERT(LibXR::Topic::Find("def_vis_early_tp", &explicit_def) ==
                  static_cast<LibXR::Topic::TopicHandle>(early_tp) &&
              LibXR::Topic::Find("def_vis_early_tp") ==
                  static_cast<LibXR::Topic::TopicHandle>(early_tp));

  static_assert(sizeof(int64_t) == sizeof(double) && alignof(int64_t) == alignof(double));
  auto domain = LibXR::Topic::Domain("message_topic_contract_domain");
  auto topic = LibXR::Topic::CreateTopic<double>("contract_tp", &domain);

  ExpectTopicFatal(
      false, [&] { (void)LibXR::Topic::FindOrCreate<double>("contract_tp", &domain); });
  ExpectTopicFatal(
      true, [&] { (void)LibXR::Topic::CreateTopic<float>("contract_tp", &domain); });
  ExpectTopicFatal(
      true, [&] { (void)LibXR::Topic::FindOrCreate<int64_t>("contract_tp", &domain); });
  ExpectTopicFatal(true,
                   [&]
                   {
                     static float v = 0;
                     LibXR::Topic::SyncSubscriber<float> s(topic, v);
                     UNUSED(s);
                   });
  ExpectTopicFatal(true,
                   [&]
                   {
                     auto cb = LibXR::Topic::Callback::Create(
                         [](bool, void*, float&) {}, static_cast<void*>(nullptr));
                     topic.RegisterCallback(cb);
                   });
  ExpectTopicFatal(
      true,
      [&] { (void)LibXR::Topic::CreateTopic<double>("contract_tp", &domain, true); });
  ExpectTopicFatal(
      true,
      [&] { (void)LibXR::Topic::FindOrCreate<double>("contract_tp", &domain, true); });
  for (size_t sz : {LibXR::Topic::PACK_BASE_SIZE,
                    std::numeric_limits<size_t>::max() - LibXR::CACHE_LINE_SIZE})
  {
    ExpectTopicFatal(true,
                     [sz]
                     {
                       LibXR::Topic::Server s(sz);
                       UNUSED(s);
                     });
  }
  ExpectTopicFatal(
      true,
      [&]
      {
        auto d2 = LibXR::Topic::Domain("message_topic_crc_collide_dom2");
        LibXR::Topic::Server srv(128);
        srv.Register(LibXR::Topic::CreateTopic<double>("crc_collide_name", &domain));
        srv.Register(LibXR::Topic::CreateTopic<double>("crc_collide_name", &d2));
      });
}
