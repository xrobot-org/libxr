/**
 * @file test_crc.cpp
 * @brief CRC 计算与校验测试 / CRC calculation and verification tests.
 */

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

#include "crc.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{
template <typename T>
T RefCrc(const void* raw, size_t len, T init, T poly)
{
  const uint8_t* buf = static_cast<const uint8_t*>(raw);
  T crc = init;
  while (len-- > 0)
  {
    crc = static_cast<T>(crc ^ *buf++);
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc & 1U) ? static_cast<T>((crc >> 1U) ^ poly) : static_cast<T>(crc >> 1U);
  }
  return crc;
}

constexpr char CHECK_INPUT[] = "123456789";
constexpr size_t CHECK_LEN = sizeof(CHECK_INPUT) - 1;
constexpr uint8_t CHECK_CRC8 = 0x0B;
constexpr uint16_t CHECK_CRC16 = 0x6F91;
constexpr uint32_t CHECK_CRC32 = 0x340BC6D9U;
constexpr uint64_t CHECK_CRC64 = 0x66A2364420E6C605ULL;

static_assert(LibXR::CRC8::TABLE.size() == 256 && LibXR::CRC8::TABLE[1] == 0x5E &&
              LibXR::CRC8::TABLE[128] == 0x8C && LibXR::CRC8::TABLE[255] == 0x35);
static_assert(LibXR::CRC16::TABLE.size() == 256 && LibXR::CRC16::TABLE[1] == 0x1189 &&
              LibXR::CRC16::TABLE[128] == 0x8408 && LibXR::CRC16::TABLE[255] == 0x0F78);
static_assert(LibXR::CRC32::TABLE.size() == 256 &&
              LibXR::CRC32::TABLE[1] == 0x77073096U &&
              LibXR::CRC32::TABLE[128] == 0xEDB88320U &&
              LibXR::CRC32::TABLE[255] == 0x2D02EF8DU);
static_assert(LibXR::CRC64::TABLE.size() == 256 &&
              LibXR::CRC64::TABLE[1] == 0xB32E4CBE03A75F6FULL &&
              LibXR::CRC64::TABLE[128] == 0xC96C5795D7870F42ULL &&
              LibXR::CRC64::TABLE[255] == 0xE0ADA17364673F59ULL);

struct CrcResults
{
  uint8_t crc8;
  uint16_t crc16;
  uint32_t crc32;
  uint64_t crc64;
  bool verify_ok;
};

void FillPseudoRandom(std::vector<uint8_t>& data, uint32_t seed)
{
  for (auto& byte : data)
  {
    seed = seed * 1664525U + 1013904223U;
    byte = static_cast<uint8_t>(seed >> 24U);
  }
}
}  // namespace

void test_crc()
{
  auto check_packed = []<typename Crc, typename T>(T init_mul)
  {
    struct __attribute__((packed))
    {
      double a;
      char b;
      T crc;
    } rec{.a = LibXR::PI * init_mul, .b = 'X', .crc = 0};
    rec.crc = Crc::Calculate(&rec, sizeof(rec) - sizeof(T));
    TEST_ASSERT(Crc::Verify(&rec, sizeof(rec)));
  };
  check_packed.operator()<LibXR::CRC8, uint8_t>(1);
  check_packed.operator()<LibXR::CRC16, uint16_t>(2);
  check_packed.operator()<LibXR::CRC32, uint32_t>(3);

  TEST_ASSERT(LibXR::CRC8::Calculate(CHECK_INPUT, CHECK_LEN) == CHECK_CRC8 &&
              LibXR::CRC16::Calculate(CHECK_INPUT, CHECK_LEN) == CHECK_CRC16 &&
              LibXR::CRC32::Calculate(CHECK_INPUT, CHECK_LEN) == CHECK_CRC32 &&
              LibXR::CRC64::Calculate(CHECK_INPUT, CHECK_LEN) == CHECK_CRC64);
  TEST_ASSERT(RefCrc<uint8_t>(CHECK_INPUT, CHECK_LEN, 0xFF, 0x8C) == CHECK_CRC8 &&
              RefCrc<uint16_t>(CHECK_INPUT, CHECK_LEN, 0xFFFF, 0x8408) == CHECK_CRC16 &&
              RefCrc<uint32_t>(CHECK_INPUT, CHECK_LEN, 0xFFFFFFFFU, 0xEDB88320U) ==
                  CHECK_CRC32 &&
              RefCrc<uint64_t>(CHECK_INPUT, CHECK_LEN, 0xFFFFFFFFFFFFFFFFULL,
                               0xC96C5795D7870F42ULL) == CHECK_CRC64);

  TEST_ASSERT(LibXR::CRC8::Calculate(CHECK_INPUT, 0) == 0xFF &&
              LibXR::CRC16::Calculate(CHECK_INPUT, 0) == 0xFFFF &&
              LibXR::CRC32::Calculate(CHECK_INPUT, 0) == 0xFFFFFFFFU &&
              LibXR::CRC64::Calculate(CHECK_INPUT, 0) == 0xFFFFFFFFFFFFFFFFULL);

  std::vector<uint8_t> data(600);
  FillPseudoRandom(data, 0x12345678U);
  for (size_t len : {size_t{1}, size_t{2}, size_t{3}, size_t{7}, size_t{8}, size_t{255},
                     size_t{256}, size_t{257}, data.size()})
  {
    TEST_ASSERT(LibXR::CRC8::Calculate(data.data(), len) ==
                    RefCrc<uint8_t>(data.data(), len, 0xFF, 0x8C) &&
                LibXR::CRC16::Calculate(data.data(), len) ==
                    RefCrc<uint16_t>(data.data(), len, 0xFFFF, 0x8408) &&
                LibXR::CRC32::Calculate(data.data(), len) ==
                    RefCrc<uint32_t>(data.data(), len, 0xFFFFFFFFU, 0xEDB88320U) &&
                LibXR::CRC64::Calculate(data.data(), len) ==
                    RefCrc<uint64_t>(data.data(), len, 0xFFFFFFFFFFFFFFFFULL,
                                     0xC96C5795D7870F42ULL));
  }

  TEST_ASSERT(!LibXR::CRC8::Verify(data.data(), 1) &&
              !LibXR::CRC16::Verify(data.data(), 1) &&
              !LibXR::CRC32::Verify(data.data(), 3));
  std::vector<uint8_t> rec(data.begin(), data.begin() + 64);
  rec.push_back(RefCrc<uint8_t>(rec.data(), rec.size(), 0xFF, 0x8C));
  TEST_ASSERT(LibXR::CRC8::Verify(rec.data(), rec.size()));
  rec[10] ^= 0x01;
  TEST_ASSERT(!LibXR::CRC8::Verify(rec.data(), rec.size()));
}

void test_crc_first_call_race()
{
  const size_t n_threads = std::max<size_t>(8, std::thread::hardware_concurrency() * 2);
  std::vector<uint8_t> data(512);
  FillPseudoRandom(data, 0xA5A5A5A5U);
  const size_t len = data.size();

  const uint8_t e8 = RefCrc<uint8_t>(data.data(), len, 0xFF, 0x8C);
  const uint16_t e16 = RefCrc<uint16_t>(data.data(), len, 0xFFFF, 0x8408);
  const uint32_t e32 = RefCrc<uint32_t>(data.data(), len, 0xFFFFFFFFU, 0xEDB88320U);
  const uint64_t e64 =
      RefCrc<uint64_t>(data.data(), len, 0xFFFFFFFFFFFFFFFFULL, 0xC96C5795D7870F42ULL);

  auto make_rec = [&](const void* crc, size_t sz)
  {
    std::vector<uint8_t> r(data);
    r.resize(len + sz);
    std::memcpy(r.data() + len, crc, sz);
    return r;
  };
  auto rec8 = make_rec(&e8, sizeof(e8)), rec16 = make_rec(&e16, sizeof(e16)),
       rec32 = make_rec(&e32, sizeof(e32));

  std::vector<CrcResults> results(n_threads);
  std::atomic<size_t> ready{0};
  std::atomic<bool> go{false};
  std::vector<std::thread> threads;
  threads.reserve(n_threads);
  for (size_t i = 0; i < n_threads; ++i)
  {
    threads.emplace_back(
        [&, i]()
        {
          ready.fetch_add(1, std::memory_order_acq_rel);
          while (!go.load(std::memory_order_acquire))
          {
          }
          results[i] = {
              LibXR::CRC8::Calculate(data.data(), len),
              LibXR::CRC16::Calculate(data.data(), len),
              LibXR::CRC32::Calculate(data.data(), len),
              LibXR::CRC64::Calculate(data.data(), len),
              LibXR::CRC8::Verify(rec8.data(), rec8.size()) &&
                  LibXR::CRC16::Verify(rec16.data(), rec16.size()) &&
                  LibXR::CRC32::Verify(rec32.data(), rec32.size()),
          };
        });
  }
  while (ready.load(std::memory_order_acquire) != n_threads) std::this_thread::yield();
  go.store(true, std::memory_order_release);
  for (auto& t : threads) t.join();
  for (const auto& r : results)
    TEST_ASSERT(r.crc8 == e8 && r.crc16 == e16 && r.crc32 == e32 && r.crc64 == e64 &&
                r.verify_ok);
  TEST_ASSERT(LibXR::CRC32::Calculate(CHECK_INPUT, CHECK_LEN) == CHECK_CRC32 &&
              LibXR::CRC64::Calculate(CHECK_INPUT, CHECK_LEN) == CHECK_CRC64);
}
