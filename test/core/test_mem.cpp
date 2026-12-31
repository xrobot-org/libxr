/**
 * @file test_mem.cpp
 * @brief 检查内存填充、复制和比较。 /
 * Tests memory fill, copy and comparison.
 */

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "test.hpp"
#include "test_assert.hpp"

static int Sign(int v) { return (v > 0) - (v < 0); }

void test_memory()
{
  {
    uint8_t buf[64] = {}, guard = 0x5A;
    LibXR::Memory::FastSet(buf, 0xAA, sizeof(buf));
    for (uint8_t b : buf)
    {
      TEST_ASSERT(b == 0xAA);
    }
    LibXR::Memory::FastSet(&guard, 0x00, 0);
    LibXR::Memory::FastSet(nullptr, 0x00, 0);
    TEST_ASSERT(guard == 0x5A);
  }

  {
    uint8_t src[128], dst[128], backup[128];
    for (size_t i = 0; i < sizeof(src); ++i)
    {
      src[i] = static_cast<uint8_t>(i ^ 0x5C);
      dst[i] = 0x00;
    }
    LibXR::Memory::FastCopy(dst, src, sizeof(src));
    TEST_ASSERT(std::memcmp(dst, src, sizeof(src)) == 0);

    dst[17] = 0x11;
    LibXR::Memory::FastCopy(dst, src, 0);
    LibXR::Memory::FastCopy(nullptr, nullptr, 0);
    TEST_ASSERT(dst[17] == 0x11);

    std::memcpy(backup, src, sizeof(src));
    LibXR::Memory::FastCopy(src, src, sizeof(src));
    TEST_ASSERT(std::memcmp(src, backup, sizeof(src)) == 0);

    LibXR::Memory::FastMove(nullptr, nullptr, 0);
    LibXR::Memory::FastSet(dst, 0x00, sizeof(dst));
    LibXR::Memory::FastMove(dst + 3, src + 1, 61);
    TEST_ASSERT(std::memcmp(dst + 3, src + 1, 61) == 0 && dst[2] == 0x00 &&
                dst[64] == 0x00);

    for (size_t n = 1; n <= 65; ++n)
    {
      for (size_t i = 0; i < sizeof(src); ++i)
      {
        src[i] = static_cast<uint8_t>(i + n);
        dst[i] = 0xEE;
      }
      LibXR::Memory::FastCopy(dst + 7, src + 5, n);
      TEST_ASSERT(std::memcmp(dst + 7, src + 5, n) == 0 && dst[6] == 0xEE &&
                  dst[7 + n] == 0xEE);
    }

    static constexpr size_t OFFSETS[][2] = {{0, 1}, {0, 2}, {0, 3}, {0, 4},
                                            {0, 5}, {0, 6}, {0, 7}, {1, 0},
                                            {2, 5}, {3, 1}, {5, 2}, {7, 4}};
    static constexpr size_t LENS[] = {0,  1,  3,  7,  8,  9,  15, 16, 17,
                                      23, 24, 31, 32, 33, 63, 64, 65, 97};
    alignas(8) uint8_t sbuf[16 + 128], dbuf[16 + 128];
    uint8_t* const sb = sbuf + 8;
    uint8_t* const db = dbuf + 8;
    for (size_t i = 0; i < sizeof(sbuf); ++i)
    {
      sbuf[i] = static_cast<uint8_t>(0x5A ^ (i * 13));
    }
    for (const auto& p : OFFSETS)
    {
      for (size_t len : LENS)
      {
        std::memset(dbuf, 0xEE, sizeof(dbuf));
        LibXR::Memory::FastCopy(db + p[0], sb + p[1], len);
        TEST_ASSERT(db[p[0] - 1] == 0xEE && db[p[0] + len] == 0xEE);
        TEST_ASSERT(len == 0 || std::memcmp(db + p[0], sb + p[1], len) == 0);
      }
    }
  }

  {
    uint8_t a[96], b[96];
    for (size_t i = 0; i < sizeof(a); ++i)
    {
      a[i] = b[i] = static_cast<uint8_t>(0x3C ^ (i * 7));
    }
    TEST_ASSERT(LibXR::Memory::FastCmp(a, b, sizeof(a)) == 0);
    for (size_t idx : {size_t{0}, size_t{37}, size_t{95}})
    {
      b[idx] = static_cast<uint8_t>(b[idx] + (idx == 37 ? -1 : 5));
      TEST_ASSERT(Sign(LibXR::Memory::FastCmp(a, b, sizeof(a))) ==
                  Sign(std::memcmp(a, b, sizeof(a))));
      b[idx] = a[idx];
    }
    TEST_ASSERT(LibXR::Memory::FastCmp(a, b, 0) == 0 &&
                LibXR::Memory::FastCmp(nullptr, nullptr, 0) == 0);

    uint8_t c[128], d[128];
    for (size_t i = 0; i < sizeof(c); ++i)
    {
      c[i] = d[i] = static_cast<uint8_t>(i * 11);
    }
    d[19] ^= 0x01;
    TEST_ASSERT(Sign(LibXR::Memory::FastCmp(c + 1, d + 3, 64)) ==
                Sign(std::memcmp(c + 1, d + 3, 64)));
  }
}
