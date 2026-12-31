/**
 * @file test_encoder.cpp
 * @brief FloatEncoder 编解码测试 / FloatEncoder encoding and decoding tests.
 */

#include <cmath>
#include <initializer_list>

#include "float_encoder.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

void test_float_encoder()
{
  using namespace LibXR;
  constexpr int BITS = 21;

  struct Case
  {
    float lo, hi, in, exp, tol;
  };
  for (const auto& c : {
           Case{-2000.0f, 2000.0f, 123.456f, 123.456f, 0.001f},
           Case{-24.0f, 24.0f, -9.81f, -9.81f, 0.001f},
           Case{-LibXR::PI, LibXR::PI, LibXR::PI / 2.0f, LibXR::PI / 2.0f, 0.001f},
           Case{-100.0f, 100.0f, -150.0f, -100.0f, 1e-3f},
           Case{-100.0f, 100.0f, 150.0f, 100.0f, 1e-3f},
           Case{-100.0f, 100.0f, -100.0f, -100.0f, 1e-5f},
           Case{-100.0f, 100.0f, 100.0f, 100.0f, 1e-5f},
           Case{-50.0f, 50.0f, 0.0f, 0.0f, 1e-4f},
           Case{-100.0f, 100.0f, INFINITY, 100.0f, 1e-3f},
           Case{-100.0f, 100.0f, -INFINITY, -100.0f, 1e-3f},
       })
  {
    FloatEncoder<BITS> enc(c.lo, c.hi);
    TEST_ASSERT(std::abs(enc.Decode(enc.Encode(c.in)) - c.exp) < c.tol);
  }
  {
    FloatEncoder<BITS> enc(-100.0f, 100.0f);
    volatile float nan_dec = enc.Decode(enc.Encode(NAN));
    (void)nan_dec;
  }
  {
    FloatEncoder<1> enc(-1.0f, 1.0f);
    TEST_ASSERT(enc.Encode(-1.0f) == 0 && enc.Encode(1.0f) == 1 &&
                enc.Decode(0) <= -0.5f && enc.Decode(1) >= 0.5f);
  }
  {
    FloatEncoder<BITS> asym(-16777216.0f, 3.0f);
    const float near_max = asym.Decode(asym.MaxInt() - 1U);
    TEST_ASSERT(asym.Decode(asym.MaxInt()) == 3.0f && near_max >= -16777216.0f &&
                near_max <= 3.0f);
  }
  static_assert(sizeof(FloatEncoder<BITS, float>) == 12U &&
                sizeof(FloatEncoder<BITS, double>) == 24U);
  FloatEncoder<25> enc25(0.0f, 1.0f);
  TEST_ASSERT(enc25.Encode(0.0f) == 0U && enc25.Encode(1.0f) == 33554431U &&
              enc25.Encode(INFINITY) == 33554431U && enc25.Encode(0.5f) <= 33554431U &&
              enc25.Decode(33554431U) == 1.0f);
  FloatEncoder<31> enc31(-1.0f, 1.0f);
  TEST_ASSERT(enc31.Encode(1.0f) == enc31.MaxInt() &&
              enc31.Decode(enc31.MaxInt()) == 1.0f);
}
