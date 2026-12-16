/**
 * @file test_encoder.cpp
 * @brief FloatEncoder 编解码测试 / FloatEncoder encoding and decoding tests.
 *
 * 检查量化误差、端点、越界限幅、零值、单比特编码和无穷值处理。
 * Check quantization error, endpoints, clamping, zero, one-bit encoding and infinities.
 */

#include <cfenv>
#include <cfloat>
#include <cmath>
#include <limits>

#include "float_encoder.hpp"
#include "libxr_def.hpp"
#include "test.hpp"
#include "test_assert.hpp"

namespace
{

template <int BITS, typename Scalar>
void VerifyExtremeRange()
{
  constexpr Scalar MAX_VAL = std::numeric_limits<Scalar>::max();
  const LibXR::FloatEncoder<BITS, Scalar> enc(-MAX_VAL, MAX_VAL);
  TEST_ASSERT(enc.Encode(-MAX_VAL) == 0U);
  TEST_ASSERT(enc.Encode(MAX_VAL) == enc.MaxInt());
  const uint32_t mid_code = enc.Encode(Scalar(0));
  TEST_ASSERT(mid_code >= (enc.MaxInt() / 2U) - 1U &&
              mid_code <= (enc.MaxInt() / 2U) + 1U);
  TEST_ASSERT(enc.Decode(0U) == -MAX_VAL);
  TEST_ASSERT(enc.Decode(enc.MaxInt()) == MAX_VAL);
  TEST_ASSERT(std::isfinite(enc.Decode(mid_code)));
}

}  // namespace

void test_float_encoder()
{
  using namespace LibXR;

  constexpr int BITS = 21;

  // 1. Gyroscope test: ±2000 deg/s
  {
    FloatEncoder<BITS> encoder(-2000.0f, 2000.0f);

    struct __attribute__((packed))
    {
      float input;
      uint32_t encoded;
      float decoded;
    } gyro;

    gyro.input = 123.456f;
    gyro.encoded = encoder.Encode(gyro.input);
    gyro.decoded = encoder.Decode(gyro.encoded);

    float error = std::abs(gyro.decoded - gyro.input);

    UNUSED(error);

    TEST_ASSERT(error < 0.001f);  // Allowable error: ±0.001 deg/s
  }

  // 2. Accelerometer test: ±24g
  {
    FloatEncoder<BITS> encoder(-24.0f, 24.0f);

    struct __attribute__((packed))
    {
      float input;
      uint32_t encoded;
      float decoded;
    } accl;

    accl.input = -9.81f;
    accl.encoded = encoder.Encode(accl.input);
    accl.decoded = encoder.Decode(accl.encoded);

    float error = std::abs(accl.decoded - accl.input);

    UNUSED(error);

    TEST_ASSERT(error < 0.001f);  // Higher precision required (±0.001g)
  }

  // 3. Euler angle test: [-π, π]
  {
    FloatEncoder<BITS> encoder(-LibXR::PI, LibXR::PI);

    struct __attribute__((packed))
    {
      float input;
      uint32_t encoded;
      float decoded;
    } eulr;

    eulr.input = LibXR::PI / 2.0f;
    eulr.encoded = encoder.Encode(eulr.input);
    eulr.decoded = encoder.Decode(eulr.encoded);

    float error = std::abs(eulr.decoded - eulr.input);

    UNUSED(error);

    TEST_ASSERT(error < 0.001f);  // Require high angular accuracy (±0.001 rad)
  }

  // 4. Out-of-range test: values exceeding min/max should be clamped
  {
    FloatEncoder<BITS> encoder(-100.0f, 100.0f);

    float min_val = encoder.Decode(encoder.Encode(-150.0f));  // below range
    float max_val = encoder.Decode(encoder.Encode(150.0f));   // above range

    TEST_ASSERT(std::abs(min_val + 100.0f) < 1e-3f);
    TEST_ASSERT(std::abs(max_val - 100.0f) < 1e-3f);

    UNUSED(min_val && max_val);
  }

  // 5. Test boundary values: verify encoding and decoding of min/max
  {
    FloatEncoder<BITS> encoder(-100.0f, 100.0f);
    float min_decoded = encoder.Decode(encoder.Encode(-100.0f));
    float max_decoded = encoder.Decode(encoder.Encode(100.0f));

    TEST_ASSERT(std::abs(min_decoded + 100.0f) < 1e-5f);
    TEST_ASSERT(std::abs(max_decoded - 100.0f) < 1e-5f);

    UNUSED(min_decoded && max_decoded);
  }

  // 6. Test encoding of 0.0 (center point)
  {
    FloatEncoder<BITS> encoder(-50.0f, 50.0f);
    float decoded = encoder.Decode(encoder.Encode(0.0f));
    TEST_ASSERT(std::abs(decoded - 0.0f) < 1e-4f);

    UNUSED(decoded);
  }

  // 7. Minimum bit-width test (Bits = 1)
  {
    FloatEncoder<1> encoder(-1.0f, 1.0f);
    uint32_t code0 = encoder.Encode(-1.0f);
    uint32_t code1 = encoder.Encode(1.0f);
    TEST_ASSERT(code0 == 0);
    TEST_ASSERT(code1 == 1);

    float decoded0 = encoder.Decode(code0);
    float decoded1 = encoder.Decode(code1);
    TEST_ASSERT(decoded0 <= -0.5f);
    TEST_ASSERT(decoded1 >= 0.5f);

    UNUSED(decoded0 && decoded1);
  }

  // 8. Special values test (NaN / INF): ensure robustness
  {
    FloatEncoder<BITS> encoder(-100.0f, 100.0f);

    float decoded_nan = encoder.Decode(encoder.Encode(NAN));
    float decoded_inf = encoder.Decode(encoder.Encode(INFINITY));
    float decoded_ninf = encoder.Decode(encoder.Encode(-INFINITY));

    TEST_ASSERT(std::abs(decoded_inf - 100.0f) < 1e-3f);
    TEST_ASSERT(std::abs(decoded_ninf + 100.0f) < 1e-3f);
    // Behavior of NaN is undefined; main goal is to ensure no crash

    UNUSED(decoded_nan && decoded_inf && decoded_ninf);
  }

  // 9. Extreme finite ranges (default & FE_TOWARDZERO rounding): no inf/NaN/saturation
  {
    VerifyExtremeRange<BITS, float>();
    VerifyExtremeRange<BITS, double>();

    const int prev_round = std::fegetround();
    if (std::fesetround(FE_TOWARDZERO) == 0)
    {
      VerifyExtremeRange<BITS, float>();
      VerifyExtremeRange<BITS, double>();
      TEST_ASSERT(std::fesetround(prev_round) == 0);
    }
  }

  // 10. Asymmetric finite range where max - min rounds up in binary32
  {
    FloatEncoder<BITS> asymmetric(-16777216.0f, 3.0f);
    const float decoded_max = asymmetric.Decode(asymmetric.MaxInt());
    TEST_ASSERT(decoded_max == 3.0f);
    const float decoded_near_max = asymmetric.Decode(asymmetric.MaxInt() - 1U);
    TEST_ASSERT(decoded_near_max >= -16777216.0f && decoded_near_max <= 3.0f);
  }

  // 11. Bits >= 25 with float: rounding MaxInt() must never exceed MaxInt()
  {
    FloatEncoder<25> enc25(0.0f, 1.0f);
    TEST_ASSERT(enc25.Encode(0.0f) == 0U);
    TEST_ASSERT(enc25.Encode(1.0f) == 33554431U);
    TEST_ASSERT(enc25.Encode(INFINITY) == 33554431U);
    TEST_ASSERT(enc25.Encode(0.5f) <= 33554431U);
    TEST_ASSERT(enc25.Decode(33554431U) == 1.0f);

    FloatEncoder<31> enc31(-1.0f, 1.0f);
    TEST_ASSERT(enc31.Encode(1.0f) == enc31.MaxInt());
    TEST_ASSERT(enc31.Decode(enc31.MaxInt()) == 1.0f);

    FloatEncoder<31> asym_extreme(-0x1p127f, FLT_MAX);
    const float asym_decoded = asym_extreme.Decode(asym_extreme.MaxInt() - 1U);
    TEST_ASSERT(std::isfinite(asym_decoded));
    TEST_ASSERT(asym_decoded >= -0x1p127f && asym_decoded <= FLT_MAX);
  }

  // 12. Half-scale boundary invariant across rounding modes & size preservation
  {
    static_assert(sizeof(FloatEncoder<BITS, float>) == 12U);
    static_assert(sizeof(FloatEncoder<BITS, double>) == 24U);

    auto verify_boundary_range = [](float min_val, float max_val)
    {
      FloatEncoder<16> enc(min_val, max_val);
      TEST_ASSERT(enc.Encode(min_val) == 0U);
      TEST_ASSERT(enc.Encode(max_val) == enc.MaxInt());
      TEST_ASSERT(enc.Decode(0U) == min_val);
      TEST_ASSERT(enc.Decode(enc.MaxInt()) == max_val);
      const uint32_t mid = enc.Encode(0.0f);
      TEST_ASSERT(mid <= enc.MaxInt());
      const float decoded_mid = enc.Decode(mid);
      TEST_ASSERT(std::isfinite(decoded_mid));
      TEST_ASSERT(decoded_mid >= min_val && decoded_mid <= max_val);
    };

    const int prev_round = std::fegetround();
    static constexpr int MODES[] = {FE_TONEAREST, FE_TOWARDZERO, FE_DOWNWARD};
    for (int mode : MODES)
    {
      if (std::fesetround(mode) == 0)
      {
        verify_boundary_range(-0x1p103f, FLT_MAX);
      }
    }
    if (std::fesetround(FE_UPWARD) == 0)
    {
      verify_boundary_range(-std::numeric_limits<float>::denorm_min(), FLT_MAX);
      FloatEncoder<25, float> subnormal_enc(-FLT_MAX,
                                            std::numeric_limits<float>::denorm_min());
      const float subnormal_decoded = subnormal_enc.Decode(subnormal_enc.MaxInt() - 1U);
      TEST_ASSERT(subnormal_decoded >= -FLT_MAX &&
                  subnormal_decoded <= std::numeric_limits<float>::denorm_min());
    }
    if (std::fesetround(FE_DOWNWARD) == 0)
    {
      FloatEncoder<24> cross_mode_enc(-0x1p103f, FLT_MAX);
      if (std::fesetround(FE_UPWARD) == 0)
      {
        TEST_ASSERT(cross_mode_enc.Encode(FLT_MAX) == cross_mode_enc.MaxInt());
      }
    }
    TEST_ASSERT(std::fesetround(prev_round) == 0);
  }
}
