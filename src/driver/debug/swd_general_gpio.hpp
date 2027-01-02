#pragma once

#include <cmath>
#include <concepts>
#include <cstdint>
#include <type_traits>

#include "gpio.hpp"
#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "swd.hpp"
#include "timebase.hpp"

namespace LibXR::Debug
{
/// SWDIO 在驱动阶段的输出方式 / Output type of SWDIO in the drive phase.
enum class SwdIoDriveMode : uint8_t
{
  PUSH_PULL = 0,  ///< 推挽输出 / Push-pull output.
  OPEN_DRAIN = 1  ///< 开漏输出 / Open-drain output.
};

/**
 * @brief SwdGeneralGPIO 的时序参数，单位是 CPU 周期，与 CPU 主频无关。
 *        Timing parameters of SwdGeneralGPIO, in CPU cycles, independent of the CPU
 *        clock.
 *
 * 带延时路径每个 SWCLK 周期耗时 a + b·N 个 CPU 周期（N 为每半周期延时循环次数），
 * 无延时路径为 c 个。b 由所用时基类的 BusyLoop() 决定，参数只对标定时的时基类有效。
 * 默认值保守（b = 2, a = 0, c = 1），按经验估算未标定平台实际时钟通常明显慢于请求值。
 * 构造函数仅编译期求值，参数可带小数，如 `SwdGpioTiming{9.0f, 16.9f, 11.4f}`。
 * A delayed SWCLK period costs a + b·N CPU cycles (N = delay-loop count per half
 * period); the undelayed path costs c. b depends on the timebase BusyLoop(), so a
 * parameter set is valid only for the timebase it was calibrated with. Defaults are
 * conservative (b = 2, a = 0, c = 1): empirically, an uncalibrated platform typically
 * runs well below the requested clock. The constructor is consteval; fractions are
 * allowed, e.g. `SwdGpioTiming{9.0f, 16.9f, 11.4f}`.
 */
class SwdGpioTiming
{
 public:
  /// 保守的默认值：b = 2，a = 0，c = 1 / Conservative defaults: b = 2, a = 0, c = 1.
  constexpr SwdGpioTiming() = default;

  /**
   * @brief 用标定出的周期数构造 / Construct from calibrated cycle counts
   * @param step_cycles b：N 每加 1，每个 SWCLK 周期增加的 CPU 周期数 / b: CPU cycles
   *        added to one SWCLK period per step of N.
   * @param intercept_cycles a：带延时路径的截距 / a: intercept of the delayed path.
   * @param fast_cycles c：无延时路径每个 SWCLK 周期的 CPU 周期数 / c: CPU cycles per
   *        SWCLK period on the path without delay.
   */
  template <std::floating_point Step, std::floating_point Intercept,
            std::floating_point Fast>
  consteval SwdGpioTiming(Step step_cycles, Intercept intercept_cycles, Fast fast_cycles)
      : step_(ToFixed(step_cycles)),
        intercept_(ToFixed(intercept_cycles)),
        fast_(ToFixed(fast_cycles))
  {
  }

  /**
   * @brief 每个半周期的延时循环次数 / Delay-loop count per half period.
   *
   * f >= f_cpu / c 时返回 0（无延时路径不超速）；否则取 N >= 1 中最接近请求周期的
   * 一档，同样近时取较慢者。
   * Returns 0 when f >= f_cpu / c (undelayed path does not overshoot); otherwise the
   * N >= 1 step closest to the requested period, the slower one on a tie.
   *
   * @param cpu_hz CPU 主频（Hz），0 时返回 0 / CPU clock (Hz); 0 returns 0.
   * @param hz 请求的 SWCLK 频率（Hz） / Requested SWCLK frequency (Hz).
   * @return 延时循环次数 / Delay-loop count.
   */
  constexpr uint32_t DelayLoops(uint32_t cpu_hz, uint32_t hz) const
  {
    if (cpu_hz == 0u || hz == 0u)
    {
      return 0u;
    }
    // 都乘以 hz 比较，避免周期取整。误差 = |每周期周期数 × hz − f_cpu|。
    // Compare after multiplying by hz, so the period is never rounded. The error is
    // |cycles per period x hz - f_cpu|.
    const uint64_t target = static_cast<uint64_t>(cpu_hz) * FIXED_ONE;
    const uint64_t req_hz = hz;
    if (static_cast<uint64_t>(fast_) * req_hz >= target)
    {
      return 0u;
    }

    const uint64_t a = intercept_;
    const uint64_t b = (step_ == 0u) ? 1u : step_;

    // 最接近的 N 是 floor((目标 − a) / b) 或它加 1（至少为 1）。
    // The closest N is floor((target - a) / b) or one more (at least 1).
    uint64_t lo = 1u;
    if (target > a * req_hz)
    {
      lo = (target - a * req_hz) / (b * req_hz);
      if (lo < 1u)
      {
        lo = 1u;
      }
    }

    uint64_t best_n = lo;
    const uint64_t lo_err = AbsDiff((a + b * lo) * req_hz, target);
    const uint64_t next_err = AbsDiff((a + b * (lo + 1u)) * req_hz, target);
    // 一样近时取较慢的一档 / On a tie take the slower step.
    if (next_err <= lo_err)
    {
      best_n = lo + 1u;
    }
    return (best_n >= UINT32_MAX) ? UINT32_MAX : static_cast<uint32_t>(best_n);
  }

 private:
  /// 定点数里 1 个 CPU 周期的值 / Value of one CPU cycle in the fixed-point form.
  static constexpr uint32_t FIXED_ONE = 10u;
  /// 可接受的最大周期数 / Largest cycle count accepted.
  static constexpr uint32_t MAX_CYCLES = 100'000u;

  /// 只有声明：编译期求值走到这里就是编译错误，表示周期数超出范围
  /// Declared only: reaching it during constant evaluation is a compile error and means
  /// that a cycle count is out of range.
  static void CycleCountOutOfRange();

  /// 周期数换算成定点数，四舍五入 / Convert a cycle count to fixed point, rounded.
  template <std::floating_point Cycles>
  static consteval uint32_t ToFixed(Cycles cycles)
  {
    if (!(cycles >= Cycles{0}) || cycles > static_cast<Cycles>(MAX_CYCLES))
    {
      CycleCountOutOfRange();
    }
    return static_cast<uint32_t>(static_cast<double>(cycles) * FIXED_ONE + 0.5);
  }

  /// 两数之差的绝对值 / Absolute difference of two values.
  static constexpr uint64_t AbsDiff(uint64_t x, uint64_t y)
  {
    return x > y ? x - y : y - x;
  }

  uint32_t step_ = 2u * FIXED_ONE;  ///< b，定点数 / b in fixed point.
  uint32_t intercept_ = 0u;         ///< a，定点数 / a in fixed point.
  uint32_t fast_ = FIXED_ONE;       ///< c，定点数 / c in fixed point.
};

/**
 * @brief 基于 GpioType 轮询 bit-bang 的 SWD 探针。
 *        SWD probe based on polling bit-bang using GpioType.
 *
 * @tparam SwclkGpioType SWCLK GPIO 类型 / SWCLK GPIO type
 * @tparam SwdioGpioType SWDIO GPIO 类型 / SWDIO GPIO type
 * @tparam IO_DRIVE_MODE SWDIO 在驱动阶段的输出方式 / Output type of SWDIO in the drive
 *         phase
 * @tparam TimebaseType 提供 BusyLoop() 的时基类；默认的 Timebase 使用通用循环，平台的
 *         时基类可以提供自己的循环 / Timebase class that provides BusyLoop(); the default
 *         Timebase uses the generic loop, and the timebase class of a platform may
 *         provide its own
 *
 * @note 推荐外围电路：SWCLK/SWDIO 均串联 33Ω 限流电阻，SWDIO 端接 10k 上拉电阻。
 *       Recommended circuit: 33Ω series resistors on SWCLK/SWDIO, 10k pull-up on SWDIO.
 * @note 驱动强度由 BSP 设置，本类不改；部分芯片 SWDIO 切为输出需若干 CPU 周期才生效，
 *       GpioType::SetConfig 需计入。
 *       Drive strength is set by the BSP, not here; on some chips SWDIO needs several
 *       CPU cycles to become an output, which GpioType::SetConfig must account for.
 */
template <typename SwclkGpioType, typename SwdioGpioType,
          SwdIoDriveMode IO_DRIVE_MODE = SwdIoDriveMode::PUSH_PULL,
          typename TimebaseType = Timebase>
class SwdGeneralGPIO final : public Swd
{
  static_assert(std::is_base_of_v<Timebase, TimebaseType>);

  /// 最低 SWCLK 频率（Hz） / Lowest SWCLK frequency (Hz).
  static constexpr uint32_t MIN_HZ = 50'000u;
  /// 最高 SWCLK 频率（Hz） / Highest SWCLK frequency (Hz).
  static constexpr uint32_t MAX_HZ = 100'000'000u;

  static_assert(MIN_HZ > 0u);
  static_assert(MAX_HZ >= MIN_HZ);

 public:
  /**
   * @brief 配置两个引脚并设置默认 SWCLK 频率
   *        Configures the two pins and sets the default SWCLK frequency
   * @param swclk 用作 SWCLK 的 GPIO / GPIO used as SWCLK.
   * @param swdio 用作 SWDIO 的 GPIO / GPIO used as SWDIO.
   * @param cpu_hz 执行本类的 CPU 主频（Hz）；0 表示始终走无延时路径 /
   *        Clock of the CPU that runs this class (Hz); 0 always takes the path
   *        without delay.
   * @param timing 本平台标定的时序参数（见 SwdGpioTiming） / Timing parameters
   *        calibrated for this platform (see SwdGpioTiming).
   * @param default_hz 默认 SWCLK 频率（Hz） / Default SWCLK frequency (Hz).
   */
  explicit SwdGeneralGPIO(SwclkGpioType& swclk, SwdioGpioType& swdio, uint32_t cpu_hz,
                          const SwdGpioTiming& timing,
                          uint32_t default_hz = DEFAULT_CLOCK_HZ)
      : swclk_(swclk), swdio_(swdio), cpu_hz_(cpu_hz), timing_(timing)
  {
    // SWCLK 初始为推挽输出、高电平 / SWCLK starts as a push-pull output, high.
    swclk_.SetConfig(
        {SwclkGpioType::Direction::OUTPUT_PUSH_PULL, SwclkGpioType::Pull::NONE});
    swclk_.Write(true);

    // SWDIO 初始为驱动状态、高电平 / SWDIO starts driven, high.
    (void)SetSwdioDriveMode();
    swdio_.Write(true);

    (void)SetClockHz(default_hz);
  }

  ~SwdGeneralGPIO() override = default;

  SwdGeneralGPIO(const SwdGeneralGPIO&) = delete;
  SwdGeneralGPIO& operator=(const SwdGeneralGPIO&) = delete;

  /**
   * @brief 设置 SWCLK 频率 / Set the SWCLK frequency
   * @param hz 目标频率（Hz），限制在 MIN_HZ 到 MAX_HZ 之间；0 表示走无延时路径 / Target
   *        frequency (Hz), clamped to MIN_HZ..MAX_HZ; 0 takes the path without delay.
   * @return 总是 OK / Always OK.
   */
  ErrorCode SetClockHz(uint32_t hz) override
  {
    if (hz == 0u)
    {
      half_period_loops_ = 0u;
      return ErrorCode::OK;
    }

    if (hz < MIN_HZ)
    {
      hz = MIN_HZ;
    }
    if (hz > MAX_HZ)
    {
      hz = MAX_HZ;
    }

    half_period_loops_ = timing_.DelayLoops(cpu_hz_, hz);
    return ErrorCode::OK;
  }

  void Close() override
  {
    InvalidateSelectCache();

    // 安全状态：Safe state:
    // - SWCLK 高电平（历史行为） / SWCLK high (legacy).
    // - SWDIO 上拉输入（不驱动） / SWDIO input with pull-up (no drive).
    swclk_.Write(true);
    (void)SetSwdioSampleMode();
  }

  ErrorCode LineReset() override
  {
    InvalidateSelectCache();
    if (Delayed())
    {
      LineResetImpl<true>();
    }
    else
    {
      LineResetImpl<false>();
    }
    return ErrorCode::OK;
  }

  ErrorCode EnterSwd() override
  {
    InvalidateSelectCache();
    if (Delayed())
    {
      EnterSwdImpl<true>();
    }
    else
    {
      EnterSwdImpl<false>();
    }
    return ErrorCode::OK;
  }

  ErrorCode Transfer(const SwdProtocol::Request& req,
                     SwdProtocol::Response& resp) override
  {
    // 每个入口只选一次路径 / Each entry point picks the path once.
    return Delayed() ? TransferImpl<true>(req, resp) : TransferImpl<false>(req, resp);
  }

  void IdleClocks(uint32_t cycles) override
  {
    if (Delayed())
    {
      IdleClocksImpl<true>(cycles);
    }
    else
    {
      IdleClocksImpl<false>(cycles);
    }
  }

  /**
   * @brief 在 SWDIO 上按 LSB-first 输出位序列 / Write bit sequence LSB-first on SWDIO.
   * @param cycles 输出位数 / Number of bit cycles.
   * @param data_lsb_first 待输出数据（LSB-first） / Input data buffer (LSB-first).
   * @return 操作结果错误码 / Error code indicating status.
   */
  ErrorCode SeqWriteBits(uint32_t cycles, const uint8_t* data_lsb_first) override
  {
    if (cycles == 0u)
    {
      swclk_.Write(false);
      return ErrorCode::OK;
    }
    if (data_lsb_first == nullptr)
    {
      return ErrorCode::ARG_ERR;
    }

    if (Delayed())
    {
      SeqWriteBitsImpl<true>(cycles, data_lsb_first);
    }
    else
    {
      SeqWriteBitsImpl<false>(cycles, data_lsb_first);
    }
    return ErrorCode::OK;
  }

  /**
   * @brief 从 SWDIO 按 LSB-first 读取位序列 / Read bit sequence LSB-first from SWDIO.
   * @param cycles 读取位数 / Number of bit cycles.
   * @param out_lsb_first 输出缓冲区（LSB-first） / Output buffer (LSB-first).
   * @return 操作结果错误码 / Error code indicating status.
   */
  ErrorCode SeqReadBits(uint32_t cycles, uint8_t* out_lsb_first) override
  {
    if (cycles == 0u)
    {
      swclk_.Write(false);
      return ErrorCode::OK;
    }
    if (out_lsb_first == nullptr)
    {
      return ErrorCode::ARG_ERR;
    }

    const uint32_t bytes = (cycles + 7u) / 8u;
    Memory::FastSet(out_lsb_first, 0, bytes);

    if (Delayed())
    {
      SeqReadBitsImpl<true>(cycles, out_lsb_first);
    }
    else
    {
      SeqReadBitsImpl<false>(cycles, out_lsb_first);
    }
    return ErrorCode::OK;
  }

 private:
  /// 32 位数据的奇偶校验位：1 的个数为奇数时是 1
  /// Parity bit of 32-bit data: 1 for an odd number of ones.
  static inline uint8_t Parity32(uint32_t x)
  {
    x ^= x >> 16;
    x ^= x >> 8;
    x ^= x >> 4;
    x &= 0xFu;
    static constexpr uint8_t LUT[16] = {
        0, 1, 1, 0, 1, 0, 0, 1,
        1, 0, 0, 1, 0, 1, 1, 0};  ///< 奇偶校验查找表（4-bit 折叠） / Parity lookup table
                                  ///< (4-bit fold).
    return LUT[x];
  }

 private:
  /**
   * @enum SwdioMode
   * @brief SWDIO 管脚当前模式 / Current SWDIO pin mode.
   */
  enum class SwdioMode : uint8_t
  {
    UNKNOWN = 0,  ///< 未知/未初始化 / Unknown / uninitialized.
    DRIVE,        ///< 输出驱动阶段 / Drive phase.
    SAMPLE_IN,    ///< 输入采样阶段 / Sample phase.
  };

  /// 把 SWDIO 切到输出（按 IO_DRIVE_MODE 推挽或开漏）；已是输出时不重复配置
  /// Switches SWDIO to output (push-pull or open-drain per IO_DRIVE_MODE); it is not
  /// configured again when it already is one.
  ErrorCode SetSwdioDriveMode()
  {
    if (swdio_mode_ != SwdioMode::DRIVE)
    {
      const ErrorCode ec =
          swdio_.SetConfig({(IO_DRIVE_MODE == SwdIoDriveMode::OPEN_DRAIN)
                                ? SwdioGpioType::Direction::OUTPUT_OPEN_DRAIN
                                : SwdioGpioType::Direction::OUTPUT_PUSH_PULL,
                            SwdioGpioType::Pull::NONE});
      if (ec != ErrorCode::OK)
      {
        return ec;
      }
    }

    swdio_mode_ = SwdioMode::DRIVE;
    return ErrorCode::OK;
  }

  /// 把 SWDIO 切到上拉输入；已是输入时不重复配置
  /// Switches SWDIO to a pulled-up input; it is not configured again when it already is
  /// one.
  ErrorCode SetSwdioSampleMode()
  {
    if (swdio_mode_ != SwdioMode::SAMPLE_IN)
    {
      // 采样阶段统一把 SWDIO 置为上拉输入，这样目标开始驱动 ACK/数据之前，
      // 总线空闲电平始终有明确定义。
      // Sampling should always leave SWDIO as a pulled-up input so the line has a
      // defined idle level before the target actively drives ACK/data.
      const ErrorCode ec =
          swdio_.SetConfig({SwdioGpioType::Direction::INPUT, SwdioGpioType::Pull::UP});
      if (ec != ErrorCode::OK)
      {
        return ec;
      }
    }

    swdio_mode_ = SwdioMode::SAMPLE_IN;
    return ErrorCode::OK;
  }

  /// SetClockHz 只在无延时路径时把延时次数设为 0 / SetClockHz sets the delay count to
  /// 0 only for the path without delay.
  bool Delayed() const { return half_period_loops_ != 0u; }

  // 位级辅助函数以 DELAYED 区分两条路径，强制内联以免 -Os 下每位变成函数调用。
  // Bit-level helpers take DELAYED for both paths; forced inline so -Os does not turn
  // every bit into a call.
  /// 带延时的路径上忙等半个 SWCLK 周期，无延时路径上为空
  /// Busy-waits for half an SWCLK period on the delayed path; empty on the other.
  template <bool DELAYED>
  LIBXR_ALWAYS_INLINE void DelayHalf()
  {
    if constexpr (DELAYED)
    {
      TimebaseType::BusyLoop(half_period_loops_);
    }
  }

  /// 一个 SWCLK 周期：先低半周期，再高半周期
  /// One SWCLK period: the low half, then the high half.
  template <bool DELAYED>
  LIBXR_ALWAYS_INLINE void GenOneClk()
  {
    swclk_.Write(false);
    DelayHalf<DELAYED>();
    swclk_.Write(true);
    DelayHalf<DELAYED>();
  }

  /// 输出一位：先设置 SWDIO，再打一个时钟
  /// Sends one bit: sets SWDIO, then one clock.
  template <bool DELAYED>
  LIBXR_ALWAYS_INLINE void WriteBit(bool bit)
  {
    swdio_.Write(bit);
    GenOneClk<DELAYED>();
  }

  // 字节收发展开成 8 位、无逐位循环：消除逐位循环跳转开销及取指等待周期平台上的布局抖动。
  // Byte functions are unrolled to 8 bits with no loop, eliminating per-bit loop
  // branch overhead and layout-dependent jitter on wait-state flash.
  /// 输出一个字节，LSB 在先 / Sends one byte, LSB first.
  template <bool DELAYED>
  inline void WriteByteLSB(uint8_t b)
  {
    WriteBit<DELAYED>((b & 0x01u) != 0u);
    WriteBit<DELAYED>((b & 0x02u) != 0u);
    WriteBit<DELAYED>((b & 0x04u) != 0u);
    WriteBit<DELAYED>((b & 0x08u) != 0u);
    WriteBit<DELAYED>((b & 0x10u) != 0u);
    WriteBit<DELAYED>((b & 0x20u) != 0u);
    WriteBit<DELAYED>((b & 0x40u) != 0u);
    WriteBit<DELAYED>((b & 0x80u) != 0u);
  }

  /// 读一位：在低半周期结束时采样 SWDIO，再把 SWCLK 拉高
  /// Reads one bit: samples SWDIO at the end of the low half, then raises SWCLK.
  template <bool DELAYED>
  LIBXR_ALWAYS_INLINE bool ReadBitAndClock()
  {
    swclk_.Write(false);
    DelayHalf<DELAYED>();
    const bool bit = swdio_.Read();
    swclk_.Write(true);
    DelayHalf<DELAYED>();
    return bit;
  }

  /// 读一个字节，LSB 在先 / Reads one byte, LSB first.
  template <bool DELAYED>
  inline uint8_t ReadByteLSB()
  {
    uint8_t v = 0u;
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x01u : 0u);
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x02u : 0u);
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x04u : 0u);
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x08u : 0u);
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x10u : 0u);
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x20u : 0u);
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x40u : 0u);
    v |= static_cast<uint8_t>(ReadBitAndClock<DELAYED>() ? 0x80u : 0u);
    return v;
  }

  /// 线复位 / Line reset.
  template <bool DELAYED>
  void LineResetImpl()
  {
    // SWD 线复位：SWDIO = 1 持续 >= 50 个周期；此处使用 64 个周期。
    // SWD line reset: SWDIO = 1 for >= 50 cycles; here use 64 cycles.
    (void)SetSwdioDriveMode();
    swdio_.Write(true);
    for (uint32_t i = 0; i < LINE_RESET_CYCLES; ++i)
    {
      GenOneClk<DELAYED>();
    }
  }

  /// 线复位、JTAG-to-SWD 序列、再次线复位，最后 SWDIO 为低打 8 个时钟
  /// Line reset, the JTAG-to-SWD sequence, another line reset, then 8 clocks with SWDIO
  /// low.
  template <bool DELAYED>
  void EnterSwdImpl()
  {
    LineResetImpl<DELAYED>();
    WriteByteLSB<DELAYED>(JTAG_TO_SWD_SEQ0);
    WriteByteLSB<DELAYED>(JTAG_TO_SWD_SEQ1);
    LineResetImpl<DELAYED>();
    swdio_.Write(false);
    WriteByteLSB<DELAYED>(0x00);
  }

  /// SWDIO 为低打 cycles 个时钟 / Clocks cycles cycles with SWDIO low.
  template <bool DELAYED>
  void IdleClocksImpl(uint32_t cycles)
  {
    // CMSIS-DAP 空闲周期插入 / CMSIS-DAP idle cycles insertion.
    // 空闲时 SWDIO 驱动为低，高电平会被目标当成起始位。
    // SWDIO is driven low while idle; a high level would be taken as a start bit.
    (void)SetSwdioDriveMode();
    swdio_.Write(false);

    for (uint32_t i = 0; i < cycles; ++i)
    {
      GenOneClk<DELAYED>();
    }

    swdio_.Write(false);
  }

  /// 驱动 SWDIO 输出 cycles 位，LSB 在先 / Drives SWDIO with cycles bits, LSB first.
  template <bool DELAYED>
  void SeqWriteBitsImpl(uint32_t cycles, const uint8_t* data_lsb_first)
  {
    (void)SetSwdioDriveMode();

    // 从 SWCLK 低电平开始，也以低电平结束（沿用原有行为）。
    // Starts from SWCLK low and ends low (as before).
    swclk_.Write(false);

    for (uint32_t i = 0; i < cycles; ++i)
    {
      const bool bit = (((data_lsb_first[i / 8u] >> (i & 7u)) & 0x01u) != 0u);
      swdio_.Write(bit);

      GenOneClk<DELAYED>();
    }
    swclk_.Write(false);
  }

  /// 采样 SWDIO cycles 位，LSB 在先；调用方已把缓冲区清零
  /// Samples cycles bits from SWDIO, LSB first; the caller has cleared the buffer.
  template <bool DELAYED>
  void SeqReadBitsImpl(uint32_t cycles, uint8_t* out_lsb_first)
  {
    (void)SetSwdioSampleMode();

    // 从 SWCLK 低电平开始，也以低电平结束 / Starts from SWCLK low and ends low.
    swclk_.Write(false);

    for (uint32_t i = 0; i < cycles; ++i)
    {
      // 采样相位与 ACK 和读数据相同：低半周期结束时采样。
      // Same sampling phase as the ACK and the read data: at the end of the low half.
      if (ReadBitAndClock<DELAYED>())
      {
        out_lsb_first[i / 8u] =
            static_cast<uint8_t>(out_lsb_first[i / 8u] | (1u << (i & 7u)));
      }

      // 每一位结束时 SWCLK 回到低电平（沿用原有行为）。
      // SWCLK returns low after every bit (as before).
      swclk_.Write(false);
    }
  }

  /// 一次 SWD 传输：请求、转向、ACK，然后是读数据或写数据
  /// One SWD transfer: request, turnaround, ACK, then the read or the write data.
  template <bool DELAYED>
  ErrorCode TransferImpl(const SwdProtocol::Request& req, SwdProtocol::Response& resp)
  {
    resp.ack = SwdProtocol::Ack::PROTOCOL;
    resp.rdata = 0u;
    resp.parity_ok = true;

    const uint8_t request_byte = SwdProtocol::EncodeRequest(req);

    (void)SetSwdioDriveMode();
    WriteByteLSB<DELAYED>(request_byte);

    (void)SetSwdioSampleMode();
    // 转向：主机到目标 / Turnaround, host to target.
    GenOneClk<DELAYED>();

    // ACK 三位，LSB 在先，在低半周期采样（与 CMSIS-DAP 的 SW_READ_BIT 相同）。
    // Three ACK bits, LSB first, sampled in the low half (as SW_READ_BIT of CMSIS-DAP).
    uint8_t ack_raw = 0u;
    for (uint32_t i = 0; i < ACK_BITS; ++i)
    {
      if (ReadBitAndClock<DELAYED>())
      {
        ack_raw |= static_cast<uint8_t>(1u << i);
      }
    }
    resp.ack = SwdProtocol::DecodeAck(static_cast<uint8_t>(ack_raw & 0x7u));

    if (resp.ack != SwdProtocol::Ack::OK)
    {
      // 转向：目标到主机；没有数据相 / Turnaround, target to host; no data phase.
      GenOneClk<DELAYED>();
      (void)SetSwdioDriveMode();
      swdio_.Write(true);
      swclk_.Write(false);
      return ErrorCode::OK;
    }

    if (req.rnw)
    {
      // 读数据：32 位，LSB 在先，再加一位校验。
      // Read data: 32 bits, LSB first, then one parity bit.
      uint32_t data = 0u;
      for (uint32_t byte = 0; byte < 4u; ++byte)
      {
        const uint32_t b = ReadByteLSB<DELAYED>();
        data |= (b << (8u * byte));
      }

      const bool parity_bit = ReadBitAndClock<DELAYED>();
      resp.rdata = data;
      resp.parity_ok = (static_cast<uint8_t>(parity_bit) == Parity32(data));

      // 转向：目标到主机，主机重新驱动 SWDIO 为高。
      // Turnaround, target to host; the host drives SWDIO high again.
      (void)SetSwdioDriveMode();
      swdio_.Write(true);
      GenOneClk<DELAYED>();

      swclk_.Write(false);
    }
    else
    {
      // 转向：目标到主机 / Turnaround, target to host.
      (void)SetSwdioDriveMode();
      GenOneClk<DELAYED>();

      // 写数据：32 位，LSB 在先，再加一位校验。
      // Write data: 32 bits, LSB first, then one parity bit.
      const uint32_t data = req.wdata;
      for (uint32_t byte = 0; byte < 4u; ++byte)
      {
        const uint8_t b = static_cast<uint8_t>((data >> (8u * byte)) & 0xFFu);
        WriteByteLSB<DELAYED>(b);
      }

      const bool parity_bit = (Parity32(data) & 0x1u) != 0u;
      WriteBit<DELAYED>(parity_bit);

      // 写数据相后 SWDIO 保持低并补时钟，让目标完成 posted 写入，否则后续 ACK 相位错。
      // Extra clocks with SWDIO low let the target finish a posted write; otherwise
      // the next request samples its ACK at the wrong phase.
      swdio_.Write(false);
      for (uint32_t k = 0; k < WRITE_TRAILING_IDLE_CLOCKS; ++k)
      {
        GenOneClk<DELAYED>();
      }

      swdio_.Write(true);
      swclk_.Write(false);
    }

    return ErrorCode::OK;
  }

 private:
  static constexpr uint32_t DEFAULT_CLOCK_HZ =
      500'000u;  ///< 默认 SWCLK 频率（Hz） / Default SWCLK frequency (Hz).
  static constexpr uint32_t LINE_RESET_CYCLES =
      64u;  ///< 线复位时钟周期数 / Line reset clock cycles.
  static constexpr uint32_t ACK_BITS = 3u;  ///< ACK 比特数 / ACK bits.
  static constexpr uint32_t WRITE_TRAILING_IDLE_CLOCKS =
      3u;  ///< 写数据相后的空闲时钟数 / Idle clocks after a write data phase.

  static constexpr uint8_t JTAG_TO_SWD_SEQ0 =
      0x9Eu;  ///< JTAG->SWD 序列字节 0 / JTAG-to-SWD sequence byte 0.
  static constexpr uint8_t JTAG_TO_SWD_SEQ1 =
      0xE7u;  ///< JTAG->SWD 序列字节 1 / JTAG-to-SWD sequence byte 1.

  SwclkGpioType& swclk_;  ///< SWCLK GPIO / GPIO for SWCLK.
  SwdioGpioType& swdio_;  ///< SWDIO GPIO / GPIO for SWDIO.

  uint32_t cpu_hz_ = 0u;  ///< CPU 主频（Hz） / CPU clock (Hz).
  SwdGpioTiming timing_;  ///< 时序参数 / Timing parameters.
  uint32_t half_period_loops_ =
      0u;  ///< 每个半周期的延时循环次数 / Delay loops per half period.

  SwdioMode swdio_mode_ =
      SwdioMode::UNKNOWN;  ///< SWDIO 当前模式缓存 / Cached current SWDIO mode.
};

}  // namespace LibXR::Debug
