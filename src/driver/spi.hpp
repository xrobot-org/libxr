#pragma once

#include "bus.hpp"
#include "gpio.hpp"

namespace LibXR
{

class SPIDevice;

/**
 * @brief SPI 物理传输与设备注册 / SPI physical transfers and device registration.
 * @note 原始 API 要求调用方独占空闲总线。普通设备请求通过 SPIDevice 调度。
 *       Raw APIs require caller-owned, idle hardware. Schedule ordinary requests
 *       through SPIDevice. Shared slot addresses never rotate automatically.
 */
class SPI : public Bus
{
 public:
  /**
   * @enum ClockPolarity
   * @brief 定义 SPI 时钟极性 / Defines the SPI clock polarity.
   */
  enum class ClockPolarity : uint8_t
  {
    LOW = 0,  ///< 时钟空闲时为低电平 / Clock idle low.
    HIGH = 1  ///< 时钟空闲时为高电平 / Clock idle high.
  };

  /**
   * @enum ClockPhase
   * @brief 定义 SPI 时钟相位 / Defines the SPI clock phase.
   */
  enum class ClockPhase : uint8_t
  {
    EDGE_1 = 0,  ///< 在第一个时钟边沿采样数据 / Data sampled on the first clock edge.
    EDGE_2 = 1   ///< 在第二个时钟边沿采样数据 / Data sampled on the second clock edge.
  };

  /** @brief SPI 时钟预分频系数 / SPI clock prescaler factor. */
  enum class Prescaler : uint8_t
  {
    DIV_1 = 0,       ///< 分频系数为 1 / Division factor is 1.
    DIV_2 = 1,       ///< 分频系数为 2 / Division factor is 2.
    DIV_4 = 2,       ///< 分频系数为 4 / Division factor is 4.
    DIV_8 = 3,       ///< 分频系数为 8 / Division factor is 8.
    DIV_16 = 4,      ///< 分频系数为 16 / Division factor is 16.
    DIV_32 = 5,      ///< 分频系数为 32 / Division factor is 32.
    DIV_64 = 6,      ///< 分频系数为 64 / Division factor is 64.
    DIV_128 = 7,     ///< 分频系数为 128 / Division factor is 128.
    DIV_256 = 8,     ///< 分频系数为 256 / Division factor is 256.
    DIV_512 = 9,     ///< 分频系数为 512 / Division factor is 512.
    DIV_1024 = 10,   ///< 分频系数为 1024 / Division factor is 1024.
    DIV_2048 = 11,   ///< 分频系数为 2048 / Division factor is 2048.
    DIV_4096 = 12,   ///< 分频系数为 4096 / Division factor is 4096.
    DIV_8192 = 13,   ///< 分频系数为 8192 / Division factor is 8192.
    DIV_16384 = 14,  ///< 分频系数为 16384 / Division factor is 16384.
    DIV_32768 = 15,  ///< 分频系数为 32768 / Division factor is 32768.
    DIV_65536 = 16,  ///< 分频系数为 65536 / Division factor is 65536.
    UNKNOWN = 0xFF   ///< 未知分频系数 / Unknown prescaler.
  };

  /**
   * @typedef OperationRW
   * @brief 定义读写操作类型的别名 / Defines an alias for the read/write operation type.
   */
  using OperationRW = WriteOperation;

  /**
   * @brief 将分频系数转换为除数 / Converts a prescaler to a divisor.
   * @param prescaler 分频系数 / Prescaler.
   * @return 除数 / Divisor.
   */
  static constexpr uint32_t PrescalerToDiv(Prescaler prescaler)
  {
    if (prescaler == Prescaler::UNKNOWN)
    {
      return 0u;
    }
    const uint8_t ORD = static_cast<uint8_t>(prescaler);
    return (ORD <= 30) ? (1u << ORD) : 0u;
  }

  /**
   * @struct Configuration
   * @brief 存储 SPI 配置参数的结构体。
   *        Structure for storing SPI configuration parameters.
   */
  struct Configuration
  {
    ClockPolarity clock_polarity =
        ClockPolarity::LOW;                       ///< SPI 时钟极性 / SPI clock polarity.
    ClockPhase clock_phase = ClockPhase::EDGE_1;  ///< SPI 时钟相位 / SPI clock phase.
    Prescaler prescaler = Prescaler::UNKNOWN;     ///< SPI 分频系数 / SPI prescaler.
    bool double_buffer = false;  ///< 是否使用双缓冲区 / Whether to use double buffer.
  };

  /** @brief 物理 SPI 传输完成回调类型 / Completion callback type for raw SPI transfers.
   */
  using Callback = LibXR::Callback<ErrorCode>;

  /** @brief 借用物理 RX/TX 存储 / Borrow physical RX/TX storage. */
  SPI(RawData rx_buffer, RawData tx_buffer) : rx_buffer_(rx_buffer), tx_buffer_(tx_buffer)
  {
  }

  /**
   * @brief 初始化期注册设备 / Register a device at initialization.
   * @param select 可选片选 GPIO / Optional select GPIO.
   * @param select_level 有效电平，默认低 / Active level, low by default.
   */
  SPIDevice RegisterDevice(GPIO* select = nullptr, bool select_level = false);

  /**
   * @brief 原始物理传输 / Raw physical transfer.
   * @pre 调用者独占且无其它物理事务；借用 buffer 到回调，不自动控制 CS。
   *      Caller owns an idle bus. Borrow buffers through completion; no automatic CS.
   * @return 非 OK 不接纳且无回调；OK 恰好一次回调，可先于返回。
   *         Non-OK rejects without callback; OK completes exactly once, possibly inline.
   */
  virtual ErrorCode ReadAndWrite(RawData read_data, ConstRawData write_data,
                                 Callback callback, bool in_isr = false) = 0;
  /** @brief 原始只读传输 / Raw read-only SPI transfer. */
  virtual ErrorCode Read(RawData data, Callback callback, bool in_isr = false)
  {
    return ReadAndWrite(data, {}, callback, in_isr);
  }
  /** @brief 原始只写传输 / Raw write-only SPI transfer. */
  virtual ErrorCode Write(ConstRawData data, Callback callback, bool in_isr = false)
  {
    return ReadAndWrite({}, data, callback, in_isr);
  }

  /**
   * @brief 设置 SPI 配置参数 / Sets SPI configuration parameters.
   * @param config 需要应用的 SPI 配置 / The SPI configuration to apply.
   * @return 操作结果的错误码 / Error code indicating the result of the operation.
   */
  virtual ErrorCode SetConfig(Configuration config) = 0;

  /**
   * @brief 获取 SPI 设备的最大时钟速度 / Gets the maximum clock speed of the SPI device.
   * @return SPI 设备的最大时钟速度（单位：Hz）。
   * The maximum clock speed of the SPI device (in Hz).
   */
  virtual uint32_t GetMaxBusSpeed() const = 0;

  /**
   * @brief 获取 SPI 设备的最大分频系数 / Gets the maximum prescaler of the SPI device.
   * @return SPI 设备的最大分频系数 / The maximum prescaler of the SPI device.
   */
  virtual Prescaler GetMaxPrescaler() const = 0;

  /**
   * @brief 获取 SPI 设备的当前总线速度 / Gets the current bus speed of the SPI device.
   * @return SPI 设备的当前总线速度（单位：Hz）。
   * The current bus speed of the SPI device (in Hz).
   */
  uint32_t GetBusSpeed() const
  {
    const uint32_t DIV = PrescalerToDiv(config_.prescaler);
    const uint32_t SRC = GetMaxBusSpeed();
    if (DIV == 0u || SRC == 0u)
    {
      return 0u;
    }
    return SRC / DIV;
  }

  /**
   * @brief 计算 SPI 分频系数 / Calculates the SPI prescaler.
   * @param target_max_bus_speed 目标最大总线速度（单位：Hz）。
   *                            Target maximum bus speed (in Hz).
   * @param target_min_bus_speed 目标最小总线速度（单位：Hz）。
   *                            Target minimum bus speed (in Hz).
   * @param increase 是否从最小分频系数开始 / Whether to start from the minimum prescaler.
   * @return 计算得到的分频系数 / The calculated prescaler.
   */
  Prescaler CalcPrescaler(uint32_t target_max_bus_speed, uint32_t target_min_bus_speed,
                          bool increase)
  {
    const uint32_t SRC = GetMaxBusSpeed();
    if (SRC == 0u)
    {
      return Prescaler::UNKNOWN;
    }

    if (target_max_bus_speed && target_min_bus_speed &&
        target_min_bus_speed > target_max_bus_speed)
    {
      uint32_t t = target_min_bus_speed;
      target_min_bus_speed = target_max_bus_speed;
      target_max_bus_speed = t;
    }

    const uint8_t MAX_IDX = static_cast<uint8_t>(GetMaxPrescaler());

    ASSERT(MAX_IDX != static_cast<uint8_t>(Prescaler::UNKNOWN));

    auto fits = [&](Prescaler p) -> bool
    {
      const uint32_t DIV = PrescalerToDiv(p);
      if (DIV == 0u)
      {
        return false;
      }
      const uint32_t F = SRC / DIV;
      if (target_max_bus_speed && F > target_max_bus_speed)
      {
        return false;
      }
      if (target_min_bus_speed && F < target_min_bus_speed)
      {
        return false;
      }
      return true;
    };

    if (increase)
    {
      for (uint8_t i = 0; i <= MAX_IDX; ++i)
      {
        Prescaler p = static_cast<Prescaler>(i);
        if (fits(p))
        {
          return p;
        }
      }
    }
    else
    {
      for (int i = static_cast<int>(MAX_IDX); i >= 0; --i)
      {
        Prescaler p = static_cast<Prescaler>(i);
        if (fits(p))
        {
          return p;
        }
      }
    }

    const uint32_t F_FASTEST = SRC / PrescalerToDiv(Prescaler::DIV_1);
    const Prescaler P_SLOWEST = static_cast<Prescaler>(MAX_IDX);
    const uint32_t F_SLOWEST = SRC / PrescalerToDiv(P_SLOWEST);

    if (target_min_bus_speed && F_FASTEST < target_min_bus_speed)
    {
      return Prescaler::DIV_1;
    }
    if (target_max_bus_speed && F_SLOWEST > target_max_bus_speed)
    {
      return P_SLOWEST;
    }

    if (increase)
    {
      for (uint8_t i = 0; i <= MAX_IDX; ++i)
      {
        Prescaler p = static_cast<Prescaler>(i);
        const uint32_t F = SRC / PrescalerToDiv(p);
        if (!target_max_bus_speed || F <= target_max_bus_speed)
        {
          return p;
        }
      }
      return P_SLOWEST;
    }
    else
    {
      for (int i = static_cast<int>(MAX_IDX); i >= 0; --i)
      {
        Prescaler p = static_cast<Prescaler>(i);
        const uint32_t F = SRC / PrescalerToDiv(p);
        if (!target_min_bus_speed || F >= target_min_bus_speed)
        {
          return p;
        }
      }
      return Prescaler::DIV_1;
    }
  }

  /**
   * @brief 取得显式 RX 槽 / Get an explicit RX slot.
   * @pre 已独占 Bus；second 仅在双缓冲有效，不得访问硬件正在写的槽。
   *      Hold ownership; second requires double buffering. Do not access a slot
   *      while hardware writes it. Addresses never rotate automatically.
   */
  RawData GetRxBuffer(bool second = false) { return BufferSlot(rx_buffer_, second); }
  /** @brief 取得显式 TX 槽；不可修改在用槽 / Get a TX slot; never modify an active slot.
   */
  RawData GetTxBuffer(bool second = false) { return BufferSlot(tx_buffer_, second); }

  /**
   * @brief 使用显式共享槽传输 / Transfer using an explicit shared slot.
   * @pre 已持有 Bus；保持权限和数据直到回调，调用方负责 CS。
   *      Hold bus ownership and storage through callback; caller manages CS.
   */
  virtual ErrorCode Transfer(bool second, size_t size, Callback callback,
                             bool in_isr = false) = 0;

  /**
   * @brief 获取 SPI 配置参数。Gets the SPI configuration parameters.
   * @return SPI 配置参数。The SPI configuration parameters.
   */
  inline Configuration& GetConfig() { return config_; }

  /**
   * @brief 检查是否使用双缓冲区 / Checks if double buffering is enabled.
   *
   * @return true
   * @return false
   */
  inline bool IsDoubleBuffer() const { return config_.double_buffer; }

 protected:
  /**
   * @brief 校验 SPI 配置是否与缓冲区布局兼容
   *        Validate SPI configuration against buffer layout.
   * @param config 待校验配置 / Configuration to validate.
   * @return 兼容返回 OK，双缓冲下存在奇数长度缓冲区返回 SIZE_ERR
   *         ErrorCode::OK if valid, ErrorCode::SIZE_ERR if double buffering is
   *         requested with an odd-sized buffer.
   */
  ErrorCode ValidateConfig(const Configuration& config) const
  {
    if (config.double_buffer &&
        (((rx_buffer_.size_ % 2U) != 0U) || ((tx_buffer_.size_ % 2U) != 0U)))
    {
      return ErrorCode::SIZE_ERR;
    }
    return ErrorCode::OK;
  }

 private:
  Configuration config_;
  RawData rx_buffer_, tx_buffer_;
  RawData BufferSlot(RawData storage, bool second) const
  {
    if ((second && !IsDoubleBuffer()) || (IsDoubleBuffer() && (storage.size_ % 2U)))
    {
      ASSERT(false);
      return {};
    }
    const size_t size = storage.size_ / (IsDoubleBuffer() ? 2U : 1U);
    return {storage.addr_ == nullptr
                ? nullptr
                : static_cast<uint8_t*>(storage.addr_) + (second ? size : 0U),
            size};
  }
};

/**
 * @brief 共享 SPI 的设备句柄 / Device handle on a shared SPI bus.
 * @note 普通缓冲区借用至完成；BLOCK timeout 只限排队，开始后等实际终结。
 *       Ordinary buffers are borrowed through completion. BLOCK timeout bounds
 *       pending admission only; an active transfer is awaited through physical end.
 */
class SPIDevice : public BusDevice
{
 public:
  /** @brief SPI 设备读写操作类型 / Read/write operation type for SPI devices. */
  using OperationRW = SPI::OperationRW;
  /** @brief 调度全双工传输，自动 CS / Schedule full-duplex transfer with automatic CS. */
  ErrorCode ReadAndWrite(RawData rx, ConstRawData tx, OperationRW& op,
                         BusLock* lock = nullptr, bool in_isr = false);
  /** @brief 调度只读传输，自动 CS / Schedule read-only transfer with automatic CS. */
  ErrorCode Read(RawData rx, OperationRW& op, BusLock* lock = nullptr,
                 bool in_isr = false)
  {
    return ReadAndWrite(rx, {}, op, lock, in_isr);
  }
  /** @brief 调度只写传输，自动 CS / Schedule write-only transfer with automatic CS. */
  ErrorCode Write(ConstRawData tx, OperationRW& op, BusLock* lock = nullptr,
                  bool in_isr = false)
  {
    return ReadAndWrite({}, tx, op, lock, in_isr);
  }
  /** @brief 持锁使用共享槽，自动 CS / Use a shared slot under lock, with automatic CS. */
  ErrorCode Transfer(bool second, size_t size, OperationRW& op, BusLock* lock,
                     bool in_isr = false);
  /**
   * @brief 持锁手动片选；无 GPIO 返回 NOT_SUPPORT / Select under lock; NOT_SUPPORT
   * without GPIO.
   */
  ErrorCode Select();
  /** @brief 持锁取消片选 / Deselect under lock. */
  ErrorCode Deselect();
  /** @brief 获取底层 SPI 总线引用 / Get the underlying SPI bus reference. */
  SPI& GetBus() const { return static_cast<SPI&>(node_->bus_); }

 private:
  friend class SPI;
  explicit SPIDevice(Detail::BusNode& node) : BusDevice(node) {}
};

}  // namespace LibXR
