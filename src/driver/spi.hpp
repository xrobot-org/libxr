#pragma once

#include <cstdint>

#include "async_request.hpp"
#include "bus.hpp"
#include "gpio.hpp"
#include "libxr_type.hpp"
#include "make_sync.hpp"

namespace LibXR
{

class SPIDevice;

namespace Detail
{
inline bool IsValidSpiBufferOverlap(RawData read_data, ConstRawData write_data) noexcept
{
  if (read_data.addr_ == nullptr || write_data.addr_ == nullptr ||
      read_data.size_ == 0U || write_data.size_ == 0U ||
      read_data.addr_ == write_data.addr_)
  {
    return true;
  }
  const uintptr_t rx_begin = reinterpret_cast<uintptr_t>(read_data.addr_);
  const uintptr_t tx_begin = reinterpret_cast<uintptr_t>(write_data.addr_);
  const uintptr_t rx_end = (read_data.size_ > UINTPTR_MAX - rx_begin)
                               ? UINTPTR_MAX
                               : (rx_begin + read_data.size_);
  const uintptr_t tx_end = (write_data.size_ > UINTPTR_MAX - tx_begin)
                               ? UINTPTR_MAX
                               : (tx_begin + write_data.size_);
  return (rx_end <= tx_begin) || (tx_end <= rx_begin);
}

AsyncRequest SpiReadAndWriteImpl(BusNode* node, RawData rx, ConstRawData tx,
                                 Callback<ErrorCode> cb, BusLock* lock, bool in_isr);
AsyncRequest SpiTransferImpl(BusNode* node, bool second, size_t size,
                             Callback<ErrorCode> cb, BusLock* lock, bool in_isr);

/** @brief SPI 设备只读异步操作句柄 / Async read-only operation handle for SPIDevice. */
struct SpiReadOp
{
  using SyncArgs = OpInputs<RawData>;   ///< 同步必选参数 / Required sync args.
  using SyncOpts = OpInputs<BusLock*>;  ///< 同步可选参数 / Optional sync args.

  /** @brief 绑定节点构造只读句柄 / Construct read-only handle bound to a bus node. */
  explicit constexpr SpiReadOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度只读传输，自动 CS / Schedule read-only transfer with automatic CS. */
  AsyncRequest operator()(RawData rx, Callback<ErrorCode> cb = {},
                          BusLock* lock = nullptr, bool in_isr = false) const
  {
    return SpiReadAndWriteImpl(node_, rx, {}, cb, lock, in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};

/** @brief SPI 设备只写异步操作句柄 / Async write-only operation handle for SPIDevice. */
struct SpiWriteOp
{
  using SyncArgs = OpInputs<ConstRawData>;  ///< 同步必选参数 / Required sync args.
  using SyncOpts = OpInputs<BusLock*>;      ///< 同步可选参数 / Optional sync args.

  /** @brief 绑定节点构造只写句柄 / Construct write-only handle bound to a bus node. */
  explicit constexpr SpiWriteOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度只写传输，自动 CS / Schedule write-only transfer with automatic CS. */
  AsyncRequest operator()(ConstRawData tx, Callback<ErrorCode> cb = {},
                          BusLock* lock = nullptr, bool in_isr = false) const
  {
    return SpiReadAndWriteImpl(node_, {}, tx, cb, lock, in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};

/** @brief SPI 设备全双工异步操作句柄 / Async full-duplex operation handle. */
struct SpiReadAndWriteOp
{
  /// 同步必选参数 / Required sync args.
  using SyncArgs = OpInputs<RawData, ConstRawData>;
  using SyncOpts = OpInputs<BusLock*>;  ///< 同步可选参数 / Optional sync args.

  /** @brief 绑定节点构造全双工句柄 / Construct full-duplex handle bound to a bus node. */
  explicit constexpr SpiReadAndWriteOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度全双工传输，自动 CS / Schedule full-duplex transfer with automatic CS. */
  AsyncRequest operator()(RawData rx, ConstRawData tx, Callback<ErrorCode> cb = {},
                          BusLock* lock = nullptr, bool in_isr = false) const
  {
    DEV_ASSERT_FROM_CALLBACK(IsValidSpiBufferOverlap(rx, tx), in_isr);
    return SpiReadAndWriteImpl(node_, rx, tx, cb, lock, in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};

/** @brief SPI 设备共享槽异步操作句柄 / Async shared-slot operation handle. */
struct SpiTransferOp
{
  using SyncArgs = OpInputs<bool, size_t>;  ///< 同步必选参数 / Required sync args.
  using SyncOpts = OpInputs<BusLock*>;      ///< 同步可选参数 / Optional sync args.

  /** @brief 绑定节点构造共享槽句柄 / Construct shared-slot handle bound to a bus node. */
  explicit constexpr SpiTransferOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 持锁使用共享槽，自动 CS / Use a shared slot under lock, with automatic CS. */
  AsyncRequest operator()(bool second, size_t size, Callback<ErrorCode> cb = {},
                          BusLock* lock = nullptr, bool in_isr = false) const
  {
    return SpiTransferImpl(node_, second, size, cb, lock, in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};
}  // namespace Detail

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
    const uint8_t ord = static_cast<uint8_t>(prescaler);
    return (ord <= 30) ? (1u << ord) : 0u;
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
   *      `read_data` 与 `write_data` 禁止部分重叠；允许同址原地传输
   *      （`read_data.addr_ == write_data.addr_`）。
   *      Caller owns an idle bus. Borrow buffers through completion; no automatic CS.
   *      Partial overlap between `read_data` and `write_data` is forbidden; exact
   *      same-address in-place transfer (`read_data.addr_ == write_data.addr_`) is
   *      supported.
   * @return 非 OK 不接纳且无回调；OK 恰好一次回调，可先于返回。
   *         Non-OK rejects without callback; OK completes exactly once, possibly inline.
   */
  virtual ErrorCode ReadAndWrite(RawData read_data, ConstRawData write_data,
                                 Callback callback, bool in_isr = false) = 0;

  /**
   * @brief 检查 SPI RX/TX 缓冲区是否满足非部分重叠契约 / Check SPI RX/TX overlap
   *        contract.
   * @param read_data RX 缓冲区 / RX buffer.
   * @param write_data TX 缓冲区 / TX buffer.
   * @return 不相交、任一为空或 `read_data.addr_ == write_data.addr_` 返回 true；
   *         存在部分重叠返回 false。
   *         Returns true when disjoint, empty, or identical base address; false on
   *         partial overlap.
   */
  static bool HasValidBufferOverlap(RawData read_data, ConstRawData write_data) noexcept
  {
    return Detail::IsValidSpiBufferOverlap(read_data, write_data);
  }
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
   * @note 配置作用于整条物理 SPI 总线。异构从设备需持 `BusLock`、确认物理空闲、
   *       在后端允许的上下文调用 `SetConfig()` 并在释放锁前按需恢复。
   *       Applies to the whole physical SPI bus; heterogeneous slaves must hold
   *       `BusLock`, ensure an idle bus, call `SetConfig()` in a backend-permitted
   *       context, and restore before unlocking.
   */
  virtual ErrorCode SetConfig(Configuration config) = 0;

  /**
   * @brief 获取 SPI 设备的最大时钟速度 / Gets the maximum clock speed of the SPI device.
   * @return SPI 设备的最大时钟速度（单位：Hz）。
   * The maximum clock speed of the SPI device (in Hz).
   */
  virtual uint32_t GetMaxBusSpeed() const = 0;

  /**
   * @brief 获取 SPI 设备的最小分频系数 / Gets the minimum prescaler of the SPI device.
   * @return SPI 设备的最小分频系数 / The minimum prescaler of the SPI device.
   */
  virtual Prescaler GetMinPrescaler() const { return Prescaler::DIV_1; }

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
    const uint32_t div = PrescalerToDiv(config_.prescaler);
    const uint32_t src = GetMaxBusSpeed();
    if (div == 0u || src == 0u)
    {
      return 0u;
    }
    return src / div;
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
    const uint32_t src = GetMaxBusSpeed();
    if (src == 0u)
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

    const Prescaler p_fastest = GetMinPrescaler();
    const uint8_t min_idx = static_cast<uint8_t>(p_fastest);
    const uint8_t max_idx = static_cast<uint8_t>(GetMaxPrescaler());

    ASSERT(min_idx != static_cast<uint8_t>(Prescaler::UNKNOWN));
    ASSERT(max_idx != static_cast<uint8_t>(Prescaler::UNKNOWN));
    ASSERT(min_idx <= max_idx);

    auto fits = [&](Prescaler p) -> bool
    {
      const uint32_t div = PrescalerToDiv(p);
      if (div == 0u)
      {
        return false;
      }
      const uint32_t f = src / div;
      if (target_max_bus_speed && f > target_max_bus_speed)
      {
        return false;
      }
      if (target_min_bus_speed && f < target_min_bus_speed)
      {
        return false;
      }
      return true;
    };

    if (increase)
    {
      for (uint8_t i = min_idx; i <= max_idx; ++i)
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
      for (int i = static_cast<int>(max_idx); i >= static_cast<int>(min_idx); --i)
      {
        Prescaler p = static_cast<Prescaler>(i);
        if (fits(p))
        {
          return p;
        }
      }
    }

    const uint32_t f_fastest = src / PrescalerToDiv(p_fastest);
    const Prescaler p_slowest = static_cast<Prescaler>(max_idx);
    const uint32_t f_slowest = src / PrescalerToDiv(p_slowest);

    if (target_min_bus_speed && f_fastest < target_min_bus_speed)
    {
      return p_fastest;
    }
    if (target_max_bus_speed && f_slowest > target_max_bus_speed)
    {
      return p_slowest;
    }

    if (increase)
    {
      for (uint8_t i = min_idx; i <= max_idx; ++i)
      {
        Prescaler p = static_cast<Prescaler>(i);
        const uint32_t f = src / PrescalerToDiv(p);
        if (!target_max_bus_speed || f <= target_max_bus_speed)
        {
          return p;
        }
      }
      return p_slowest;
    }
    else
    {
      for (int i = static_cast<int>(max_idx); i >= static_cast<int>(min_idx); --i)
      {
        Prescaler p = static_cast<Prescaler>(i);
        const uint32_t f = src / PrescalerToDiv(p);
        if (!target_min_bus_speed || f >= target_min_bus_speed)
        {
          return p;
        }
      }
      return p_fastest;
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
   * @pre 已持有 Bus；保持权限和数据直到回调，调用方负责 CS。当前选中的内部 RX 与
   *      TX 槽在 `[0, size)` 区间内禁止部分重叠（允许不相交或同址）。
   *      Hold bus ownership and storage through callback; caller manages CS. Active
   *      internal RX and TX buffers over `[0, size)` must not partially overlap
   *      (disjoint or exact same-address allowed).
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
   * @brief 校验 SPI 配置是否与缓冲区布局兼容 / Validate config against buffer layout.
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
  Configuration config_{};
  RawData rx_buffer_{}, tx_buffer_{};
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
 * @note 设备层直接借用事务中由调用方提供的缓冲区（`Transfer()` 使用总线共享槽），并
 *       在事务结束前保持借用；全双工 `ReadAndWrite` 禁止 RX 与 TX 缓冲存在部分重叠，
 *       仅允许不相交或 `rx.addr_ == tx.addr_` 同址原地传输。若传入空回调，返回
 *       `Ok()` 仅代表已接纳请求，调用方须确保 TX 缓冲（如静态只读存储）不被修改、
 *       RX 缓冲可写且在物理传输结束前保持存活（不同于内部队列拷贝型通道如
 *       `WritePort`）。可通过 `MakeSync(dev.Read, timeout)` 等适配为同步调用，超时
 *       仅限排队期，开始后须等实际终结；跨设备配置切换须持 `BusLock` 手动调
 *       `GetBus().SetConfig()` 并恢复。
 *       Caller-provided buffers passed to transfers are borrowed directly zero-copy
 *       through completion (`Transfer()` uses the shared bus slots). Full-duplex
 *       `ReadAndWrite` forbids partial overlap between RX and TX buffers, allowing
 *       disjoint ranges or exact same-address in-place transfer
 *       (`rx.addr_ == tx.addr_`). With an empty callback, `Ok()` only means admitted;
 *       callers must keep TX buffers (e.g., static read-only storage) unmodified and
 *       RX buffers writable and alive through physical end (unlike queue-copying channels
 *       such as `WritePort`). Operations can be adapted via `MakeSync` (e.g.,
 *       `MakeSync(dev.Read, timeout)`); timeouts bound pending admission only.
 *       Heterogeneous per-device `Configuration` changes must be performed and
 *       restored manually under `BusLock`.
 */
class SPIDevice : public BusDevice
{
 public:
  Fixed<Detail::SpiReadOp> Read;    ///< 只读异步操作句柄 / Async read-only handle.
  Fixed<Detail::SpiWriteOp> Write;  ///< 只写异步操作句柄 / Async write-only handle.
  Fixed<Detail::SpiReadAndWriteOp>
      ReadAndWrite;                       ///< 全双工异步操作句柄 / Full-duplex handle.
  Fixed<Detail::SpiTransferOp> Transfer;  ///< 共享槽异步操作句柄 / Shared-slot handle.

  /** @brief 复制 SPI 设备句柄 / Copy SPI device handle. */
  SPIDevice(const SPIDevice&) = default;
  SPIDevice& operator=(const SPIDevice&) = delete;

  /**
   * @brief 持锁断言并保持片选 / Assert and hold CS at active level under lock.
   * @note 无 GPIO 返回 NOT_SUPPORT。`Select` 与 `Deselect` 具有相同校验边界：无权限返回
   *       `ARG_ERR`；总线存在 Bus 管理的在途事务、或本节点处于 `PREPARING`/带
   *       `PERMISSION` 排队中返回 `BUSY`（同节点挂起普通无锁请求不阻塞）。直接调用底层
   *       `SPI::Transfer` 会绕过 Bus 状态跟踪，调用方须等裸传输完成后再 `Deselect` 或
   *       `Unlock`。
   *       Returns NOT_SUPPORT without GPIO. `Select` and `Deselect` share the same
   *       validation: returns `ARG_ERR` if unowned, and `BUSY` for Bus-managed active
   *       transfers or pending `PERMISSION` requests on this node (ordinary unpermitted
   *       queued requests do not block). Raw `SPI::Transfer` bypasses Bus state and must
   *       finish before `Deselect`/`Unlock`.
   */
  ErrorCode Select(BusLock* lock);
  /**
   * @brief 持锁撤销手动片选 / Deassert manual CS and restore automatic CS under lock.
   * @note 无 GPIO 返回 NOT_SUPPORT。若未调用 `Deselect(lock)` 直接 `lock->Unlock()`，
   *       解锁流程会保持片选有效直至所有 Bus 管理的已接纳持锁事务及在途传输结束，
   *       并在总线置为 `FREE` 和调度下一设备前自动撤销片选。
   *       Returns NOT_SUPPORT without GPIO. If `lock->Unlock()` is called while
   *       asserted, CS stays asserted until any Bus-managed admitted locked or
   *       in-flight transfer completes, and is automatically deasserted before the bus
   *       becomes `FREE` or schedules other devices.
   */
  ErrorCode Deselect(BusLock* lock);
  /** @brief 获取底层 SPI 总线引用 / Get the underlying SPI bus reference. */
  SPI& GetBus() const { return static_cast<SPI&>(GetNode()->bus_); }

 private:
  friend class SPI;
  friend AsyncRequest Detail::SpiReadAndWriteImpl(Detail::BusNode*, RawData, ConstRawData,
                                                  SPI::Callback, BusLock*, bool);
  friend AsyncRequest Detail::SpiTransferImpl(Detail::BusNode*, bool, size_t,
                                              SPI::Callback, BusLock*, bool);

  explicit SPIDevice(Detail::BusNode& node)
      : BusDevice(node),
        Read(Detail::SpiReadOp{&node}),
        Write(Detail::SpiWriteOp{&node}),
        ReadAndWrite(Detail::SpiReadAndWriteOp{&node}),
        Transfer(Detail::SpiTransferOp{&node})
  {
  }
};

}  // namespace LibXR
