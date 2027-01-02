#pragma once

#include "async_request.hpp"
#include "bus.hpp"
#include "libxr_type.hpp"
#include "make_sync.hpp"

namespace LibXR
{
namespace Detail
{
struct I2CNode;

/** @brief I2C 设备请求操作种类 / Request operation kind for I2CDevice. */
enum class I2COpKind : uint8_t
{
  READ,        ///< 纯读事务 / Read-only transaction.
  WRITE,       ///< 纯写事务 / Write-only transaction.
  WRITE_READ,  ///< 写后重复起始读 / Write then repeated-START read.
  MEM_READ,    ///< 寄存器地址前置读 / Memory-address-prefixed read.
  MEM_WRITE    ///< 寄存器地址前置写 / Memory-address-prefixed write.
};
}  // namespace Detail

class I2CDevice;

/**
 * @brief I2C 原始物理接口及设备注册 / Raw I2C physical interface and device registration.
 * @note 原始传输要求调用方独占空闲 Bus，不进行 ownership 检查。buffer 借用至回调。
 *       Raw calls require caller ownership and idle hardware; no ownership checks.
 *       Buffers are borrowed through completion. Non-OK rejects with no callback;
 *       OK completes exactly once, possibly before return.
 */
class I2C : public Bus
{
 public:
  /** @brief I2C 总线配置参数 / I2C bus configuration parameters. */
  struct Configuration
  {
    uint32_t clock_speed;  ///< 总线时钟 Hz / Bus clock in Hz.
  };
  /** @brief 器件寄存器地址宽度 / Device register address width. */
  enum class MemAddrLength : uint8_t
  {
    BYTE_8,  ///< 8 位寄存器地址 / 8-bit register address.
    BYTE_16  ///< 16 位寄存器地址 / 16-bit register address.
  };
  /** @brief 物理 I2C 传输完成回调类型 / Completion callback type for raw I2C transfers.
   */
  using Callback = LibXR::Callback<ErrorCode>;

  /**
   * @brief 在 I2C 总线上注册设备句柄 / Register a device handle on the I2C bus.
   * @param slave_addr 不含 R/W 位的从机地址；寻址宽度由后端配置决定 / Slave address
   *                   without R/W bit; addressing width follows backend config.
   */
  I2CDevice RegisterDevice(uint16_t slave_addr);
  /**
   * @brief 原始全异步 I2C 读 / Raw asynchronous I2C read.
   * @note 必须全异步执行，不进行同步轮询。`data.size_ == 0` 立即成功回调；
   *       `data.size_ > 0 && !data.addr_` 返回 `ARG_ERR` 且不回调。
   *       Must execute asynchronously without synchronous polling. `data.size_ == 0`
   *       completes immediately with `OK`; non-zero size with null pointer rejects
   *       with `ARG_ERR` and no callback. Buffers are borrowed through completion.
   */
  virtual ErrorCode Read(uint16_t slave_addr, RawData data, Callback callback,
                         bool in_isr = false) = 0;
  /**
   * @brief 原始全异步两段写（不发中间 STOP）/ Raw asynchronous two-part write without
   *        intermediate STOP.
   * @note 允许 `prefix.size_ == 0` 或 `data.size_ == 0`；两者皆为 0 立即成功回调。
   *       任意非零长度段为空指针时返回 `ARG_ERR` 且不回调。禁止同步轮询。
   *       Allows zero-length `prefix` or `data`; if both are zero, completes immediately
   *       with `OK`. Non-zero segment with null pointer rejects with `ARG_ERR` and no
   *       callback. Prefix and data buffers are borrowed through completion.
   */
  virtual ErrorCode Write(uint16_t slave_addr, ConstRawData prefix, ConstRawData data,
                          Callback callback, bool in_isr = false) = 0;
  /**
   * @brief 原始纯数据写便捷重载（无名称隐藏）/ Raw data-only write convenience helper.
   */
  ErrorCode WriteData(uint16_t slave_addr, ConstRawData data, Callback callback,
                      bool in_isr = false)
  {
    return Write(slave_addr, ConstRawData{}, data, callback, in_isr);
  }
  /**
   * @brief 原始全异步写后 Repeated START 读 / Raw asynchronous write followed by
   *        repeated-START read.
   * @note 双向均非零时为一笔不可分割事务，写完后发 Repeated START 紧接读，不发中间
   *       STOP。`write_data.size_ == 0` 等同纯 `Read`；`read_data.size_ == 0` 等同纯
   *       `Write({}, write_data, ...)`；两者皆为 0 立即成功回调。非零段空指针返回
   *       `ARG_ERR` 且不回调。
   *       When both sizes are non-zero, forms one indivisible transaction bridged by
   *       repeated START without intermediate STOP. Single-sided zero length degrades to
   *       pure `Read` or pure `Write`; both zero completes immediately with `OK`.
   */
  virtual ErrorCode WriteRead(uint16_t slave_addr, ConstRawData write_data,
                              RawData read_data, Callback callback,
                              bool in_isr = false) = 0;
  /**
   * @brief 持锁修改全局配置，不隐式等待 / Change global config under ownership, no
   * implicit wait.
   */
  virtual ErrorCode SetConfig(Configuration config) = 0;
};

namespace Detail
{
AsyncRequest I2cRequestImpl(BusNode* node, I2COpKind kind, uint16_t reg, RawData rx,
                            ConstRawData tx, I2C::MemAddrLength length, I2C::Callback cb,
                            BusLock* lock, bool in_isr);

/** @brief I2C 设备读异步操作句柄 / Async read operation handle for I2CDevice. */
struct I2cReadOp
{
  using SyncArgs = OpInputs<RawData>;   ///< 同步必选参数 / Required sync args.
  using SyncOpts = OpInputs<BusLock*>;  ///< 同步可选参数 / Optional sync args.

  /** @brief 绑定节点构造读句柄 / Construct read handle bound to a bus node. */
  explicit constexpr I2cReadOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度一次 I2C 读传输 / Schedule an I2C read transfer. */
  AsyncRequest operator()(RawData data, I2C::Callback cb = {}, BusLock* lock = nullptr,
                          bool in_isr = false) const
  {
    return I2cRequestImpl(node_, I2COpKind::READ, 0U, data, {},
                          I2C::MemAddrLength::BYTE_8, cb, lock, in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};

/** @brief I2C 设备写异步操作句柄 / Async write operation handle for I2CDevice. */
struct I2cWriteOp
{
  using SyncArgs = OpInputs<ConstRawData>;  ///< 同步必选参数 / Required sync args.
  using SyncOpts = OpInputs<BusLock*>;      ///< 同步可选参数 / Optional sync args.

  /** @brief 绑定节点构造写句柄 / Construct write handle bound to a bus node. */
  explicit constexpr I2cWriteOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度一次 I2C 写传输 / Schedule an I2C write transfer. */
  AsyncRequest operator()(ConstRawData data, I2C::Callback cb = {},
                          BusLock* lock = nullptr, bool in_isr = false) const
  {
    return I2cRequestImpl(node_, I2COpKind::WRITE, 0U, {}, data,
                          I2C::MemAddrLength::BYTE_8, cb, lock, in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};

/** @brief I2C 设备先写后重复起始读句柄 / Async write-then-repeated-START-read handle. */
struct I2cWriteReadOp
{
  /// 同步必选参数 / Required sync args.
  using SyncArgs = OpInputs<ConstRawData, RawData>;
  using SyncOpts = OpInputs<BusLock*>;  ///< 同步可选参数 / Optional sync args.

  /** @brief 绑定节点构造写后读句柄 / Construct write-read handle bound to a bus node. */
  explicit constexpr I2cWriteReadOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度先写后 Repeated START 读 / Schedule write-then-repeated-START-read. */
  AsyncRequest operator()(ConstRawData write_data, RawData read_data,
                          I2C::Callback cb = {}, BusLock* lock = nullptr,
                          bool in_isr = false) const
  {
    return I2cRequestImpl(node_, I2COpKind::WRITE_READ, 0U, read_data, write_data,
                          I2C::MemAddrLength::BYTE_8, cb, lock, in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};

/** @brief I2C 设备寄存器读异步操作句柄 / Async memory-address read handle. */
struct I2cMemReadOp
{
  /// 同步必选参数 / Required sync args.
  using SyncArgs = OpInputs<uint16_t, RawData>;
  /// 同步可选参数 / Optional sync args.
  using SyncOpts = OpInputs<I2C::MemAddrLength, BusLock*>;

  /** @brief 绑定节点构造寄存器读句柄 / Construct mem-read handle bound to a bus node. */
  explicit constexpr I2cMemReadOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度一次寄存器读 / Schedule a memory-address-prefixed read. */
  AsyncRequest operator()(uint16_t reg, RawData data, I2C::Callback cb = {},
                          I2C::MemAddrLength length = I2C::MemAddrLength::BYTE_8,
                          BusLock* lock = nullptr, bool in_isr = false) const
  {
    return I2cRequestImpl(node_, I2COpKind::MEM_READ, reg, data, {}, length, cb, lock,
                          in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};

/** @brief I2C 设备寄存器写异步操作句柄 / Async memory-address write handle. */
struct I2cMemWriteOp
{
  /// 同步必选参数 / Required sync args.
  using SyncArgs = OpInputs<uint16_t, ConstRawData>;
  /// 同步可选参数 / Optional sync args.
  using SyncOpts = OpInputs<I2C::MemAddrLength, BusLock*>;

  /** @brief 绑定节点构造寄存器写句柄 / Construct mem-write handle bound to a bus node. */
  explicit constexpr I2cMemWriteOp(BusNode* node = nullptr) noexcept : node_(node) {}

  /** @brief 调度一次寄存器写 / Schedule a memory-address-prefixed write. */
  AsyncRequest operator()(uint16_t reg, ConstRawData data, I2C::Callback cb = {},
                          I2C::MemAddrLength length = I2C::MemAddrLength::BYTE_8,
                          BusLock* lock = nullptr, bool in_isr = false) const
  {
    return I2cRequestImpl(node_, I2COpKind::MEM_WRITE, reg, {}, data, length, cb, lock,
                          in_isr);
  }

 private:
  BusNode* node_ = nullptr;  ///< 关联总线节点 / Bound bus node.
};
}  // namespace Detail

/**
 * @brief 共享 I2C 上的单槽设备句柄 / Single-request device handle on a shared I2C bus.
 * @note 通过本设备提交的事务均零拷贝借用调用方缓冲区直至完成；若传入空回调，返回
 *       `Ok()` 仅代表已接纳请求，调用方须确保缓冲区在物理事务结束前保持有效且不被修改
 *       （不同于内部队列拷贝型通道如 `WritePort`）。可通过 `MakeSync` 适配为同步调用，
 *       超时仅限排队，开始后等真实终结；同节点槽位未空时返回 `BUSY`。
 *       Transactions submitted through this device borrow caller buffers zero-copy
 *       through completion; with an empty callback, `Ok()` only means admitted and the
 *       caller must keep buffers alive and unmodified through physical end (unlike
 *       queue-copying channels such as `WritePort`). Operations can be adapted via
 *       `MakeSync`; timeouts are pending-only and active transfers wait through
 *       physical completion. Same-node slot overlap returns `BUSY`.
 */
class I2CDevice : public BusDevice
{
 public:
  Fixed<Detail::I2cReadOp> Read;            ///< 读异步操作句柄 / Async read handle.
  Fixed<Detail::I2cWriteOp> Write;          ///< 写异步操作句柄 / Async write handle.
  Fixed<Detail::I2cWriteReadOp> WriteRead;  ///< 写后读异步句柄 / Async write-read handle.
  Fixed<Detail::I2cMemReadOp> MemRead;      ///< 寄存器读异步句柄 / Async mem-read handle.
  Fixed<Detail::I2cMemWriteOp> MemWrite;  ///< 寄存器写异步句柄 / Async mem-write handle.

  /** @brief 复制 I2C 设备句柄 / Copy I2C device handle. */
  I2CDevice(const I2CDevice&) = default;
  I2CDevice& operator=(const I2CDevice&) = delete;

  /** @brief 获取底层 I2C 总线引用 / Get the underlying I2C bus reference. */
  I2C& GetBus() const { return static_cast<I2C&>(GetNode()->bus_); }

 private:
  friend class I2C;
  friend struct Detail::I2CNode;
  friend AsyncRequest Detail::I2cRequestImpl(Detail::BusNode*, Detail::I2COpKind,
                                             uint16_t, RawData, ConstRawData,
                                             I2C::MemAddrLength, I2C::Callback, BusLock*,
                                             bool);

  explicit I2CDevice(Detail::BusNode& node)
      : BusDevice(node),
        Read(Detail::I2cReadOp{&node}),
        Write(Detail::I2cWriteOp{&node}),
        WriteRead(Detail::I2cWriteReadOp{&node}),
        MemRead(Detail::I2cMemReadOp{&node}),
        MemWrite(Detail::I2cMemWriteOp{&node})
  {
  }
};

}  // namespace LibXR
