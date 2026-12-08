#pragma once

#include "bus.hpp"
#include "libxr_rw.hpp"

namespace LibXR
{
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
  /** @brief 原始 I2C 读 / Raw I2C read. */
  virtual ErrorCode Read(uint16_t slave_addr, RawData data, Callback callback,
                         bool in_isr = false) = 0;
  /** @brief 原始 I2C 写 / Raw I2C write. */
  virtual ErrorCode Write(uint16_t slave_addr, ConstRawData data, Callback callback,
                          bool in_isr = false) = 0;
  /**
   * @brief 持锁修改全局配置，不隐式等待 / Change global config under ownership, no
   * implicit wait.
   */
  virtual ErrorCode SetConfig(Configuration config) = 0;
  /**
   * @brief 地址前缀写 + repeated START 读 / Address-prefix write + repeated START read.
   * @note 8/16 位寄存器地址便捷接口，不是任意器件协议。16 位地址高字节在前。
   *       Convenience for 8/16-bit register addresses, MSB first for 16-bit addresses;
   *       not a universal device protocol. One indivisible physical transaction.
   */
  virtual ErrorCode MemRead(uint16_t slave_addr, uint16_t mem_addr, RawData data,
                            Callback callback,
                            MemAddrLength length = MemAddrLength::BYTE_8,
                            bool in_isr = false) = 0;
  /** @brief 寄存器地址前缀写 / Memory-address-prefixed I2C write. */
  virtual ErrorCode MemWrite(uint16_t slave_addr, uint16_t mem_addr, ConstRawData data,
                             Callback callback,
                             MemAddrLength length = MemAddrLength::BYTE_8,
                             bool in_isr = false) = 0;
};

/**
 * @brief 共享 I2C 上的单槽设备句柄 / Single-request device handle on a shared I2C bus.
 * @note 异步 buffer 借用至完成；BLOCK timeout 仅限 PENDING，开始后等真实终结。
 *       Borrow async buffers through completion. BLOCK timeout is pending-only;
 *       once active, wait through physical completion. Same-device overlap is BUSY.
 */
class I2CDevice : public BusDevice
{
 public:
  /** @brief 调度一次 I2C 读传输 / Schedule an I2C read transfer. */
  ErrorCode Read(RawData data, ReadOperation& op, BusLock* lock = nullptr,
                 bool in_isr = false);
  /** @brief 调度一次 I2C 写传输 / Schedule an I2C write transfer. */
  ErrorCode Write(ConstRawData data, WriteOperation& op, BusLock* lock = nullptr,
                  bool in_isr = false);
  /** @brief 调度一次寄存器读 / Schedule a memory-address-prefixed read. */
  ErrorCode MemRead(uint16_t reg, RawData data, ReadOperation& op,
                    I2C::MemAddrLength length = I2C::MemAddrLength::BYTE_8,
                    BusLock* lock = nullptr, bool in_isr = false);
  /** @brief 调度一次寄存器写 / Schedule a memory-address-prefixed write. */
  ErrorCode MemWrite(uint16_t reg, ConstRawData data, WriteOperation& op,
                     I2C::MemAddrLength length = I2C::MemAddrLength::BYTE_8,
                     BusLock* lock = nullptr, bool in_isr = false);
  /** @brief 获取底层 I2C 总线引用 / Get the underlying I2C bus reference. */
  I2C& GetBus() const { return static_cast<I2C&>(node_->bus_); }

 private:
  friend class I2C;
  explicit I2CDevice(Detail::BusNode& node) : BusDevice(node) {}
  ErrorCode Request(bool read, bool memory, uint16_t reg, RawData rx, ConstRawData tx,
                    I2C::MemAddrLength length, Operation<ErrorCode>& op, BusLock* lock,
                    bool in_isr);
};
}  // namespace LibXR
