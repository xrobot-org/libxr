#include "i2c.hpp"

namespace LibXR
{
namespace Detail
{
/**
 * @brief I2C 从设备请求节点 / Per-device I2C request node.
 */
struct I2CNode : Detail::BusNode
{
  /// 操作类型别名 / Operation kind alias.
  using OpKind = I2CDevice::OpKind;

  /**
   * @brief 构造 I2C 设备节点 / Construct an I2C device node.
   * @param bus 所属 I2C 总线 / Owning I2C bus.
   * @param address 从机地址 / Slave device address.
   */
  I2CNode(I2C& bus, uint16_t address) : BusNode(bus, StartTransfer), address_(address) {}
  const uint16_t address_;      ///< 从机地址 / Slave device address.
  OpKind kind_ = OpKind::READ;  ///< 待执行操作类型 / Pending operation kind.
  uint8_t mem_addr_buf_[2]{};   ///< 寄存器地址字节缓存 / Encoded register address bytes.
  uint8_t mem_addr_len_ = 0;    ///< 寄存器地址字节长度 / Register address byte length.
  RawData rx_;                  ///< 接收缓冲区 / Receive buffer.
  ConstRawData tx_;             ///< 发送缓冲区 / Transmit buffer.

  /**
   * @brief 发起当前排队的 I2C 传输 / Dispatch the queued I2C transfer.
   * @param base 基类总线节点引用 / Base bus node reference.
   * @param callback 完成回调 / Completion callback.
   * @param in_isr 是否处于中断上下文 / Whether invoked from ISR context.
   * @return 启动状态码 / Dispatch status code.
   */
  static ErrorCode StartTransfer(BusNode& base, I2C::Callback callback, bool in_isr)
  {
    auto& n = static_cast<I2CNode&>(base);
    auto& bus = static_cast<I2C&>(n.bus_);
    switch (n.kind_)
    {
      case OpKind::READ:
        if (n.rx_.size_ == 0)
        {
          callback.Run(in_isr, ErrorCode::OK);
          return ErrorCode::OK;
        }
        return bus.Read(n.address_, n.rx_, callback, in_isr);
      case OpKind::WRITE:
        if (n.tx_.size_ == 0)
        {
          callback.Run(in_isr, ErrorCode::OK);
          return ErrorCode::OK;
        }
        return bus.Write(n.address_, ConstRawData{}, n.tx_, callback, in_isr);
      case OpKind::WRITE_READ:
        if (n.tx_.size_ == 0 && n.rx_.size_ == 0)
        {
          callback.Run(in_isr, ErrorCode::OK);
          return ErrorCode::OK;
        }
        if (n.tx_.size_ == 0)
        {
          return bus.Read(n.address_, n.rx_, callback, in_isr);
        }
        if (n.rx_.size_ == 0)
        {
          return bus.Write(n.address_, ConstRawData{}, n.tx_, callback, in_isr);
        }
        return bus.WriteRead(n.address_, n.tx_, n.rx_, callback, in_isr);
      case OpKind::MEM_READ:
        if (n.rx_.size_ == 0)
        {
          return bus.Write(n.address_, ConstRawData{n.mem_addr_buf_, n.mem_addr_len_},
                           ConstRawData{}, callback, in_isr);
        }
        return bus.WriteRead(n.address_, ConstRawData{n.mem_addr_buf_, n.mem_addr_len_},
                             n.rx_, callback, in_isr);
      case OpKind::MEM_WRITE:
        return bus.Write(n.address_, ConstRawData{n.mem_addr_buf_, n.mem_addr_len_},
                         n.tx_, callback, in_isr);
    }
    return ErrorCode::ARG_ERR;
  }
};
}  // namespace Detail

I2CDevice I2C::RegisterDevice(uint16_t slave_addr)
{
  auto* node = new Detail::I2CNode(*this, slave_addr);
  ASSERT(node != nullptr);
  Register(*node);
  return I2CDevice(*node);
}

ErrorCode I2CDevice::Request(OpKind kind, uint16_t reg, RawData rx, ConstRawData tx,
                             I2C::MemAddrLength length, Operation<ErrorCode>& op,
                             BusLock* lock, bool in_isr)
{
  if ((rx.size_ && !rx.addr_) || (tx.size_ && !tx.addr_))
  {
    return ErrorCode::ARG_ERR;
  }
  const bool is_mem = (kind == OpKind::MEM_READ) || (kind == OpKind::MEM_WRITE);
  if (is_mem)
  {
    if (length != I2C::MemAddrLength::BYTE_8 && length != I2C::MemAddrLength::BYTE_16)
    {
      return ErrorCode::ARG_ERR;
    }
    if (length == I2C::MemAddrLength::BYTE_8 && reg > 0xFFU)
    {
      return ErrorCode::ARG_ERR;
    }
  }
  return Submit(op, lock, in_isr,
                [&]
                {
                  auto& n = static_cast<Detail::I2CNode&>(*node_);
                  n.kind_ = kind;
                  n.rx_ = rx;
                  n.tx_ = tx;
                  if (is_mem)
                  {
                    if (length == I2C::MemAddrLength::BYTE_16)
                    {
                      n.mem_addr_buf_[0] = static_cast<uint8_t>((reg >> 8) & 0xFFU);
                      n.mem_addr_buf_[1] = static_cast<uint8_t>(reg & 0xFFU);
                      n.mem_addr_len_ = 2;
                    }
                    else
                    {
                      n.mem_addr_buf_[0] = static_cast<uint8_t>(reg & 0xFFU);
                      n.mem_addr_len_ = 1;
                    }
                  }
                  else
                  {
                    n.mem_addr_len_ = 0;
                  }
                });
}

ErrorCode I2CDevice::Read(RawData data, ReadOperation& op, BusLock* lock, bool in_isr)
{
  return Request(OpKind::READ, 0, data, {}, I2C::MemAddrLength::BYTE_8, op, lock, in_isr);
}
ErrorCode I2CDevice::Write(ConstRawData data, WriteOperation& op, BusLock* lock,
                           bool in_isr)
{
  return Request(OpKind::WRITE, 0, {}, data, I2C::MemAddrLength::BYTE_8, op, lock,
                 in_isr);
}
ErrorCode I2CDevice::WriteRead(ConstRawData write_data, RawData read_data,
                               ReadOperation& op, BusLock* lock, bool in_isr)
{
  return Request(OpKind::WRITE_READ, 0, read_data, write_data, I2C::MemAddrLength::BYTE_8,
                 op, lock, in_isr);
}
ErrorCode I2CDevice::MemRead(uint16_t reg, RawData data, ReadOperation& op,
                             I2C::MemAddrLength length, BusLock* lock, bool in_isr)
{
  return Request(OpKind::MEM_READ, reg, data, {}, length, op, lock, in_isr);
}
ErrorCode I2CDevice::MemWrite(uint16_t reg, ConstRawData data, WriteOperation& op,
                              I2C::MemAddrLength length, BusLock* lock, bool in_isr)
{
  return Request(OpKind::MEM_WRITE, reg, {}, data, length, op, lock, in_isr);
}
}  // namespace LibXR
