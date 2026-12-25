#include "i2c.hpp"

namespace LibXR
{
namespace Detail
{
/// 每个 I2C 设备的总线请求节点 / Per-device I2C request node.
struct I2CNode : Detail::BusNode
{
  /// 构造设备 I2C 节点 / Construct an I2C node for one slave address.
  I2CNode(I2C& bus, uint16_t address) : BusNode(bus, StartTransfer), address_(address) {}
  const uint16_t address_ = 0U;       ///< 从机地址 / Target slave address.
  I2COpKind kind_ = I2COpKind::READ;  ///< 事务类型 / Active transfer kind.
  uint8_t mem_addr_buf_[2]{};         ///< 寄存器地址字节暂存 / Staged register address.
  uint8_t mem_addr_len_ = 0;          ///< 寄存器地址长度 / Register address length.
  RawData rx_{};                      ///< 接收缓冲区 / Receive buffer descriptor.
  ConstRawData tx_{};                 ///< 发送缓冲区 / Transmit buffer descriptor.

  /// 派发已排队 I2C 事务，处理零长度与寄存器地址规则 / Dispatch queued I2C transfer.
  static ErrorCode StartTransfer(BusNode& base, I2C::Callback callback, bool in_isr)
  {
    auto& n = static_cast<I2CNode&>(base);
    auto& bus = static_cast<I2C&>(n.bus_);
    switch (n.kind_)
    {
      case I2COpKind::READ:
        if (n.rx_.size_ == 0)
        {
          callback.Run(in_isr, ErrorCode::OK);
          return ErrorCode::OK;
        }
        return bus.Read(n.address_, n.rx_, callback, in_isr);
      case I2COpKind::WRITE:
        if (n.tx_.size_ == 0)
        {
          callback.Run(in_isr, ErrorCode::OK);
          return ErrorCode::OK;
        }
        return bus.Write(n.address_, ConstRawData{}, n.tx_, callback, in_isr);
      case I2COpKind::WRITE_READ:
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
      case I2COpKind::MEM_READ:
        if (n.rx_.size_ == 0)
        {
          return bus.Write(n.address_, ConstRawData{n.mem_addr_buf_, n.mem_addr_len_},
                           ConstRawData{}, callback, in_isr);
        }
        return bus.WriteRead(n.address_, ConstRawData{n.mem_addr_buf_, n.mem_addr_len_},
                             n.rx_, callback, in_isr);
      case I2COpKind::MEM_WRITE:
        return bus.Write(n.address_, ConstRawData{n.mem_addr_buf_, n.mem_addr_len_},
                         n.tx_, callback, in_isr);
    }
    return ErrorCode::ARG_ERR;
  }
};

AsyncRequest I2cRequestImpl(BusNode* node, I2COpKind kind, uint16_t reg, RawData rx,
                            ConstRawData tx, I2C::MemAddrLength length, I2C::Callback cb,
                            BusLock* lock, bool in_isr)
{
  if (node == nullptr || (rx.size_ && !rx.addr_) || (tx.size_ && !tx.addr_))
  {
    return AsyncRequest(ErrorCode::ARG_ERR);
  }
  const bool is_mem = (kind == I2COpKind::MEM_READ) || (kind == I2COpKind::MEM_WRITE);
  if (is_mem)
  {
    if (length != I2C::MemAddrLength::BYTE_8 && length != I2C::MemAddrLength::BYTE_16)
    {
      return AsyncRequest(ErrorCode::ARG_ERR);
    }
    if (length == I2C::MemAddrLength::BYTE_8 && reg > 0xFFU)
    {
      return AsyncRequest(ErrorCode::ARG_ERR);
    }
  }
  return I2CDevice::SubmitNode(
      *node, cb, lock, in_isr,
      [&]
      {
        auto& n = static_cast<I2CNode&>(*node);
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
}  // namespace Detail

I2CDevice I2C::RegisterDevice(uint16_t slave_addr)
{
  auto* node = new Detail::I2CNode(*this, slave_addr);
  ASSERT(node != nullptr);
  Register(*node);
  return I2CDevice(*node);
}
}  // namespace LibXR
