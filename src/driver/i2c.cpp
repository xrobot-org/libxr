#include "i2c.hpp"

namespace LibXR
{
namespace
{
struct I2CNode : Detail::BusNode
{
  I2CNode(I2C& bus, uint16_t address)
      : BusNode(bus, StartTransfer, [](BusNode&) {}), address_(address)
  {
  }
  const uint16_t address_;
  bool read_ = false;
  bool memory_ = false;
  uint16_t reg_ = 0;
  I2C::MemAddrLength length_ = I2C::MemAddrLength::BYTE_8;
  RawData rx_;
  ConstRawData tx_;

  static ErrorCode StartTransfer(BusNode& base, I2C::Callback callback, bool in_isr)
  {
    auto& n = static_cast<I2CNode&>(base);
    auto& bus = static_cast<I2C&>(n.bus_);
    if (n.memory_)
    {
      return n.read_
                 ? bus.MemRead(n.address_, n.reg_, n.rx_, callback, n.length_, in_isr)
                 : bus.MemWrite(n.address_, n.reg_, n.tx_, callback, n.length_, in_isr);
    }
    return n.read_ ? bus.Read(n.address_, n.rx_, callback, in_isr)
                   : bus.Write(n.address_, n.tx_, callback, in_isr);
  }
};
}  // namespace

I2CDevice I2C::RegisterDevice(uint16_t slave_addr)
{
  auto* node = new I2CNode(*this, slave_addr);
  ASSERT(node != nullptr);
  Register(*node);
  return I2CDevice(*node);
}

ErrorCode I2CDevice::Request(bool read, bool memory, uint16_t reg, RawData rx,
                             ConstRawData tx, I2C::MemAddrLength length,
                             Operation<ErrorCode>& op, BusLock* lock, bool in_isr)
{
  if ((rx.size_ && !rx.addr_) || (tx.size_ && !tx.addr_))
  {
    return ErrorCode::ARG_ERR;
  }
  return Submit(op, lock, in_isr,
                [&]
                {
                  auto& n = static_cast<I2CNode&>(*node_);
                  n.read_ = read;
                  n.memory_ = memory;
                  n.reg_ = reg;
                  n.length_ = length;
                  n.rx_ = rx;
                  n.tx_ = tx;
                });
}

ErrorCode I2CDevice::Read(RawData data, ReadOperation& op, BusLock* lock, bool in_isr)
{
  return Request(true, false, 0, data, {}, I2C::MemAddrLength::BYTE_8, op, lock, in_isr);
}
ErrorCode I2CDevice::Write(ConstRawData data, WriteOperation& op, BusLock* lock,
                           bool in_isr)
{
  return Request(false, false, 0, {}, data, I2C::MemAddrLength::BYTE_8, op, lock, in_isr);
}
ErrorCode I2CDevice::MemRead(uint16_t reg, RawData data, ReadOperation& op,
                             I2C::MemAddrLength length, BusLock* lock, bool in_isr)
{
  return Request(true, true, reg, data, {}, length, op, lock, in_isr);
}
ErrorCode I2CDevice::MemWrite(uint16_t reg, ConstRawData data, WriteOperation& op,
                              I2C::MemAddrLength length, BusLock* lock, bool in_isr)
{
  return Request(false, true, reg, {}, data, length, op, lock, in_isr);
}
}  // namespace LibXR
