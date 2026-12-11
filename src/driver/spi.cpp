#include "spi.hpp"

namespace LibXR
{
namespace
{
struct SPINode : Detail::BusNode
{
  SPINode(SPI& bus, GPIO* select, bool level)
      : BusNode(bus, StartTransfer, FinishTransfer, ReleaseLock),
        select_(select),
        select_level_(level)
  {
  }
  GPIO* select_;
  bool select_level_;
  RawData rx_;
  ConstRawData tx_;
  size_t size_ = 0;
  bool shared_ = false;
  bool second_ = false;

  static ErrorCode StartTransfer(BusNode& base, SPI::Callback callback, bool in_isr)
  {
    auto& n = static_cast<SPINode&>(base);
    auto& spi = static_cast<SPI&>(n.bus_);
    if (n.select_ && !n.manual_hold_)
    {
      n.select_->Write(n.select_level_);
    }
    return n.shared_ ? spi.Transfer(n.second_, n.size_, callback, in_isr)
                     : spi.ReadAndWrite(n.rx_, n.tx_, callback, in_isr);
  }
  static void FinishTransfer(BusNode& base)
  {
    auto& n = static_cast<SPINode&>(base);
    if (n.select_ && !n.manual_hold_)
    {
      n.select_->Write(!n.select_level_);
    }
  }
  static void ReleaseLock(BusNode& base)
  {
    auto& n = static_cast<SPINode&>(base);
    if (n.select_ && n.manual_hold_)
    {
      n.select_->Write(!n.select_level_);
    }
    n.manual_hold_ = false;
  }
};
}  // namespace

SPIDevice SPI::RegisterDevice(GPIO* select, bool select_level)
{
  auto* node = new SPINode(*this, select, select_level);
  ASSERT(node != nullptr);
  if (select)
  {
    select->Write(!select_level);
  }
  Register(*node);
  return SPIDevice(*node);
}

ErrorCode SPIDevice::ReadAndWrite(RawData rx, ConstRawData tx, OperationRW& op,
                                  BusLock* lock, bool in_isr)
{
  if ((rx.size_ && rx.addr_ == nullptr) || (tx.size_ && tx.addr_ == nullptr))
  {
    return ErrorCode::ARG_ERR;
  }
  return Submit(op, lock, in_isr,
                [&]
                {
                  auto& n = static_cast<SPINode&>(*node_);
                  n.rx_ = rx;
                  n.tx_ = tx;
                  n.shared_ = false;
                });
}

ErrorCode SPIDevice::Transfer(bool second, size_t size, OperationRW& op, BusLock* lock,
                              bool in_isr)
{
  if (lock == nullptr)
  {
    return ErrorCode::ARG_ERR;
  }
  if (size > GetBus().GetTxBuffer(second).size_ ||
      size > GetBus().GetRxBuffer(second).size_)
  {
    return ErrorCode::SIZE_ERR;
  }
  return Submit(op, lock, in_isr,
                [&]
                {
                  auto& n = static_cast<SPINode&>(*node_);
                  n.shared_ = true;
                  n.second_ = second;
                  n.size_ = size;
                });
}

ErrorCode SPIDevice::Select(BusLock* lock)
{
  auto& n = static_cast<SPINode&>(*node_);
  if (!n.select_)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  const auto ec = CheckOwnedIdle(lock);
  if (ec != ErrorCode::OK)
  {
    return ec;
  }
  n.manual_hold_ = true;
  n.select_->Write(n.select_level_);
  return ErrorCode::OK;
}

ErrorCode SPIDevice::Deselect(BusLock* lock)
{
  auto& n = static_cast<SPINode&>(*node_);
  if (!n.select_)
  {
    return ErrorCode::NOT_SUPPORT;
  }
  const auto ec = CheckOwnedIdle(lock);
  if (ec != ErrorCode::OK)
  {
    return ec;
  }
  n.select_->Write(!n.select_level_);
  n.manual_hold_ = false;
  return ErrorCode::OK;
}
}  // namespace LibXR
