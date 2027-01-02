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
  GPIO* select_ = nullptr;
  bool select_level_ = false;
  RawData rx_{};
  ConstRawData tx_{};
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

namespace Detail
{
AsyncRequest SpiReadAndWriteImpl(BusNode* node, RawData rx, ConstRawData tx,
                                 Callback<ErrorCode> cb, BusLock* lock, bool in_isr)
{
  if (node == nullptr || (rx.size_ && rx.addr_ == nullptr) ||
      (tx.size_ && tx.addr_ == nullptr))
  {
    return AsyncRequest(ErrorCode::ARG_ERR);
  }
  return SPIDevice::SubmitNode(*node, cb, lock, in_isr,
                               [&]
                               {
                                 auto& n = static_cast<SPINode&>(*node);
                                 n.rx_ = rx;
                                 n.tx_ = tx;
                                 n.shared_ = false;
                               });
}

AsyncRequest SpiTransferImpl(BusNode* node, bool second, size_t size,
                             Callback<ErrorCode> cb, BusLock* lock, bool in_isr)
{
  if (node == nullptr || lock == nullptr)
  {
    return AsyncRequest(ErrorCode::ARG_ERR);
  }
  auto& spi = static_cast<SPI&>(node->bus_);
  if (size > spi.GetTxBuffer(second).size_ || size > spi.GetRxBuffer(second).size_)
  {
    return AsyncRequest(ErrorCode::SIZE_ERR);
  }
  DEV_ASSERT_FROM_CALLBACK(
      SPI::HasValidBufferOverlap({spi.GetRxBuffer(second).addr_, size},
                                 {spi.GetTxBuffer(second).addr_, size}),
      in_isr);
  return SPIDevice::SubmitNode(*node, cb, lock, in_isr,
                               [&]
                               {
                                 auto& n = static_cast<SPINode&>(*node);
                                 n.shared_ = true;
                                 n.second_ = second;
                                 n.size_ = size;
                               });
}
}  // namespace Detail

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

ErrorCode SPIDevice::Select(BusLock* lock)
{
  auto& n = static_cast<SPINode&>(*GetNode());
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
  auto& n = static_cast<SPINode&>(*GetNode());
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
