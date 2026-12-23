#pragma once

#include "cdc_base.hpp"
#include "ep.hpp"
#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "serialized_service.hpp"

namespace LibXR::USB
{

class CDCUart;

/**
 * @brief USB CDC 接收端口 / USB CDC receive port
 */
class CDCUartReadPort : public ReadPort
{
 public:
  /**
   * @brief 构造接收端口 / Construct the receive port
   * @param size 接收缓冲区大小 / Receive buffer size
   * @param owner 所属 CDC UART / Owning CDC UART
   */
  explicit CDCUartReadPort(uint32_t size, CDCUart& owner) : ReadPort(size), owner_(owner)
  {
  }

 protected:
  /**
   * @brief 在接收队列腾出空间后恢复接收 / Resume reception when queue space is available
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   */
  void OnReadQueueSpaceAvailable(bool in_isr) override;

 public:
  CDCUart& owner_;           ///< 所属 CDC UART / Owning CDC UART
  bool recv_pause_ = false;  ///< 接收暂停标志 / Receive pause flag
  ConstRawData pending_data_{nullptr,
                             0};  ///< 待入队的端点数据 / Endpoint data awaiting enqueue
};

/**
 * @brief USB CDC-ACM UART 适配器 / USB CDC-ACM UART adapter
 */
class CDCUart : public CDCBase, public LibXR::UART
{
 public:
  using LibXR::UART::Read;
  using LibXR::UART::read_port_;
  using LibXR::UART::Write;
  using LibXR::UART::write_port_;

  /**
   * @brief 构造 CDC UART / Construct the CDC UART
   * @param data_in_ep_num 数据 IN 端点号 / Data IN endpoint number
   * @param data_out_ep_num 数据 OUT 端点号 / Data OUT endpoint number
   * @param comm_ep_num 通信端点号 / Communication endpoint number
   * @param rx_buffer_size 接收队列容量 / Receive queue capacity
   * @param tx_buffer_size 发送数据队列容量 / Transmit data queue capacity
   * @param tx_queue_size 发送请求队列容量 / Transmit request queue capacity
   * @param control_interface_string 控制接口名称 / Control interface name
   * @param data_interface_string 数据接口名称 / Data interface name
   */
  CDCUart(
      Endpoint::EPNumber data_in_ep_num, Endpoint::EPNumber data_out_ep_num,
      Endpoint::EPNumber comm_ep_num, size_t rx_buffer_size = 128,
      size_t tx_buffer_size = 128, size_t tx_queue_size = 5,
      const char* control_interface_string = CDCBase::DEFAULT_CONTROL_INTERFACE_STRING,
      const char* data_interface_string = CDCBase::DEFAULT_DATA_INTERFACE_STRING)
      : CDCBase(data_in_ep_num, data_out_ep_num, comm_ep_num, control_interface_string,
                data_interface_string),
        LibXR::UART(&read_port_cdc_, &write_port_cdc_),
        read_port_cdc_(rx_buffer_size, *this),
        write_port_cdc_(tx_queue_size, tx_buffer_size)
  {
    write_port_cdc_ = WriteFun;  // NOLINT
  }

  /**
   * @brief 设置 CDC 线路编码 / Set CDC line coding
   * @param cfg UART 配置 / UART configuration
   * @param in_isr 是否在中断中调用，本实现不使用 / ISR context, unused by this
   * implementation
   * @return 配置结果 / Configuration result
   */
  ErrorCode SetConfig(UART::Configuration cfg, bool in_isr = false) override
  {
    UNUSED(in_isr);
    auto& line_coding = GetLineCoding();

    switch (cfg.stop_bits)
    {
      case 1:
        line_coding.bCharFormat = 0;
        break;
      case 2:
        line_coding.bCharFormat = 2;
        break;
      default:
        return ErrorCode::ARG_ERR;
    }

    switch (cfg.parity)
    {
      case UART::Parity::NO_PARITY:
        line_coding.bParityType = 0;
        break;
      case UART::Parity::ODD:
        line_coding.bParityType = 1;
        break;
      case UART::Parity::EVEN:
        line_coding.bParityType = 2;
        break;
      default:
        return ErrorCode::ARG_ERR;
    }

    switch (cfg.data_bits)
    {
      case 5:
      case 6:
      case 7:
      case 8:
      case 16:
        line_coding.bDataBits = static_cast<uint8_t>(cfg.data_bits);
        break;
      default:
        return ErrorCode::ARG_ERR;
    }

    line_coding.dwDTERate = cfg.baudrate;
    SendSerialState();
    return ErrorCode::OK;
  }

  /**
   * @brief 回填暂存数据并重新启动 OUT 接收 / Enqueue saved data and restart OUT reception
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   * @return 端点是否处于接收中 / Whether the endpoint is armed for reception
   */
  bool TryRearmOut(bool in_isr)
  {
    RequestRx(in_isr);
    auto* ep = GetDataOutEndpoint();
    return Inited() && ep != nullptr && ep->GetState() == Endpoint::State::BUSY;
  }

 protected:
  /**
   * @brief 绑定端点并恢复配置前已排队的发送 / Bind endpoints and resume queued writes
   * @param endpoint_pool 端点池 / Endpoint pool
   * @param start_itf_num 起始接口号 / Starting interface number
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   * @note 未配置时写入只入队，WriteFun 不启动传输；队列满后写入返回 FULL，
   *       不再触发 WriteFun，所以必须在绑定后重新请求发送。发送推进统一经
   *       RequestTx 进入，避免与完成中断路径交错。
   *       Writes before configuration are only queued and WriteFun starts no
   *       transfer; once the queue is full, writes return FULL without calling
   *       WriteFun, so transmission must be re-requested after binding. TX progress
   *       enters through RequestTx so it cannot interleave with the completion
   *       interrupt path.
   */
  void BindEndpoints(EndpointPool& endpoint_pool, uint8_t start_itf_num,
                     bool in_isr) override;

  /**
   * @brief 解绑端点并清理接收暂存状态 / Unbind endpoints and clear saved receive state
   * @param endpoint_pool 端点池 / Endpoint pool
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   */
  void UnbindEndpoints(EndpointPool& endpoint_pool, bool in_isr) override
  {
    CDCBase::UnbindEndpoints(endpoint_pool, in_isr);
    need_write_zlp_ = false;
    read_port_cdc_.recv_pause_ = false;
    read_port_cdc_.pending_data_ = {nullptr, 0};
  }

  /**
   * @brief 发送队列写入门铃 / Transmit queue write doorbell
   * @param port 写端口 / Write port
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   */
  static void WriteFun(WritePort& port, bool in_isr);

  /**
   * @brief 将 OUT 数据交给接收消费者 / Hand completed OUT data to the RX consumer
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   * @param data 收到的端点数据 / Received endpoint data
   */
  void OnDataOutComplete(bool in_isr, ConstRawData& data) override
  {
    if (data.size_ != 0U)
    {
      DEV_ASSERT_FROM_CALLBACK(read_port_cdc_.pending_data_.size_ == 0U, in_isr);
      read_port_cdc_.pending_data_ = data;
    }
    RequestRx(in_isr);
  }

  /**
   * @brief 在 IN 完成后请求推进发送 / Request TX progress after IN completion
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   * @param data 已发送的端点数据，本实现不使用 / Sent endpoint data, unused here
   */
  void OnDataInComplete(bool in_isr, ConstRawData& data) override;

 private:
  /**
   * @brief 发布发送推进请求并尝试取得执行权 / Publish a TX progress request and try to
   * claim execution
   * @param in_isr 当前调用上下文 / Context of this call
   * @note 重入或并发调用只发布事件，由当前消费者在自己的上下文中继续推进；取得执行权
   *       的一方以自己的上下文执行 ServiceTx，完成回调的 in_isr 与之一致。
   *       Reentrant or concurrent calls only publish events; the current consumer
   *       continues in its own context. The claimer runs ServiceTx with its own
   *       context, so completion callbacks observe the same in_isr.
   */
  void RequestTx(bool in_isr);

  /**
   * @brief 发布接收推进请求并尝试取得执行权 / Publish an RX progress request and try to
   * claim execution
   * @param in_isr 当前调用上下文 / Context of this call
   */
  void RequestRx(bool in_isr);

  /**
   * @brief 在唯一消费者中搬运暂存数据并重挂 OUT 接收 / Drain pending data and rearm OUT
   * reception in the sole consumer
   * @param in_isr 取得执行权的上下文 / Context of the claimer
   */
  void ServiceRx(bool in_isr);

  /**
   * @brief 在唯一消费者中处理待发 ZLP 与续发 / Handle the pending ZLP and further
   * progress in the sole consumer
   * @param in_isr 取得执行权的上下文 / Context of the claimer
   */
  void ServiceTx(bool in_isr);

  /**
   * @brief 启动已填充的 IN 缓冲区 / Start the filled IN buffer
   * @param ep 数据 IN 端点 / Data IN endpoint
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   */
  void StartTxBuffer(Endpoint& ep, [[maybe_unused]] bool in_isr);

  /**
   * @brief 将队首数据复制到 IN 缓冲区 / Copy the front request into the IN buffer
   * @param ep 数据 IN 端点 / Data IN endpoint
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   * @note 完成回调前先发布缓冲区长度和传输状态。
   *       Publish buffer length and transfer state before the completion callback.
   */
  void FillTxBuffer(Endpoint& ep, bool in_isr);

  /**
   * @brief 续发已填充的数据并预填下一缓冲区 / Send prepared data and prefill the next
   * buffer
   * @param in_isr 是否在中断中调用 / Whether called in an ISR
   */
  void ProgressTx(bool in_isr);

  CDCUartReadPort read_port_cdc_;    ///< CDC 接收端口 / CDC receive port
  LibXR::WritePort write_port_cdc_;  ///< CDC 发送端口 / CDC transmit port
  SerializedService tx_service_;     ///< 发送消费者与唤醒合并 / TX consumer and wakeup
                                     ///< coalescing
  SerializedService rx_service_;     ///< 接收消费者与唤醒合并 / RX consumer and wakeup
                                     ///< coalescing
  bool need_write_zlp_ = false;      ///< 待发送零长度包 / Pending zero-length packet
};

inline void CDCUartReadPort::OnReadQueueSpaceAvailable(bool in_isr)
{
  (void)owner_.TryRearmOut(in_isr);
}

}  // namespace LibXR::USB
