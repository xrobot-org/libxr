#pragma once

#include <cstdint>

#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "libxr_type.hpp"

namespace LibXR
{

/**
 * @class UART
 * @brief 通用异步收发传输（UART）基类 / Abstract base class for Universal Asynchronous
 * Receiver-Transmitter (UART)
 *
 * 该类定义了 UART 设备的基本接口，包括配置和数据传输端口。
 * This class defines the basic interface for a UART device, including configuration and
 * data transmission ports.
 */
class UART
{
 public:
  /**
   * @enum Parity
   * @brief 奇偶校验模式 / Parity mode
   *
   * 指定 UART 传输时的奇偶校验模式。
   * Specifies the parity mode used in UART transmission.
   */
  enum class Parity : uint8_t
  {
    NO_PARITY = 0,  ///< 无校验 / No parity
    EVEN = 1,       ///< 偶校验 / Even parity
    ODD = 2         ///< 奇校验 / Odd parity
  };

  /**
   * @struct Configuration
   * @brief UART 配置结构体 / UART configuration structure
   *
   * 该结构体包含 UART 端口的基本配置参数，如波特率、数据位、停止位等。
   * This structure contains basic configuration parameters for the UART port, such as
   * baud rate, data bits, and stop bits.
   */
  struct Configuration
  {
    uint32_t baudrate;  ///< 波特率 / Baud rate
    // TODO: Mark, Space
    Parity parity;  ///< 校验模式 / Parity mode
    /// 有效数据位数。按字节接收时仅低 data_bits 位有效，高位由调用方按需屏蔽。
    /// Number of valid data bits. For byte-wise RX, only the low data_bits bits are
    /// valid; callers mask the unspecified upper bits when needed.
    uint8_t data_bits;
    // TODO: 0.5 1.5
    uint8_t stop_bits;  ///< 停止位长度 / Number of stop bits
  };

  Fixed<Detail::UARTReadOp> Read;    ///< 异步读取操作句柄 / Async read operation handle.
  Fixed<Detail::UARTWriteOp> Write;  ///< 异步写入操作句柄 / Async write operation handle.

  /**
   * @brief UART 构造函数 / UART constructor
   * @param read_port 接收端口 / Read port
   * @param write_port 发送端口 / Write port
   *
   * 该构造函数初始化 UART 的读取和写入操作句柄。
   * This constructor initializes the read and write operation handles of the UART.
   */
  template <typename ReadPortType = ReadPort, typename WritePortType = WritePort>
  UART(ReadPortType* read_port, WritePortType* write_port)
      : Read(Detail::UARTReadOp{read_port}), Write(Detail::UARTWriteOp{write_port})
  {
  }

  /**
   * @brief 设置 UART 配置 / Sets the UART configuration
   * @param config UART 配置信息 / UART configuration settings
   * @param in_isr 调用者是否位于中断上下文 / Whether the caller is in an ISR.
   * @note 配置应用时机和允许的调用环境由具体后端规定。
   *       Application timing and supported call contexts depend on the backend.
   * @return 返回操作状态，成功时返回 `ErrorCode::OK`，否则返回相应错误码 / Returns the
   * operation status, `ErrorCode::OK` if successful, otherwise an error code
   *
   * 该方法为纯虚函数，子类必须实现具体的 UART 配置逻辑。
   * This is a pure virtual function. Subclasses must implement the specific UART
   * configuration logic.
   */
  virtual ErrorCode SetConfig(Configuration config, bool in_isr = false) = 0;
};

}  // namespace LibXR
