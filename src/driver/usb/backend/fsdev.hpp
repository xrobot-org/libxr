#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "usb/core/ep.hpp"
#include "usb/core/ep_pool.hpp"
#include "usb/core/usb_detach_timer.hpp"
#include "usb/core/usb_service.hpp"
#include "usb/device/dev_core.hpp"

/**
 * @file fsdev.hpp
 * @brief PMA 型全速设备控制器（FSDEV）的后端，由多个平台共用 / Backend of the PMA-based
 *        full-speed device controller (FSDEV), shared by several platforms
 *
 * 每个端点每个方向一个 PMA 包缓冲，CPU 在槽与 PMA 之间逐包拷贝。寄存器只在设备服务的
 * owner 中访问（ServiceHardware 与端点后端函数），例外仅 Dispatch 在 owner 之外的几步：
 * EP0 快速确认、状态 OUT 晚放行、等状态包期间锁存其他端点的完成（见
 * FSDevDevice::EnableEp0FastAck、EnableEp0LateStatus）。不进临界区，不关全部中断。
 * 非等时端点（FSDevEndpoint）每次硬件只挂一个请求；等时端点（FSDevIsoEndpoint，由
 * FSDevIso 启用）用同号两方向的 PMA 做双缓冲。
 * One PMA packet buffer per endpoint and direction; the CPU copies packets between slot
 * and PMA. Registers are accessed only in the service owner (ServiceHardware and the
 * endpoint backend functions), except a few Dispatch steps outside it: EP0 fast ack,
 * late release of the status OUT, and latching other endpoints' completions while the
 * status packet is awaited (see FSDevDevice::EnableEp0FastAck, EnableEp0LateStatus).
 * No critical section, never disables all interrupts. Non-isochronous endpoints
 * (FSDevEndpoint) hold one hardware request at a time; isochronous endpoints
 * (FSDevIsoEndpoint, opt in via FSDevIso) double-buffer in the PMA of both directions.
 *
 * 平台设备类派生 FSDevDevice：构造时给出寄存器块与 PMA 地址，开时钟后在构造末尾调用
 * DetachAtConstruction（带拔出保持与最短断开计时）或 InitController（时钟常开基线初始
 * 化），二者都会发布本实例供 Dispatch 使用；实现 Connect、MaskInterrupt、
 * UnmaskInterrupt，可选 PendInterrupt；在控制器中断里调用 Dispatch。寄存器布局不同的
 * 变体（32 位寄存器的 DRD）覆盖对应虚函数。
 * A platform derives FSDevDevice, passes the register and PMA addresses, and after
 * enabling clocks ends construction with DetachAtConstruction (detach hold plus minimum
 * detach timer) or InitController (clock-on baseline); both publish the instance for
 * Dispatch. It implements Connect, MaskInterrupt, UnmaskInterrupt, optionally
 * PendInterrupt, and calls Dispatch from the controller interrupt. Variants with another
 * register layout (DRD, 32-bit registers) override the matching virtuals.
 */

namespace LibXR::USB
{

/// 寄存器相对寄存器块基址的偏移；EPnR 在 4n / Register offsets from the base of the
/// register block; EPnR is at 4n
constexpr uint32_t FSDEV_REG_CNTR = 0x40U;
constexpr uint32_t FSDEV_REG_ISTR = 0x44U;    ///< 中断状态 / Interrupt status
constexpr uint32_t FSDEV_REG_FNR = 0x48U;     ///< 帧号 / Frame number
constexpr uint32_t FSDEV_REG_DADDR = 0x4CU;   ///< 设备地址 / Device address
constexpr uint32_t FSDEV_REG_BTABLE = 0x50U;  ///< BTABLE 偏移 / BTABLE offset

/**
 * @brief EPnR 的位 / Bits of EPnR
 * @note CTR 写 0 清除、写 1 保持；STAT 与 DTOG 写 1 翻转；SETUP 只读。
 *       CTR is cleared by writing 0 and kept by writing 1; STAT and DTOG toggle on a
 *       written 1; SETUP is read-only.
 */
constexpr uint32_t FSDEV_EP_CTR_RX = 0x8000U;
constexpr uint32_t FSDEV_EP_DTOG_RX = 0x4000U;  ///< 接收数据翻转位 / Receive data toggle
constexpr uint32_t FSDEV_EP_STAT_RX = 0x3000U;  ///< 接收状态 / Receive status
constexpr uint32_t FSDEV_EP_SETUP = 0x0800U;  ///< 收到的是 SETUP / The packet was a SETUP
constexpr uint32_t FSDEV_EP_TYPE = 0x0600U;   ///< 端点类型 / Endpoint type
constexpr uint32_t FSDEV_EP_TYPE_ISO = 0x0400U;  ///< 等时端点类型位 / Isochronous EP_TYPE
constexpr uint32_t FSDEV_EP_KIND = 0x0100U;      ///< 类型附加位 / Endpoint kind
constexpr uint32_t FSDEV_EP_CTR_TX = 0x0080U;    ///< 发送完成 / Transmission complete
constexpr uint32_t FSDEV_EP_DTOG_TX = 0x0040U;  ///< 发送数据翻转位 / Transmit data toggle
constexpr uint32_t FSDEV_EP_STAT_TX = 0x0030U;  ///< 发送状态 / Transmit status
constexpr uint32_t FSDEV_EP_ADDR = 0x000FU;     ///< 端点地址 / Endpoint address
/**
 * @brief 没有端点使用的地址 / An address no endpoint uses
 * @note 改写 STAT 的片刻里端点停在这里，见 FSDevEndpointCore::SetStat。
 *       An endpoint is parked here for the moment its STAT is rewritten, see
 *       FSDevEndpointCore::SetStat.
 */
constexpr uint32_t FSDEV_EP_PARK_ADDR = 0x000FU;
/// 经典型写 EPnR 时写 1 保持的位 / Bits a write to EPnR keeps by writing 1 (classic)
constexpr uint32_t FSDEV_EP_KEEP_MASK = FSDEV_EP_CTR_RX | FSDEV_EP_SETUP | FSDEV_EP_TYPE |
                                        FSDEV_EP_KIND | FSDEV_EP_CTR_TX | FSDEV_EP_ADDR;

/// ISTR 的标志 / Flags of ISTR
constexpr uint16_t FSDEV_ISTR_CTR = 0x8000U;
constexpr uint16_t FSDEV_ISTR_WKUP = 0x1000U;   ///< 唤醒 / Wake-up
constexpr uint16_t FSDEV_ISTR_SUSP = 0x0800U;   ///< 挂起 / Suspend
constexpr uint16_t FSDEV_ISTR_RESET = 0x0400U;  ///< 总线复位 / Bus reset
constexpr uint16_t FSDEV_ISTR_SOF = 0x0200U;    ///< 帧起始 / Start of frame
/// PMAOVR | ERR | ESOF：只清除，不处理 / Only cleared, never handled
constexpr uint16_t FSDEV_ISTR_NOISE = 0x6100U;
/// ISTR 的 EP_ID 字段 / The EP_ID field of ISTR
constexpr uint16_t FSDEV_ISTR_EP_ID = 0x000FU;

/// CNTR 的位 / Bits of CNTR
constexpr uint16_t FSDEV_CNTR_SOFM = 0x0200U;
/// CTRM | RESETM | SUSPM | WKUPM：运行时打开的中断 / The interrupts enabled while running
constexpr uint16_t FSDEV_CNTR_RUN_MASK = 0x8000U | 0x0400U | 0x0800U | 0x1000U;
constexpr uint16_t FSDEV_CNTR_FSUSP = 0x0008U;   ///< 强制挂起 / Force suspend
constexpr uint16_t FSDEV_CNTR_LPMODE = 0x0004U;  ///< 低功耗模式 / Low-power mode

/// FNR 的 RXDP：D+ 线的电平 / RXDP of FNR: level of the D+ line
constexpr uint16_t FSDEV_FNR_RXDP = 0x8000U;
constexpr uint16_t FSDEV_CNTR_FRES = 0x0001U;  ///< 强制复位 / Force reset
constexpr uint16_t FSDEV_CNTR_PDWN = 0x0002U;  ///< 关模拟部分 / Power down

/// STAT 的目标值（低 16 位，两种变体相同）/ STAT targets (low half, both variants)
constexpr uint32_t FSDEV_STAT_TX_DIS = 0x0000U;
constexpr uint32_t FSDEV_STAT_TX_STALL = 0x0010U;  ///< 回复 STALL / Reply STALL
constexpr uint32_t FSDEV_STAT_TX_NAK = 0x0020U;    ///< 回复 NAK / Reply NAK
constexpr uint32_t FSDEV_STAT_TX_VALID = 0x0030U;  ///< 发送数据 / Send data
constexpr uint32_t FSDEV_STAT_RX_DIS = 0x0000U;    ///< 不应答 / Ignore tokens
constexpr uint32_t FSDEV_STAT_RX_STALL = 0x1000U;  ///< 回复 STALL / Reply STALL
constexpr uint32_t FSDEV_STAT_RX_NAK = 0x2000U;    ///< 回复 NAK / Reply NAK
constexpr uint32_t FSDEV_STAT_RX_VALID = 0x3000U;  ///< 接收数据 / Accept data

class FSDevDevice;
class FSDevEndpoint;
class FSDevIsoEndpoint;

/**
 * @brief 启用 FSDEV 硬件双缓冲等时端点的标记类型 / Opt-in tag selecting the
 *        isochronous-capable (PipelinedEndpoint) FSDEV endpoint pool
 */
struct FSDevIso
{
};

/**
 * @class FSDevEndpointCore
 * @brief FSDEV 端点的共享硬件状态与非等时操作 / Shared hardware state and
 *        non-isochronous operations of an FSDEV endpoint
 *
 * 供 FSDevEndpoint（SingleEndpoint）与 FSDevIsoEndpoint（PipelinedEndpoint）组合复用，
 * 不含等时双缓冲环与流水线基类继承，使默认非等时构建仅链接 SingleEndpoint。
 * Composed by both FSDevEndpoint (SingleEndpoint) and FSDevIsoEndpoint
 * (PipelinedEndpoint) with no PipelinedEndpoint inheritance or isochronous double-buffer
 * ring, so default non-isochronous builds link SingleEndpoint only.
 */
class FSDevEndpointCore
{
 public:
  /**
   * @brief 构造共享端点核心 / Construct shared endpoint core
   * @param ep 所属抽象端点对象 / Owning Endpoint object
   * @param device 所属设备 / Owning device
   * @param pma_addr 本端点缓冲在 PMA 中的字节偏移 / Byte offset of the buffer in the PMA
   * @param pma_size 本端点 PMA 缓冲的字节数 / Size of the PMA buffer in bytes
   */
  FSDevEndpointCore(Endpoint& ep, FSDevDevice& device, uint16_t pma_addr, size_t pma_size)
      : ep_(ep),
        device_(device),
        pma_addr_(pma_addr),
        pma_size_(static_cast<uint16_t>(pma_size))
  {
    ASSERT(pma_size <= UINT16_MAX);
  }

  /// 是否为 IN 端点 / Whether this is an IN endpoint
  bool IsIn() const { return ep_.AvailableDirection() == Endpoint::Direction::IN; }
  /// 端点号 / Endpoint number
  uint8_t Num() const { return Endpoint::EPNumberToInt8(ep_.GetNumber()); }

  /**
   * @brief 把本方向 STAT 写成 target，写后读回 / Write this direction's STAT to target
   *        and read it back
   * @return true：已到达，或装填时事务已完成（STAT 是硬件自动回的 NAK）或 EP0 有未处理
   *         的 SETUP（不装填）；false：三轮重算仍未到达。
   *         true: reached, or when arming the transaction has already completed (STAT is
   *         the NAK the hardware set) or EP0 has an unhandled SETUP (not armed); false:
   *         not reached after three recomputations.
   * @note EP0 装填时读到未处理的 SETUP 就不装填；写后才看到的 SETUP 改写回 NAK。
   *       When arming EP0 and an unhandled SETUP is read, it does not arm; a SETUP seen
   *       only after the write makes it write NAK back.
   */
  bool SetStat(uint32_t target);
  /// 写类型和地址字段 / Write the type and address fields
  void WriteType(uint32_t bits);
  /// 把本方向 DTOG 清为 DATA0 / Reset this direction's DTOG to DATA0
  void ClearDataToggle();
  /**
   * @brief 装填当前包 / Arm the current packet
   * @note IN 拷入 PMA 并写计数，OUT 写接收区大小；然后置 VALID。
   *       IN copies into the PMA and writes the count, OUT writes the receive size; then
   *       sets VALID.
   */
  bool Arm();
  /// 读值里有本方向的完成可收：CTR 置位，且不是 EP0 OUT 上的 SETUP / The value holds a
  /// completion of this direction to collect: CTR set and not a SETUP on EP0 OUT
  bool Completed(uint32_t epr) const;
  /**
   * @brief 收下一个已完成的包并清本方向 CTR / Collect one completed packet and clear
   *        this direction's CTR
   * @param result 请求结束时写入：OK，或 OUT 包超过剩余空间时 OUT_OF_RANGE / Written when
   *        the request ends: OK, or OUT_OF_RANGE when an OUT packet exceeds the room left
   * @return 请求是否结束 / Whether the request has ended
   */
  bool TakePacket(ErrorCode& result);
  /// ServiceHardware 中本方向 CTR：收包，结束则报告，否则装填下一包 / This direction's
  /// CTR in ServiceHardware: collect, report if ended, otherwise arm the next packet
  void OnPacket(bool in_isr);
  /// EP0 OUT：处理快速确认时拷出的那个包（CTR_RX 已清）/ EP0 OUT: handle the packet
  /// the fast acknowledgement copied out (CTR_RX already cleared)
  void OnShadowPacket(bool in_isr, const uint8_t* data, size_t bytes);
  /// 清本方向 CTR，不收包 / Clear this direction's CTR without collecting the packet
  void DropPacket();
  /**
   * @brief 本端点是 EP0 OUT，且它的包可能早于请求被收下（FSDevDevice::EnableEp0EarlyOut）
   *        / This is EP0 OUT and its packets may be taken before their request
   *        (FSDevDevice::EnableEp0EarlyOut)
   */
  bool EarlyOut() const;
  /// 总线复位的 SE0 期间控制器把 EPnR 按在 0 上、写不进 / The controller holds EPnR at 0
  /// and ignores writes during the SE0 of a bus reset
  bool HeldInReset() const;
  /**
   * @brief 推进未结束的停止 / Advance the pending stop
   * @param in_isr 是否在中断中 / Whether in an ISR
   * @param frame 调用者在读 EPnR 之前读到的帧号 / Frame number the caller read before
   *        any EPnR
   * @param force 调用者已知线上没有本端点的事务（本方向的 CTR、总线复位、挂起、控制
   *        端点的 SETUP）/ The caller knows no transaction of this endpoint is on the
   *        wire (this direction's CTR, bus reset, suspend, a SETUP on the control
   *        endpoint)
   * @note 调用者：ServiceHardware。停稳时清掉期间锁存的 CTR 并报告一次；NAK 还没写进时
   *       重写，仍写不进报 TIMEOUT，之后不再报告。
   *       Caller: ServiceHardware. When quiescent it clears a CTR latched meanwhile and
   *       reports once; if NAK is not written yet it writes it again and reports
   *       TIMEOUT if that fails, after which it reports nothing more.
   */
  void AdvanceStop(bool in_isr, uint16_t frame, bool force);

  /// 同号另一方向的端点，没有时为空 / The endpoint of the other direction of the
  /// number, null if there is none
  FSDevEndpointCore* Partner() const;
  /// 同号另一方向是已配置的等时端点 / The other direction of the number is a
  /// configured isochronous endpoint
  bool PartnerIsochronous() const;

  /// 非等时包长上限计算（等时返回 0）/ Non-ISO packet limit calculation (0 for ISO)
  size_t NonIsoPacketLimit(Endpoint::Direction direction, Endpoint::Type type) const;
  /// 共享硬件类型冲突校验 / Shared hardware type conflict check
  ErrorCode CheckHardwareBase(const Endpoint::Config& cfg) const;
  /// 记录包长、写 EP_TYPE（非等时部分）/ Configure non-isochronous endpoint hardware
  void ConfigureHardwareNonIso(const Endpoint::Config& cfg);
  /// 关闭非等时端点或清理共用的停止/锁存状态 / Close non-isochronous hardware
  void CloseHardwareNonIso();
  /// 启动非等时请求 / Start a non-isochronous request
  ErrorCode StartHardwareNonIso(uint8_t* data, size_t length);
  /// 停止非等时请求，返回状态并通过 actual 输出已传字节数 / Stop a non-isochronous
  /// request, returning ErrorCode and writing actual bytes via actual
  ErrorCode StopHardwareNonIso(size_t& actual);
  /// 非等时 STALL / Stall non-isochronous hardware
  ErrorCode StallHardwareNonIso();
  /// 非等时清除 STALL / Clear stall on non-isochronous hardware
  ErrorCode ClearStallHardwareNonIso();

  Endpoint& ep_;         ///< 所属端点 / Owning endpoint
  FSDevDevice& device_;  ///< 所属设备；构造时固定 / Owning device; fixed

  /// @name 在途请求与共享状态：仅 owner / Request in flight and shared state: owner only
  /// @{
  uint8_t* data_ = nullptr;   ///< 在途请求缓冲区 / Active request buffer
  size_t length_ = 0U;        ///< 在途请求总字节数 / Active request length
  size_t progress_ = 0U;      ///< 已完成字节数 / Completed byte count
  const uint16_t pma_addr_;   ///< PMA 字节偏移；构造时固定 / PMA byte offset; fixed
  const uint16_t pma_size_;   ///< PMA 字节数；构造时固定 / PMA bytes; fixed
  uint16_t stop_frame_ = 0U;  ///< 请求停止时的帧号 / Frame number when stop started
  bool busy_ = false;         ///< 请求在途 / Request in flight
  bool status_held_ = false;  ///< EP0 状态 OUT 等待先确认 / EP0 status OUT held
  bool stopping_ = false;     ///< 正在停止 / Stop in progress
  bool nak_written_ = false;  ///< 停止时已写入 NAK / NAK written for stop
  bool stop_failed_ = false;  ///< 停止写 NAK 失败 / Stop failed to write NAK
  bool iso_ = false;          ///< 当前配置为等时 / Configured as isochronous
  /// @}
};

/**
 * @class FSDevEndpoint
 * @brief 非等时 FSDEV 端点（SingleEndpoint）/ Non-isochronous FSDEV endpoint
 *        (SingleEndpoint)
 *
 * IN：启动时把第一个包拷进 PMA 并置 VALID，每个 CTR_TX（主机已 ACK）推进下一包。OUT：
 * 启动时置 VALID，每个 CTR_RX 把包从 PMA 拷进槽，短包或收满时完成。不支持等时传输
 * （HardwareLimits 返回 max_packet_size=0）；需要等时请构造带 FSDevIso 标记的设备
 * （FSDevIsoEndpoint）。
 * IN: the first packet is copied into the PMA at start and STAT set VALID; every CTR_TX
 * (the host ACKed) advances the next packet. OUT: STAT is set VALID at start; every
 * CTR_RX copies the packet from the PMA into the slot, and a short packet or a full
 * request completes it. Isochronous transfers are rejected (HardwareLimits returns
 * max_packet_size=0); construct the device with FSDevIso for isochronous support
 * (FSDevIsoEndpoint).
 */
class FSDevEndpoint final : public SingleEndpoint
{
 public:
  /**
   * @brief 构造端点 / Construct the endpoint
   * @param device 所属设备 / Owning device
   * @param number 端点号，小于 FSDevPool::MAX_EPS / Endpoint number, below
   *        FSDevPool::MAX_EPS
   * @param direction IN 或 OUT / IN or OUT
   * @param buffer 槽内存 / Slot memory
   * @param pma_addr 本端点缓冲在 PMA 中的字节偏移 / Byte offset of the buffer in the PMA
   * @param pma_size 本端点 PMA 缓冲的字节数 / Size of the PMA buffer in bytes
   * @param slot_count 槽数，0 为核心默认值 / Slot count, 0 for the core default
   * @note 调用者：FSDevPool 的构造函数 / Caller: the constructor of FSDevPool
   */
  FSDevEndpoint(FSDevDevice& device, EPNumber number, Direction direction, RawData buffer,
                uint16_t pma_addr, size_t pma_size, uint8_t slot_count = 0);

  /// 由 FSDevEndpointCore 经 EndpointOps 回调完成 / Completion bridge via EndpointOps
  static void CompleteFromCore(FSDevEndpointCore& core, bool in_isr, size_t actual,
                               ErrorCode result);
  /// 供 EndpointOps 访问核心 / Core accessor for EndpointOps
  FSDevEndpointCore& Core() { return hw_; }

 protected:
  ErrorCode CheckHardware(const Config& cfg) const override;
  void ConfigureHardware(const Config& cfg) override;
  void CloseHardware(bool in_isr) override;
  ErrorCode StartHardware(const HwRequest& request, bool in_isr) override;
  StopOutcome StopHardware(bool in_isr) override;
  ErrorCode StallHardware(bool in_isr) override;
  ErrorCode ClearStallHardware(bool in_isr) override;
  HwLimits HardwareLimits(Direction direction, Type type) const override;

 private:
  friend class FSDevDevice;
  FSDevEndpointCore hw_;
};

/**
 * @class FSDevIsoEndpoint
 * @brief 支持等时双缓冲的 FSDEV 端点（PipelinedEndpoint）/ Isochronous-capable
 *        FSDEV endpoint (PipelinedEndpoint)
 * @note 等时端点（RM0008 p.634–635，CH32 RM p.325）：EP_TYPE=10，硬件固定双缓冲，
 *       缓冲 0 在 ADDRn_TX/COUNTn_TX，缓冲 1 在 ADDRn_RX/COUNTn_RX；OUT 的两个 COUNT 都用
 *       接收块编码（p.650 COUNTn_RX 下的“等时 IN 端点有两个 USB_COUNTn_TX”按笔误读作
 *       OUT）。DTOG 指出下一事务用哪块，每个事务后硬件翻转 DTOG 并置 CTR，STAT 不变。
 *       缓冲 0 用本端点的 PMA，缓冲 1 借同号另一方向的 PMA（两份大小必须相同），因此
 *       同号另一方向不能配置。STAT 只用 00/11：配置时清空两块、DTOG 指向缓冲 0、STAT 置
 *       11；IN 在无请求的缓冲上发零长度包，OUT 无请求时丢包。每请求一包，硬件上最多
 *       两个请求，按提交顺序进缓冲。
 *       Isochronous endpoints (RM0008 p.634-635, CH32 RM p.325): EP_TYPE=10, hardware
 *       double-buffers; buffer 0 at ADDRn_TX/COUNTn_TX, buffer 1 at ADDRn_RX/COUNTn_RX,
 *       both OUT COUNTs use the receive block encoding. DTOG picks the next buffer and
 *       toggles per transaction; STAT stays 11 (or 00). Buffer 0 uses this endpoint's
 *       PMA, buffer 1 borrows the other direction's (same size), so that direction
 *       cannot be configured. IN sends a zero-length packet from an empty buffer; OUT
 *       drops packets without a request. One packet per request, at most two in flight,
 *       in submission order.
 */
class FSDevIsoEndpoint final : public PipelinedEndpoint
{
 public:
  /**
   * @brief 构造支持等时的端点 / Construct an isochronous-capable endpoint
   * @param device 所属设备 / Owning device
   * @param number 端点号，小于 FSDevPool::MAX_EPS / Endpoint number, below
   *        FSDevPool::MAX_EPS
   * @param direction IN 或 OUT / IN or OUT
   * @param buffer 槽内存 / Slot memory
   * @param pma_addr 本端点缓冲在 PMA 中的字节偏移 / Byte offset of the buffer in the PMA
   * @param pma_size 本端点 PMA 缓冲的字节数 / Size of the PMA buffer in bytes
   * @param slot_count 槽数，0 为核心默认值 / Slot count, 0 for the core default
   */
  FSDevIsoEndpoint(FSDevDevice& device, EPNumber number, Direction direction,
                   RawData buffer, uint16_t pma_addr, size_t pma_size,
                   uint8_t slot_count = 0);

  /// 由 FSDevEndpointCore 经 EndpointOps 回调完成 / Completion bridge via EndpointOps
  static void CompleteFromCore(FSDevEndpointCore& core, bool in_isr, size_t actual,
                               ErrorCode result);
  /// HaltController 清理等时环状态 / Halt-time isochronous ring reset
  static void HaltIsoFromCore(FSDevEndpointCore& core);
  /// ServiceHardware 中等时 CTR 处理 / Isochronous CTR handler bridge
  static void IsoOnPacketFromCore(FSDevEndpointCore& core, bool in_isr);
  /// 供 EndpointOps 访问核心 / Core accessor for EndpointOps
  FSDevEndpointCore& Core() { return hw_; }

 protected:
  ErrorCode CheckHardware(const Config& cfg) const override;
  void ConfigureHardware(const Config& cfg) override;
  void CloseHardware(bool in_isr) override;
  ErrorCode StartHardware(const HwRequest& request, bool in_isr) override;
  StopOutcome StopHardware(bool in_isr) override;
  ErrorCode StallHardware(bool in_isr) override;
  ErrorCode ClearStallHardware(bool in_isr) override;
  HwLimits HardwareLimits(Direction direction, Type type) const override;

 private:
  friend class FSDevDevice;

  void IsoEmpty(uint8_t buffer);
  void IsoLoad();
  void IsoOnPacket(bool in_isr);
  StopOutcome IsoStop();
  void IsoWriteStat(uint32_t target);

  FSDevEndpointCore hw_;

  static constexpr uint8_t ISO_REQUESTS = 2U;
  static constexpr int8_t ISO_STOPPED = -2;
  struct IsoRequest
  {
    uint8_t* data = nullptr;
    size_t length = 0;
    int8_t buffer = -1;
  };
  IsoRequest iso_req_[ISO_REQUESTS] = {};
  uint8_t iso_head_ = 0U;
  uint8_t iso_count_ = 0U;
};

/**
 * @class FSDevPool
 * @brief 本控制器的端点池：布 PMA、建端点 / Endpoint pool of this controller: lays out
 *        the PMA and creates the endpoints
 * @note 设备核心构造时要求池里已有 EP0，所以端点在设备核心之前建好；本类作为
 *       FSDevDevice 排在 DeviceCore 之前的基类。不访问硬件。
 *       The device core requires EP0 in the pool at its construction, so the endpoints
 *       are built before it; this class is the base of FSDevDevice placed before
 *       DeviceCore. Does not touch the hardware.
 */
class FSDevPool : public EndpointPool
{
 public:
  /// 硬件的端点号数量 / Number of endpoint numbers of the hardware
  static constexpr uint8_t MAX_EPS = 8;
  static_assert(MAX_EPS <= FSDEV_EP_PARK_ADDR, "the park address is an endpoint number");

  /**
   * @brief 端点配置：槽内存与 PMA 缓冲字节 / Endpoint configuration: slot memory and PMA
   *        bytes
   * @note 等时端点用同号两个方向的 PMA 做双缓冲：本方向的是缓冲 0，另一方向的是缓冲 1，
   *       两项的 pma_size 必须相同；那个方向只出 PMA，不能再配置成端点。
   *       An isochronous endpoint double-buffers in the PMA of both directions of its
   *       number: its own is buffer 0, the other direction's is buffer 1, and both
   *       entries must have the same pma_size; that direction lends its PMA only and
   *       cannot be configured as an endpoint as well.
   */
  struct EPConfig
  {
    RawData buffer;   ///< 槽内存 / Slot memory
    size_t pma_size;  ///< PMA 字节数，MemoryMap::alignment 的倍数 / PMA bytes, a multiple
                      ///< of MemoryMap::alignment
  };

  /// 控制器的地址与 PMA 的形状 / Addresses of the controller and shape of the PMA
  struct MemoryMap
  {
    uintptr_t registers;        ///< 寄存器块基址（EP0R）/ Register block base (EP0R)
    uintptr_t packet_memory;    ///< PMA 基址 / PMA base
    size_t packet_memory_size;  ///< PMA 字节数 / PMA bytes
    /// 经典型 PMA 里每个 16 位数据字占几个 16 位地址（2 或 1）/ How many 16-bit
    /// addresses one 16-bit data word takes in a classic PMA (2 or 1)
    uint8_t word_stride;
    uint8_t alignment;  ///< 缓冲地址与长度的对齐字节数 / Alignment of buffers in bytes
  };

 protected:
  /// 非等时与等时端点池的分派表 / Dispatch table separating non-ISO and ISO pools
  struct EndpointOps
  {
    /// 构造端点并返回其硬件核心 / Create an endpoint and return its core
    FSDevEndpointCore* (*create)(FSDevDevice& device, Endpoint::EPNumber number,
                                 Endpoint::Direction direction, RawData buffer,
                                 uint16_t pma_addr, size_t pma_size, uint8_t slot_count);
    /// 把核心完成通知转发回所属端点 / Forward hardware completion to owning endpoint
    void (*complete)(FSDevEndpointCore& core, bool in_isr, size_t actual,
                     ErrorCode result);
    /// HaltController 时复位等时环状态（非等时可为空）/ Reset ISO ring on halt
    void (*halt_iso)(FSDevEndpointCore& core);
    /// ServiceHardware 中等时 CTR 处理入口（非等时可为空）/ ISO CTR handler
    void (*iso_on_packet)(FSDevEndpointCore& core, bool in_isr);
  };

  /// 非等时端点池分派表（定义在 fsdev.cpp）/ Non-ISO endpoint pool ops
  static const EndpointOps& SingleOps();
  /// 支持等时的端点池分派表（定义在 fsdev_iso.cpp）/ ISO-capable endpoint pool ops
  static const EndpointOps& IsoOps();

  /**
   * @brief 布 PMA 并建全部端点 / Lay out the PMA and create every endpoint
   * @param device 端点所属设备（构造中）/ Device of the endpoints (under construction)
   * @param memory_map PMA 的形状 / Shape of the PMA
   * @param rx_ep_cfgs OUT 端点，第 i 项是 EP i，EP0 必须有；不用的非 0 索引可传
   *        `{{nullptr, 0}, 0}` 跳过 / OUT endpoints, entry i is EP i, EP0 mandatory;
   * unused non-zero indices may pass `{{nullptr, 0}, 0}` to skip
   * @param tx_ep_cfgs IN 端点，规则同上 / IN endpoints, same rules
   * @param pma_limit PMA 可用字节，0 为全部 / Usable PMA bytes, 0 for all
   * @param slot_count 每个端点的槽数，0 为核心默认 / Slots per endpoint, 0 for default
   * @param ops 端点分派表（非等时或等时）/ Endpoint ops table (SingleOps or IsoOps)
   * @note 布局：BTABLE 每端点 8 字节在 0，之后依次是各 OUT、各 IN 缓冲。
   *       Layout: the BTABLE takes 8 bytes per endpoint at 0, followed by every OUT,
   *       then every IN buffer.
   */
  FSDevPool(FSDevDevice& device, const MemoryMap& memory_map,
            const std::initializer_list<EPConfig>& rx_ep_cfgs,
            const std::initializer_list<EPConfig>& tx_ep_cfgs, size_t pma_limit,
            uint8_t slot_count, const EndpointOps& ops);

  /// 按端点号的 IN 端点核心；构造时写 / IN endpoint cores by number; written at
  /// construction
  FSDevEndpointCore* in_[MAX_EPS] = {};
  /// 按端点号的 OUT 端点核心；构造时写 / OUT endpoint cores by number; written at
  /// construction
  FSDevEndpointCore* out_[MAX_EPS] = {};
  /// 当前池的端点分派表 / Endpoint ops table selected at construction
  const EndpointOps& ops_;
  /// 用到的端点号数量；构造时写 / Endpoint numbers in use; written at construction
  uint8_t endpoint_count_ = 1;
};

/**
 * @class FSDevDevice
 * @brief FSDEV 设备：各平台 FSDEV 设备类的基类 / FSDEV device: base of the platforms'
 *        FSDEV device classes
 *
 * 实现设备服务的 ServiceHardware 和设备核心的后端函数；MaskInterrupt、UnmaskInterrupt、
 * PendInterrupt 和 Connect 由平台实现。一个程序只能有一个对象（Dispatch 是静态入口）。
 * Implements the device service's ServiceHardware and the device core's backend
 * functions; MaskInterrupt, UnmaskInterrupt, PendInterrupt and Connect are the
 * platform's. A program has one object only (Dispatch is a static entry).
 *
 * @note ServiceHardware 的顺序：读 ISTR 快照；RESET；CTR 循环（每轮一个端点，最多 8
 *       轮）；按帧号推进未结束的停止；SOF；SUSP；WKUP；噪声位。一个端点先处理 CTR_TX
 *       再处理 CTR_RX，EP0 的 SETUP 只在读到 CTR_TX 已清时交给设备核心，满足 SETUP 顺序
 *       约定。
 *       Order in ServiceHardware: ISTR snapshot; RESET; CTR loop (one endpoint per pass,
 *       at most 8 passes); pending stops advanced by the frame number; SOF; SUSP; WKUP;
 *       noise flags. Per endpoint CTR_TX comes before CTR_RX, and an EP0 SETUP goes to
 *       the device core only when CTR_TX reads clear, which meets the SETUP ordering
 *       contract.
 * @note 未结束的停止靠帧起始中断得到下一轮 ServiceHardware：运行时 SOF 中断一直开着；
 *       总线挂起时关掉，那时停止当场完成。不用毫秒节拍，也不要求 PendInterrupt。
 *       A pending stop gets its next ServiceHardware pass from the start-of-frame
 *       interrupt: it stays enabled while running and is off while the bus is suspended,
 *       when stops complete at once. No millisecond tick is used and PendInterrupt is
 *       not required.
 */
class FSDevDevice : public DeviceService, public FSDevPool, public DeviceCore
{
 public:
  ~FSDevDevice() override;

  /**
   * @brief 中断入口 / Interrupt entry
   * @note 调用者：平台的控制器中断函数；PublishInstance() 之前什么也不做（与 CAN
   *       共用向量时 CAN 中断也会进来）。hw_held_（时钟关闭）期间绝不访问 USB
   *       寄存器：独立中断线先屏蔽（防 F103 关钟中断风暴），再 seq_cst fence，
   *       最后检查并服务待处理软件事件；共享中断线不屏蔽 NVIC，仅运行待处理软件事件。
   *       Caller: the platform's controller interrupt handler; does nothing before
   *       PublishInstance() (a CAN interrupt may arrive on a shared vector). While
   *       hw_held_ (clock gated) never touches USB registers: a dedicated line is
   *       masked first (F103 clock-off IRQ storm), then seq_cst fence, then pending
   *       software work is served; a shared line is never NVIC-masked and serves
   *       software work only.
   */
  static void Dispatch();

 protected:
  /**
   * @brief 构造非等时设备、布 PMA、建端点并登记到设备服务；不访问硬件 / Construct a
   *        non-isochronous device, lay out the PMA, create SingleEndpoint endpoints and
   *        register them with the device service; the hardware is not touched
   * @note 参数见 FSDevPool 和 DeviceCore / Parameters as for FSDevPool and DeviceCore
   */
  FSDevDevice(
      const MemoryMap& memory_map, const std::initializer_list<EPConfig>& rx_ep_cfgs,
      const std::initializer_list<EPConfig>& tx_ep_cfgs,
      DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid, uint16_t bcd,
      const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
      ConstRawData uid = {nullptr, 0}, size_t pma_limit = 0, uint8_t slot_count = 0);

  /**
   * @brief 构造支持等时双缓冲的设备；参数前加 FSDevIso{} 标记 / Construct an
   *        isochronous-capable device; opt in with FSDevIso{}
   * @note 参数见 FSDevPool 和 DeviceCore / Parameters as for FSDevPool and DeviceCore
   */
  FSDevDevice(
      FSDevIso, const MemoryMap& memory_map,
      const std::initializer_list<EPConfig>& rx_ep_cfgs,
      const std::initializer_list<EPConfig>& tx_ep_cfgs,
      DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid, uint16_t bcd,
      const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
      ConstRawData uid = {nullptr, 0}, size_t pma_limit = 0, uint8_t slot_count = 0);

  /**
   * @brief 把控制器置为“已复位、中断源关、未接上拉”，并在未发布时发布 Dispatch 入口
   *        Bring the controller to "reset, interrupt sources off, pull-up off" and
   *        publish the Dispatch entry if not yet published
   * @note 供不走 DetachAtConstruction 的派生类在开钟后完成构造收尾。内部保持态切换由
   *       ResetControllerBaseline 处理，避免在 HoldDetached 关钟前提前暴露实例。
   *       Used by derived constructors that finish clock-on initialization without
   *       DetachAtConstruction. Internal hold transitions call ResetControllerBaseline
   *       so the instance is never exposed before HoldDetached gates the clock.
   */
  void InitController();

  /**
   * @brief 打开 EP0 的快速确认 / Enable the fast acknowledgement of EP0
   * @note 控制器在 EP0 的 CTR_RX 未清前不收新 SETUP，而主机连发控制传输时下一个
   *       SETUP 在状态包后几十微秒就到，等 owner 清除会晚。打开后 Dispatch 在交给 owner
   *       之前先看 EP0：普通包（非 SETUP）拷进影子缓冲并清 CTR_RX，owner 那一轮先处理
   *       影子里的包，顺序不变。
   *       The controller takes no new SETUP while EP0 CTR_RX is set, but back-to-back
   *       control transfers send the next SETUP tens of microseconds after the status
   *       packet. When enabled, Dispatch looks at EP0 before the owner: an ordinary
   *       (non-SETUP) packet is copied to a shadow buffer and CTR_RX cleared; the owner
   *       handles the shadowed packet first in its pass, so the order is unchanged.
   * @note 仅 owner 总在控制器中断里运行的平台（PendInterrupt 返回 true）可打开，使快速
   *       确认与 owner 不会同时碰 EP0R；平台构造时调用。owner 正在运行时到达的包仍要
   *       等该轮结束。
   *       Only for platforms whose owner always runs in the controller interrupt
   *       (PendInterrupt returns true), so the fast ack and the owner never touch EP0R
   *       concurrently; call at platform construction. A packet arriving during an
   *       owner pass still waits for that pass to end.
   */
  void EnableEp0FastAck() { ep0_fast_ack_ = true; }

  /**
   * @brief 打开状态 OUT 的晚放行 / Enable the late release of the status OUT
   * @note 控制读里设备核心在首包数据前就请求接收状态包。打开后该请求照常受理但
   *       STAT_RX 留在 NAK，待 EP0 IN 无包在途（末包数据已完成且 owner 处理完），
   *       Dispatch 在 owner 那一轮之后写 VALID（顺序见 RM0008 p.631、RM0365 p.1019），
   *       避免状态包在 owner 处理“数据发完”期间被收下、其 CTR_RX 挡住下一个 SETUP。
   *       In a control read the status request is accepted early but STAT_RX stays
   *       NAK until no packet is in flight on EP0 IN (last data packet completed and
   *       handled); Dispatch then writes VALID after the owner's pass (RM0008 p.631,
   *       p.1019), so the status packet is never taken mid-pass and its CTR_RX cannot
   *       block the next SETUP.
   * @note 放行后到状态包被收下前，Dispatch 不让 owner 开始新一轮：其他非等时端点的
   *       完成只清 CTR 并记下，帧起始只清标志并计数；状态包（或等时端点完成、SETUP、
   *       总线复位、挂起、唤醒）到达时 owner 才进来并先处理记下的完成。硬件在每包后已
   *       将该端点置 NAK、数据留在 PMA（RM0008 p.630），晚处理不丢包。数到
   *       STATUS_WINDOW_SOFS 个帧起始仍无状态包则恢复正常处理。期间其他上下文发给 owner
   *       的请求一并推迟。
   *       From release until the status packet is taken, completions of other
   *       non-isochronous endpoints are only CTR-cleared and latched, and SOF is only
   *       flag-cleared and counted; the owner enters on the status packet (or an
   *       isochronous endpoint completion, SETUP, bus reset, suspend, wake-up) and
   *       handles the latched completions first. Data stay in the PMA with the endpoint
   *       NAKed (RM0008 p.630), so nothing is lost. After STATUS_WINDOW_SOFS SOFs
   *       without a status packet normal handling resumes. Requests to the owner from
   *       other contexts are postponed meanwhile.
   * @note 数据阶段未结束时提前到的状态包得到 NAK；末包数据的 ACK 在总线上丢失时状态包
   *       持续得到 NAK，直到主机放弃后的下一个 SETUP。
   *       A status packet sent before the data stage ended is NAKed; if the ACK of the
   *       last data packet is lost, it stays NAKed until the next SETUP.
   * @note 平台条件同 EnableEp0FastAck；平台构造时调用。
   *       Same platform condition as EnableEp0FastAck; call at platform construction.
   */
  void EnableEp0LateStatus() { ep0_late_status_ = true; }

  /**
   * @brief 声明 EP0 的 OUT 包可能早于它的请求被收下 / Declare that an OUT packet of EP0
   *        may be taken before its request
   * @note 有的控制器在控制端点上不按 STAT_RX 回 NAK：SETUP 后、接收请求启动前主机发来
   *       的数据包或状态包也被 ACK 并锁存 CTR_RX。打开后，EP0 OUT 请求启动时已锁存的
   *       普通包算作其第一包，由 CTR 处理收下；请求始终未启动则下次中断丢弃。要求同时
   *       打开 EnableEp0FastAck；平台构造时调用。
   *       Some controllers ACK and latch CTR_RX for a packet sent after the SETUP and
   *       before the receive request starts. When enabled, an ordinary packet latched
   *       when an EP0 OUT request starts counts as its first packet and the CTR handling
   *       takes it; if no request starts it is dropped at the next interrupt. Requires
   *       EnableEp0FastAck; call at platform construction.
   */
  void EnableEp0EarlyOut() { ep0_early_out_ = true; }

  /**
   * @brief 控制写期间把 EP0 设为 BULK，并在中断入口先读走 SETUP / Type EP0 BULK
   *        during a control write, and read the SETUP first at the interrupt entry
   * @note 有的控制器（CH32V203）EP0 为 CONTROL 时不按 STAT_RX 回 NAK，会覆盖上一包
   *       或未读走的 SETUP；为 BULK 时按 STAT_RX 回 NAK 但不理会 SETUP（TinyUSB #3648、
   *       #3712）。打开后：
   *       - 中断入口先（CaptureSetup）把未处理 SETUP 读进影子并清 CTR_RX；有数据阶段
   *         的控制写则同一次写把类型设为 BULK。读后 COUNT 非 8 说明 SETUP 被数据包
   *         覆盖，该 SETUP 不交付，传输超时结束，类型写回 CONTROL。
   *       - 控制写的数据包按 BULK 装填并在写 BULK 的同一次写里清 CTR_RX。
   *       - 其余装填、STALL 与控制写外清 EP0 CTR_RX 都同次写回 CONTROL；故等 SETUP
   *         时总是 CONTROL，仅控制写数据阶段中主机的 SETUP 得不到应答（主机中途放弃
   *         时发生，由随后的总线复位恢复）。
   *       控制读后早到的状态包由快速确认或 EnableEp0EarlyOut 接住。要求同时打开
   *       EnableEp0FastAck；平台构造时调用。
   *       Some controllers (CH32V203) do not NAK by STAT_RX while EP0 is typed
   *       CONTROL and overwrite the previous packet or an unread SETUP; typed BULK
   *       they NAK but ignore a SETUP (TinyUSB #3648, #3712). When enabled:
   *       - The interrupt entry (CaptureSetup) first reads an unhandled SETUP into a
   *         shadow and clears CTR_RX; for a control write with a data stage the same
   *         write types EP0 BULK. A COUNT other than 8 afterwards means a data packet
   *         overwrote the SETUP: it is not delivered, the transfer times out and EP0 is
   *         typed CONTROL again.
   *       - Control-write data packets are armed typed BULK, and their CTR_RX is cleared
   *         in the same BULK write.
   *       - Every other arm, STALL, and clearing EP0 CTR_RX outside a control write type
   *         CONTROL again in the same write; so a SETUP is awaited as CONTROL, and only
   *         during a control write's data stage does a host SETUP go unanswered (host
   *         abandoned it; the following bus reset recovers).
   *       An early status packet after a control read is caught by the fast ack or
   *       EnableEp0EarlyOut. Requires EnableEp0FastAck; call at platform construction.
   */
  void EnableEp0BulkGate() { ep0_bulk_gate_ = true; }

  /**
   * @brief 打开 COUNT_RX 锁存 / Enable the COUNT_RX latch
   * @note 有的控制器（CH32V203）在 OUT 包待读（CTR_RX 置位）期间若有 IN 事务被 ACK，
   *       之后被 NAK 的 OUT 数据包会把 COUNTn_RX 写成 0x3FE；PMA 数据不变，长度丢失。
   *       打开后，中断处理端点时先于 IN 完成读下 COUNTn_RX，取包时用该值；CTR_RX 被清
   *       （任何写 0 的 EPnR 写）或总线复位时作废。剩余窗口是 CTR_RX 置位到中断处理
   *       该端点之间。平台构造时调用。
   *       Some controllers (CH32V203) write COUNTn_RX 0x3FE for a NAKed OUT packet if
   *       an IN transaction was ACKed while an earlier OUT packet awaited reading;
   *       the PMA data stays but the length is lost. When enabled, COUNTn_RX is read
   *       when the interrupt handles the endpoint, before its IN completion, and taking
   *       the packet uses it.
   *       Void once CTR_RX is cleared (any EPnR write with it 0) or on bus reset. The
   *       remaining window is from CTR_RX set to the interrupt handling the endpoint.
   *       Call at platform construction.
   */
  void EnableRxCountLatch() { rx_count_latch_ = true; }

  /**
   * @brief 另在中断入口（EP0 的入口处理之后）和 CTR 循环每一轮扫一遍全部非等时 OUT 端点
   *        的计数 / Also sweep the counts of all non-isochronous OUT endpoints at the
   *        interrupt entry (after the EP0 entry steps) and in every pass of the CTR loop
   * @note 要求 EnableRxCountLatch，平台条件同 EnableEp0FastAck（owner 总在控制器中断里
   *       运行，否则与 owner 清 CTR_RX 并发）。缩小 COUNT_RX 被覆盖的窗口但拉长中断；
   *       CH32V203 在 HSI 48 MHz 下 EP0 控制写失败会上升（见 CH32USBDeviceFS 类说明）。
   *       默认关闭，由应用按主频选择。
   *       Requires EnableRxCountLatch and the platform condition of EnableEp0FastAck
   *       (the owner always runs in the controller interrupt). Narrows the COUNT_RX
   *       overwrite window but lengthens the interrupt; failed EP0 control writes rise
   *       on a CH32V203 at HSI 48 MHz (see CH32USBDeviceFS class notes). Off by
   *       default; the application chooses by its clock.
   */
  void EnableRxCountSweep() { rx_count_sweep_ = rx_count_latch_; }

  /**
   * @brief 标记本设备是否与其他外设共用同一个硬件中断线
   *        Marks whether this device shares its hardware interrupt line with another
   *        peripheral.
   *
   * 仅在构造阶段调用一次；共用时不按拔出态屏蔽整条中断线，以免误伤同线外设。
   * Called once during construction; when true, detach hold keeps the interrupt line
   * unmasked so peer peripherals on the same line keep running.
   *
   * @param shared 是否共用中断线 / Whether the interrupt line is shared
   */
  void SetSharedIrq(bool shared) { shared_irq_ = shared; }
  /// 本设备是否与其他外设共用硬件中断线 / Whether this device shares its IRQ line
  bool IsSharedIrq() const { return shared_irq_; }

  /// 接通或断开 D+ 上拉；平台实现 / Connect or disconnect the D+ pull-up; platform
  virtual void Connect(bool on) = 0;

  /// 读偏移处的寄存器，经典型 16 位访问 / Read a register, 16-bit access on classic
  virtual uint32_t ReadRegister(uint32_t offset);
  /// 写偏移处的寄存器 / Write a register
  virtual void WriteRegister(uint32_t offset, uint32_t value);
  /// 写端点 num 发送缓冲地址 / Write endpoint num's transmit buffer address
  virtual void SetTxBuf(uint8_t num, uint16_t addr);
  /// 写端点 num 下一个 IN 包的字节数 / Write the byte count of endpoint num's next IN
  virtual void SetTxCount(uint8_t num, uint16_t bytes);
  /// 写端点 num 接收缓冲地址 / Write endpoint num's receive buffer address
  virtual void SetRxBuf(uint8_t num, uint16_t addr);
  /// 按包长 mps 写端点 num 接收区大小（块编码）/ Write the receive size of endpoint num
  /// for packet size mps (block encoding)
  virtual void SetRxCountEncoded(uint8_t num, uint16_t mps);
  /// 端点 num 收到的字节数 / Bytes endpoint num received
  virtual uint16_t GetRxCount(uint8_t num);
  /**
   * @brief 等时 IN：写缓冲 buffer 下一个包的字节数 / Isochronous IN: write the byte count
   *        of the next packet of buffer `buffer`
   * @note 缓冲 0 是发送位置的 COUNT（COUNTn_TX_0），缓冲 1 是接收位置的 COUNT
   *       （COUNTn_TX_1，只写计数位）。
   *       Buffer 0 is the COUNT of the transmit location (COUNTn_TX_0), buffer 1 the
   *       COUNT of the receive location (COUNTn_TX_1, count bits only).
   */
  virtual void SetIsoTxCount(uint8_t num, uint8_t buffer, uint16_t bytes);
  /**
   * @brief 等时 OUT：按包长 mps 写缓冲 buffer 的接收区大小（块编码）/ Isochronous OUT:
   *        write the receive size of buffer `buffer` for packet size mps (block encoding)
   * @note 缓冲 0 写在发送位置的 COUNT（COUNTn_RX_0），缓冲 1 写在接收位置的 COUNT
   *       （COUNTn_RX_1）。
   *       Buffer 0 goes into the COUNT of the transmit location (COUNTn_RX_0), buffer 1
   *       into that of the receive location (COUNTn_RX_1).
   */
  virtual void SetIsoRxSize(uint8_t num, uint8_t buffer, uint16_t mps);
  /// 等时 OUT：缓冲 buffer 收到的字节数 / Isochronous OUT: bytes buffer `buffer`
  /// received
  virtual uint16_t GetIsoRxCount(uint8_t num, uint8_t buffer);
  /// 把 len 字节拷进 PMA 偏移 addr / Copy len bytes into the PMA at offset addr
  virtual void PmaWrite(uint16_t addr, const uint8_t* src, size_t len);
  /// 从 PMA 偏移 addr 拷出 len 字节 / Copy len bytes out of the PMA at offset addr
  virtual void PmaRead(uint8_t* dst, uint16_t addr, size_t len);
  /// 复位控制器并清全部中断标志 / Reset the controller and clear every interrupt flag
  virtual void InitRegs();
  /// 进入挂起 / Enter suspend
  virtual void SuspendRegs();
  /// 挂起标志清除后的动作，经典型没有 / Step after the suspend flag is cleared; none on
  /// classic
  virtual void SuspendClocked();
  /// 离开挂起 / Leave suspend
  virtual void ResumeRegs();
  /**
   * @brief 断开期间平台把 D+ 拉低 / The platform holds D+ low while detached
   * @note 调用者：HaltController（经 HaltAndHold），在 Connect(false) 和
   *       ResetControllerBaseline() 之后，控制器中断源已关（独立中断线已预先屏蔽）。
   *       返回 true 表示平台动了控制器（如关时钟）：StartController 在 ReleaseDetached
   *       之后会重新运行 ResetControllerBaseline()，其间不可访问控制器寄存器。
   *       默认什么也不做。
   *       Caller: HaltController (via HaltAndHold), after Connect(false) and
   *       ResetControllerBaseline(), interrupt sources off (a dedicated IRQ line
   *       already masked). Returns true when the platform touched the controller (e.g.
   *       gated its clock): StartController then reruns ResetControllerBaseline() after
   *       ReleaseDetached, and registers must not be accessed in between.
   *       Default: nothing.
   */
  virtual bool HoldDetached() { return false; }
  /**
   * @brief 断开时间到，平台放开 D+ / The detach time is over, the platform releases D+
   * @note 调用者：owner 的 StartController，在断开时间已过、接上拉之前，仅在 HoldDetached
   *       返回 true 之后。默认什么也不做。
   *       Caller: owner's StartController, after the detach time and before connecting
   *       the pull-up, only after HoldDetached returned true. Does nothing by default.
   */
  virtual void ReleaseDetached() {}
  /**
   * @brief 构造时屏蔽独立线、断开并保持、发布 Dispatch 入口，再启动最短断开计时
   *        Mask dedicated line, halt/hold, publish Dispatch entry, then arm detach timer
   */
  void DetachAtConstruction();

  /**
   * @brief 在派生类构造全部完成（含优先级对齐与 DetachAtConstruction）后发布
   *        Dispatch 入口
   *        Publish this instance as Dispatch()'s entry after derived initialization
   */
  void PublishInstance();

  /**
   * @brief 在软件挂起独立中断线后，若 hw_held_ 为真则打开中断线以唤醒 owner
   *        Unmask a dedicated held line after pending it so the owner wakes
   */
  void WakeHeldOnPend();

  /// 处理硬件事件，见类说明 / Handle hardware events, see the class notes
  void ServiceHardware(bool in_isr) override;
  /// 状态 IN 完成后写 DADDR / Write DADDR once the status IN has completed
  void SetAddress(uint8_t address, AddressStage stage) override;
  /// 仅 owner：必要时恢复时钟并重新初始化，打开中断源并接上拉 / Owner only: release
  /// hold if active, re-init, enable interrupts and connect pull-up
  void StartController(bool in_isr) override;
  /// 仅 owner：断开上拉、复位 EPnR、按需 HoldDetached() 并启动最短断开计时 / Owner
  /// only: disconnect, reset EPnR, optionally hold detached, and arm detach timer
  HaltResult HaltController(bool in_isr) override;
  /// 仅 owner：最短断开时间是否已满足 / Owner only: whether minimum detach elapsed
  bool CanAttach() const override { return detach_.Elapsed(); }

  /// 读 EPnR / Read EPnR
  uint32_t ReadEp(uint8_t num) { return ReadRegister(static_cast<uint32_t>(num) * 4U); }
  /// 写 EPnR / Write EPnR
  void WriteEp(uint8_t num, uint32_t value, bool keep_rx_count = false)
  {
    WriteRegister(static_cast<uint32_t>(num) * 4U, value);
    if ((value & FSDEV_EP_CTR_RX) == 0U && !keep_rx_count)
    {
      // CTR_RX 写 0 即清：锁存的计数作废；HoldStatusWindow 延迟交付时保留。
      // CTR_RX written 0 clears it: the latched count is void unless kept for
      // HoldStatusWindow deferred delivery.
      rx_counts_valid_ = static_cast<uint16_t>(rx_counts_valid_ & ~(1U << num));
    }
  }
  /// 读 CNTR / Read CNTR
  uint16_t ReadCntr() { return static_cast<uint16_t>(ReadRegister(FSDEV_REG_CNTR)); }
  /// 写 CNTR / Write CNTR
  void WriteCntr(uint16_t value) { WriteRegister(FSDEV_REG_CNTR, value); }
  /// 读 ISTR / Read ISTR
  uint16_t ReadIstr() { return static_cast<uint16_t>(ReadRegister(FSDEV_REG_ISTR)); }
  /// 清给出的 ISTR 标志（写 0），其余写 1 保持 / Clear the given ISTR flags (write 0),
  /// keep the others (write 1)
  void ClearIstr(uint16_t flags)
  {
    WriteRegister(FSDEV_REG_ISTR, ~static_cast<uint32_t>(flags));
  }
  /// 写 DADDR / Write DADDR
  void WriteDaddr(uint16_t value) { WriteRegister(FSDEV_REG_DADDR, value); }
  /// 清发送方向 CTR，保持接收方向 / Clear the transmit CTR, keep the receive one
  void ClearCtrTx(uint8_t num);
  /// 清接收方向 CTR，保持发送方向 / Clear the receive CTR, keep the transmit one
  void ClearCtrRx(uint8_t num, bool keep_rx_count = false);

  /// 控制器地址与 PMA 形状；构造时固定 / Controller addresses and PMA shape; fixed
  const MemoryMap memory_map_;
  /// EPnR 里接收、发送方向的错误位；经典型为 0 / Error bits of EPnR; 0 on classic
  uint32_t ep_err_rx_ = 0U;
  uint32_t ep_err_tx_ = 0U;  ///< 见 ep_err_rx_ / See ep_err_rx_
  /// 写 EPnR 时写 1 保持的位；变体在 InitController 之前改写 / Bits a write to EPnR keeps
  /// by writing 1; a variant sets it before InitController
  uint32_t ep_keep_mask_ = FSDEV_EP_KEEP_MASK;

 private:
  friend class FSDevEndpointCore;
  friend class FSDevEndpoint;
  friend class FSDevIsoEndpoint;

  FSDevDevice(
      const MemoryMap& memory_map, const std::initializer_list<EPConfig>& rx_ep_cfgs,
      const std::initializer_list<EPConfig>& tx_ep_cfgs,
      DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid, uint16_t bcd,
      const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
      ConstRawData uid, size_t pma_limit, uint8_t slot_count, const EndpointOps& ops);

  void CompleteEndpoint(FSDevEndpointCore& core, bool in_isr, size_t actual,
                        ErrorCode result);

  static constexpr uint32_t HOLD_ACTIVE = 1U;
  static constexpr uint32_t HOLD_ENTERING = 2U;
  static constexpr uint32_t HOLD_WAKE_PENDED = 4U;
  /// 硬件是否处于（或正在进入）HoldDetached 关钟保持 / Whether HoldDetached() clock-off
  /// hold is active or being entered
  bool IsHardwareHeld() const { return hw_held_.load(std::memory_order_acquire) != 0U; }
  /// 断开至少保持这么久主机才看得见（毫秒，节拍计数）/ Time a detach must last for the
  /// host to see it (ms, counted in ticks)
  static constexpr uint32_t DETACH_MS = 5U;
  /// 最短断开计时器（纯时间门控，到期发布 LIFECYCLE_EVENT）/ Pure minimum-detach timer
  DetachTimer detach_{*this, DETACH_MS};
  /// 复位寄存器与 BTABLE 基线，不发布实例 / Reset register and BTABLE baseline without
  /// publishing self_
  void ResetControllerBaseline();
  /// 断开并停稳控制器，若需要则进入 hw_held_（不启动计时器）/ Halt and optionally hold
  /// detached without arming detach_
  void HaltAndHold();
  /// 平台 HoldDetached() 返回 true 后置位，期间禁止访问 USB 寄存器 / True while
  /// HoldDetached() keeps the USB clock gated; blocks all USB MMIO
  std::atomic<uint32_t> hw_held_{0U};
  /// CTR 循环，最多 8 轮 / CTR loop, at most 8 passes
  void HandleCtr(bool in_isr);
  /// 处理端点 num 的 CTR_TX、CTR_RX / Handle CTR_TX and CTR_RX of endpoint num
  void HandleEp(bool in_isr, uint8_t num);
  /// COUNT_RX 锁存：epr 里 CTR_RX 置位、还没锁存时读下端点 num 的 COUNTn_RX / COUNT_RX
  /// latch: read COUNTn_RX of endpoint num when epr has CTR_RX set and none is latched
  void LatchRxCount(uint8_t num, uint32_t epr);
  /// EnableRxCountSweep：扫一遍非等时 OUT 端点 / EnableRxCountSweep: a sweep of the
  /// non-isochronous OUT endpoints
  void LatchRxCounts();
  /// 取包用的计数：锁存的值（用后作废），没有则现读 / The count for taking a packet: the
  /// latched value (void after use), else read now
  uint16_t TakeRxCount(uint8_t num);
  /// 处理端点 num 的 CTR_TX / Handle CTR_TX of endpoint num
  void HandleCtrTx(bool in_isr, uint8_t num);
  /// 处理端点 num 的 CTR_RX（不是 SETUP）/ Handle CTR_RX of endpoint num (no SETUP)
  void HandleCtrRx(bool in_isr, uint8_t num);
  /**
   * @brief 快速确认：EP0 的普通包拷进影子缓冲并清 CTR_RX / Fast acknowledgement: copy
   *        an ordinary EP0 packet to the shadow and clear CTR_RX
   * @note 在 Dispatch 里、owner 之前调用。
   *       Called in Dispatch, before the owner.
   */
  void FastAckEp0();
  /// BULK 闸：中断入口第一件事把未处理的 SETUP 读进影子，见 EnableEp0BulkGate / BULK
  /// gate: an unhandled SETUP is read into the shadow first thing at the interrupt entry,
  /// see EnableEp0BulkGate
  void CaptureSetup();
  /// owner 交付影子里的 SETUP / The owner hands over the SETUP in the shadow
  void ServiceSetupShadow(bool in_isr);
  /// owner 处理影子里的包：先处理 EP0 已锁存的 CTR_TX，再交付这个包 / The owner
  /// handles the packet in the shadow: a latched CTR_TX of EP0 first, then the packet
  void ServiceEp0Shadow(bool in_isr);
  /**
   * @brief 放行被留住的状态 OUT / Release the held status OUT
   * @note 调用者：Dispatch，在 owner 那一轮之后。EP0 IN 上还有包在途就不动；否则把
   *       STAT_RX 写成 VALID，写不进就留到下一次中断再写。不报告任何结果。
   *       Caller: Dispatch, after the owner's pass. Nothing happens while a packet is in
   *       flight on EP0 IN; otherwise STAT_RX is written VALID, and a write that does
   *       not take is repeated at the next interrupt. Nothing is reported.
   */
  void ReleaseEp0Status();
  /**
   * @brief 等状态包期间的中断入口 / Interrupt entry while the status packet is awaited
   * @return true：这次只有其他端点的完成和帧起始，已记下，owner 不进来；false：等待已结
   *         束，owner 照常进来 / true: only completions of other endpoints and starts of
   *         frame were pending and are latched, the owner stays out; false: the wait is
   *         over and the owner comes in as usual
   * @note 调用者：Dispatch，在快速确认之后、owner 之前。等时端点的 CTR 不记下：它结束
   *       等待，owner 照常进来（双缓冲只容得下一帧的延迟）。
   *       Caller: Dispatch, after the fast acknowledgement and before the owner. The
   *       CTR of an isochronous endpoint is not latched: it ends the wait and the owner
   *       comes in as usual (the double buffer tolerates one frame of delay only).
   */
  bool HoldStatusWindow();
  /// owner 处理等状态包期间记下的完成 / The owner handles the completions latched
  /// while the status packet was awaited
  void ServiceLatched(bool in_isr);
  /// 等状态包最多数这么多个帧起始 / Starts of frame counted at most while the status
  /// packet is awaited
  static constexpr uint8_t STATUS_WINDOW_SOFS = 4U;

  /// 快速确认已打开；平台构造时写 / Fast acknowledgement enabled; set at the
  /// platform's construction
  bool ep0_fast_ack_ = false;
  /// 状态 OUT 的晚放行已打开；平台构造时写 / Late release of the status OUT enabled;
  /// set at the platform's construction
  bool ep0_late_status_ = false;
  /// EP0 的 OUT 包可能早于请求被收下；平台构造时写 / An OUT packet of EP0 may be taken
  /// before its request; set at the platform's construction
  bool ep0_early_out_ = false;
  /// EnableEp0BulkGate / EnableEp0BulkGate
  bool ep0_bulk_gate_ = false;
  /// 当前控制传输是有数据阶段的控制写（BULK 闸用）/ The current control transfer is a
  /// control write with a data stage (for the BULK gate)
  bool ep0_out_data_ = false;
  /**
   * @brief 状态 OUT 已放行、状态包还没到 / The status OUT is released and the status
   *        packet not yet taken
   * @note ReleaseEp0Status 置位，HoldStatusWindow 清零。owner 只经 Dispatch 进来，而
   *       Dispatch 在它为真时先调 HoldStatusWindow，所以 owner 运行期间它总是假，记下的完
   *       成也已在那一轮的 ServiceHardware 开头处理掉。
   *       Set by ReleaseEp0Status, cleared by HoldStatusWindow. The owner comes in
   *       through Dispatch only, and Dispatch calls HoldStatusWindow first while this is
   *       true, so it is always false while the owner runs, and the latched completions
   *       were handled at the start of that pass's ServiceHardware.
   */
  bool status_window_ = false;
  /// 这次等待里已数到的帧起始 / Starts of frame counted in this wait
  uint8_t window_sofs_ = 0U;
  /// 等待期间清掉过帧起始标志，owner 还没有报告 / A start-of-frame flag was cleared
  /// during the wait and the owner has not reported it yet
  bool sof_latched_ = false;
  /// 等待期间记下的完成：位 n 是端点 n 的 OUT，位 8+n 是端点 n 的 IN / Completions
  /// latched during the wait: bit n is OUT of endpoint n, bit 8+n is IN of endpoint n
  uint16_t latched_ = 0U;
  /// EnableRxCountLatch / EnableRxCountLatch
  bool rx_count_latch_ = false;
  /// EnableRxCountSweep / EnableRxCountSweep
  bool rx_count_sweep_ = false;
  /// 是否与其他外设共用硬件中断线 / Whether the hardware IRQ line is shared with another
  /// peripheral
  bool shared_irq_ = false;
  /// 锁存的 COUNTn_RX 计数；位 n 表示端点 n 的有效 / Latched COUNTn_RX counts; bit n
  /// marks endpoint n's as valid
  uint16_t rx_counts_[MAX_EPS] = {};
  uint16_t rx_counts_valid_ = 0U;
  /// 影子里有一个包等 owner 处理；FastAckEp0 置位，owner 清零 / A packet in the shadow
  /// awaits the owner; set by FastAckEp0, cleared by the owner
  bool ep0_shadow_pending_ = false;
  /// 影子里那个包的 COUNT_RX / COUNT_RX of the packet in the shadow
  uint16_t ep0_shadow_count_ = 0;
  /// EP0 OUT 包的影子缓冲 / Shadow buffer of an EP0 OUT packet
  uint8_t ep0_shadow_[64] = {};
  /// 影子里有一个 SETUP 等 owner 交付（BULK 闸）/ A SETUP in the shadow awaits the owner
  /// (BULK gate)
  bool setup_shadow_pending_ = false;
  /// SETUP 的影子 / Shadow of the SETUP
  uint8_t setup_shadow_[8] = {};
  /// 当前帧号 / The current frame number
  uint16_t FrameNumber()
  {
    return static_cast<uint16_t>(ReadRegister(FSDEV_REG_FNR) & 0x07FFU);
  }
  /**
   * @brief 推进所有未结束的停止 / Advance every pending stop
   * @param force 总线上没有事务（总线复位、挂起）/ No transaction is on the bus (bus
   *        reset, suspend)
   * @note 先读帧号再读各 EPnR：帧号变了之后读到的 EPnR 里，写 NAK 时在线上的那个事务
   *       的 CTR 已经锁存。
   *       The frame number is read before any EPnR: an EPnR read after the frame number
   *       changed already holds the CTR of the transaction that was on the wire at the
   *       NAK.
   */
  void AdvanceStops(bool in_isr, bool force);

  /// 停止未结束的端点数；仅 owner / Endpoints whose stop is pending; owner only
  uint8_t pending_stops_ = 0;
  /// 总线已挂起（SUSP 之后，WKUP 或 RESET 之前）；仅 owner / The bus is suspended (after
  /// SUSP, before WKUP or RESET); owner only
  bool suspended_ = false;
  /// 本次挂起里被判为噪声的唤醒次数；仅 owner / Wake-ups of this suspend that were
  /// taken for noise; owner only
  uint8_t noise_wakeups_ = 0;
  /// 一次挂起里最多把这么多次唤醒判为噪声 / Wake-ups of one suspend taken for noise at
  /// most
  static constexpr uint8_t MAX_NOISE_WAKEUPS = 2U;
  /// 经典型 BTABLE 字段（0 ADDR_TX，1 COUNT_TX，2 ADDR_RX，3 COUNT_RX）/ Classic BTABLE
  /// field (0 ADDR_TX, 1 COUNT_TX, 2 ADDR_RX, 3 COUNT_RX)
  volatile uint16_t* BtField(uint8_t num, unsigned field) const;

  /// 唯一实例，Dispatch 的入口 / The single instance, entry of Dispatch
  static inline std::atomic<FSDevDevice*> self_{nullptr};
};

}  // namespace LibXR::USB
