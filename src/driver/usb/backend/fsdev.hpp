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
 * 硬件每个端点每个方向只有一个 PMA 包缓冲，CPU 在槽与 PMA 之间逐包拷贝；硬件从不读写
 * 槽内存。寄存器只在设备服务的 owner 中访问（ServiceHardware 和端点的后端函数），例外
 * 只有 Dispatch 里、owner 之外的几步：EP0 的快速确认，状态 OUT 的晚放行，以及等状态包
 * 期间把其他端点的完成先记下（见 FSDevDevice::EnableEp0FastAck、EnableEp0LateStatus）。
 * 本后端不进临界区，也不关全部中断。非等时端点（FSDevEndpoint，继承
 * SingleEndpoint）硬件每次只挂一个请求；等时端点（FSDevIsoEndpoint，继承
 * PipelinedEndpoint，由 FSDevIso 标签启用）用同号两个方向的 PMA 做双缓冲，见
 * FSDevEndpointCore 与 FSDevIsoEndpoint 的类说明。
 * The hardware has one PMA packet buffer per endpoint and direction, and the CPU copies
 * packet by packet between the slot and the PMA; the hardware never touches slot
 * memory. Registers are accessed only in the device service's owner (ServiceHardware
 * and the endpoints' backend functions). The only exceptions are steps of Dispatch
 * outside the owner: the fast acknowledgement of EP0, the late release of the status
 * OUT, and latching the other endpoints' completions while the status packet is awaited
 * (see FSDevDevice::EnableEp0FastAck and EnableEp0LateStatus). This backend takes no
 * critical section and never disables all interrupts. By default (FSDevEndpoint, deriving
 * from SingleEndpoint) endpoints hold one request on the hardware at a time; with the
 * FSDevIso opt-in tag (FSDevIsoEndpoint, deriving from PipelinedEndpoint), an isochronous
 * endpoint uses the PMA of both directions of its number as a double buffer, see the
 * class notes of FSDevEndpointCore and FSDevIsoEndpoint.
 *
 * 平台的设备类派生 FSDevDevice：构造时给出寄存器块和 PMA 的地址，打开时钟后调用
 * InitController；实现 Connect、MaskInterrupt、UnmaskInterrupt，可选
 * PendInterrupt；在控制器中断里调用 Dispatch。寄存器布局不同的变体（32 位寄存器的
 * DRD）覆盖对应的虚函数。
 * The platform's device class derives from FSDevDevice: it gives the addresses of the
 * register block and the PMA at construction and calls InitController after enabling
 * the clocks; it implements Connect, MaskInterrupt, UnmaskInterrupt and optionally
 * PendInterrupt, and calls Dispatch from the controller interrupt. A variant with another
 * register layout (DRD with 32-bit registers) overrides the corresponding virtuals.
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
 * @note 等时端点（RM0008 p.634–635，CH32 RM p.325）。EP_TYPE 为 10，硬件固定双缓冲：
 *       缓冲 0 在 BTABLE 的发送位置（ADDRn_TX/COUNTn_TX），缓冲 1 在接收位置
 *       （ADDRn_RX/COUNTn_RX）；OUT 的两个 COUNT 都用接收的块编码（p.650 写在
 *       COUNTn_RX 下的“等时 IN 端点有两个 USB_COUNTn_TX”按笔误读作 OUT）。本方向的
 *       DTOG 指出硬件下一次事务用哪一块，每个事务结束硬件翻转 DTOG 并置本方向 CTR，
 *       STAT 不变。缓冲 0 用本端点自己的 PMA，缓冲 1 借用同号另一方向的 PMA，两份
 *       大小必须相同；所以等时端点占用整个 EPnR，同号另一方向不能配置。
 *       STAT 只用 00（禁用）和 11（有效）。配置时两块都清空、DTOG 指向缓冲 0、STAT
 *       置 11，此后一直有效：IN 在没有请求的那块上发零长度包，从不重发旧数据；OUT
 *       收到包而没有请求时丢弃。每个请求一个包，硬件上最多两个请求（一块缓冲一个），
 *       按提交顺序进缓冲。
 *       Isochronous endpoints (RM0008 p.634-635, CH32 RM p.325). EP_TYPE is 10 and the
 *       hardware always double-buffers: buffer 0 at ADDRn_TX/COUNTn_TX, buffer 1 at
 *       ADDRn_RX/COUNTn_RX; both COUNTs of OUT use the receive block encoding. DTOG picks
 *       the next buffer and toggles per transaction while STAT stays 11 (or 00 disabled).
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
   * @brief 打开 CTR、RESET、SUSP、WKUP、SOF 中断，最后接上拉 / Enable the CTR, RESET,
   *        SUSP, WKUP and SOF interrupts, then connect the pull-up
   * @note 调用者：应用，任何线程（in_owner = false），或由 SettleStopBusy() 在 owner 内
   *       补调（in_owner = true），见 DeviceCore::StartController。 / Caller: the
   *       application, any thread (in_owner = false), or SettleStopBusy() inside the
   *       owner (in_owner = true); see DeviceCore::StartController.
   * @note 不等待。detach_.WantAttach 为 true（断开时间已过）且未已完成接通、未在保持等待
   *       时就地 AttachAgain；为 false 时什么也不做，到点后 Dispatch 做 AttachAgain。
   *       Never waits. When detach_.WantAttach is true (the detach time has passed) and
   *       not already attached or holding, it runs AttachAgain in place; when false it
   *       does nothing more, and Dispatch runs AttachAgain once the time has passed.
   */
  void StartController(bool in_isr, bool in_owner) override;

  /**
   * @brief 断开总线并让控制器静止 / Detach from the bus and make the controller
   *        quiescent
   * @note 仅 owner，处理 Stop 的请求时调用，见 DeviceCore::StopController。与
   *       ResetController 的前半相同，只是不再接上总线，并关掉控制器的中断源。
   *       Owner only, called when the Stop request is served, see
   *       DeviceCore::StopController. The same as the first half of ResetController,
   *       except that the bus is not attached again and the controller's interrupt
   *       sources are switched off.
   */
  void StopController(bool in_isr) override;

  /**
   * @brief 中断入口 / Interrupt entry
   * @note 调用者：平台的控制器中断函数。InitController 之前什么也不做（共享 CAN 向量时
   *       CAN 中断也会进来）。
   *       Caller: the platform's controller interrupt handler. Does nothing before
   *       InitController (with a vector shared with CAN, CAN interrupts come here too).
   * @note D+ 拉住期间（detach_held_）若尚未到接上时刻只按需屏蔽非共享中断线；已到
   *       接上时刻（detach_.AttachDue()）则直接转交 owner，由 ServiceHardware 在持锁后
   *       调用 AttachAgain 完成恢复，防止高优先级共享中断重入抢占在接通期间访问已关闭
   *       的时钟或覆盖控制寄存器。
   *       While D+ is held (detach_held_) and no attach is due yet, it masks only
   *       dedicated IRQ lines so peer peripherals on shared vectors keep running; once
   *       detach_.AttachDue() is set, Dispatch enters OnControllerInterrupt() so
   *       ServiceHardware runs AttachAgain inside the owner before reading ISTR,
   *       preventing nested shared-IRQ preemption from racing with clock gating or
   *       FinishDetach().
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
   * @brief 把控制器置为“已复位、中断源关、未接上拉” / Bring the controller to "reset,
   *        interrupt sources off, pull-up off"
   * @note 调用者：平台构造函数在打开时钟后一次；ResetController。
   *       Callers: the platform constructor once after enabling the clocks;
   *       ResetController.
   */
  void InitController();

  /**
   * @brief 打开 EP0 的快速确认 / Enable the fast acknowledgement of EP0
   * @note 本控制器在 EP0 的 CTR_RX 没清之前不收新的 SETUP；主机把控制传输排着队发时，
   *       下一个 SETUP 在状态包之后几十微秒就到，等 owner 来清就晚了（STM32F302 实测：
   *       空闲时进中断到清除 23~40 µs，紧跟控制读之后的传输失败 0.02%~0.7%）。打开后，
   *       Dispatch 在把事件交给 owner 之前先看 EP0：收到的是普通包（不是 SETUP）就把它
   *       拷进一块影子缓冲、清 CTR_RX；owner 那一轮先处理影子里的包，顺序不变。
   *       This controller takes no new SETUP while CTR_RX of EP0 is set; a host that
   *       queues control transfers sends the next SETUP some tens of microseconds after
   *       the status packet, too early for the owner to have cleared it (measured on an
   *       STM32F302: 23 to 40 us from interrupt entry to the clear when idle, 0.02 to
   *       0.7 % of the transfers following a control read failing). When enabled,
   *       Dispatch looks at EP0 before handing the events to the owner: an ordinary
   *       packet (no SETUP) is copied to a shadow buffer and CTR_RX cleared; the owner
   *       handles the packet in the shadow first in its pass, so the order is unchanged.
   * @note 只有 owner 总在控制器中断里运行的平台（PendInterrupt 返回 true）可以打开：
   *       那时快速确认和 owner 在同一个中断里先后执行，不会同时碰 EP0R。平台构造时
   *       调用。owner 正在跑一轮时来的包仍要等这一轮结束，快速确认缩短不了那一段。
   *       Only a platform whose owner always runs in the controller interrupt
   *       (PendInterrupt returns true) may enable it: the fast acknowledgement and the
   *       owner then run one after the other in the same interrupt and never touch EP0R
   *       at the same time. Called at the platform's construction. A packet arriving
   *       while an owner pass is running still waits for the end of that pass; the fast
   *       acknowledgement cannot shorten that part.
   */
  void EnableEp0FastAck() { ep0_fast_ack_ = true; }

  /**
   * @brief 打开状态 OUT 的晚放行 / Enable the late release of the status OUT
   * @note 控制读里设备核心在第一包数据之前就请求接收状态包。打开后，这个请求照常受理，
   *       但 STAT_RX 留在 NAK；等 EP0 IN 上没有包在途（最后一包数据已完成，owner 也已
   *       处理完），Dispatch 在 owner 那一轮之后才写 VALID。这是手册规定的顺序（RM0008
   *       p.631、RM0365 p.1019）：放行最后一个数据阶段时相反方向保持 NAK，控制操作完成
   *       后再改成 VALID。状态包因此不会在 owner 处理“数据发完”的那一轮中间被收下，
   *       它的 CTR_RX 不会留到那一轮结束而挡住主机的下一个 SETUP。
   *       In a control read the device core requests the status packet before the first
   *       data packet. When enabled, the request is accepted as usual but STAT_RX stays
   *       NAK; once no packet is in flight on EP0 IN (the last data packet completed and
   *       the owner handled it), Dispatch writes VALID after the owner's pass. This is
   *       the order the manual prescribes (RM0008 p.631, RM0365 p.1019): while the last
   *       data stage is enabled the opposite direction stays NAK, and it becomes VALID
   *       when the control operation has completed. The status packet is therefore never
   *       taken in the middle of the pass that handles the sent data, and its CTR_RX
   *       does not stay until the end of that pass, blocking the host's next SETUP.
   * @note 放行之后到状态包被收下之前，Dispatch 不让 owner 开始新的一轮：其他端点的完成
   *       只清 CTR、记下，帧起始只清标志、计数；状态包（或 SETUP、总线复位、挂起、唤醒）
   *       一到，owner 才进来，先处理记下的完成。硬件在每个包之后已把那个端点置 NAK，数据
   *       留在 PMA 里（RM0008 p.630），所以晚处理不丢包。这样状态包到达时控制器中断里
   *       没有长的一轮在跑，它的 CTR_RX 由下一次中断入口清掉。主机迟迟不发状态包时，数到
   *       STATUS_WINDOW_SOFS 个帧起始就恢复正常处理。这段时间里其他上下文发给 owner 的
   *       请求也一并推迟。
   *       Between the release and the taking of the status packet Dispatch keeps the
   *       owner from starting a pass: completions of other endpoints only have their CTR
   *       cleared and are latched, a start of frame only has its flag cleared and is
   *       counted; when the status packet (or a SETUP, a bus reset, a suspend, a wake-up)
   *       arrives the owner comes in and handles the latched completions first. The
   *       hardware has set such an endpoint to NAK after its packet and the data stay in
   *       the PMA (RM0008 p.630), so handling them later loses nothing. No long pass is
   *       then running in the controller interrupt when the status packet arrives, and
   *       the next interrupt entry clears its CTR_RX. If the host does not send the
   *       status packet, normal handling resumes after STATUS_WINDOW_SOFS starts of
   *       frame. Requests other contexts make to the owner are postponed for the same
   *       time.
   * @note 数据阶段还没结束时主机提前发来的状态包得到 NAK。最后一包数据的 ACK 在总线上
   *       丢失时，设备看不到“数据发完”，状态包一直得到 NAK，到主机放弃后的下一个 SETUP
   *       为止。
   *       A status packet the host sends before the data stage ended is answered NAK.
   *       When the ACK of the last data packet is lost on the bus, the device never sees
   *       the data as sent and the status packet is answered NAK until the next SETUP
   *       after the host gave up.
   * @note 平台条件与 EnableEp0FastAck 相同：owner 总在控制器中断里运行，放行和 owner 在
   *       同一个中断里先后执行。平台构造时调用。
   *       The platform condition is that of EnableEp0FastAck: the owner always runs in
   *       the controller interrupt, so the release and the owner run one after the other
   *       in the same interrupt. Called at the platform's construction.
   */
  void EnableEp0LateStatus() { ep0_late_status_ = true; }

  /**
   * @brief 声明 EP0 的 OUT 包可能早于它的请求被收下 / Declare that an OUT packet of EP0
   *        may be taken before its request
   * @note 有的控制器在控制端点上不按 STAT_RX 回 NAK：SETUP 之后、接收请求启动之前主机
   *       发来的数据包或状态包也被 ACK，并锁存 CTR_RX。打开后，EP0 OUT 的请求启动时已
   *       锁存的普通包算作它的第一包：不清掉，由 CTR 处理收下。请求一直没有启动时，这个
   *       包在下一次中断里被丢弃（主机已收到 ACK）。要求同时打开 EnableEp0FastAck。平台
   *       构造时调用。
   *       Some controllers do not answer NAK from STAT_RX on a control endpoint: a data
   *       or status packet the host sends after the SETUP and before the receive request
   *       starts is ACKed too and latches CTR_RX. When enabled, an ordinary packet
   *       latched when a request of EP0 OUT starts counts as its first packet: it is not
   *       cleared and the CTR handling takes it. If no request starts, the packet is
   *       dropped in the next interrupt (the host has seen the ACK). Requires
   *       EnableEp0FastAck as well. Called at the platform's construction.
   */
  void EnableEp0EarlyOut() { ep0_early_out_ = true; }

  /**
   * @brief 控制写期间把 EP0 的类型写成 BULK，并在中断入口先读走 SETUP / Type EP0 BULK
   *        during a control write, and read the SETUP first thing at the interrupt entry
   * @note 有的控制器（CH32V203 实测）在 EP0 为 CONTROL 类型时收下并 ACK 主机的每个 OUT
   *       数据包：STAT_RX 是 NAK 也收，上一包的 CTR_RX 还没清也收（上一包被覆盖），还没
   *       读走的 SETUP 也被覆盖。类型为 BULK 时它按 STAT_RX 回 NAK，但也不理会 SETUP
   *       （TinyUSB #3648、#3712）。打开后：
   *       - 中断入口第一件事（CaptureSetup）：未处理的 SETUP 读进影子，清 CTR_RX；是有
   *         数据阶段的控制写时，同一次写把类型写成 BULK。读完再看 COUNT：不是 8 说明一个
   *         数据包覆盖了 SETUP、或在读与清之间到达，这个 SETUP 不交付，传输以超时结束，
   *         类型写回 CONTROL。
   *       - 控制写的数据包按 BULK 装填（VALID 与 BULK 同一次写），每包的 CTR_RX 也在写
   *         BULK 的同一次写里清：整个数据阶段控制器都按 STAT_RX 回 NAK。
   *       - 其余装填（数据 IN、状态 IN、状态 OUT）和 STALL 在同一次写里把类型写回
   *         CONTROL；控制写之外清 EP0 的 CTR_RX（例如控制读的状态包）也写回 CONTROL。
   *         所以等 SETUP 的时候类型总是 CONTROL，只有控制写的数据阶段里主机的 SETUP 得不
   *         到应答（主机中途放弃控制写才会这样，由随后的总线复位恢复）。
   *       早到的状态包（控制读之后在类型仍为 CONTROL 时被收下）由快速确认或
   *       EnableEp0EarlyOut 接住。平台构造时调用；要求同时打开 EnableEp0FastAck。
   *       Some controllers (measured on a CH32V203) take and ACK every OUT data packet of
   *       the host while EP0 is typed CONTROL: with STAT_RX at NAK, with the previous
   *       packet's CTR_RX not yet cleared (that packet is overwritten), and over a SETUP
   *       not yet read. Typed BULK they answer NAK by STAT_RX, but ignore a SETUP too
   *       (TinyUSB #3648, #3712). When enabled:
   *       - First thing at the interrupt entry (CaptureSetup): an unhandled SETUP is read
   *         into a shadow and CTR_RX is cleared; for a control write with a data stage
   *         the same write types EP0 BULK. COUNT is checked afterwards: other than 8
   *         means a data packet overwrote the SETUP or came between the read and the
   *         clear; that SETUP is not handed over, the transfer ends with a timeout and
   *         EP0 is typed CONTROL again.
   *       - Data packets of a control write are armed typed BULK (VALID and BULK in one
   *         write), and each one's CTR_RX is cleared in a write that types it BULK: the
   *         controller answers NAK by STAT_RX for the whole data stage.
   *       - Every other arm (data IN, status IN, status OUT) and a STALL type EP0
   *         CONTROL again in the same write; clearing EP0's CTR_RX outside a control
   *         write (the status packet of a control read, say) does too. So the type is
   *         CONTROL whenever a SETUP is awaited; only during the data stage of a
   *         control write does a SETUP of the host go unanswered (which happens only
   *         when the host abandons the control write, and the bus reset that follows
   *         recovers it).
   *       An early status packet (taken after a control read while EP0 is still typed
   *       CONTROL) is caught by the fast acknowledgement or EnableEp0EarlyOut. Called at
   *       the platform's construction; requires EnableEp0FastAck as well.
   */
  void EnableEp0BulkGate() { ep0_bulk_gate_ = true; }

  /**
   * @brief 打开 COUNT_RX 锁存 / Enable the COUNT_RX latch
   * @note 有的控制器（CH32V203 实测）在 OUT 包等着被读（CTR_RX 置位）时，只要其间有
   *       一个 IN 事务被 ACK，之后被 NAK 的下一个 OUT 数据包就把 COUNTn_RX 写成 0x3FE
   *       （收到 0 字节减去 CRC）；PMA 里那个包的数据不变，长度丢了。打开后，中断处理
   *       一个端点时，先于它的 IN 完成把它的 COUNTn_RX 读下来，取包时用这个值。CTR_RX
   *       被清（任何写 0 的 EPnR 写）或总线复位时作废。剩下的窗口是 CTR_RX 置位到中断
   *       处理这个端点之间（例如中断正忙在别的端点的回调里）。扫描全部 OUT 端点能再缩小
   *       窗口，但每次多读寄存器都拉长中断，EP0 的控制写失败随之上升（CH32V203 实测，见
   *       CH32USBDeviceFS 类说明），所以不做。
   *       平台构造时调用。
   *       Some controllers (measured on a CH32V203): while an OUT packet waits to be read
   *       (CTR_RX set), once an IN transaction has been ACKed meanwhile, the next NAKed
   *       OUT data packet writes COUNTn_RX 0x3FE (0 bytes taken, minus the CRC); the
   *       packet's data in the PMA stay, its length is lost. When enabled, COUNTn_RX is
   *       read when the interrupt handles an endpoint, before its IN completion, and
   *       taking the packet uses that value. It is void once CTR_RX is cleared (any EPnR
   *       write with it 0) or on a bus reset. The window left is from CTR_RX being set to
   *       the interrupt handling that endpoint (say, while it is busy in another
   *       endpoint's callbacks). Sweeping all OUT endpoints narrows it further, but every
   *       extra register read lengthens the interrupt and failed control writes on EP0 go
   *       up (measured on a CH32V203, see the CH32USBDeviceFS class notes), so it is not
   *       done.
   *       Called at the platform's construction.
   */
  void EnableRxCountLatch() { rx_count_latch_ = true; }

  /**
   * @brief 另在中断入口（EP0 的入口处理之后）和 CTR 循环每一轮扫一遍全部非等时 OUT 端点
   *        的计数 / Also sweep the counts of all non-isochronous OUT endpoints at the
   *        interrupt entry (after the EP0 entry steps) and in every pass of the CTR loop
   * @note 要求 EnableRxCountLatch。缩小 COUNT_RX 被盖的窗口，但拉长中断；CH32V203 在
   *       HSI 48 MHz 下 EP0 控制写的失败随之上升（CH32USBDeviceFS 类说明）。默认不开，
   *       由应用按主频选择。
   *       Requires EnableRxCountLatch. Narrows the window in which COUNT_RX is
   *       overwritten but lengthens the interrupt; on a CH32V203 at HSI 48 MHz failed
   *       control writes on EP0 go up with it (CH32USBDeviceFS class notes). Off by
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
   * @note 调用者：HaltController，在 Connect(false) 和 InitController 之后，控制器中断源
   *       已关。返回 true 表示平台动了控制器（例如关了它的时钟），ReleaseDetached 之后
   *       要重新 InitController，其间控制器的寄存器不可访问。默认什么也不做。
   *       Caller: HaltController, after Connect(false) and InitController, with the
   *       controller's interrupt sources off. Returns true when the platform touched the
   *       controller (for example switched its clock off): InitController runs again
   *       after ReleaseDetached, and the controller's registers are not to be accessed in
   *       between. Does nothing by default.
   */
  virtual bool HoldDetached() { return false; }
  /**
   * @brief 断开时间到，平台放开 D+ / The detach time is over, the platform releases D+
   * @note 调用者：AttachAgain（Dispatch 在 owner 里，或 StartController 就地），断开
   *       时间已过、接上拉之前，仅在 HoldDetached 返回 true 之后。默认什么也不做。
   *       Caller: AttachAgain (Dispatch in the owner, or StartController in place), after
   *       the detach time and before the pull-up is connected, only after HoldDetached
   *       returned true. Does nothing by default.
   */
  virtual void ReleaseDetached() {}
  /**
   * @brief 构造时断开一次，Start 时按 DETACH_MS 接上 / Detach once at construction; Start
   *        attaches after DETACH_MS
   * @note HaltController 内已调 detach_.OnHalted(false)：从构造起开始计时，Start 时已过
   *       就地接上，未过则到点后由 owner 接上。构造时节拍可能还没开始（STM32 的 HAL
   *       tick 在 HAL_Init 之后才有）；计时只会因此变长。
   *       HaltController calls detach_.OnHalted(false): the count starts at construction;
   *       Start attaches in place when it has passed, otherwise the owner attaches once
   *       it has. The tick may not run yet at construction (on STM32 the HAL tick runs
   *       only after HAL_Init); that only makes the count longer.
   * @note 调用者：平台的构造函数，代替 InitController。复位后主机可能还以为设备在线（外部
   *       上拉的板子），这一次断开让主机重新枚举。
   *       Caller: the platform's constructor, instead of InitController. After a reset
   *       the host may still believe the device is present (boards with an external
   *       pull-up); this detach makes it enumerate again.
   */
  void DetachAtConstruction() { HaltController(false, false); }

  /// 处理硬件事件，见类说明 / Handle hardware events, see the class notes
  void ServiceHardware(bool in_isr) override;
  bool ShouldUnmaskAfterHardware() const override { return !defer_unmask_; }
  /// 状态 IN 完成后写 DADDR / Write DADDR once the status IN has completed
  void SetAddress(uint8_t address, AddressStage stage) override;
  /**
   * @brief 停止失败后复位控制器 / Reset the controller after a failed stop
   * @note 立即断开上拉并作废未结束的停止，在无活跃 pre-owner Dispatch 帧时立即执行
   *       InitController() 复位 EPnR/BTABLE 与 HoldDetached()；若外层 pre-owner Dispatch
   *       仍在栈上，则置 DISP_HOLD_PENDING 并将 InitController()、HoldDetached() 与
   *       detach_.OnHalted(true) 延后至最后一个活跃帧退出 TryCompleteHold()
   * 时执行，不等待。 到点后 Dispatch 做 AttachAgain（若原本已处于 DETACHED，则在
   * TryCompleteHold() 退出时 安排 owner 就地接上）。InitController() 会清掉全部
   * EPnR（STAT 为 DISABLED、没有 CTR），未结束的停止就此作废、不再报告，之后的
   * StopHardware 返回 ABORTED。 Disconnects the pull-up and voids pending stops at once,
   * then runs InitController() (EPnR/BTABLE reset) and HoldDetached() +
   * detach_.OnHalted(true) immediately if no pre-owner Dispatch frame is active, or sets
   * DISP_HOLD_PENDING and defers them until the last active frame exits into
   * TryCompleteHold(), returning without waiting (if already DETACHED, TryCompleteHold()
   * schedules owner attach via MarkAttachDue/WakeAttachDue). InitController() clears
   * every EPnR (STAT DISABLED, no CTR); pending stops are void and reported no more, and
   * a later StopHardware returns ABORTED.
   */
  void ResetController(bool in_isr) override;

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

  /**
   * @brief 断开总线，让硬件不再为任何端点工作，作废未结束的停止，并在 HoldDetached() 后
   *        推进断开计时器 / Detach, make the hardware stop working for every endpoint,
   *        void pending stops, and advance DetachTimer once HoldDetached() completes
   * @note StopController、ResetController 和 DetachAtConstruction 共用。
   *       Shared by StopController, ResetController, and DetachAtConstruction.
   */
  void HaltController(bool attach_wanted, bool in_isr);
  /**
   * @brief 后半段：detach_held_ 时 ReleaseDetached、InitController，再开中断源、接上拉
   *        Second half: with detach_held_ ReleaseDetached and InitController, then the
   *        interrupt sources and the pull-up
   * @note 调用者：ServiceHardware（owner，in_owner = true，BeginAttach 为 true）或
   *       StartController（WantAttach 为 true）。in_owner（SettleStopBusy 位于
   *       device_handler_.Run()）、shared_irq_ 或尚有活跃 pre-owner 帧时，
   *       StartController 通过 MarkAttachDue() / WakeAttachDue() 转交下一轮受屏蔽的
   *       ServiceHardware() 执行 AttachAgain(true)；AttachAgain(false) 仅在 owner 外且
   *       独立中断线上先屏蔽再接通并解除屏蔽，接上后清除 detach_held_。
   *       Callers: ServiceHardware (owner, in_owner = true, BeginAttach true) or
   *       StartController (WantAttach true). When called as in_owner (inside
   *       device_handler_.Run() from SettleStopBusy()), on shared IRQ lines, or with
   *       active pre-owner frames, StartController delegates via MarkAttachDue() /
   *       WakeAttachDue() to AttachAgain(true) in the next masked ServiceHardware()
   *       pass; AttachAgain(false) runs only outside the owner on dedicated lines under
   *       MaskInterrupt() and clears detach_held_ only after Connect(true).
   */
  void AttachAgain(bool in_owner = false);
  /// 若有推迟的 DISP_HOLD_PENDING 且无在途 pre-owner Dispatch，则完成 HoldDetached() 与
  /// 断开计时起点推进 / Complete a deferred HoldDetached() and start DetachTimer once
  /// active pre-owner Dispatch frames drop to 0
  void TryCompleteHold(bool in_isr);
  /// 是否已完成 HoldDetached 关钟保持 / Whether HoldDetached() clock-off hold is active
  bool IsDetachHeld() const
  {
    return (disp_state_.load(std::memory_order_acquire) & DISP_DETACH_HELD) != 0U;
  }
  /// 硬件是否处于 HoldDetached 等待/保持区间 / Whether hold is pending, running, or held
  bool IsHardwareHeld() const
  {
    return (disp_state_.load(std::memory_order_acquire) &
            (DISP_HOLD_PENDING | DISP_HOLDING | DISP_DETACH_HELD)) != 0U;
  }
  /// 断开至少保持这么久主机才看得见（毫秒，节拍计数）/ Time a detach must last for the
  /// host to see it (ms, counted in ticks)
  static constexpr uint32_t DETACH_MS = 5U;
  /**
   * @brief 最短断开时间 / Minimum detach time
   * @note TryCompleteHold 在 HoldDetached() 返回之后调 OnHalted（若已处于
   *       DISP_DETACH_HELD 则在 HaltController 内直接调 OnHalted）：ResetController 传
   *       true，StopController 和构造传 false。D+ 拉住、时钟关着时不会再碰寄存器：那期间
   *       Dispatch 只屏蔽中断线，owner 不运行，StopController 和 ResetController 都要等
   *       接上之后。
   *       OnHalted runs after HoldDetached() in TryCompleteHold (or directly in
   *       HaltController when already DISP_DETACH_HELD): true from ResetController,
   *       false from StopController and construction. Registers are not touched while D+
   *       is held with the clock off: Dispatch only masks the line then and the owner
   *       does not run, so StopController and ResetController wait for the attach.
   */
  DetachTimer detach_{*this, DETACH_MS, WakeHeld, this};
  /**
   * @brief 到点的唤醒（节拍上下文，DetachTimer 的 defer）：打开中断线并挂起
   *        Wake-up when the time has passed (tick context, DetachTimer's defer): open the
   *        interrupt line and pend it
   * @note 拉住期间 Dispatch 屏蔽了中断线（时钟关着时中断请求可能一直有效），所以不能只
   *       挂起。没有拉住时打开是空操作。这是"只有 owner 屏蔽、打开中断线"的例外，原因和
   *       F103 的实测见 DeviceService::MaskInterrupt。
   *       Dispatch masked the line while held (with the clock off the interrupt request
   *       may stay active), so a pend alone is not enough. Without a hold the unmask
   *       changes nothing. This is the exception to "only the owner masks and unmasks
   *       the line"; the reason and the F103 measurement are at
   *       DeviceService::MaskInterrupt.
   */
  static bool WakeHeld(void* arg);
  static constexpr uint32_t DISP_ACTIVE_MASK = 0x007FFFFFU;
  static constexpr uint32_t DISP_DEFER_MASKED = 1U << 23U;
  static constexpr uint32_t DISP_PRE_OWNER = 1U << 24U;
  static constexpr uint32_t DISP_READY = 1U << 25U;
  static constexpr uint32_t DISP_ATTACHED = 1U << 26U;
  static constexpr uint32_t DISP_SERVICE_MISSED = 1U << 27U;
  static constexpr uint32_t DISP_HOLD_PENDING = 1U << 30U;
  static constexpr uint32_t DISP_HOLDING = 1U << 29U;
  static constexpr uint32_t DISP_DETACH_HELD = 1U << 31U;
  static constexpr uint32_t DISP_ATTACH_WANTED = 1U << 28U;

  /// Dispatch pre-owner 活跃计数与 HoldDetached/D+ 保持协议字 /
  /// Pre-owner Dispatch active count and HoldDetached/D+ hold coordination word
  std::atomic<uint32_t> disp_state_{0U};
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
  /// 本轮 ServiceHardware 因 pre-owner/hold 推迟而保留屏蔽 / True when this
  /// ServiceHardware pass deferred and must retain MaskInterrupt() across Serve()
  bool defer_unmask_ = false;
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
  static inline FSDevDevice* self_ = nullptr;
};

}  // namespace LibXR::USB
