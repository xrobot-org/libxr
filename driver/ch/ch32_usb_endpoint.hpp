#pragma once

#include <cstddef>
#include <cstdint>

#include "ch32_usb.hpp"
#include "driver_async_condition.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "usb/core/ep.hpp"

namespace LibXR
{

class CH32USBOtgFS;
class CH32USBOtgHS;

#if defined(USBFSD) || defined(__DOXYGEN__)

/**
 * @class CH32EndpointOtgFs
 * @brief CH32 OTG FS 端点 / CH32 OTG FS endpoint
 *
 * 单向端点由硬件直接读写两个槽（零拷贝）；双向共用端点由硬件固定访问 128 B 共享块
 * （OUT 在基址、IN 在 +64），CPU 在共享块与各方向槽之间逐包拷贝；EP0 双向共用一块。
 * 批量/中断端点关闭硬件自动翻转，由软件在 owner 内维护 DATA0/1，避免停止时读改写
 * TX_CTRL/RX_CTRL 抹掉硬件翻转（手册 p.359）。
 * Single-direction endpoints DMA directly into two slots; shared-number endpoints use
 * a fixed 128 B block (OUT at base, IN at +64) with CPU per-packet copy to/from each
 * slot; EP0 shares one block. Bulk/interrupt endpoints keep hardware auto-toggle off and
 * maintain DATA0/1 in software inside the owner so stop RMW on TX_CTRL/RX_CTRL never
 * clobbers a hardware toggle (manual p.359).
 *
 * @note 寄存器仅在设备 owner 中访问。停止由本端点完成事件、SIE 空闲、写 NAK 后的首个
 *       SOF、挂起或总线复位结束（不报 TIMEOUT）。INT_BUSY 不约束等时事务，由
 *       CH32USBOtgFS::ServiceHardware 在清 UIF_TRANSFER 前后各查一次 INT_ST 补交付。
 *       Registers are accessed in the device owner only. Stops end on this endpoint's
 *       completion, SIE idle, first SOF after NAK, suspend, or bus reset (no TIMEOUT).
 *       Because INT_BUSY does not hold off isochronous transfers,
 *       CH32USBOtgFS::ServiceHardware checks INT_ST before and after clearing
 *       UIF_TRANSFER.
 */
class CH32EndpointOtgFs : public USB::SingleEndpoint
{
 public:
  /**
   * @brief 构造端点并置 NAK / Construct endpoint, register in table, and set NAK
   * @param ep_num 端点号 / Endpoint number
   * @param dir 方向（IN 或 OUT）/ Direction (IN or OUT)
   * @param buffer 槽内存（单向/EP0 由硬件直接访问；共享时仅 CPU 访问）/
   *        Slot memory (DMA-accessed for single/EP0; CPU-only when shared)
   * @param shared_block 双向共用时传 128 B 硬件块基址，否则 nullptr /
   *        128 B hardware block base when both directions share ep_num, else nullptr
   * @note 由 CH32USBOtgFS 构造函数在使能控制器中断前调用。/
   *       Called by CH32USBOtgFS constructor before controller IRQ is enabled.
   */
  CH32EndpointOtgFs(EPNumber ep_num, Direction dir, RawData buffer,
                    uint8_t* shared_block);

  /// 停止未结束的端点数（诊断用）/ Pending stop count (diagnostics)
  static uint8_t PendingStops() { return pending_stops_; }

 protected:
  void ConfigureHardware(const Config& cfg) override;
  void CloseHardware(bool in_isr) override;
  /**
   * @brief 启动一次硬件传输 / Start one hardware transfer
   * @note 单向直达 DMA 不支持 `request.length > mps && (mps & 3U) != 0U`，返回
   *       `ErrorCode::NOT_SUPPORT`（单包及 4 字节对齐包长正常支持）。/
   *       Direct-DMA single-direction endpoints reject `request.length > mps &&
   *       (mps & 3U) != 0U` with `ErrorCode::NOT_SUPPORT`.
   */
  ErrorCode StartHardware(const HwRequest& request, bool in_isr) override;
  /**
   * @brief 写 NAK；SIE 空闲且无锁存事件时立即返回结果，否则 PENDING /
   *        Write NAK; settle immediately if SIE is idle with no latched event, else
   * PENDING
   * @note 处理 SETUP 期间对 EP0 的停止当场完成（SETUP 标志未清时控制器全回 NAK）。/
   *       Control endpoint stops complete immediately during SETUP handling.
   */
  StopOutcome StopHardware(bool in_isr) override;
  ErrorCode StallHardware(bool in_isr) override;
  ErrorCode ClearStallHardware(bool in_isr) override;
  HwLimits HardwareLimits(Direction direction, Type type) const override;

 private:
  friend class CH32USBOtgFS;

  static constexpr uint8_t EP_OTG_FS_MAX_SIZE = 8;
  static constexpr size_t SHARED_BLOCK_HALF = 64U;

  /// 停止时计入的完成事件 / Completion event accounted at stop
  struct StopEvent
  {
    bool mine = false;    ///< 命中本端点方向 / Matches this endpoint and direction
    size_t size = 0U;     ///< OUT：RX_LEN / OUT: RX_LEN
    bool tog_ok = false;  ///< OUT：TOG_OK / OUT: TOG_OK
  };

  /// 结算被停请求（OUT 以 ABORTED 交付、不借出槽）/ Settle stopped request
  StopOutcome SettleStop(const StopEvent& event);
  /// 标记停止未结束并记录当前 SOF 锁存状态 / Mark stop pending and latch SOF state
  void BeginPending();
  /// 停止结束，减少计数 / End pending stop and decrement count
  void EndPending();
  /// 结束未结束的停止并报告 / Finish pending stop and report outcome
  void FinishStop(bool in_isr, const StopEvent& event);
  /// 结束已停稳的停止（force=true 表示总线无事务）/ Finish quiescent pending stops
  static void FinishQuietStops(bool in_isr, bool force, bool only_ep0);
  /// 写 NAK 后收到新 SOF 时结束未结束停止（事务不跨帧）/ End pending stops on new SOF
  static void FinishStopsAtSof(bool in_isr);
  /// 处理本端点一次硬件完成事件 / Handle one hardware completion for this endpoint
  void TransferComplete(bool in_isr, size_t size, bool tog_ok);
  /// 翻转批量/中断端点的软件 DATA0/1 / Flip software DATA0/1 for bulk/interrupt
  void AdvanceToggle();
  /// 写入本方向 RES 字段，保留其余位 / Write this direction's RES bits
  void SetResponse(uint8_t res);
  /// 开时钟后初始化全部已登记端点的 DMA 与 NAK / Init UEPn DMA and NAK after clock on
  static void InitHardware();

  /// 端点表（构造写，owner 读）/ Endpoint table (written at ctor, read in owner)
  static inline CH32EndpointOtgFs* map_[EP_OTG_FS_MAX_SIZE][2] = {};
  /// 本轮 ServiceHardware 持有 UIF_TRANSFER 期间置位 / Set while ServiceHardware holds
  /// UIF_TRANSFER
  static inline bool transfer_held_ = false;
  /// 本轮 ServiceHardware 持有未清的 SETUP 标志 / Set while SETUP flag is held
  static inline bool setup_held_ = false;
  /// 未结束停止计数（仅 owner）/ Pending stop count (owner only)
  static inline uint8_t pending_stops_ = 0U;

  /// 构造时传入的块基址（共享时 UEPn_DMA 固定指向此）/ Block base at ctor
  uint8_t* const block_dma_base_;
  /// 该端点号是否仅单方向 / True if only this direction exists for ep_num
  const bool single_direction_;

  bool stopping_ = false;         ///< 已写 NAK 等待停稳 / NAK written, waiting quiesce
  bool sof_before_stop_ = false;  ///< 停止前已锁存 SOF，跳过一次 / Skip pre-stop SOF
  /// EP0 软件 DATA0/1（true 表示下一包 DATA1）/ EP0 software toggle (true = DATA1)
  bool tog_ = false;

  /// @name 在途请求（仅 owner）/ Request in flight (owner only)
  /// @{
  bool transfer_active_ = false;        ///< 请求在途 / Request active on hardware
  uint16_t transfer_armed_ = 0U;        ///< 当前挂包字节数 / Armed packet bytes
  size_t transfer_requested_ = 0;       ///< 请求总字节数 / Requested bytes
  size_t transfer_accumulated_ = 0;     ///< OUT 已收字节数 / OUT accumulated bytes
  uint8_t* transfer_cursor_ = nullptr;  ///< 下一包槽内指针 / Next packet slot cursor
  size_t transfer_remaining_ = 0;       ///< IN 剩余字节数 / IN remaining bytes
  /// @}
};

#endif  // defined(USBFSD) || defined(__DOXYGEN__)

#if LIBXR_CH32_HAS_USBHS || defined(__DOXYGEN__)

/**
 * @class CH32EndpointOtgHs
 * @brief CH32 OTG HS 端点 / CH32 OTG HS endpoint
 *
 * EP1-15 双向 DMA 寄存器分立；EP0 双向共用 UEP0_DMA。批量/中断 IN 使用硬件自动
 * toggle，OUT 由软件在每个 TOG_OK 包后翻转。写 TX_LEN/TX_CTRL/RX_CTRL 所在 32 位字
 * 会丢失 IN 自动翻转，由 RepairLostToggle 补翻。
 * EP1-15 use separate DMA registers per direction; EP0 shares UEP0_DMA. Bulk/interrupt
 * IN uses hardware auto-toggle; OUT toggles in software on TOG_OK. Writing the 32-bit
 * word holding TX_LEN/TX_CTRL/RX_CTRL drops IN auto-toggle updates, repaired via
 * RepairLostToggle.
 *
 * @note 寄存器仅在设备 owner 中访问。普通端点停止由完成事件、SIE 空闲、STOP_AGE_US
 *       节拍老化、挂起或总线复位结束（不报 TIMEOUT）；等时 IN 若超过
 *       ISO_STOP_TIMEOUT_US (20000 us) 未停稳则报 TIMEOUT 并保留槽位至控制器复位，
 *       SIE 空闲时可撤回已装载包。等时 IN 发送使能在配置期间保持开启，仅在刚发出一包
 *       （toggle 变化，手册 p.347）后更新 TX_LEN/TX_CTRL/TX_DMA（空闲后首包可能晚一个
 *       服务区间）；SOF 中断保持关闭以免改写 INT_ST。
 *       Registers are owner-only. Normal stops retire on completion, SIE idle,
 *       STOP_AGE_US tick aging, suspend, or bus reset (no TIMEOUT); unsettled iso IN
 *       stops report TIMEOUT after ISO_STOP_TIMEOUT_US (20000 us) and pin the slot until
 *       controller reset, retracting a loaded packet when SIE is idle. Iso IN TX enable
 *       stays on while configured and updates TX regs only after a packet sends (manual
 *       p.347; first packet after idle may trail by one service interval); SOF IRQ stays
 *       off so INT_ST is not overwritten.
 */
class CH32EndpointOtgHs : public USB::SingleEndpoint
{
 public:
  /**
   * @brief 构造端点，登记到端点表，设 DMA 地址，硬件置 NAK / Construct, enter the
   *        endpoint table, set the DMA address, NAK in hardware
   * @param ep_num 端点号 / Endpoint number
   * @param dir 方向（IN 或 OUT）/ Direction (IN or OUT)
   * @param buffer 槽内存；EP0 两个方向传同一块 / Slot memory; both EP0 directions pass
   *        the same block
   * @note 调用者：CH32USBOtgHS 构造，控制器中断使能之前。
   *       Caller: the CH32USBOtgHS constructor, before the interrupt is enabled.
   */
  CH32EndpointOtgHs(EPNumber ep_num, Direction dir, RawData buffer);

 protected:
  void ConfigureHardware(const Config& cfg) override;
  void CloseHardware(bool in_isr) override;
  /**
   * @brief 启动一次硬件传输 / Start one hardware transfer
   * @note 不支持 `request.length > mps && (mps & 3U) != 0U` 的直达 DMA 多包传输，及 EP0
   * OUT 单次超过 `max_packet_size` 的接收，均返回 `ErrorCode::NOT_SUPPORT`；EP0 OUT
   * 实际收包 超过请求长度返回 `ErrorCode::OUT_OF_RANGE`，`stop_failed_` 锁定期间返回
   * `FAILED`。 Rejects direct-DMA multi-packet transfers with `request.length > mps &&
   * (mps & 3U) != 0U` and EP0 OUT requests exceeding `max_packet_size` via
   * `ErrorCode::NOT_SUPPORT`; oversized EP0 OUT packets complete with
   * `ErrorCode::OUT_OF_RANGE`, and requests while `stop_failed_` is latched fail with
   * `ErrorCode::FAILED`.
   */
  ErrorCode StartHardware(const HwRequest& request, bool in_isr) override;
  /**
   * @brief 写 NAK；SIE 此刻空闲就收下本端点已锁存的完成并给结果，否则 PENDING
   *        Write NAK; with the SIE free now, collect this endpoint's latched completion
   *        and give the outcome, else PENDING
   * @note 不等线上的事务。未结束的停止由本端点的完成事件、之后读到的 SIE 空闲、总线
   *       复位或挂起结束；都没有时由毫秒节拍挂起 USB 中断、在那一轮里按时间结束
   *       （这个控制器的 SOF 中断会改写未读的 OUT 事件，不能代替节拍）。节拍由板级
   *       工程每毫秒调用 DriverAsyncCondition::OnTick 提供。处理 SETUP 期间对控制端点
   *       的停止当场完成。
   *       The transaction on the wire is not waited for. A pending stop ends on this
   *       endpoint's completion event, on the SIE read free later, on a bus reset or on
   *       suspend; failing all of these the millisecond tick pends the USB interrupt and
   *       that pass ends it by time (this controller's SOF interrupt rewrites an unread
   *       OUT event and cannot stand in for the tick). The board project supplies the
   *       tick by calling DriverAsyncCondition::OnTick every millisecond. A stop of the
   *       control endpoint during SETUP handling is complete at once.
   */
  StopOutcome StopHardware(bool in_isr) override;
  ErrorCode StallHardware(bool in_isr) override;
  ErrorCode ClearStallHardware(bool in_isr) override;
  HwLimits HardwareLimits(Direction direction, Type type) const override;

 private:
  friend class CH32USBOtgHS;

  /// OTG HS 端点号个数 / Number of OTG HS endpoint numbers
  static constexpr uint8_t EP_OTG_HS_MAX_SIZE = 16;
  /// tog_window_ 的有效位 / Valid bit of tog_window_
  static constexpr uint8_t TOG_WINDOW = 0x80;

  /// 停止时要计入的本端点完成事件 / The completion event of this endpoint to count at
  /// the stop
  struct StopEvent
  {
    /// 有一个本端点、本方向的完成事件 / There is a completion event of this endpoint
    /// and direction
    bool mine = false;
    bool in_acked = false;  ///< IN：该事件不带 IS_NAK / IN: that event carries no IS_NAK
    bool out_tog_ok = false;  ///< OUT：该事件的包 toggle 正确 / OUT: packet in step
    size_t rx_len = 0U;       ///< OUT：该事件的 RX_LEN / OUT: RX_LEN of that event
  };

  /**
   * @brief 结算被停的请求：计入最后一个完成事件，给出结果和字节数 / Settle the stopped
   *        request: count the last completion event, give the result and byte count
   * @param event 停止时的完成事件；没有时为 {} / The completion event at the stop; {}
   *        when there is none
   * @param flip_out 批量和中断 OUT 的软件 toggle 还没有为这个包翻过 / The software
   *        toggle of a bulk or interrupt OUT has not been flipped for this packet yet
   * @note 没有事件时，批量和中断 IN 仍按自动 toggle 是否翻过判断这一包发出没有
   *       （CH32V307 实测：带 IS_NAK 上报的 IN 包里有已经发出的，toggle 才可信）。
   *       Without an event a bulk or interrupt IN still decides by the auto toggle
   *       whether the packet went out (measured on a CH32V307: some IN packets reported
   *       with IS_NAK had been delivered; the toggle is what can be trusted).
   */
  StopOutcome SettleStop(const StopEvent& event, bool flip_out);
  /// 停止转为未结束：计数、记下时刻、启动节拍等待 / The stop becomes pending: count it,
  /// note the time and start the tick wait
  void BeginPending();
  /// 停止不再未结束：计数减一 / The stop is no longer pending: uncount it
  void EndPending();
  /// 结束未结束的停止并报告 / End a pending stop and report it
  void FinishStop(bool in_isr, const StopOutcome& outcome);
  /**
   * @brief 结束所有已停稳的未结束停止 / End every pending stop that is quiescent
   * @param force 调用者已知总线上没有事务（总线复位、挂起、控制端点的 SETUP）
   *        The caller knows no transaction is on the bus (bus reset, suspend, a SETUP on
   *        the control endpoint)
   * @param only_ep0 只处理控制端点 / Control endpoint only
   * @note 不带 force 时要求 SIE 空闲且没有待处理的传输事件。SIE 空闲是充分条件：满负荷
   *       时它可能长时间不出现（CH32V307 实测 1200 次里 41 次超过 2 ms），那时由
   *       AgeStops 按时间结束。
   *       Without force it requires a free SIE and no transfer event waiting. A free SIE
   *       is sufficient only: under saturated traffic it may not show for a long time
   *       (more than 2 ms in 41 of 1200 on a CH32V307), and AgeStops then ends the stop
   *       by time.
   */
  static void FinishQuietStops(bool in_isr, bool force, bool only_ep0);
  /**
   * @brief 按时间结束未结束的停止 / End pending stops by time
   * @note 调用者：ServiceHardware，每次调用的末尾、还有停止未结束时。写下 NAK 已满
   *       STOP_AGE_US 的停止结束：这段时间长于任何一包在线上的时间，写 NAK 时在线上的
   *       事务已经结束。还有未结束的就再启动节拍等待，保证之后有一轮来查。
   *       Caller: ServiceHardware, at the end of every call while a stop is pending. A
   *       stop whose NAK was written STOP_AGE_US ago ends: that is longer than any packet
   *       stays on the wire, so the transaction on the wire at the NAK is over. With
   *       stops still pending the tick wait is started again, so that a later pass
   *       checks them.
   */
  static void AgeStops(bool in_isr);

  /**
   * @brief 一次本端点的硬件完成 / One hardware completion of this endpoint
   * @param size OUT：RX_LEN；IN：不用 / OUT: RX_LEN; IN: unused
   * @param tog_ok OUT：INT_ST.TOG_OK / OUT: INT_ST.TOG_OK
   * @note 调用者：ServiceHardware（owner）。批量和中断 OUT 先按 TOG_OK 翻软件 toggle；
   *       推进多包请求，或结束请求并报告。没有请求在途时不报告。
   *       Caller: ServiceHardware (owner). Bulk and interrupt OUT flip the software
   *       toggle on TOG_OK first; advances a multi-packet request, or ends it and
   *       reports. Reports nothing with no request in flight.
   */
  void TransferComplete(bool in_isr, size_t size, bool tog_ok);

  /**
   * @brief 非 EP0 OUT 与并发 SETUP 竞态导致共享 RX_LEN 不可信时的失败收尾 /
   *        Fail an active non-EP0 OUT request when a concurrent SETUP poisoned RX_LEN
   */
  void FailOutOnSetupRace(bool in_isr);

  /// 挂着的批量或中断 IN 包是否已被主机 ACK（自动 toggle 已翻）/ Whether the armed
  /// bulk or interrupt IN packet was ACKed by the host (the auto toggle moved)
  bool InPacketAcked() const;

  /**
   * @brief 等时 IN 在上次写 TX_CTRL 之后发出过一包 / An isochronous IN packet has gone
   *        out since TX_CTRL was last written
   * @note 依据是 toggle 位已变。
   *       Told by the toggle bits having changed.
   */
  bool IsoInSent() const;
  /// 等时 IN：换成没有包的状态（长度 0，DATA0）/ Isochronous IN: load the no-packet
  /// state (length 0, DATA0)
  void IdleIsoIn();
  /// 等时 IN：把在途请求的包装上硬件 / Isochronous IN: load the packet of the request
  /// in flight
  void LoadIsoIn();
  /**
   * @brief 等时 IN：本端点刚发出一包 / Isochronous IN: the endpoint has just sent a
   *        packet
   * @note 装着的包发出了就完成请求（停止未结束时结束停止），然后把寄存器换成没有包的
   *       状态；有请求在等时把它装上。
   *       If the loaded packet went out the request completes (a pending stop ends),
   *       then the registers go to the no-packet state; a waiting request is loaded.
   */
  void OnIsoInSent(bool in_isr);
  /**
   * @brief 对每个刚发出一包的等时 IN 端点调用 OnIsoInSent / Call OnIsoInSent for every
   *        isochronous IN endpoint that has just sent a packet
   * @note 调用者：ServiceHardware，每轮有 UIF_TRANSFER 时一次。
   *       Caller: ServiceHardware, once per round with UIF_TRANSFER.
   */
  static void ServiceIsoIn(bool in_isr);

  /// 好包之后补上被同号 OUT 挂包吞掉的 IN toggle 推进 / After a good packet, redo an IN
  /// toggle advance lost while the OUT of the same number was armed
  void RepairLostToggle();

  /// 将指定 ep0_dma_ 缓冲前 8 字节拍入 ep0_prev_head_ / Snapshot first 8 bytes of
  /// ep0_dma_[buf] into ep0_prev_head_ via volatile reads
  static void SnapshotEp0Head(uint8_t buf);
  /// 比对 ep0_dma_[buf] 前 8 字节是否已偏离 ep0_prev_head_ / Check via volatile reads
  /// whether ep0_dma_[buf]'s first 8 bytes differ from ep0_prev_head_
  static bool Ep0HeadChanged(uint8_t buf);

  /// EP0 IN 双缓冲切 UEP0_DMA 装包并校验 SETUP 竞态（含 pre-EOP 前导快照）/ Stage an
  /// EP0 IN chunk into inactive ep0_dma_, switch UEP0_DMA, and check SETUP/pre-EOP race
  bool StageEp0InChunk(const void* data, size_t chunk);

  /// 从隔离的 ep0_dma_ 校验并拷出 EP0 OUT 载荷，越界返回 OUT_OF_RANGE / Validate and copy
  /// EP0 OUT payload from ep0_dma_, returning OUT_OF_RANGE on oversize packets
  ErrorCode CopyEp0OutPayload(bool rx_len_suspect, uint16_t& rx_len);

  /**
   * @brief 完成所有已被 ACK 而 INT_ST 没报的 IN 包 / Complete every IN packet that was
   *        ACKed although INT_ST did not report it
   * @note 调用者：ServiceHardware，每轮有 UIF_TRANSFER 时一次。
   *       Caller: ServiceHardware, once per round with UIF_TRANSFER.
   */
  static void CompleteAckedInPackets(bool in_isr);

  /**
   * @brief 清 HALT 的 toggle 复位：翻转位回到 DATA0，RES 只有 STALL 时改成 NAK / The
   *        toggle reset of a cleared halt: the toggle returns to DATA0, RES becomes NAK
   *        only when it is STALL
   * @note 调用者：ClearStallHardware（不在事件轮里时），FinishClearToggles。
   *       Caller: ClearStallHardware (outside an event round), FinishClearToggles.
   */
  void ApplyClearToggle();

  /**
   * @brief 执行本轮推迟的清 HALT toggle 复位 / Apply the toggle resets of the halts
   *        cleared in this round
   * @note 调用者：ServiceHardware，每轮清标志之前，在本轮的完成都已交付之后。高速控制器
   *       一轮可以锁存多个事务：SETUP 之前已完成的本端点事务要到 SETUP 之后才交付，它要按
   *       旧相位处理（OUT 的软件 toggle 翻一次，IN 按挂包时的 toggle 认出已发），所以复位
   *       推迟到这里。标志清掉之前 INT_BUSY 和 SETUP_ACT 让控制器对其他事务回 NAK。
   *       Caller: ServiceHardware, every round before the flags are cleared and after the
   *       round's completions were delivered. The high-speed controller can latch several
   *       transactions per round: one of this endpoint that completed before the SETUP
   *       is delivered after the SETUP and must be handled at the old phase (an OUT's
   *       software toggle flips once, an IN is recognised as sent by the toggle at
   *       arming), hence the reset waits until here. Until the flags are cleared INT_BUSY
   *       and SETUP_ACT make the controller NAK other transactions.
   */
  static void FinishClearToggles();

  /// 推迟到本轮末尾的清 HALT，位 2*n+方向 / Halts cleared and deferred to the end of
  /// the round, bit 2*n+direction
  static inline uint32_t clear_tog_pending_ = 0U;

  /// 写入本方向 RES 字段，保留其他位 / Write this direction's RES field, keep the rest
  void SetResponse(uint8_t res);
  /// 开时钟后初始化全部已登记端点的 DMA 寄存器与 NAK / Initialize UEPn DMA and NAK
  /// registers of all registered endpoints after clock enable
  static void InitHardware();

  /**
   * @brief 端点表 / Endpoint table
   * @note 写：端点构造；读：ServiceHardware、StopHardware、OUT 的 StartHardware（取同号
   *       IN）、CompleteAckedInPackets。
   *       Written by the endpoint constructor; read by ServiceHardware, StopHardware,
   *       an OUT's StartHardware (the IN of the same number), CompleteAckedInPackets.
   */
  static inline CH32EndpointOtgHs* map_[EP_OTG_HS_MAX_SIZE][2] = {};

  /**
   * @brief ServiceHardware 已读到 UIF_TRANSFER，要到本轮结束才清 / ServiceHardware has
   *        read UIF_TRANSFER and clears it at the end of its round
   * @note 写：ServiceHardware；读：StopHardware。置位时锁存的事件已由事件循环分发，
   *       INT_BUSY 又让控制器对其他事务回 NAK，所以停止不收任何锁存事件。
   *       Written by ServiceHardware; read by StopHardware. While set, the latched event
   *       belongs to the event loop and INT_BUSY makes the controller NAK every other
   *       transaction, so a stop collects no latched event.
   */
  static inline bool transfer_held_ = false;

  /**
   * @brief EP0 软件 DATA0/1：true 表示下一包用 DATA1 / EP0 software DATA0/1: true
   *        means DATA1 next
   * @note 写：总线复位、SETUP（ServiceHardware）、EP0 IN 的 StartHardware、status OUT
   *       的 StartHardware；读：EP0 IN 的 StartHardware。均在 owner。
   *       Written by bus reset and SETUP (ServiceHardware), EP0 IN StartHardware and
   *       status OUT StartHardware; read by EP0 IN StartHardware. All in the owner.
   */
  bool tog0_ = false;

  /// ServiceHardware 正在处理 SETUP，标志还没有清 / ServiceHardware is handling a SETUP
  /// whose flag is not cleared yet
  static inline bool setup_held_ = false;
  /// 停止未结束的端点数；仅 owner / Endpoints whose stop is pending; owner only
  static inline uint8_t pending_stops_ = 0U;
  /**
   * @brief 设备的节拍等待对象 / The device's tick wait
   * @note 写：设备构造；用：owner（BeginPending、AgeStops）。它只负责约 1 ms 后挂起 USB
   *       中断，让中断再处理一轮；停止是否结束由时刻决定。
   *       Written at the device's construction; used in the owner (BeginPending,
   *       AgeStops). It only pends the USB interrupt about 1 ms later, so that the
   *       interrupt runs another pass; whether a stop is over is decided by its time.
   */
  static inline DriverAsyncCondition* tick_ = nullptr;
  /// ServiceHardware 的轮次，从 1 起；ServiceHardware 开头加一 / Pass number of
  /// ServiceHardware, from 1; incremented at the start of ServiceHardware
  static inline uint32_t pass_ = 0U;

  /// 停止已写下、硬件还没有停稳 / The stop was issued and the hardware is not
  /// quiescent yet
  bool stopping_ = false;
  /// 等时 IN 停止已超时 / Isochronous IN stop timed out
  bool stop_failed_ = false;
  /// UEP0_DMA 双缓冲（非当前缓冲用于 CPU 装载 EP0 IN，避免写覆盖并发 SETUP）/
  /// Ping-pong UEP0_DMA buffers (CPU stages EP0 IN into the inactive buffer so memcpy
  /// never overwrites an incoming SETUP)
  alignas(4) static inline uint8_t ep0_dma_[2][64] = {};
  /// 当前由 UEP0_DMA 指向的缓冲索引（0 或 1）/ Buffer index currently pointed to by
  /// UEP0_DMA
  static inline uint8_t ep0_active_buf_ = 0U;
  /// UEP0_DMA 切换窗口撞上并发 SETUP：丢弃不可信快照并 STALL 恢复 /
  /// Concurrent SETUP hit the UEP0_DMA switch window: drop untrusted snapshot and STALL
  static inline bool ep0_setup_corrupted_ = false;
  /// StageEp0InChunk 切 UEP0_DMA 前对原激活缓冲前 8 字节拍的快照，用于捕获 pre-EOP 期间
  /// 硬件已写入原缓冲但 UIF_SETUP_ACT 尚未置位的窗口 / Snapshot of old active buffer's
  /// first 8 bytes before switching UEP0_DMA to catch pre-EOP SETUP DMA before SETUP_ACT
  alignas(4) static inline uint8_t ep0_prev_head_[8] = {};
  /// 自上次 SETUP/复位后已切换过 UEP0_DMA，下个 SETUP 到来时需比对 ep0_prev_head_ /
  /// UEP0_DMA switched since last SETUP/reset; next SETUP must validate ep0_prev_head_
  static inline bool ep0_switched_ = false;
  /// 写下 NAK 的时刻（µs），stopping_ 时有效 / Time the NAK was written (µs), valid
  /// while stopping_
  uint32_t stop_us_ = 0U;

  /// @name 在途请求：仅 owner / Request in flight: owner only
  /// @{
  /// 有请求挂在硬件上且尚未结束 / A request is on the hardware and not ended
  bool transfer_active_ = false;
  uint16_t transfer_armed_ = 0U;     ///< 当前挂包字节数 / Currently armed IN packet bytes
  size_t transfer_requested_ = 0;    ///< 请求字节数 / Bytes requested
  size_t transfer_accumulated_ = 0;  ///< OUT 已收字节 / OUT bytes received
  uint8_t* transfer_cursor_ = nullptr;  ///< 下一包在槽中的位置 / Next packet in the slot
  size_t transfer_remaining_ = 0;       ///< IN 尚未挂出的字节 / IN bytes not armed yet
  /// IN：挂包时 TX_CTRL 的 toggle 位 / IN: the TX_CTRL toggle bits when armed
  uint8_t tx_tog_armed_ = 0;
  /// 已配置为等时 IN；ConfigureHardware 写，CloseHardware 清 / Configured as an
  /// isochronous IN; written by ConfigureHardware, cleared by CloseHardware
  bool iso_in_ = false;
  /// 等时 IN：在途请求的包已装上硬件 / Isochronous IN: the packet of the request in
  /// flight is on the hardware
  bool iso_loaded_ = false;
  /**
   * @brief 等时 IN 上一次发出一包所在的那一轮 ServiceHardware / The ServiceHardware
   *        pass in which the isochronous IN last sent a packet
   * @note 0 表示没有。
   *       0 for none.
   */
  uint32_t iso_free_pass_ = 0U;
  /**
   * @brief 仅 IN：同号 OUT 挂包期间完成了事务时，挂包前的 IN toggle 位（| TOG_WINDOW）；
   *        否则 0 / IN only: the IN toggle bits from before an arm of the OUT of the same
   *        number during which a transaction completed (| TOG_WINDOW); 0 otherwise
   * @note 写：同号 OUT 的 StartHardware；读并清：RepairLostToggle（每个被 ACK 的包）；
   *       清：ClearStallHardware、ConfigureHardware（它们把 toggle 复位为 DATA0，留下的
   *       窗口会在下一个包后误翻）。
   *       Written by the OUT's StartHardware; read and cleared by RepairLostToggle (every
   *       ACKed packet); cleared by ClearStallHardware and ConfigureHardware (they reset
   *       the toggle to DATA0, and a window left behind would flip it wrongly after the
   *       next packet).
   */
  uint8_t tog_window_ = 0;
  /// @}
  /// 构造时保存的槽基址；SetUpController 时再写入 UEPn_*_DMA / Slot base saved at ctor;
  /// programmed into UEPn_*_DMA inside SetUpController
  void* const dma_base_;
};

#endif  // LIBXR_CH32_HAS_USBHS || defined(__DOXYGEN__)

}  // namespace LibXR
