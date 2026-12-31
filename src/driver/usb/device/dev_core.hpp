#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <initializer_list>

#include "device_class.hpp"
#include "device_composition.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "usb/core/core.hpp"
#include "usb/core/desc_dev.hpp"
#include "usb/core/desc_str.hpp"
#include "usb/core/ep.hpp"
#include "usb/core/ep_pool.hpp"
#include "usb/core/usb_service.hpp"

namespace LibXR::USB
{

/**
 * @class DeviceCore
 * @brief USB 设备核心：EP0 控制传输和设备生命周期 / USB device core: EP0 control
 *        transfers and the device lifecycle
 *
 * 后端设备类派生本类和 DeviceService。核心不存事件、不暂缓、不接续：后端在
 * ServiceHardware 中报告的总线事件和 SETUP 当场处理；Init、Deinit、类的服务请求和停止
 * 失败经设备服务的事件位，在同一个 owner 中处理。端点停止不等待：处理函数返回时，其
 * 调用的端点函数都已生效（状态已变、请求都已回调），只有端点自己的硬件动作和请求启动
 * 等停止结束。
 * The backend device class derives from this class and from DeviceService. The core
 * stores no event, defers nothing and has no continuation: bus events and SETUPs
 * reported from ServiceHardware are handled at once; Init, Deinit, class service
 * requests and stop failures arrive as device service event bits in the same owner.
 * Endpoint stops are never waited for: when a handler returns, the endpoint functions
 * it called have taken effect (state changed, every request called back); only the
 * endpoints' own hardware steps and request starts wait for a stop to end.
 *
 * @note 因此 SET_CONFIGURATION、SET_INTERFACE 的状态阶段可能早于旧绑定端点停稳；总线
 *       串行，停止写入后仍发出的旧包排在状态事务之前，但换主机不保证。
 *       Hence the status stage of SET_CONFIGURATION or SET_INTERFACE may precede the
 *       quiescence of the old binding's endpoints; the bus is serial, so old packets
 *       sent after the stop is written precede the status transaction, which another
 *       host does not guarantee.
 * @note owner 一轮顺序（DeviceService 定）：ServiceHardware（后端按硬件顺序报告端点
 *       完成、总线事件、SETUP，核心当场处理）；设备事件位，依次 STOP_FAILED_EVENT、
 *       生命周期推进（LIFECYCLE/STOPS_ENDED）、ENABLE_EVENT、SERVICE_EVENT；最后启动
 *       端点。
 *       Owner pass order (set by DeviceService): ServiceHardware (the backend reports
 *       endpoint completions, bus events and SETUPs in hardware order, handled at
 *       once); device event bits in the order STOP_FAILED_EVENT, lifecycle advance
 *       (LIFECYCLE/STOPS_ENDED), ENABLE_EVENT, SERVICE_EVENT; then endpoint starts.
 * @note 同一次状态读取的事件按此顺序报告：总线复位、端点完成（EP0 的在 SETUP 之前）、
 *       SETUP、挂起和恢复（最后报告的与硬件当前状态一致）、断开。断开总是最后：拔出、
 *       重插和主机复位落在同一次读取时，先报的复位初始化设备，随后的断开又将其
 *       Deinitialize，直到主机下次复位（枚举重试）。目前只有 STM32 OTG 报告断开。
 *       Events of one status read are reported in this order: bus reset, endpoint
 *       completions (EP0 ones before the SETUP), SETUP, suspend and resume (the one
 *       reported last agrees with the hardware), disconnect. Disconnect is always last:
 *       when unplug, replug and the host's reset fall into one read, the reset
 *       initializes the device and the disconnect then deinitializes it again until the
 *       host's next reset (an enumeration retry). Only STM32 OTG reports a disconnect.
 * @note 生命周期仅 4 个 owner 状态（LifecycleState），与 Init/Deinit 意图
 *       （enable_requested_）、Start/Stop 意图（running_requested_）和 inited_ 正交。
 *       任意上下文的 Start/Stop/Init/Deinit 只写意图并发布事件，硬件与状态转换都在
 *       单一 owner 中执行：
 *
 *       // clang-format off
 *       | 当前态   | 条件 / 事件                       | 动作与目标态                |
 *       |----------|-----------------------------------|-----------------------------|
 *       | STOPPED  | running==RUNNING && CanAttach()   | StartController -> RUNNING  |
 *       | STOPPED  | CAS(STOP_PENDING->STOPPED) && inited | Deinit -> STOPPING       |
 *       | RUNNING  | CAS(STOP_PENDING->STOPPED)        | Deinit -> STOPPING          |
 *       | RUNNING  | STOP_FAILED                       | Halt -> STOPPED/FAULT       |
 *       | STOPPING | !AnyStopPending()                 | Halt/CloseAll -> STOPPED/FLT|
 *       | STOPPING | STOP_FAILED                       | Halt/CloseAll -> STOPPED/FLT|
 *       | FAULT    | 生命周期事件                      | 忽略（仍交付 SERVICE_EVENT）|
 *       // clang-format on
 *
 *       Lifecycle has exactly 4 owner-only states (LifecycleState), orthogonal to
 *       enable_requested_, running_requested_ and inited_. Start/Stop/Init/Deinit from
 *       any context only write intent and post events; all hardware and state
 *       transitions run in the single owner.
 * @note 合法状态：未初始化时闸门 CLOSED、未配置、EP0 关闭、无控制传输；已配置蕴含
 *       已初始化；每个处理函数返回时闸门等于 (已初始化, 挂起, 已配置) 决定的值。
 *       Legal states: while uninitialized the gate is CLOSED, the device unconfigured,
 *       EP0 closed and no control transfer open; configured implies initialized; when a
 *       handler returns the gate equals the value given by (initialized, suspended,
 *       configured).
 */
class DeviceCore
{
 public:
  /// SET_ADDRESS 的地址写在哪个阶段 / Stage at which the SET_ADDRESS address is written
  enum class AddressStage : uint8_t
  {
    BEFORE_STATUS,   ///< 收到 SETUP，状态 IN 之前 / SETUP received, before status IN
    STATUS_COMPLETE  ///< 状态 IN 已完成 / Status IN completed
  };

  /**
   * @brief 构造 / Construct
   * @param service 本控制器的设备服务（后端自身）/ This controller's device service
   *        (the backend itself)
   * @param pool 端点池，EP0 已经 SetEndpoint0 / Endpoint pool with EP0 already set
   * @param spec USB 规范版本 / USB specification release
   * @param speed 控制器能跑的最高速度，FULL 或 HIGH / Highest speed of the
   *        controller, FULL or HIGH
   * @param packet_size EP0 包长；HIGH 时必须为 64 / EP0 packet size; 64 for HIGH
   * @param vid 厂商 ID / Vendor ID
   * @param pid 产品 ID / Product ID
   * @param bcd bcdDevice
   * @param languages 字符串语言包 / String language packs
   * @param configs 每个配置的类列表 / Class list of each configuration
   * @param uid 序列号字符串后缀，可为空（构造期间拷贝，无需调用方保活） / Serial-number
   *            suffix, may be empty (copied during construction)
   * @note 调用者：后端设备构造，在控制器中断使能之前。建组合层、分配控制缓冲、写设备
   *       描述符，并向 service 设置设备事件处理程序。只在这里分配内存。
   *       Caller: the backend device's constructor, before the controller interrupt is
   *       enabled. Builds the composition, allocates the control buffer, writes the
   *       device descriptor and sets the device event handler on service. Memory is
   *       allocated here only.
   */
  DeviceCore(
      DeviceService& service, EndpointPool& pool, USBSpec spec, Speed speed,
      DeviceDescriptor::PacketSize0 packet_size, uint16_t vid, uint16_t pid, uint16_t bcd,
      const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
      ConstRawData uid = {nullptr, 0});

  /// 经基类指针销毁后端设备 / Destroy a backend device through the base class
  virtual ~DeviceCore() = default;
  /// 不可复制 / Not copyable
  DeviceCore(const DeviceCore&) = delete;
  /// 不可复制赋值 / Not copy-assignable
  DeviceCore& operator=(const DeviceCore&) = delete;

  /**
   * @brief 请求初始化 / Request initialization
   * @note 任何上下文。记下"要启用"，发布 ENABLE_EVENT；owner 中未初始化时打开 EP0、闸门
   *       改为 EP0、调用 OnControlReady。处理程序可能在返回前运行。后端的中断线使能晚于
   *       本调用时，请求在使能后才被处理（见 Start）。
   *       Any context. Records "enabled" and publishes ENABLE_EVENT; in the owner, if not
   *       initialized, EP0 is opened, the gate becomes EP0 and OnControlReady runs. The
   *       handler may run before this returns. If the backend enables its interrupt line
   *       after this call, the request is served once it does (see Start).
   */
  void Init(bool in_isr);

  /**
   * @brief 请求反初始化 / Request deinitialization
   * @note 任何上下文。记下"不启用"，发布 ENABLE_EVENT；owner 中已初始化时按 Deinitialize
   *       收尾。
   *       Any context. Records "not enabled" and publishes ENABLE_EVENT; in the owner,
   *       if initialized, it winds down as Deinitialize does.
   */
  void Deinit(bool in_isr);

  /**
   * @brief 请求启动控制器并接上总线（异步意图）/ Request starting the controller and
   *        attaching to the bus (asynchronous intent)
   * @note 任何上下文，不等待、不直接访问硬件。写 running_requested_ = INTENT_RUNNING
   *       并发布 DeviceService::LIFECYCLE_EVENT；owner 在 STOPPED 且 CanAttach() 为
   *       true 时调用 StartController()。不取消进行中的 STOPPING，待其停稳并满足最短
   *       断开时间后重新接上。
   *       Any context, non-blocking, never touches hardware directly. Sets
   *       running_requested_ = INTENT_RUNNING and posts
   *       DeviceService::LIFECYCLE_EVENT; the owner calls StartController() once
   *       STOPPED and CanAttach() is true. Does not cancel an in-progress STOPPING;
   *       reattaches after it settles and the minimum detach time elapses.
   */
  void Start(bool in_isr);

  /**
   * @brief 请求断开总线并停止控制器（异步意图）/ Request detaching from the bus and
   *        stopping the controller (asynchronous intent)
   * @note 任何上下文，不等待。写 running_requested_ = INTENT_STOP_PENDING 并发布
   *       DeviceService::LIFECYCLE_EVENT；owner 用 CAS 认领后 Deinitialize、进入
   *       STOPPING，所有端点停止结束后调用 HaltController() 并启动最短断开计时。
   *       STOPPED 且 !inited_ 时幂等。owner 认领前收到 Start() 则取消此次停机。
   *       Any context, non-blocking. Sets running_requested_ = INTENT_STOP_PENDING and
   *       posts DeviceService::LIFECYCLE_EVENT; the owner claims it via CAS,
   *       deinitializes, enters STOPPING until all endpoint stops end, then calls
   *       HaltController() and arms the minimum detach timer. Idempotent when STOPPED
   *       and !inited_. A Start() before the CAS cancels the stop.
   */
  void Stop(bool in_isr);

 protected:
  /// @name 后端在 ServiceHardware 中调用（owner）/ Called by the backend from
  ///       ServiceHardware (owner)
  /// @{

  /**
   * @brief 收到 SETUP，当场处理 / A SETUP arrived; handle it at once
   * @param in_isr owner 是否在中断中，同 ServiceHardware / Whether the owner is in an
   *        ISR, as for ServiceHardware
   * @param setup 8 字节 SETUP，只在本调用内读 / The 8-byte SETUP, read during this call
   *        only
   * @note 未初始化时忽略。否则依次：旧传输被类接受过则调用其 OnControlAbort；EP0 IN、
   *       OUT 各 Flush（上一传输以协议 STALL 结束时改为 ClearStall），旧请求以 ABORTED
   *       回调，核心忽略；然后分发新请求。EP0 IN、OUT 各一个槽、一次一个请求；Flush
   *       依赖 Endpoint::StopHardware 规则 5：停止仍未结束且槽未归还时，新应答借不到槽
   *       （BUSY），按分发失败 StallTransfer，主机重试，核心不等待。旧传输排队的应答
   *       不会发给新传输（见 Endpoint::StartHardware），被挡住的以 FAILED 或 ABORTED
   *       结束并被忽略。可能调用 EP0 和数据端点的后端函数（嵌套在 ServiceHardware 里）。
   *       Ignored when not initialized. Otherwise, in order: if a class accepted the old
   *       transfer, its OnControlAbort is called; EP0 IN and OUT are each flushed
   *       (ClearStall instead when the previous transfer ended in a protocol stall), old
   *       requests are called back with ABORTED and ignored; then the new request is
   *       dispatched. EP0 IN and OUT use one slot each and one request at a time; the
   *       flushes rely on rule 5 of Endpoint::StopHardware: if the stop is still pending
   *       and the slot was not given back, the new reply gets no slot (BUSY), counts as
   *       a failed dispatch and is refused (StallTransfer), the host retries; the core
   *       never waits. A queued reply of the old transfer never goes to the new one (see
   *       Endpoint::StartHardware); the held-off reply ends with FAILED or ABORTED and
   *       is ignored. May call backend functions of EP0 and data endpoints (nested in
   *       ServiceHardware).
   */
  void OnSetup(bool in_isr, const SetupPacket& setup);

  /**
   * @brief 总线复位 / Bus reset
   * @param in_isr owner 是否在中断中，同 ServiceHardware / Whether the owner is in an
   *        ISR, as for ServiceHardware
   * @param speed 复位后协商出的速度，不得高于构造时的速度 / Speed negotiated by the
   *        reset; not above the construction speed
   * @note 依次：Deinitialize；把 speed 存进设备服务（速度只存这一份）；清挂起；记下要
   *       启用时 Initialize。后端在报告前完成自己的复位记账，并已报告所有未结束的停止
   *       （见 Endpoint::StopHardware）。
   *       In order: Deinitialize; store speed in the device service (the only copy of
   *       the speed); clear suspended; Initialize if enabled is recorded. The backend
   *       does its own reset bookkeeping before reporting and has reported every
   *       pending stop by then (see Endpoint::StopHardware).
   */
  void OnBusReset(bool in_isr, Speed speed);

  /// 总线挂起：记下挂起，闸门关闭，在途请求不停止 / Bus suspend: record suspended,
  /// close the gate; requests in flight are not stopped
  void OnSuspend(bool in_isr);

  /// 总线恢复：清挂起，闸门按状态重开，排队请求启动 / Bus resume: clear suspended,
  /// reopen the gate from the state; queued requests start
  void OnResume(bool in_isr);

  /**
   * @brief 断开（VBUS 消失等） / Disconnect (VBUS lost and the like)
   * @note Deinitialize，清挂起；之后的复位按记下的启用决定。
   *       Deinitialize, clear suspended; a later reset follows the recorded enable.
   */
  void OnDisconnect(bool in_isr);

  /**
   * @brief 帧起始 / Start of frame
   * @param in_isr owner 是否在中断中，同 ServiceHardware / Whether the owner is in an
   *        ISR, as for ServiceHardware
   * @param frame 帧号（11 位），0xffff 表示不知道 / Frame number (11 bits), 0xffff
   *        when unknown
   * @param microframe 微帧 0-7，0xff 表示只报告整帧 / Microframe 0-7, 0xff for whole
   *        frames only
   * @note 已配置时转给当前配置的类，否则什么也不做；核心不存帧号。
   *       Forwarded to the classes of the current configuration when configured,
   *       otherwise nothing; the core keeps no frame number.
   */
  void OnStartOfFrame(bool in_isr, uint16_t frame, uint8_t microframe = 0xffU);

  /// 是否已初始化（EP0 已打开）；仅 owner / Whether initialized (EP0 open); owner only
  bool IsInited() const { return inited_; }
  /// 控制器是否处于 RUNNING 态；仅 owner / Whether controller is RUNNING; owner only
  bool IsRunning() const { return state_ == LifecycleState::RUNNING; }

  /// @}
  /// @name 后端实现 / Implemented by the backend
  /// @{

  /**
   * @brief 写设备地址 / Write the device address
   * @param address 主机给的地址 0-127 / Address from the host, 0-127
   * @param stage BEFORE_STATUS 在发状态 IN 之前调用，STATUS_COMPLETE 在状态 IN 完成后
   *        调用；后端在控制器要求的那一次写入。
   *        BEFORE_STATUS is called before the status IN is sent, STATUS_COMPLETE after
   *        it completed; the backend writes at the one its controller needs.
   * @note 仅 owner / Owner only
   */
  virtual void SetAddress(uint8_t address, AddressStage stage) = 0;

  /**
   * @brief 让 EP0 准备接收下一个 SETUP / Make EP0 ready for the next SETUP
   * @note 仅 owner；Initialize 末尾和每个控制传输的状态阶段以 OK 完成时调用，被取代、
   *       STALL 或中止的传输之后不调用。默认什么也不做。Initialize 末尾调用时，上一次
   *       Deinitialize 关 EP0 的停止可能未结束，EP0 的 CloseHardware、ConfigureHardware
   *       会在之后到来；它们不得撤销这里做的准备（见 Endpoint::CloseHardware）。
   *       Owner only; called at the end of Initialize and when a control transfer's
   *       status stage completes with OK, never after a superseded, stalled or aborted
   *       transfer. Does nothing by default. When called at the end of Initialize, the
   *       stop of EP0 from the last Deinitialize may still be pending and EP0's
   *       CloseHardware and ConfigureHardware come afterwards; they must not undo what
   *       this prepared (see Endpoint::CloseHardware).
   */
  virtual void OnControlReady() {}

  /**
   * @brief 启动控制器并接上总线（仅 owner）/ Start the controller and attach (owner only)
   * @note 仅在 DeviceCore 处于 STOPPED 且 CanAttach() 为 true 时调用。不得触碰 owner
   *       之外的生命周期状态；硬件中断线须在后端构造完成时已具备唤醒能力。
   *       Called only when STOPPED and CanAttach() is true. Backend IRQ line must be
   *       capable of waking the owner upon construction.
   */
  virtual void StartController(bool in_isr) = 0;

  /**
   * @brief 断开总线并尝试让控制器静止（仅 owner）/ Detach and halt the controller
   *        (owner only)
   * @return HaltResult::QUIESCENT：硬件已停稳并启动最短断开计时（DetachTimer::Arm）；
   *         HaltResult::FAULT：停机失败，DeviceCore 永久锁存 FAULT，随后调用
   *         CloseAllEndpoints() 使未停稳的直驱 DMA 槽继续钉住至硬复位。
   *         HaltResult::QUIESCENT: hardware quiescent and minimum detach timer armed;
   *         HaltResult::FAULT: halt failed, DeviceCore latches FAULT permanently and
   *         CloseAllEndpoints() pins stalled direct-DMA slots until hard reset.
   */
  virtual HaltResult HaltController(bool in_isr) = 0;

  /**
   * @brief 后端此刻是否允许重新接通总线（仅 owner）/ Whether the backend allows
   *        attaching now (owner only)
   * @note 带最短断开时间的后端返回 detach_.Elapsed()。
   *       Backends with a minimum detach time return detach_.Elapsed().
   */
  virtual bool CanAttach() const { return true; }

  /// @}

 private:
  /// Init、Deinit 发布：重新比较"要启用"与"已初始化" / Published by Init and Deinit:
  /// compare "enabled" with "initialized" again
  static constexpr uint32_t ENABLE_EVENT = 1U << 0U;
  static_assert(DeviceClass::SERVICE_EVENT != ENABLE_EVENT &&
                    DeviceService::LIFECYCLE_EVENT != ENABLE_EVENT &&
                    DeviceService::LIFECYCLE_EVENT != DeviceClass::SERVICE_EVENT,
                "event bits must differ");

  /// 控制器生命周期状态（仅 owner）/ Controller lifecycle state (owner only)
  enum class LifecycleState : uint8_t
  {
    STOPPED,   ///< 已断开或尚未启动 / Detached or not started yet
    RUNNING,   ///< 已调用 StartController / StartController has been called
    STOPPING,  ///< 已开始停机收尾，等待端点停稳 / Unwinding; awaiting stop completion
    FAULT      ///< HaltController 返回 FAULT，永久锁存 / Permanent fault latch
  };

  /// 控制传输阶段 / Control transfer phase
  enum class Phase : uint8_t
  {
    IDLE,        ///< 没有控制传输 / No control transfer
    DATA_IN,     ///< IN 数据阶段，状态 OUT 已挂 / IN data stage, status OUT armed
    DATA_OUT,    ///< OUT 数据阶段 / OUT data stage
    STATUS_IN,   ///< 状态 IN 在途 / Status IN in flight
    STATUS_OUT,  ///< IN 数据发完，等状态 OUT / IN data sent, awaiting status OUT
  };

  /// 设备事件处理（owner）：STOP_FAILED 时收尾停机，推进生命周期，按 enable_requested_
  /// 处理 ENABLE_EVENT；SERVICE_EVENT 总被分发（FAULT 下亦然）
  /// Device event handler (owner): finish halt on STOP_FAILED, advance the lifecycle,
  /// handle ENABLE_EVENT per enable_requested_; SERVICE_EVENT is always dispatched
  /// (even in FAULT)
  void HandleDeviceEvents(bool in_isr, uint32_t events);
  /// 按当前意图与条件推进 4 态生命周期 / Advance the 4-state lifecycle machine
  void AdvanceLifecycle(bool in_isr);
  /// 调用 HaltController 并关闭所有端点 / Call HaltController and close all endpoints
  void FinishHalt(bool in_isr);

  /// 打开 EP0、置已初始化、更新闸门、OnControlReady / Open EP0, set initialized,
  /// update the gate, OnControlReady
  void Initialize(bool in_isr);

  /// 回到未初始化：中止控制传输，SetConfiguration(0)，关 EP0，闸门 CLOSED；未初始化时
  /// 无操作。这些 Close 的停止可未结束，之后的 Initialize 照常 Configure EP0
  /// Return to uninitialized: abort control, SetConfiguration(0), close EP0, gate CLOSED;
  /// no-op when uninitialized. The Close stops may still be pending; a later Initialize
  /// configures EP0 all the same
  void Deinitialize(bool in_isr);

  /// 按 (已初始化, 挂起, 已配置) 设置设备服务的闸门 / Set the device service's gate
  /// from (initialized, suspended, configured)
  void UpdateGate();

  /// 分发 setup_：标准请求或类、厂商请求；非 OK 时调用者 STALL / Dispatch setup_ as a
  /// standard or a class/vendor request; on non-OK the caller stalls
  ErrorCode Dispatch(bool in_isr);

  /// 标准请求；SYNCH_FRAME 总是 NOT_SUPPORT / Standard requests; SYNCH_FRAME is always
  /// NOT_SUPPORT
  ErrorCode HandleStandard(bool in_isr);

  /// GET_DESCRIPTOR / GET_DESCRIPTOR
  ErrorCode SendDescriptor(bool in_isr);

  /**
   * @brief 类和厂商请求 / Class and vendor requests
   * @note 设备为接收者的厂商请求先给 BOS；接口、端点为接收者的交给拥有它的类的
   *       OnControlRequest。
   *       Vendor requests to the device go to the BOS first; requests to an interface or
   *       an endpoint go to the owning class's OnControlRequest.
   */
  ErrorCode HandleClassOrVendor(bool in_isr);

  /// 开始 IN 数据阶段：按 wLength 截短，先挂状态 OUT，再发第一包 / Start the IN data
  /// stage: truncate to wLength, arm the status OUT, then send the first packet
  void StartIn(bool in_isr, ConstRawData data);

  /// 把下一包 IN 数据拷进 EP0 的槽并提交；最后一包带 zlp / Copy the next IN packet into
  /// EP0's slot and submit it; the last one carries zlp
  void SendNextIn(bool in_isr);

  /// 为 OUT 数据阶段挂下一包接收 / Arm the next packet of the OUT data stage
  void ReceiveNextOut(bool in_isr);

  /// 发状态 IN（零长度包）/ Send the status IN (a zero-length packet)
  void StatusIn(bool in_isr);

  /// 清空传输状态并取走原类指针 / Clear transfer state and return owning class
  inline DeviceClass* ClearTransfer()
  {
    DeviceClass* item = control_class_;
    control_class_ = nullptr;
    phase_ = Phase::IDLE;
    in_data_ = {nullptr, 0};
    transferred_ = 0U;
    return item;
  }

  /// 传输正常结束：阶段回到空闲，类 OnControlComplete，OnControlReady / Normal end:
  /// phase back to idle, class OnControlComplete, OnControlReady
  void Finish(bool in_isr);

  /// 拒绝传输：中止它，再 Stall EP0 IN 和 OUT / Refuse the transfer: abort it, then
  /// Stall EP0 IN and OUT
  void StallTransfer(bool in_isr);

  /// 阶段回到空闲；类接受过的传输调用其 OnControlAbort / Phase back to idle; a transfer a
  /// class accepted gets its OnControlAbort
  void AbortTransfer(bool in_isr);

  /**
   * @brief EP0 IN 完成 / EP0 IN completion
   * @note 只在 DATA_IN、STATUS_IN 且 result 为 OK 时动作；其他（包括 Flush 交付的旧
   *       请求）忽略，阶段已不匹配。
   *       Acts only in DATA_IN or STATUS_IN with OK; anything else (old requests a
   *       flush delivers included) is ignored, as the phase no longer matches.
   */
  void InComplete(bool in_isr, const Endpoint::Completion& completion);

  /**
   * @brief EP0 OUT 完成 / EP0 OUT completion
   * @note DATA_OUT：拷贝数据，收齐交 OnControlData；DATA_IN（主机提前发状态 OUT）或
   *       STATUS_OUT：Flush EP0 IN 后 Finish，不再发数据。其他忽略。交回槽。
   *       DATA_OUT: copy the data and hand it to OnControlData when complete; DATA_IN
   *       (the host sent the status OUT early) or STATUS_OUT: flush EP0 IN, then Finish
   *       and send no more data. Anything else is ignored. The slot is handed back.
   */
  void OutComplete(bool in_isr, const Endpoint::Completion& completion);

  /// @name 构造时固定 / Fixed at construction
  /// @{
  DeviceService& service_;  ///< 设备服务（含速度和闸门）/ Device service (speed, gate)
  /// 端点池；EP0 每次经 GetEndpoint0In/Out 取 / Endpoint pool; EP0 is fetched through
  /// GetEndpoint0In/Out each time
  EndpointPool& pool_;
  const Speed max_speed_;  ///< 控制器最高速度 / Highest controller speed
  /// 设备描述符，类的改写已在构造时完成 / Device descriptor, class rewrite done at
  /// construction
  DeviceDescriptor device_desc_;
  DeviceComposition composition_;  ///< 类与配置 / Classes and configurations
  /// 控制缓冲：OUT 数据阶段和核心自己的小应答 / Control buffer: OUT data stage and
  /// the core's own short answers
  RawData control_buffer_{nullptr, 0};
  /// @}

  /**
   * @brief 应用是否要求启用 / Whether the application asked for the device enabled
   * @note Init、Deinit 在任何上下文写；设备事件处理程序和 OnBusReset 在 owner 中读。
   *       Written by Init and Deinit in any context; read in the owner by the device
   *       event handler and OnBusReset.
   */
  std::atomic<uint32_t> enable_requested_{0U};
  /// running_requested_ 编码：无待消费停机（空闲或已认领停机）/ 要求运行 /
  /// 待一次性认领的停止请求
  static constexpr uint32_t INTENT_STOPPED = 0U;
  static constexpr uint32_t INTENT_RUNNING = 1U;
  static constexpr uint32_t INTENT_STOP_PENDING = 2U;
  /// 应用运行/停止意图（Start 写 RUNNING，Stop 写 STOP_PENDING，owner CAS 消费）
  std::atomic<uint32_t> running_requested_{INTENT_STOPPED};

  /// @name 仅 owner / Owner only
  /// @{
  /// 控制器生命周期 4 状态 / 4-state controller lifecycle
  LifecycleState state_ = LifecycleState::STOPPED;
  /// 已初始化（EP0 打开）：Initialize、Deinitialize 写 / Initialized (EP0 open):
  /// written by Initialize and Deinitialize
  bool inited_ = false;
  /**
   * @brief 总线挂起 / Bus suspended
   * @note OnSuspend、OnResume、OnBusReset、OnDisconnect 写，UpdateGate 读。
   *       Written by OnSuspend, OnResume, OnBusReset, OnDisconnect; read by UpdateGate.
   */
  bool suspended_ = false;
  /// 当前控制传输的阶段 / Phase of the current control transfer
  Phase phase_ = Phase::IDLE;
  /// 当前 SETUP；phase_ 不为 IDLE 时有效 / Current SETUP; valid while phase_ is not IDLE
  SetupPacket setup_{};
  /// 接受了当前传输的类；标准请求为 nullptr / Class that accepted the current
  /// transfer; nullptr for standard requests
  DeviceClass* control_class_ = nullptr;
  /// IN 数据阶段要发的全部数据（已截短）/ All data of the IN data stage (truncated)
  ConstRawData in_data_{nullptr, 0};
  /// 数据阶段已传输的字节数（IN 已提交、OUT 已收到）/ Bytes of the data stage moved
  /// so far (submitted for IN, received for OUT)
  size_t transferred_ = 0;
  /// @}
};

}  // namespace LibXR::USB
