#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "daplink_v2_def.hpp"
#include "daplink_v2_framing.hpp"
#include "daplink_v2_jtag.hpp"
#include "daplink_v2_swd.hpp"
#include "daplink_v2_wake.hpp"
#include "device_class.hpp"
#include "ep.hpp"
#include "gpio.hpp"
#include "libxr_cb.hpp"
#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "libxr_type.hpp"
#include "structure/slot_pool.hpp"
#include "winusb_msos20.hpp"

namespace LibXR::USB
{
#ifndef LIBXR_USB_DAPLINK_V2_BUILD_CONFIG_DEFINED
#define LIBXR_USB_DAPLINK_V2_BUILD_CONFIG_DEFINED
/// DAP v2 的编译配置；profile 头文件可以先定义它 / Build configuration of DAP v2; a
/// profile header may define it first
namespace DapLinkV2BuildConfig
{
/// 是否编入 JTAG 支持；未包含 profile 头文件时为 true / Whether JTAG support is
/// compiled in; true when no profile header is included
static constexpr bool ENABLE_JTAG = true;
}  // namespace DapLinkV2BuildConfig
#endif

/**
 * @class DapLinkV2Class
 * @brief CMSIS-DAP v2（批量）USB 类 / CMSIS-DAP v2 (bulk) USB class
 *
 * 一个厂商接口，两个批量端点：OUT 收命令，IN 发响应；由 WinUSB 绑定。支持 SWD 和
 * JTAG（daplink_v2_profile_swd.hpp 可去掉 JTAG），可选 nRESET。
 * One vendor interface with two bulk endpoints: OUT receives commands, IN sends
 * responses; WinUSB binds it. SWD and JTAG (daplink_v2_profile_swd.hpp leaves JTAG
 * out), optional nRESET.
 *
 * @note 三种上下文。owner（设备的串行执行者）：WriteDescriptors、BindEndpoints、
 *       UnbindEndpoints、端点完成回调和 OnService；它把 OUT 包拼成命令交给 Step 线程，
 *       并把暂存的响应提交给 IN。Step 线程（应用调用 Step() 的线程）：执行命令，SWD 和
 *       JTAG 只在这里访问；没有暂存响应在排队时，它把响应直接写进借来的 IN 槽并在本线程
 *       提交，Submit 可能就地运行 owner。设置函数（SetInfoStrings、SetJtag、
 *       SetCommandHook）在设备启动前调用。
 *       Three contexts. The owner (the device's serialized executor): WriteDescriptors,
 *       BindEndpoints, UnbindEndpoints, the endpoint completion callbacks and OnService;
 *       it assembles OUT packets into commands for the Step thread and submits staged
 *       responses to IN. The Step thread (the thread that calls Step()): executes the
 *       commands and is the only one to touch SWD and JTAG; with no staged response
 *       waiting it writes the response straight into a borrowed IN slot and submits it
 *       from this thread, where Submit may run the owner in place. The setters
 *       (SetInfoStrings, SetJtag, SetCommandHook) are called before the device starts.
 * @note 会话：每次绑定和解绑使 epoch_ 加一。命令带着收到时的 epoch，Step 线程据此丢弃
 *       旧会话的命令和响应，并在自己的线程里关闭 SWD、恢复默认状态（SyncSession）。
 *       Session: every bind and unbind adds one to epoch_. A command carries the epoch
 *       it was received in; with it the Step thread drops commands and responses of an
 *       old session, and it closes SWD and restores the defaults in its own thread
 *       (SyncSession).
 *
 * @tparam SwdPort SWD 链路类型 / SWD link type
 * @tparam DefaultDapPacketSize 全速批量下的 DAP 包长下限 / DAP packet size the
 *         response slots must at least hold
 * @tparam AdvertisedPacketCount DAP_Info 通告的在途命令数（实际最多 4）/ Commands in
 *         flight announced by DAP_Info (4 at most in effect)
 * @tparam MaxDapPacketSize 主机可见的 DAP 包长上限 / Upper bound of the DAP packet size
 *         the host sees
 */
template <typename SwdPort, uint16_t DefaultDapPacketSize = 512u,
          uint8_t AdvertisedPacketCount = 8u, uint16_t MaxDapPacketSize = 1024u>
class DapLinkV2Class : public DeviceClass
{
 public:
  /// 编译期是否包含 JTAG 支持 / Whether JTAG support is compiled in
  static constexpr bool JTAG_ENABLED = DapLinkV2BuildConfig::ENABLE_JTAG;
  /// 默认的接口字符串 / Default interface string
  static constexpr const char* DEFAULT_INTERFACE_STRING = "CMSIS-DAP v2";

  /// DAP_Info 返回的字符串；空指针项返回空字符串 / Strings returned by DAP_Info; a null
  /// entry yields an empty string
  using InfoStrings = Detail::DapLinkV2InfoStrings;

  /**
   * @brief 命令钩子，在标准分发之前调用 / Command hook called before the standard
   *        dispatch
   * @return true：命令已处理（响应已写）/ true: the command was handled (the response,
   *         if any, written)
   */
  using CommandHookFun = Detail::DapCommandHookFun;

  /**
   * @brief 厂商命令长度钩子 / Vendor command length hook
   *
   * req 指向一条厂商命令（0x80..0x9F），avail 是从它开始已有的字节数；能确定这条命令的
   * 完整长度时写入 len 并返回 true。只做解析，不阻塞：它也在 USB owner 上下文（可能是中
   * 断）里判断收包是否完整时调用。
   * req points at one vendor command (0x80..0x9F) and avail is the number of bytes
   * present from there; when the whole length of that command is known, write it to len
   * and return true. Parsing only, never blocking: it is also called in the USB owner
   * context (possibly an interrupt) to decide whether a received command is complete.
   */
  using CommandLengthHookFun = Detail::DapCommandLengthHookFun;

  /**
   * @brief 标准命令完成钩子，在标准分发结束后、响应提交前同步调用 / Post-dispatch
   *        completion hook invoked synchronously after standard command execution and
   *        before the response buffer is submitted or released
   *
   * 仅对未由 `CommandHookFun` 拦截的标准命令触发（涵盖单条命令、`DAP_ExecuteCommands` /
   * `DAP_QueueCommands` 内每条子命令及 `ExecuteExternal()`）；`resp` 与 `out_len` 为标准
   * 处理器写入的实际回复，仅在回调期间有效。
   * Triggered only for standard commands not handled by `CommandHookFun` (covering
   * single commands, every subcommand inside `DAP_ExecuteCommands` /
   * `DAP_QueueCommands`, and `ExecuteExternal()`); `resp` and `out_len` hold the actual
   * reply written by the standard handler and remain valid for the callback duration.
   */
  using CommandPostHookFun = Detail::DapCommandPostHookFun;

  /// 会话复位闸门：返回 false 时，USB 绑定/解绑不复位 SWD 与 DAP 状态 / Session reset
  /// gate: when it returns false, a USB bind/unbind does not reset the SWD and DAP state
  using SessionResetGateFun = Detail::DapSessionResetGateFun;

  /**
   * @brief 构造 / Construct
   * @param data_in_ep_num 批量 IN 端点号 / Bulk IN endpoint number
   * @param data_out_ep_num 批量 OUT 端点号 / Bulk OUT endpoint number
   * @param swd_link SWD 链路，须比本对象长寿 / SWD link; must outlive this object
   * @param nreset_gpio 可选的 nRESET 引脚 / Optional nRESET pin
   * @param interface_string 接口字符串，须保持有效 / Interface string; must stay valid
   * @note 不碰 SWD/JTAG，不起线程；命令由应用线程循环调用 Step() 执行。
   *       Touches neither SWD nor JTAG and starts no thread; commands run when the
   *       application thread calls Step() in a loop.
   */
  explicit DapLinkV2Class(Endpoint::EPNumber data_in_ep_num,
                          Endpoint::EPNumber data_out_ep_num, SwdPort& swd_link,
                          LibXR::GPIO* nreset_gpio = nullptr,
                          const char* interface_string = DEFAULT_INTERFACE_STRING)
      : swd_(swd_link),
        interface_string_(interface_string),
        data_in_num_(data_in_ep_num),
        data_out_num_(data_out_ep_num),
        data_out_cb_(
            Callback<const Endpoint::Completion&>::Create(OnDataOutCompleteStatic, this)),
        data_in_cb_(
            Callback<const Endpoint::Completion&>::Create(OnDataInCompleteStatic, this))
  {
    swj_pins_.nreset_gpio = nreset_gpio;
  }

  /// 设置 DAP_Info 的字符串；启动前 / Set the DAP_Info strings; before start
  void SetInfoStrings(const InfoStrings& info) { framing_.SetInfoStrings(info); }

  /**
   * @brief 设置 JTAG 后端 / Set the JTAG backend
   * @param jtag JTAG 驱动，其时钟设为当前 SWJ 时钟；未编译 JTAG 时忽略。
   *        JTAG driver, its clock set to the current SWJ clock; ignored when JTAG is not
   *        compiled in.
   * @note 启动前调用。 / Call before start.
   */
  void SetJtag(LibXR::Debug::Jtag* jtag)
  {
    if constexpr (JTAG_ENABLED)
    {
      jtag_.SetJtag(jtag, swj_clock_hz_);
    }
    else
    {
      (void)jtag;
    }
  }

  /// DAP 会话状态；在 Step 线程里或 Step 不运行时读 / DAP session state; read in the
  /// Step thread or while Step does not run
  const LibXR::USB::DapLinkV2Def::State& GetState() const { return dap_state_; }

  /// 端点已绑定（主机已配置本接口）；任何上下文 / The endpoints are bound (the host
  /// has configured this interface); any context
  bool IsInited() const { return in_ep_ref_.load(std::memory_order_acquire) != nullptr; }

  /**
   * @brief 注册命令钩子，ctx 原样传回；启动前 / Register the command hook, ctx passed
   *        through; before start
   *
   * 给出 length 时，DAP_ExecuteCommands / DAP_QueueCommands 里也可以包含厂商命令
   * （0x80..0x9F），并在整包接收拼装阶段按长度判断完整性。不给 length 时，含厂商命令的
   * 批次回 DAP_ERROR。
   * With length, DAP_ExecuteCommands / DAP_QueueCommands may also contain vendor
   * commands (0x80..0x9F) and whole-packet receive framing can determine their length.
   * Without length a batch containing a vendor command answers DAP_ERROR.
   *
   * @param hook      命令处理钩子 / Command handler hook
   * @param ctx       钩子上下文，原样传回 / Hook context passed through
   * @param length    可选的厂商命令长度钩子 / Optional vendor command length hook
   * @param post_hook 可选的标准命令完成钩子 / Optional post-dispatch completion hook
   */
  void SetCommandHook(CommandHookFun hook, void* ctx = nullptr,
                      CommandLengthHookFun length = nullptr,
                      CommandPostHookFun post_hook = nullptr)
  {
    framing_.SetCommandHook(hook, ctx, length, post_hook);
  }

  /**
   * @brief 注册会话复位闸门，ctx 原样传回；启动前 / Register the session reset gate, ctx
   *        passed through; before start
   *
   * 探针被 USB 以外的传输（ExecuteExternal）占用时，USB 绑定或解绑默认会关闭 SWD 并复位
   * DAP 状态。闸门在 Step 线程复位之前调用；返回 false 时只记下新的 epoch 并清掉解绑置位
   * 的中止位，SWD 与 DAP 状态保持不变。绑定变化前收到的 USB 命令仍按旧 epoch 丢弃。
   * When a transport other than USB (ExecuteExternal) owns the probe, a USB bind/unbind
   * would otherwise close SWD and reset the DAP state. The gate is called in the Step
   * thread before the reset; when it returns false, only the new epoch is recorded and
   * the abort bit is cleared, keeping SWD and DAP state intact. USB commands received
   * before the binding change are still dropped as stale.
   *
   * @param gate 会话复位闸门回调 / Session reset gate callback
   * @param ctx  回调上下文 / Callback context
   */
  void SetSessionResetGate(SessionResetGateFun gate, void* ctx = nullptr)
  {
    session_reset_gate_ = gate;
    session_reset_gate_ctx_ = ctx;
  }

  /**
   * @brief 在调用线程里同步执行一条 DAP 命令，供 USB 以外的传输使用（例如 TCP）
   *        / Execute one DAP command synchronously in the caller's thread, for transports
   *        other than USB (for example TCP)
   * @param req 请求 / Request
   * @param req_len 请求长度 / Request length
   * @param resp 响应缓冲 / Response buffer
   * @param resp_cap 响应缓冲容量 / Response buffer capacity
   * @param out_len 响应长度，0 表示没有响应 / Response length; 0 means no response
   * @return 命令处理结果 / Result of the command
   * @note 延时类命令在本调用里等到完成。本入口要求单调用方串行执行，不可与 `Step()`
   *       或另一次 `ExecuteExternal()` 并发，也不检查、不排他 USB；跨线程或中断中止在途
   *       外部传输请调用 `RequestExternalAbort()`，勿并发调用
   *       `ExecuteExternal(TRANSFER_ABORT)`。
   *       Delay-type commands are waited for inside this call. This entry requires
   *       single-caller serial invocation (must not run concurrently with `Step()` or
   *       another `ExecuteExternal()` call) and neither checks nor excludes USB; to
   *       cancel an in-flight external transfer from another thread or ISR, call
   *       `RequestExternalAbort()` instead of calling `ExecuteExternal(TRANSFER_ABORT)`
   *       concurrently.
   */
  ErrorCode ExecuteExternal(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                            uint16_t resp_cap, uint16_t& out_len)
  {
    out_len = 0u;
    exec_state_.fetch_and(~DapLinkV2Def::DAP_EXEC_ABORT_BIT, std::memory_order_acq_rel);
    const ErrorCode ec = ProcessOneCommand(req, req_len, resp, resp_cap, out_len);
    exec_state_.fetch_and(~DapLinkV2Def::DAP_EXEC_ABORT_BIT, std::memory_order_acq_rel);
    return ec;
  }

  /**
   * @brief 从其他线程或中断请求中止当前正在执行的 ExecuteExternal() 传输 / Request
   *        cancellation of an in-flight ExecuteExternal() transfer from another thread
   *        or ISR
   *
   * @note 仅当没有 USB `Step()` 正在执行（`DAP_EXEC_ACTIVE_BIT == 0`）时置位中止标记，
   *       不触碰 `DAP_EXEC_ACTIVE_BIT` 与执行序号，也不会并发进入 `ProcessOneCommand()`；
   *       若调用时没有在途的 `ExecuteExternal()`，下一次 `ExecuteExternal()` 入口会清除
   *       该滞后标记。请勿并发调用 `ExecuteExternal(TRANSFER_ABORT)` 来打断传输。
   *       Sets the abort bit only while no USB `Step()` is active (`DAP_EXEC_ACTIVE_BIT
   *       == 0`), leaving `DAP_EXEC_ACTIVE_BIT` and the execution sequence untouched
   *       without entering `ProcessOneCommand()` concurrently; if no `ExecuteExternal()`
   *       is in flight, the next `ExecuteExternal()` entry clears the stale bit. Do not
   *       call `ExecuteExternal(TRANSFER_ABORT)` concurrently to abort a transfer.
   */
  void RequestExternalAbort()
  {
    uint32_t cur = exec_state_.load(std::memory_order_acquire);
    while ((cur & DapLinkV2Def::DAP_EXEC_ACTIVE_BIT) == 0u &&
           (cur & DapLinkV2Def::DAP_EXEC_ABORT_BIT) == 0u)
    {
      if (exec_state_.compare_exchange_weak(cur, cur | DapLinkV2Def::DAP_EXEC_ABORT_BIT,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire))
      {
        return;
      }
    }
  }

  /**
   * @brief 在调用线程里做一次 DAP 工作：等一条命令并执行它 / Do one unit of DAP work in
   *        the calling thread: wait for a command and execute it
   * @param timeout_ms 等命令或响应缓冲的最长时间；0 不等 / Longest wait for a command
   *        or a response buffer; 0 does not wait
   * @return OK：做了一件事（执行或丢弃一条命令，或落实了会话的开始/结束）；TIMEOUT：
   *         期限内没有工作，或命令还在等响应缓冲（下一次 Step 接着等）。
   *         OK: something was done (a command executed or dropped, or the session
   *         start/end applied); TIMEOUT: no work arrived in time, or the command still
   *         waits for a response buffer (the next Step goes on waiting).
   * @note 只在一个应用线程里循环调用，例如 while (true) { dap.Step(); }。没有暂存响应
   *       在排队且有空闲 IN 槽时，响应直接写进 IN 槽并由本线程提交；否则写进暂存槽，由
   *       owner 在 IN 槽空出时拷进去提交。暂存槽用完时在这里等。
   *       Call it in a loop from one application thread only, for example
   *       while (true) { dap.Step(); }. With no staged response waiting and an IN slot
   *       free, the response is written into the IN slot and submitted by this thread;
   *       otherwise it goes into a staging slot and the owner copies it into an IN slot
   *       and submits it when one is free. With the staging slots used up it waits here.
   */
  ErrorCode Step(uint32_t timeout_ms = UINT32_MAX)
  {
    async_resp_waiting_ = false;
    const uint32_t start_ms = Detail::DapLinkV2Wake::StartTimestampMs(timeout_ms);
    CommandPollCtx cmd_ctx{this, false};
    const ErrorCode cmd_wait = wake_.WaitUntil(
        start_ms, timeout_ms, false, &DapLinkV2Class::PollAcquireCommand, &cmd_ctx);
    if (cmd_wait != ErrorCode::OK)
    {
      return cmd_wait;
    }
    if (cmd_ctx.epoch_synced)
    {
      return ErrorCode::OK;
    }
    if (!StepStillBound())
    {
      AbandonCurrent();
      SyncSession(epoch_.load(std::memory_order_acquire));
      return ErrorCode::OK;
    }
    SyncSession(cur_epoch_);
    RespPollCtx resp_ctx{this, false};
    const ErrorCode resp_wait = wake_.WaitUntil(
        start_ms, timeout_ms, false, &DapLinkV2Class::PollAcquireRespSlot, &resp_ctx);
    if (resp_wait != ErrorCode::OK)
    {
      return resp_wait;
    }
    if (resp_ctx.abandoned)
    {
      return ErrorCode::OK;
    }
    if (!StepStillBound())
    {
      AbandonCurrent();
      SyncSession(epoch_.load(std::memory_order_acquire));
      return ErrorCode::OK;
    }
    ExecuteCurrent();
    return ErrorCode::OK;
  }

  /// @brief 查询是否仍有 Step() 未处理完的当前 USB 命令 / Return whether Step() still
  ///        holds an unfinished current USB command
  /// @return true 表示存在待完成的当前命令 / true if a current command is held
  bool HasPendingStepCommand() const { return cur_cmd_ != SLOT_NONE; }

  /**
   * @brief 等待下一次 USB DAP 工作或外部唤醒 / Wait until USB DAP work or an external
   *        wake becomes available
   *
   * @param timeout_ms 最长等待时间（毫秒）；0 为非阻塞检查，UINT32_MAX 为永久等待 /
   *                   Timeout in milliseconds (0 polls, UINT32_MAX waits forever)
   * @param consume_wake 为 true 时在 WaitForWork() 内消费 WakeStep() 外部唤醒；
   *                     为 false 时保留 timeout_ms == 0 的外部唤醒令牌，并在 timeout_ms >
   * 0 唤醒时返回 TIMEOUT。无论该值为 true 或 false，只要 SubmitAsyncResponse()
   * 正在等待暂存槽，WaitForWork() 均会抑制未取 命令造成的忙等，并在释槽后立即返回 OK /
   *                     When true, consumes WakeStep() external wakes in WaitForWork();
   *                     when false, preserves tokens on timeout_ms == 0 and wakes with
   *                     TIMEOUT when timeout_ms > 0. Regardless of consume_wake, while
   *                     SubmitAsyncResponse() awaits a staging slot, WaitForWork()
   *                     suppresses queued-command spins and wakes on slot release.
   * @return ErrorCode::OK 表示有可推进工作；ErrorCode::TIMEOUT 表示超时或仅有被抑制的
   *         外部唤醒 / ErrorCode::OK when work is actionable; ErrorCode::TIMEOUT
   * otherwise
   *
   * @note 仅由 Step 线程调用，不可与 Step() 并发。无论 consume_wake 取何值，在响应暂存
   *       池满等待期间，SendStagedResponses 释槽后均会通过 resp_seq 唤醒 WaitForWork()；
   *       当 consume_wake == false 时，timeout_ms == 0 不会偷走外部唤醒令牌。
   *       Call from the Step thread only, never concurrently with Step(). For either
   *       consume_wake setting, SendStagedResponses slot release wakes WaitForWork()
   *       via resp_seq during staging backpressure; with consume_wake == false,
   *       timeout_ms == 0 preserves external wake tokens.
   */
  ErrorCode WaitForWork(uint32_t timeout_ms, bool consume_wake = false)
  {
    const uint32_t start_ms = Detail::DapLinkV2Wake::StartTimestampMs(timeout_ms);
    WorkPollCtx ctx{this, consume_wake};
    return wake_.WaitUntil(start_ms, timeout_ms, consume_wake,
                           &DapLinkV2Class::PollUsbWork, &ctx);
  }

  /// @brief 从任何线程或中断叫醒等待中的 Step 线程 / Wake the waiting Step thread
  ///        from any thread or an interrupt
  /// @param in_isr 是否处于中断上下文 / Whether invoked from an ISR context
  void WakeStep(bool in_isr = false) { wake_.WakeExternal(in_isr); }

  /**
   * @brief 非阻塞取走一条排队的 USB DAP 命令，供异步转发链路使用 / Non-blocking take of
   *        one queued USB DAP command for asynchronous forwarders
   *
   * 仅由 Step 线程调用。若 Step 仍持有未完成命令或缓冲指针为空则返回 false；取到已过期
   * 会话或长度非法/超容量的命令时会释放命令槽并触发类服务恢复被留住的 OUT 包，然后
   * 返回 false。
   * Call from the Step thread only. Returns false when Step still holds an unfinished
   * command or out_buf is null. A command from an ended session or with invalid/oversized
   * length releases its slot, requests class service to drain held OUT packets, and
   * returns false.
   */
  bool TryTakeCommand(uint8_t* out_buf, uint16_t cap, uint16_t& out_len,
                      uint32_t& out_epoch)
  {
    out_len = 0u;
    if (cur_cmd_ != SLOT_NONE || out_buf == nullptr)
    {
      return false;
    }
    size_t slot = SLOT_NONE;
    if (cmd_pool_.Take(slot) != ErrorCode::OK)
    {
      const uint32_t cur_epoch = epoch_.load(std::memory_order_acquire);
      if (cur_epoch != session_epoch_)
      {
        SyncSession(cur_epoch);
      }
      return false;
    }
    cmd_queued_.fetch_sub(1u, std::memory_order_acq_rel);
    const CommandSlot& command = cmd_pool_.At(slot);
    const uint32_t cmd_epoch = command.epoch;
    const uint16_t len = command.len;
    if (!IsInited() || cmd_epoch != epoch_.load(std::memory_order_acquire))
    {
      cmd_pool_.Release(slot);
      SyncSession(epoch_.load(std::memory_order_acquire));
      RequestService(false);
      return false;
    }
    SyncSession(cmd_epoch);
    if (len == 0u || len > cap)
    {
      cmd_pool_.Release(slot);
      RequestService(false);
      return false;
    }
    Memory::FastCopy(out_buf, command.data, len);
    out_len = len;
    out_epoch = cmd_epoch;
    async_resp_waiting_ = false;
    cmd_pool_.Release(slot);
    RequestService(false);
    return true;
  }

  /**
   * @brief 异步提交一条 USB DAP 响应（必须按原命令顺序在 Step 线程调用） /
   *        Asynchronously submit one USB DAP response in command order from the Step
   *        thread
   * @param cmd_epoch 原命令所属 USB 会话代次 / Session epoch captured with the command
   * @param resp 响应数据指针 / Pointer to response bytes
   * @param len 响应长度（字节） / Response byte count
   * @return true 表示已受理或因会话结束/空响应/无响应命令丢弃；false
   * 表示响应暂存池已满需等待 WaitForWork 后重试 / true if staged or safely dropped; false
   * if staging pool is full (caller should retry after WaitForWork)
   */
  bool SubmitAsyncResponse(uint32_t cmd_epoch, const uint8_t* resp, uint16_t len)
  {
    if (!IsInited() || cmd_epoch != epoch_.load(std::memory_order_acquire))
    {
      async_resp_waiting_ = false;
      return true;
    }
    if (len == 0u || resp == nullptr ||
        resp[0] == Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER_ABORT))
    {
      async_resp_waiting_ = false;
      RequestService(false);
      return true;
    }
    size_t rslot = SLOT_NONE;
    if (resp_pool_.Acquire(rslot) != ErrorCode::OK)
    {
      const uint32_t pre_seq = wake_.ReadRespSeq();
      std::atomic_thread_fence(std::memory_order_seq_cst);
      if (resp_pool_.Acquire(rslot) != ErrorCode::OK)
      {
        async_resp_seq_ = pre_seq;
        async_resp_waiting_ = true;
        return false;
      }
    }
    async_resp_waiting_ = false;
    if (!IsInited() || cmd_epoch != epoch_.load(std::memory_order_acquire))
    {
      resp_pool_.Release(rslot);
      return true;
    }
    const uint16_t copy_len = ClipResponseLength(len, RESP_SLOT_SIZE);
    ResponseSlot& dst = resp_pool_.At(rslot);
    Memory::FastCopy(dst.payload, resp, copy_len);
    dst.len = copy_len;
    dst.epoch = cmd_epoch;
    staged_outstanding_.fetch_add(1u, std::memory_order_acq_rel);
    resp_pool_.Publish(rslot);
    RequestService(false);
    return true;
  }

  /// @brief 取消异步响应池满等待标记（须在 Step 线程调用） / Cancel async response
  ///        backpressure waiting state so queued commands are visible again (Step thread)
  void CancelAsyncResponseWait() { async_resp_waiting_ = false; }

  /// @brief 查询等待唤醒标志是否挂好（供白盒测试同步） / Return whether the Step wake
  ///        wait flag is currently armed (for white-box test synchronization)
  /// @return true 表示已挂起等待信号量 / true if armed for WaitUntil notification
  bool IsStepWaitArmed() const { return wake_.IsArmed(); }

 protected:
  /// @name DeviceClass 的实现 / DeviceClass implementation
  /// @{
  size_t GetInterfaceCount() const override { return 1U; }
  bool HasIAD() const override { return false; }
  size_t GetMaxConfigSize() const override { return sizeof(desc_block_); }

  const char* GetInterfaceString(size_t local_interface_index) const override
  {
    return (local_interface_index == 0U) ? interface_string_ : nullptr;
  }

  void CollectDeviceFeatures(const DeviceFeatureCollector& collector) const override
  {
    WinUsbMsOs20::ContributeInterfaceGuid(collector,
                                          "{CDB3B5AD-293B-4663-AA36-1AAE46463776}");
  }

  ErrorCode WriteDescriptors(const EndpointPool& pool, Speed speed,
                             uint8_t first_interface, ConstRawData& block) override
  {
    bool ok = WriteEndpointDescriptor(pool, speed, data_out_num_, DATA_OUT_CONFIG, 0U,
                                      desc_block_.ep_out);
    ok = WriteEndpointDescriptor(pool, speed, data_in_num_, DATA_IN_CONFIG, 0U,
                                 desc_block_.ep_in) &&
         ok;
    if (!ok)
    {
      return ErrorCode::NOT_SUPPORT;
    }
    desc_block_.intf = {9U,
                        static_cast<uint8_t>(DescriptorType::INTERFACE),
                        first_interface,
                        0U,
                        2U,
                        VENDOR_SPECIFIC,
                        0U,
                        0U,
                        GetInterfaceStringIndex(0U)};
    block = {&desc_block_, sizeof(desc_block_)};
    return ErrorCode::OK;
  }

  [[nodiscard]] ErrorCode BindEndpoints(EndpointPool& pool, uint8_t first_interface,
                                        bool in_isr) override
  {
    UNUSED(first_interface);
    ErrorCode result = BindEndpoint(pool, data_out_num_, DATA_OUT_CONFIG,
                                    desc_block_.ep_out.wMaxPacketSize, in_isr, data_out_);
    if (result == ErrorCode::OK)
    {
      result = BindEndpoint(pool, data_in_num_, DATA_IN_CONFIG,
                            desc_block_.ep_in.wMaxPacketSize, in_isr, data_in_);
    }
    if (result != ErrorCode::OK)
    {
      return result;
    }
    const size_t in_capacity = data_in_->MaxTransferSize();
    dap_packet_size_.store((in_capacity < MAX_DAP_PACKET_SIZE)
                               ? static_cast<uint16_t>(in_capacity)
                               : MAX_DAP_PACKET_SIZE,
                           std::memory_order_release);
    data_out_->SetOnComplete(data_out_cb_);
    data_in_->SetOnComplete(data_in_cb_);
    ResetChannels();
    in_ep_ref_.store(data_in_, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);
    wake_.Notify(in_isr);
    TopUpReceives(in_isr);
    return ErrorCode::OK;
  }

  void UnbindEndpoints(EndpointPool& pool, bool in_isr) override
  {
    in_ep_ref_.store(nullptr, std::memory_order_release);
    ResetChannels();
    std::atomic_thread_fence(std::memory_order_seq_cst);
    (void)RequestUsbAbort();
    wake_.Notify(in_isr);
    UnbindEndpoint(pool, data_in_, in_isr);
    UnbindEndpoint(pool, data_out_, in_isr);
  }

  bool OwnsEndpoint(uint8_t ep_addr) const override
  {
    return ep_addr == Endpoint::EPNumberToAddr(data_in_num_, Endpoint::Direction::IN) ||
           ep_addr == Endpoint::EPNumberToAddr(data_out_num_, Endpoint::Direction::OUT);
  }

  void OnService(bool in_isr) override
  {
    if (data_in_ == nullptr || data_out_ == nullptr)
    {
      return;
    }
    SendStagedResponses(in_isr);
    DrainHeldPackets(in_isr);
    TopUpReceives(in_isr);
  }
  /// @}

 private:
  struct CommandPollCtx
  {
    DapLinkV2Class* self = nullptr;
    bool epoch_synced = false;
  };

  struct RespPollCtx
  {
    DapLinkV2Class* self = nullptr;
    bool abandoned = false;
  };

  struct WorkPollCtx
  {
    DapLinkV2Class* self = nullptr;
    bool consume_wake = false;
  };

  bool HasEpochChange() const
  {
    return epoch_.load(std::memory_order_acquire) != session_epoch_;
  }

  bool HasHeldUsbWork() const
  {
    return cur_resp_ != SLOT_NONE || cur_in_.Valid() || !StepStillBound() ||
           wake_.ReadRespSeq() != step_resp_seq_;
  }

  static Detail::DapLinkV2Wake::PollResult PollAcquireCommand(void* raw_ctx,
                                                              bool allow_ext)
  {
    auto* ctx = static_cast<CommandPollCtx*>(raw_ctx);
    DapLinkV2Class* self = ctx->self;
    if (self->cur_cmd_ != SLOT_NONE)
    {
      return Detail::DapLinkV2Wake::PollResult::READY_OK;
    }
    size_t slot = SLOT_NONE;
    if (self->cmd_pool_.Take(slot) == ErrorCode::OK)
    {
      self->cmd_queued_.fetch_sub(1u, std::memory_order_acq_rel);
      self->cur_cmd_ = slot;
      self->cur_epoch_ = self->cmd_pool_.At(slot).epoch;
      return Detail::DapLinkV2Wake::PollResult::READY_OK;
    }
    const uint32_t cur_epoch = self->epoch_.load(std::memory_order_acquire);
    if (cur_epoch != self->session_epoch_)
    {
      self->SyncSession(cur_epoch);
      ctx->epoch_synced = true;
      return Detail::DapLinkV2Wake::PollResult::READY_OK;
    }
    if (allow_ext && self->wake_.ConsumeExternalWake())
    {
      return Detail::DapLinkV2Wake::PollResult::READY_TIMEOUT;
    }
    return Detail::DapLinkV2Wake::PollResult::SLEEP;
  }

  static Detail::DapLinkV2Wake::PollResult PollAcquireRespSlot(void* raw_ctx,
                                                               bool allow_ext)
  {
    auto* ctx = static_cast<RespPollCtx*>(raw_ctx);
    DapLinkV2Class* self = ctx->self;
    if (self->cur_resp_ == SLOT_NONE && !self->cur_in_.Valid())
    {
      self->TakeInSlot();
    }
    if (self->cur_resp_ != SLOT_NONE || self->cur_in_.Valid())
    {
      if (!self->StepStillBound())
      {
        self->AbandonCurrent();
        self->SyncSession(self->epoch_.load(std::memory_order_acquire));
        ctx->abandoned = true;
      }
      return Detail::DapLinkV2Wake::PollResult::READY_OK;
    }
    if (!self->StepStillBound())
    {
      self->AbandonCurrent();
      self->SyncSession(self->epoch_.load(std::memory_order_acquire));
      ctx->abandoned = true;
      return Detail::DapLinkV2Wake::PollResult::READY_OK;
    }
    while (true)
    {
      const uint32_t cur_seq = self->wake_.ReadRespSeq();
      self->step_resp_seq_ = cur_seq;
      std::atomic_thread_fence(std::memory_order_seq_cst);
      if (self->resp_pool_.Acquire(self->cur_resp_) == ErrorCode::OK)
      {
        if (!self->StepStillBound())
        {
          self->AbandonCurrent();
          self->SyncSession(self->epoch_.load(std::memory_order_acquire));
          ctx->abandoned = true;
        }
        return Detail::DapLinkV2Wake::PollResult::READY_OK;
      }
      self->cur_resp_ = SLOT_NONE;
      if (!self->StepStillBound())
      {
        self->AbandonCurrent();
        self->SyncSession(self->epoch_.load(std::memory_order_acquire));
        ctx->abandoned = true;
        return Detail::DapLinkV2Wake::PollResult::READY_OK;
      }
      if (self->wake_.ReadRespSeq() != cur_seq)
      {
        continue;
      }
      break;
    }
    if (allow_ext && self->wake_.ConsumeExternalWake())
    {
      return Detail::DapLinkV2Wake::PollResult::READY_TIMEOUT;
    }
    return Detail::DapLinkV2Wake::PollResult::SLEEP;
  }

  static Detail::DapLinkV2Wake::PollResult PollUsbWork(void* raw_ctx, bool allow_ext)
  {
    auto* ctx = static_cast<WorkPollCtx*>(raw_ctx);
    DapLinkV2Class* self = ctx->self;
    if (self->cur_cmd_ != SLOT_NONE)
    {
      if (self->HasHeldUsbWork())
      {
        return Detail::DapLinkV2Wake::PollResult::READY_OK;
      }
      if (allow_ext && self->wake_.ConsumeExternalWake())
      {
        return ctx->consume_wake ? Detail::DapLinkV2Wake::PollResult::READY_OK
                                 : Detail::DapLinkV2Wake::PollResult::READY_TIMEOUT;
      }
      return Detail::DapLinkV2Wake::PollResult::SLEEP;
    }
    if (self->HasEpochChange())
    {
      return Detail::DapLinkV2Wake::PollResult::READY_OK;
    }
    if (self->async_resp_waiting_)
    {
      const uint32_t seq = self->wake_.ReadRespSeq();
      const bool drained =
          (self->staged_outstanding_.load(std::memory_order_acquire) == 0u);
      if (drained || seq != self->async_resp_seq_)
      {
        if (ctx->consume_wake)
        {
          self->async_resp_seq_ = seq;
          if (drained)
          {
            self->async_resp_waiting_ = false;
          }
        }
        return Detail::DapLinkV2Wake::PollResult::READY_OK;
      }
      if (allow_ext && self->wake_.ConsumeExternalWake())
      {
        return ctx->consume_wake ? Detail::DapLinkV2Wake::PollResult::READY_OK
                                 : Detail::DapLinkV2Wake::PollResult::READY_TIMEOUT;
      }
      return Detail::DapLinkV2Wake::PollResult::SLEEP;
    }
    if (static_cast<int32_t>(self->cmd_queued_.load(std::memory_order_acquire)) > 0)
    {
      return Detail::DapLinkV2Wake::PollResult::READY_OK;
    }
    if (allow_ext && self->wake_.ConsumeExternalWake())
    {
      return ctx->consume_wake ? Detail::DapLinkV2Wake::PollResult::READY_OK
                               : Detail::DapLinkV2Wake::PollResult::READY_TIMEOUT;
    }
    return Detail::DapLinkV2Wake::PollResult::SLEEP;
  }

  static void OnDataOutCompleteStatic(bool in_isr, DapLinkV2Class* self,
                                      const Endpoint::Completion& completion)
  {
    if (self->data_out_ == nullptr)
    {
      ASSERT_FROM_CALLBACK(!completion.slot.Valid(), in_isr);
      return;
    }
    self->OnDataOutComplete(in_isr, completion);
  }

  static void OnDataInCompleteStatic(bool in_isr, DapLinkV2Class* self,
                                     const Endpoint::Completion& completion)
  {
    UNUSED(completion);
    if (self->data_in_ != nullptr)
    {
      self->SendStagedResponses(in_isr);
    }
  }

  void OnDataOutComplete(bool in_isr, const Endpoint::Completion& completion)
  {
    if (armed_n_ > 0u)
    {
      armed_head_ = RingAt(armed_head_, 1u, ARMED_RING_SIZE);
      --armed_n_;
    }
    if (completion.result != ErrorCode::OK)
    {
      ResetStream();
      TopUpReceives(in_isr);
      return;
    }
    DEV_ASSERT_FROM_CALLBACK(completion.slot.data.size_ == completion.actual, in_isr);
    const uint16_t size = static_cast<uint16_t>(completion.slot.data.size_);
    const uint8_t* pkt = static_cast<const uint8_t*>(completion.slot.data.addr_);
    const uint32_t arrival_exec = exec_state_.load(std::memory_order_acquire);
    if (held_n_ == 0u && rx_off_ == 0u && pad_skip_ == 0u && size >= 1u &&
        pkt[0] == Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER_ABORT) &&
        RequestUsbAbortForSeq(arrival_exec) != UsbAbortResult::IDLE)
    {
      const uint16_t mps = OutChunkSize();
      const uint16_t packet = GetDapPacketSize();
      pad_base_ = ((size % mps) == 0u && size < packet) ? size : 0u;
      (void)data_out_->ReleaseSlot(completion.slot);
      TopUpReceives(in_isr);
      return;
    }
    if (held_n_ > 0u || !ConsumePacket(completion.slot, size, in_isr, arrival_exec))
    {
      ASSERT_FROM_CALLBACK(held_n_ < HELD_RING_SIZE, in_isr);
      held_[RingAt(held_head_, held_n_, HELD_RING_SIZE)] = {completion.slot,
                                                            arrival_exec};
      ++held_n_;
    }
    TopUpReceives(in_isr);
  }

  void SendStagedResponses(bool in_isr)
  {
    while (true)
    {
      if (send_idx_ == SLOT_NONE && resp_pool_.Take(send_idx_) != ErrorCode::OK)
      {
        send_idx_ = SLOT_NONE;
        return;
      }
      const ResponseSlot& response = resp_pool_.At(send_idx_);
      if (response.epoch == epoch_.load(std::memory_order_acquire))
      {
        Endpoint::Slot slot;
        if (data_in_->AcquireSlot(slot) != ErrorCode::OK)
        {
          return;
        }
        const size_t length = std::min<size_t>(response.len, slot.data.size_);
        Memory::FastCopy(slot.data.addr_, response.payload, length);
        const ErrorCode result =
            data_in_->Submit(slot, length, length < GetDapPacketSize(), in_isr);
        ASSERT_FROM_CALLBACK(result == ErrorCode::OK, in_isr);
        UNUSED(result);
      }
      resp_pool_.Release(send_idx_);
      send_idx_ = SLOT_NONE;
      uint32_t staged = staged_outstanding_.load(std::memory_order_acquire);
      while (staged != 0u && !staged_outstanding_.compare_exchange_weak(
                                 staged, staged - 1u, std::memory_order_acq_rel,
                                 std::memory_order_acquire))
      {
      }
      // Release() 必须早于 NotifyRespSlotFreed()，保证 ReadRespSeq() 与空槽可见性同步
      // Release() must precede NotifyRespSlotFreed() so ReadRespSeq() synchronizes with
      // the newly freed staging slot
      wake_.NotifyRespSlotFreed(in_isr);
    }
  }

  void TakeInSlot()
  {
    Endpoint* ep = in_ep_ref_.load(std::memory_order_acquire);
    if (ep == nullptr || staged_outstanding_.load(std::memory_order_acquire) != 0u)
    {
      return;
    }
    Endpoint::Slot slot;
    if (ep->AcquireSlot(slot) != ErrorCode::OK)
    {
      return;
    }
    if (!StepStillBound())
    {
      (void)ep->ReleaseSlot(slot);
      return;
    }
    cur_in_ = slot;
    cur_in_ep_ = ep;
  }

  void SubmitInSlot(uint16_t size)
  {
    Endpoint* ep = cur_in_ep_;
    const Endpoint::Slot slot = cur_in_;
    cur_in_ = {};
    cur_in_ep_ = nullptr;
    const ErrorCode result = ep->Submit(slot, size, size < GetDapPacketSize(), false);
    ASSERT(result == ErrorCode::OK || result == ErrorCode::ABORTED);
    UNUSED(result);
  }

  void ResetChannels()
  {
    epoch_.fetch_add(1u, std::memory_order_acq_rel);
    ResetStream();
    for (uint8_t i = 0u; i < held_n_; ++i)
    {
      (void)data_out_->ReleaseSlot(held_[RingAt(held_head_, i, HELD_RING_SIZE)].slot);
    }
    held_head_ = 0u;
    held_n_ = 0u;
    armed_head_ = 0u;
    armed_n_ = 0u;
    uint32_t drained = 0u;
    if (send_idx_ != SLOT_NONE)
    {
      resp_pool_.Release(send_idx_);
      send_idx_ = SLOT_NONE;
      ++drained;
    }
    size_t slot = SLOT_NONE;
    while (cmd_pool_.Take(slot) == ErrorCode::OK)
    {
      cmd_queued_.fetch_sub(1u, std::memory_order_acq_rel);
      cmd_pool_.Release(slot);
    }
    while (resp_pool_.Take(slot) == ErrorCode::OK)
    {
      resp_pool_.Release(slot);
      ++drained;
    }
    if (drained != 0u)
    {
      staged_outstanding_.fetch_sub(drained, std::memory_order_acq_rel);
    }
  }

  void ResetStream()
  {
    if (rx_slot_ != SLOT_NONE)
    {
      cmd_pool_.Release(rx_slot_);
      rx_slot_ = SLOT_NONE;
    }
    rx_off_ = 0u;
    known_total_ = 0u;
    pad_base_ = 0u;
    pad_skip_ = 0u;
    rx_arrival_exec_ = 0u;
  }

  bool ConsumePacket(const Endpoint::Slot& slot, uint16_t n, bool in_isr,
                     uint32_t arrival_exec = 0u)
  {
    const uint16_t mps = OutChunkSize();
    const uint16_t packet = GetDapPacketSize();
    const uint8_t* data = static_cast<const uint8_t*>(slot.data.addr_);

    if (pad_skip_ > 0u && n <= pad_skip_)
    {
      pad_skip_ = (n < mps) ? 0u : static_cast<uint16_t>(pad_skip_ - n);
      (void)data_out_->ReleaseSlot(slot);
      return true;
    }
    if (rx_off_ == 0u && pad_skip_ == 0u && pad_base_ != 0u && n == mps &&
        IsAllZero(data, n))
    {
      const uint16_t used = static_cast<uint16_t>(pad_base_ + n);
      pad_skip_ = used < packet ? static_cast<uint16_t>(packet - used) : 0u;
      pad_base_ = 0u;
      (void)data_out_->ReleaseSlot(slot);
      return true;
    }

    if (rx_slot_ == SLOT_NONE)
    {
      if (cmd_pool_.Acquire(rx_slot_) != ErrorCode::OK)
      {
        rx_slot_ = SLOT_NONE;
        return false;
      }
      rx_off_ = 0u;
      known_total_ = 0u;
      rx_arrival_exec_ = arrival_exec;
    }
    if (pad_skip_ > 0u)
    {
      data += pad_skip_;
      n = static_cast<uint16_t>(n - pad_skip_);
      pad_skip_ = 0u;
    }
    pad_base_ = 0u;

    CommandSlot& command = cmd_pool_.At(rx_slot_);
    if (static_cast<size_t>(rx_off_) + n > MAX_DAP_PACKET_SIZE)
    {
      (void)data_out_->ReleaseSlot(slot);
      ResetStream();
      return true;
    }
    Memory::FastCopy(command.data + rx_off_, data, n);
    rx_off_ = static_cast<uint16_t>(rx_off_ + n);
    (void)data_out_->ReleaseSlot(slot);

    bool done = (n == 0u) || (n % mps != 0u) || (rx_off_ >= packet);
    bool padded_candidate = false;
    if (!done)
    {
      uint16_t length = 0u;
      const Detail::DapCommandScan scan =
          framing_.ScanCommand(command.data, rx_off_, length);
      if (scan == Detail::DapCommandScan::COMPLETE && length <= rx_off_)
      {
        done = true;
        padded_candidate = true;
      }
      else if (scan == Detail::DapCommandScan::NEED_MORE)
      {
        known_total_ = 0u;
      }
      else
      {
        known_total_ = packet;
      }
    }
    if (!done)
    {
      return true;
    }

    if (rx_off_ == 0u)
    {
      cmd_pool_.Release(rx_slot_);
    }
    else if (command.data[0] ==
                 Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER_ABORT) &&
             RequestUsbAbortForSeq(rx_arrival_exec_) != UsbAbortResult::IDLE)
    {
      cmd_pool_.Release(rx_slot_);
    }
    else
    {
      command.len = rx_off_;
      command.epoch = epoch_.load(std::memory_order_relaxed);
      cmd_pool_.Publish(rx_slot_);
      cmd_queued_.fetch_add(1u, std::memory_order_acq_rel);
      std::atomic_thread_fence(std::memory_order_seq_cst);
      wake_.Notify(in_isr);
    }
    rx_slot_ = SLOT_NONE;
    pad_base_ = padded_candidate ? rx_off_ : 0u;
    rx_off_ = 0u;
    known_total_ = 0u;
    rx_arrival_exec_ = 0u;
    return true;
  }

  void DrainHeldPackets(bool in_isr)
  {
    while (held_n_ > 0u)
    {
      const HeldPacket& held = held_[held_head_];
      if (!ConsumePacket(held.slot, static_cast<uint16_t>(held.slot.data.size_), in_isr,
                         held.arrival_exec))
      {
        return;
      }
      held_head_ = RingAt(held_head_, 1u, HELD_RING_SIZE);
      --held_n_;
    }
  }

  void TopUpReceives(bool in_isr)
  {
    while (true)
    {
      const size_t size = PlanNextSize();
      if (data_out_->Receive(size, in_isr) != ErrorCode::OK)
      {
        break;
      }
      ASSERT_FROM_CALLBACK(armed_n_ < ARMED_RING_SIZE, in_isr);
      DEV_ASSERT_FROM_CALLBACK(size <= UINT16_MAX, in_isr);
      armed_sz_[RingAt(armed_head_, armed_n_, ARMED_RING_SIZE)] =
          static_cast<uint16_t>(size);
      ++armed_n_;
    }
  }

  size_t PlanNextSize() const
  {
    const size_t mps = OutChunkSize();
    size_t cap = data_out_->MaxTransferSize();
    cap -= cap % mps;
    if (cap < mps)
    {
      cap = mps;
    }
    size_t committed = 0u;
    for (uint8_t i = 0u; i < armed_n_; ++i)
    {
      committed += armed_sz_[RingAt(armed_head_, i, ARMED_RING_SIZE)];
    }
    size_t want = 0u;
    if (pad_skip_ > committed)
    {
      want = pad_skip_ - committed;
    }
    else if (rx_off_ > 0u && known_total_ > rx_off_ + committed)
    {
      want = known_total_ - rx_off_ - committed;
    }
    if (want == 0u)
    {
      return mps;
    }
    want = ((want + mps - 1u) / mps) * mps;
    return std::min(want, cap);
  }

  void ExecuteCurrent()
  {
    CommandSlot& command = cmd_pool_.At(cur_cmd_);
    uint8_t* resp = nullptr;
    uint16_t cap = std::min<uint16_t>(RESP_SLOT_SIZE, GetDapPacketSize());
    if (cur_in_.Valid())
    {
      resp = static_cast<uint8_t*>(cur_in_.data.addr_);
      cap = static_cast<uint16_t>(std::min<size_t>(cur_in_.data.size_, cap));
    }
    else
    {
      resp = resp_pool_.At(cur_resp_).payload;
    }
    uint16_t size = 0;
    const uint32_t base_seq =
        exec_state_.load(std::memory_order_relaxed) &
        ~(DapLinkV2Def::DAP_EXEC_ACTIVE_BIT | DapLinkV2Def::DAP_EXEC_ABORT_BIT);
    const uint32_t next_seq =
        static_cast<uint32_t>(base_seq + DapLinkV2Def::DAP_EXEC_SEQ_STEP);
    exec_state_.store(base_seq | DapLinkV2Def::DAP_EXEC_ACTIVE_BIT,
                      std::memory_order_seq_cst);
    if (!StepStillBound())
    {
      exec_state_.store(next_seq, std::memory_order_release);
      AbandonCurrent();
      SyncSession(epoch_.load(std::memory_order_acquire));
      return;
    }
    const auto result = ProcessOneCommand(command.data, command.len, resp, cap, size);
    exec_state_.store(next_seq, std::memory_order_release);
    UNUSED(result);
    if (size == 0u)
    {
      AbandonCurrent();
      RequestService(false);
      return;
    }
    ASSERT(size <= cap);
    CompleteResponse(size);
  }

  bool IsAbortRequested() const
  {
    return (exec_state_.load(std::memory_order_acquire) &
            DapLinkV2Def::DAP_EXEC_ABORT_BIT) != 0u;
  }

  enum class UsbAbortResult : uint8_t
  {
    IDLE,
    ABORTED,
    ALREADY_ENDED,
  };

  UsbAbortResult RequestUsbAbortForSeq(uint32_t arrival_exec)
  {
    if ((arrival_exec & DapLinkV2Def::DAP_EXEC_ACTIVE_BIT) == 0u)
    {
      return UsbAbortResult::IDLE;
    }
    const uint32_t seq_mask =
        ~(DapLinkV2Def::DAP_EXEC_ACTIVE_BIT | DapLinkV2Def::DAP_EXEC_ABORT_BIT);
    const uint32_t target_seq = arrival_exec & seq_mask;
    uint32_t cur = exec_state_.load(std::memory_order_acquire);
    while ((cur & DapLinkV2Def::DAP_EXEC_ACTIVE_BIT) != 0u &&
           (cur & seq_mask) == target_seq)
    {
      if ((cur & DapLinkV2Def::DAP_EXEC_ABORT_BIT) != 0u)
      {
        return UsbAbortResult::ABORTED;
      }
      if (exec_state_.compare_exchange_weak(cur, cur | DapLinkV2Def::DAP_EXEC_ABORT_BIT,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire))
      {
        return UsbAbortResult::ABORTED;
      }
    }
    return UsbAbortResult::ALREADY_ENDED;
  }

  UsbAbortResult RequestUsbAbort()
  {
    return RequestUsbAbortForSeq(exec_state_.load(std::memory_order_acquire));
  }

  bool StepStillBound() const
  {
    return cur_epoch_ == epoch_.load(std::memory_order_acquire);
  }

  void SyncSession(uint32_t epoch)
  {
    if (epoch == session_epoch_)
    {
      return;
    }
    session_epoch_ = epoch;
    async_resp_waiting_ = false;

    if (session_reset_gate_ != nullptr && !session_reset_gate_(session_reset_gate_ctx_))
    {
      exec_state_.fetch_and(~DapLinkV2Def::DAP_EXEC_ABORT_BIT, std::memory_order_acq_rel);
      return;
    }

    swd_.Link().Close();
    if constexpr (JTAG_ENABLED)
    {
      jtag_.Close();
    }

    dap_state_ = {};
    dap_state_.debug_port = DapLinkV2Def::DebugPort::DISABLED;
    match_mask_ = 0xFFFFFFFFu;
    exec_state_.fetch_and(~DapLinkV2Def::DAP_EXEC_ABORT_BIT, std::memory_order_acq_rel);

    swj_clock_hz_ = 1'000'000u;
    (void)swd_.Link().SetClockHz(swj_clock_hz_);
    Debug::Swd::TransferPolicy pol = swd_.Link().GetTransferPolicy();
    pol.idle_cycles = dap_state_.transfer_cfg.idle_cycles;
    pol.wait_retry = dap_state_.transfer_cfg.retry_count;
    swd_.Link().SetTransferPolicy(pol);
    if constexpr (JTAG_ENABLED)
    {
      jtag_.SetClockHz(swj_clock_hz_);
    }

    if ((swj_pins_.shadow & DapLinkV2Def::DAP_SWJ_NRESET) == 0u)
    {
      Detail::DapLinkV2Framing::DriveReset(swj_pins_, true);
    }
    Detail::DapLinkV2Framing::ResetSwjShadow(swj_pins_);
    if constexpr (JTAG_ENABLED)
    {
      jtag_.ResetChainState();
    }
  }

  void AbandonCurrent()
  {
    if (cur_in_.Valid())
    {
      (void)cur_in_ep_->ReleaseSlot(cur_in_);
      cur_in_ = {};
      cur_in_ep_ = nullptr;
    }
    if (cur_resp_ != SLOT_NONE)
    {
      resp_pool_.Release(cur_resp_);
      cur_resp_ = SLOT_NONE;
    }
    if (cur_cmd_ != SLOT_NONE)
    {
      cmd_pool_.Release(cur_cmd_);
      cur_cmd_ = SLOT_NONE;
    }
  }

  void CompleteResponse(uint16_t size)
  {
    if (cur_in_.Valid())
    {
      if (!StepStillBound())
      {
        AbandonCurrent();
        return;
      }
      SubmitInSlot(size);
    }
    else
    {
      ResponseSlot& response = resp_pool_.At(cur_resp_);
      response.len = size;
      response.epoch = cur_epoch_;
      staged_outstanding_.fetch_add(1u, std::memory_order_acq_rel);
      resp_pool_.Publish(cur_resp_);
      cur_resp_ = SLOT_NONE;
    }
    cmd_pool_.Release(cur_cmd_);
    cur_cmd_ = SLOT_NONE;
    RequestService(false);
  }

  uint16_t GetDapPacketSize() const
  {
    return static_cast<uint16_t>(dap_packet_size_.load(std::memory_order_acquire));
  }

  uint16_t ClipResponseLength(uint16_t len, uint16_t cap) const
  {
    const uint16_t dap_ps = GetDapPacketSize();
    len = std::min<uint16_t>(len, dap_ps);
    len = std::min<uint16_t>(len, RESP_SLOT_SIZE);
    return std::min<uint16_t>(len, cap);
  }

  uint16_t OutChunkSize() const
  {
    const uint16_t mps = data_out_->MaxPacketSize();
    const uint16_t packet = GetDapPacketSize();
    return mps > packet ? packet : mps;
  }

  static uint8_t RingAt(uint8_t head, uint8_t offset, uint8_t size)
  {
    return static_cast<uint8_t>((head + offset) % size);
  }

  static bool IsAllZero(const uint8_t* data, size_t size)
  {
    for (size_t i = 0u; i < size; ++i)
    {
      if (data[i] != 0u)
      {
        return false;
      }
    }
    return true;
  }

  ErrorCode ProcessOneCommand(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                              uint16_t resp_cap, uint16_t& out_len)
  {
    out_len = 0u;
    if (!req || !resp || req_len < 1u || resp_cap < 1u)
    {
      if (resp && resp_cap >= 1u)
      {
        (void)Detail::BuildNotSupportResponse(resp, resp_cap, out_len);
      }
      return ErrorCode::ARG_ERR;
    }

    if (framing_.TryCommandHook(req, req_len, resp, resp_cap, out_len))
    {
      return ErrorCode::OK;
    }

    const ErrorCode ec = DispatchStandardCommand(req, req_len, resp, resp_cap, out_len);
    framing_.NotifyCommandPostHook(req, req_len, resp, out_len);
    return ec;
  }

  ErrorCode DispatchStandardCommand(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                    uint16_t resp_cap, uint16_t& out_len)
  {
    switch (req[0])
    {
      case Detail::DapToU8(DapLinkV2Def::CommandId::INFO):
        return framing_.HandleInfo(JTAG_ENABLED && jtag_.IsPresent(),
                                   PACKET_COUNT_EFFECTIVE, GetDapPacketSize(), req,
                                   req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::HOST_STATUS):
        return Detail::DapLinkV2Framing::HandleHostStatus(req, req_len, resp, resp_cap,
                                                          out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::CONNECT):
        return HandleConnect(req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::DISCONNECT):
        return HandleDisconnect(resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER_CONFIGURE):
        return HandleTransferConfigure(req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER):
        return HandleTransfer(req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER_BLOCK):
        return HandleTransferBlock(req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER_ABORT):
        exec_state_.fetch_or(DapLinkV2Def::DAP_EXEC_ABORT_BIT, std::memory_order_acq_rel);
        out_len = 0u;
        return ErrorCode::OK;
      case Detail::DapToU8(DapLinkV2Def::CommandId::WRITE_ABORT):
        if constexpr (JTAG_ENABLED)
        {
          if (dap_state_.debug_port == DapLinkV2Def::DebugPort::JTAG)
          {
            return jtag_.HandleWriteAbort(exec_state_, req, req_len, resp, resp_cap,
                                          out_len);
          }
        }
        return swd_.HandleWriteAbort(exec_state_, req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::DELAY):
        return Detail::DapLinkV2Framing::HandleDelay(req, req_len, resp, resp_cap,
                                                     out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::RESET_TARGET):
        return Detail::DapLinkV2Framing::HandleResetTarget(swj_pins_, resp, resp_cap,
                                                           out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::SWJ_PINS):
        return Detail::DapLinkV2Framing::HandleSWJPins(swj_pins_, req, req_len, resp,
                                                       resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::SWJ_CLOCK):
        return HandleSWJClock(req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::SWJ_SEQUENCE):
        return HandleSWJSequence(req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::SWD_CONFIGURE):
        return Detail::DapLinkV2Framing::HandleSWDConfigure(
            dap_state_.swd_cfg, req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::SWD_SEQUENCE):
        return swd_.HandleSWDSequence(req, req_len, resp, resp_cap, out_len);
      case Detail::DapToU8(DapLinkV2Def::CommandId::JTAG_SEQUENCE):
        if constexpr (JTAG_ENABLED)
        {
          return jtag_.HandleSequence(req, req_len, resp, resp_cap, out_len);
        }
        (void)Detail::BuildUnknownCmdResponse(resp, resp_cap, out_len);
        return ErrorCode::NOT_SUPPORT;
      case Detail::DapToU8(DapLinkV2Def::CommandId::JTAG_CONFIGURE):
        if constexpr (JTAG_ENABLED)
        {
          return jtag_.HandleConfigure(req, req_len, resp, resp_cap, out_len);
        }
        (void)Detail::BuildUnknownCmdResponse(resp, resp_cap, out_len);
        return ErrorCode::NOT_SUPPORT;
      case Detail::DapToU8(DapLinkV2Def::CommandId::JTAG_IDCODE):
        if constexpr (JTAG_ENABLED)
        {
          return jtag_.HandleIdCode(dap_state_.debug_port, req, req_len, resp, resp_cap,
                                    out_len);
        }
        (void)Detail::BuildUnknownCmdResponse(resp, resp_cap, out_len);
        return ErrorCode::NOT_SUPPORT;
      case Detail::DapToU8(DapLinkV2Def::CommandId::QUEUE_COMMANDS):
      case Detail::DapToU8(DapLinkV2Def::CommandId::EXECUTE_COMMANDS):
        return HandleExecuteCommands(req, req_len, resp, resp_cap, out_len);
      default:
        (void)Detail::BuildUnknownCmdResponse(resp, resp_cap, out_len);
        return ErrorCode::NOT_SUPPORT;
    }
  }

  ErrorCode HandleConnect(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                          uint16_t resp_cap, uint16_t& out_len)
  {
    if (resp_cap < 2u)
    {
      out_len = 0u;
      return ErrorCode::NOT_FOUND;
    }
    resp[0] = Detail::DapToU8(DapLinkV2Def::CommandId::CONNECT);
    const uint8_t port = (req_len >= 2u) ? req[1] : 0u;

    if (port == 0u || port == Detail::DapToU8(DapLinkV2Def::Port::SWD))
    {
      (void)swd_.Link().EnterSwd();
      (void)swd_.Link().SetClockHz(swj_clock_hz_);
      dap_state_.debug_port = DapLinkV2Def::DebugPort::SWD;
      resp[1] = Detail::DapToU8(DapLinkV2Def::Port::SWD);
    }
    else if (port == Detail::DapToU8(DapLinkV2Def::Port::JTAG))
    {
      if constexpr (JTAG_ENABLED)
      {
        if (jtag_.IsPresent())
        {
          static constexpr uint8_t SWD_TO_JTAG_SEQUENCE[2] = {0x3Cu, 0xE7u};
          (void)swd_.Link().SetClockHz(swj_clock_hz_);
          (void)swd_.Link().LineReset();
          (void)swd_.Link().SeqWriteBits(16u, SWD_TO_JTAG_SEQUENCE);
          (void)swd_.Link().LineReset();
          jtag_.SetClockHz(swj_clock_hz_);
          jtag_.ResetTap();
          dap_state_.debug_port = DapLinkV2Def::DebugPort::JTAG;
          jtag_.ResetChainState();
          resp[1] = Detail::DapToU8(DapLinkV2Def::Port::JTAG);
        }
        else
        {
          resp[1] = Detail::DapToU8(DapLinkV2Def::Port::DISABLED);
        }
      }
      else
      {
        resp[1] = Detail::DapToU8(DapLinkV2Def::Port::DISABLED);
      }
    }
    else
    {
      resp[1] = Detail::DapToU8(DapLinkV2Def::Port::DISABLED);
    }

    out_len = 2u;
    return ErrorCode::OK;
  }

  ErrorCode HandleDisconnect(uint8_t* resp, uint16_t resp_cap, uint16_t& out_len)
  {
    if (resp_cap < 2u)
    {
      out_len = 0u;
      return ErrorCode::NOT_FOUND;
    }
    swd_.Link().Close();
    if constexpr (JTAG_ENABLED)
    {
      jtag_.Close();
    }
    dap_state_.debug_port = DapLinkV2Def::DebugPort::DISABLED;
    return Detail::BuildCmdStatusResponse(
        Detail::DapToU8(DapLinkV2Def::CommandId::DISCONNECT), Detail::DAP_OK_STATUS, resp,
        resp_cap, out_len);
  }

  ErrorCode HandleTransferConfigure(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                    uint16_t resp_cap, uint16_t& out_len)
  {
    if (resp_cap < 2u)
    {
      out_len = 0u;
      return ErrorCode::NOT_FOUND;
    }
    resp[0] = Detail::DapToU8(DapLinkV2Def::CommandId::TRANSFER_CONFIGURE);
    if (req_len < 6u)
    {
      resp[1] = Detail::DapToU8(DapLinkV2Def::Status::ERROR);
      out_len = 2u;
      return ErrorCode::ARG_ERR;
    }
    const uint8_t idle = req[1];
    const uint16_t wait_retry = Detail::LoadU16Le(&req[2]);
    const uint16_t match_retry = Detail::LoadU16Le(&req[4]);

    dap_state_.transfer_cfg.idle_cycles = idle;
    dap_state_.transfer_cfg.retry_count = wait_retry;
    dap_state_.transfer_cfg.match_retry = match_retry;

    Debug::Swd::TransferPolicy pol = swd_.Link().GetTransferPolicy();
    pol.idle_cycles = idle;
    pol.wait_retry = wait_retry;
    swd_.Link().SetTransferPolicy(pol);

    resp[1] = Detail::DapToU8(DapLinkV2Def::Status::OK);
    out_len = 2u;
    return ErrorCode::OK;
  }

  ErrorCode HandleTransfer(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                           uint16_t resp_cap, uint16_t& out_len)
  {
    out_len = 0u;
    if (!req || !resp || resp_cap < 3u)
    {
      return ErrorCode::ARG_ERR;
    }
    if constexpr (JTAG_ENABLED)
    {
      if (dap_state_.debug_port == DapLinkV2Def::DebugPort::JTAG)
      {
        return jtag_.HandleTransfer(dap_state_.transfer_cfg, exec_state_, match_mask_,
                                    req, req_len, resp, resp_cap, out_len);
      }
    }
    return swd_.HandleTransfer(dap_state_.transfer_cfg, exec_state_, match_mask_, req,
                               req_len, resp, resp_cap, out_len);
  }

  ErrorCode HandleTransferBlock(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                uint16_t resp_cap, uint16_t& out_len)
  {
    if (!req || !resp || resp_cap < 4u)
    {
      out_len = 0u;
      return ErrorCode::ARG_ERR;
    }
    if constexpr (JTAG_ENABLED)
    {
      if (dap_state_.debug_port == DapLinkV2Def::DebugPort::JTAG)
      {
        return jtag_.HandleTransferBlock(dap_state_.transfer_cfg, exec_state_, req,
                                         req_len, resp, resp_cap, out_len);
      }
    }
    return swd_.HandleTransferBlock(exec_state_, req, req_len, resp, resp_cap, out_len);
  }

  ErrorCode HandleSWJClock(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                           uint16_t resp_cap, uint16_t& out_len)
  {
    if (resp_cap < 2u)
    {
      out_len = 0u;
      return ErrorCode::NOT_FOUND;
    }
    resp[0] = Detail::DapToU8(DapLinkV2Def::CommandId::SWJ_CLOCK);
    if (req_len < 5u)
    {
      resp[1] = Detail::DapToU8(DapLinkV2Def::Status::ERROR);
      out_len = 2u;
      return ErrorCode::ARG_ERR;
    }
    swj_clock_hz_ = Detail::LoadU32Le(&req[1]);
    (void)swd_.Link().SetClockHz(swj_clock_hz_);
    if constexpr (JTAG_ENABLED)
    {
      jtag_.SetClockHz(swj_clock_hz_);
    }
    resp[1] = Detail::DapToU8(DapLinkV2Def::Status::OK);
    out_len = 2u;
    return ErrorCode::OK;
  }

  ErrorCode HandleSWJSequence(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                              uint16_t resp_cap, uint16_t& out_len)
  {
    if (!resp || resp_cap < 2u)
    {
      out_len = 0u;
      return ErrorCode::NOT_FOUND;
    }
    resp[0] = Detail::DapToU8(DapLinkV2Def::CommandId::SWJ_SEQUENCE);
    resp[1] = Detail::DapToU8(DapLinkV2Def::Status::OK);
    out_len = 2u;

    if (!req || req_len < 2u)
    {
      resp[1] = Detail::DapToU8(DapLinkV2Def::Status::ERROR);
      return ErrorCode::ARG_ERR;
    }
    const uint32_t bit_count = (req[1] == 0u) ? 256u : static_cast<uint32_t>(req[1]);
    const uint32_t byte_count = (bit_count + 7u) / 8u;
    if (2u + byte_count > req_len)
    {
      resp[1] = Detail::DapToU8(DapLinkV2Def::Status::ERROR);
      return ErrorCode::ARG_ERR;
    }

    const uint8_t* data = &req[2];
    ErrorCode ec = ErrorCode::OK;
    if constexpr (JTAG_ENABLED)
    {
      ec = (jtag_.IsPresent() && dap_state_.debug_port == DapLinkV2Def::DebugPort::JTAG)
               ? jtag_.RunSwjSequence(bit_count, data)
               : swd_.Link().SeqWriteBits(bit_count, data);
    }
    else
    {
      ec = swd_.Link().SeqWriteBits(bit_count, data);
    }
    if (ec != ErrorCode::OK)
    {
      resp[1] = Detail::DapToU8(DapLinkV2Def::Status::ERROR);
      return ErrorCode::OK;
    }
    Detail::DapLinkV2Framing::UpdateSwjShadowAfterSeq(swj_pins_, bit_count, data);
    return ErrorCode::OK;
  }

  ErrorCode HandleExecuteCommands(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                  uint16_t resp_cap, uint16_t& out_len)
  {
    if (!framing_.ValidateInlineCommands(req, req_len) ||
        !TryExecuteQueuedCommandStream(&req[2], static_cast<uint16_t>(req_len - 2u),
                                       req[1], resp, resp_cap, out_len))
    {
      return Detail::BuildCmdStatusResponse(
          Detail::DapToU8(DapLinkV2Def::CommandId::EXECUTE_COMMANDS),
          Detail::DAP_ERROR_STATUS, resp, resp_cap, out_len);
    }
    return ErrorCode::OK;
  }

  bool TryExecuteQueuedCommandStream(const uint8_t* cmds, uint16_t cmds_len,
                                     uint8_t count, uint8_t* resp, uint16_t resp_cap,
                                     uint16_t& out_len)
  {
    out_len = 0u;
    if (!resp || resp_cap < 2u)
    {
      return false;
    }
    resp[0] = Detail::DapToU8(DapLinkV2Def::CommandId::EXECUTE_COMMANDS);
    resp[1] = count;
    out_len = 2u;

    uint16_t req_off = 0u;
    uint16_t resp_off = 2u;
    for (uint32_t i = 0u; i < count; ++i)
    {
      if ((exec_state_.load(std::memory_order_acquire) &
           DapLinkV2Def::DAP_EXEC_ACTIVE_BIT) != 0u &&
          !StepStillBound())
      {
        return false;
      }
      if (IsAbortRequested())
      {
        resp[1] = static_cast<uint8_t>(i);
        out_len = resp_off;
        return true;
      }
      if (req_off >= cmds_len)
      {
        return false;
      }
      uint16_t cmd_len = 0u;
      if (!framing_.ParseQueuedCommandLength(
              &cmds[req_off], static_cast<uint16_t>(cmds_len - req_off), cmd_len) ||
          cmd_len == 0u)
      {
        return false;
      }
      if (resp_off >= resp_cap)
      {
        return false;
      }
      uint16_t cmd_out = 0u;
      const ErrorCode ans =
          ProcessOneCommand(&cmds[req_off], cmd_len, &resp[resp_off],
                            static_cast<uint16_t>(resp_cap - resp_off), cmd_out);
      UNUSED(ans);
      if (cmd_out == 0u || static_cast<uint32_t>(resp_off) + cmd_out > resp_cap)
      {
        return false;
      }
      req_off = static_cast<uint16_t>(req_off + cmd_len);
      resp_off = static_cast<uint16_t>(resp_off + cmd_out);
    }
    out_len = resp_off;
    return true;
  }

  static constexpr uint16_t DEFAULT_DAP_PACKET_SIZE = DefaultDapPacketSize;
  static constexpr uint8_t PACKET_COUNT_ADVERTISED = AdvertisedPacketCount;
  static constexpr uint8_t PACKET_COUNT_EFFECTIVE =
      (PACKET_COUNT_ADVERTISED > 4u) ? 4u : PACKET_COUNT_ADVERTISED;
  static constexpr uint16_t OPENOCD_SAFE_DAP_PACKET_SIZE =
      static_cast<uint16_t>((255u * 5u) + 4u);
  static constexpr uint16_t MAX_DAP_PACKET_SIZE = MaxDapPacketSize;
  static constexpr uint16_t RESP_SLOT_SIZE = MAX_DAP_PACKET_SIZE;
  static_assert(PACKET_COUNT_ADVERTISED > 0u, "PACKET_COUNT_ADVERTISED must be > 0");
  static_assert(MAX_DAP_PACKET_SIZE >= DEFAULT_DAP_PACKET_SIZE,
                "MAX_DAP_PACKET_SIZE must be >= DEFAULT_DAP_PACKET_SIZE");
  static_assert(MAX_DAP_PACKET_SIZE <= OPENOCD_SAFE_DAP_PACKET_SIZE,
                "MAX_DAP_PACKET_SIZE exceeds OpenOCD-safe limit");

  static constexpr Endpoint::Config DATA_OUT_CONFIG{Endpoint::Direction::OUT,
                                                    Endpoint::Type::BULK, 512U};
  static constexpr Endpoint::Config DATA_IN_CONFIG{Endpoint::Direction::IN,
                                                   Endpoint::Type::BULK, 512U};
  static constexpr uint8_t VENDOR_SPECIFIC = 0xFFU;

  struct ResponseSlot
  {
    uint16_t len = 0u;
    uint32_t epoch = 0u;
    uint8_t payload[RESP_SLOT_SIZE] = {};
  };

  struct CommandSlot
  {
    uint16_t len = 0u;
    uint32_t epoch = 0u;
    uint8_t data[MAX_DAP_PACKET_SIZE] = {};
  };

  struct HeldPacket
  {
    Endpoint::Slot slot;
    uint32_t arrival_exec = 0u;
  };

  LIBXR_PACKED_BEGIN
  struct DescriptorBlock
  {
    InterfaceDescriptor intf;
    EndpointDescriptor ep_out;
    EndpointDescriptor ep_in;
  };
  LIBXR_PACKED_END

  static constexpr size_t SLOT_NONE = static_cast<size_t>(-1);
  static constexpr size_t CMD_SLOT_COUNT = PACKET_COUNT_EFFECTIVE;
  static constexpr uint8_t HELD_RING_SIZE = Endpoint::MAX_SLOTS;
  static constexpr uint8_t ARMED_RING_SIZE = 2U * Endpoint::MAX_SLOTS;

  /// @name 构造时固定 / Fixed at construction
  /// @{
  Detail::DapLinkV2Swd<SwdPort> swd_;
  const char* interface_string_;
  Endpoint::EPNumber data_in_num_;
  Endpoint::EPNumber data_out_num_;
  Callback<const Endpoint::Completion&> data_out_cb_;
  Callback<const Endpoint::Completion&> data_in_cb_;
  /// @}

  /// @name 启动前设置，Step 与成帧器读 / Set before start
  /// @{
  Detail::DapLinkV2Framing framing_{};
  SessionResetGateFun session_reset_gate_ = nullptr;
  void* session_reset_gate_ctx_ = nullptr;
  /// @}

  /// @name owner 与 Step 线程之间 / Between the owner and the Step thread
  /// @{
  LibXR::SlotPool<CommandSlot> cmd_pool_{CMD_SLOT_COUNT};
  LibXR::SlotPool<ResponseSlot> resp_pool_{PACKET_COUNT_EFFECTIVE};
  Detail::DapLinkV2Wake wake_{};
  std::atomic<uint32_t> staged_outstanding_{0u};
  std::atomic<uint32_t> cmd_queued_{0u};
  std::atomic<uint32_t> epoch_{0u};
  std::atomic<uint32_t> dap_packet_size_{MAX_DAP_PACKET_SIZE};
  std::atomic<Endpoint*> in_ep_ref_{nullptr};
  std::atomic<uint32_t> exec_state_{0u};
  /// @}

  /// @name 仅 owner / Owner only
  /// @{
  Endpoint* data_in_ = nullptr;
  Endpoint* data_out_ = nullptr;
  DescriptorBlock desc_block_{};
  size_t rx_slot_ = SLOT_NONE;
  size_t send_idx_ = SLOT_NONE;
  HeldPacket held_[HELD_RING_SIZE] = {};
  uint8_t held_head_ = 0u;
  uint8_t held_n_ = 0u;
  uint16_t armed_sz_[ARMED_RING_SIZE] = {};
  uint8_t armed_head_ = 0u;
  uint8_t armed_n_ = 0u;
  uint16_t rx_off_ = 0u;
  uint16_t known_total_ = 0u;
  uint16_t pad_base_ = 0u;
  uint16_t pad_skip_ = 0u;
  uint32_t rx_arrival_exec_ = 0u;
  /// @}

  /// @name 仅 Step 线程 / Step thread only
  /// @{
  size_t cur_cmd_ = SLOT_NONE;
  size_t cur_resp_ = SLOT_NONE;
  Endpoint::Slot cur_in_{};
  Endpoint* cur_in_ep_ = nullptr;
  uint32_t cur_epoch_ = 0u;
  uint32_t session_epoch_ = 0u;
#if defined(_MSC_VER)
  [[msvc::no_unique_address]]
#else
  [[no_unique_address]]
#endif
  std::conditional_t<JTAG_ENABLED, Detail::DapLinkV2Jtag, Detail::DapLinkV2JtagDisabled>
      jtag_{};
  Detail::DapSwjPinState swj_pins_{};
  uint32_t step_resp_seq_ = 0u;
  uint32_t async_resp_seq_ = 0u;
  bool async_resp_waiting_ = false;
  DapLinkV2Def::State dap_state_{};
  uint32_t swj_clock_hz_ = 1000000u;
  uint32_t match_mask_ = 0xFFFFFFFFu;
  /// @}
};

}  // namespace LibXR::USB
