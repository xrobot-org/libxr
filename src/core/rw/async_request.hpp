#pragma once

#include <cstdint>
#include <type_traits>

#include "libxr_def.hpp"

namespace LibXR
{

class ReadPort;
class Bus;

/**
 * @brief 异步操作取消原因 / Reason for cancelling an asynchronous operation.
 */
enum class CancelReason : uint8_t
{
  ABORTED = 0U,  ///< 调用方主动取消 / Cancelled explicitly by caller.
  TIMEOUT = 1U,  ///< 外部超时触发取消 / Cancelled due to timeout expiry.
};

/**
 * @brief 同步操作参数类型列表标签 / Type-list tag for sync op input args.
 */
template <class... Args>
struct OpInputs
{
};

/**
 * @brief 禁止门面操作成员赋值的包装器 / Non-assignable facade op wrapper.
 *
 * 可拷贝传给 MakeSync 等适配器。
 * Copyable into adapters such as MakeSync.
 */
template <class Op>
struct Fixed : Op
{
  /// 由底层操作对象构造包装器 / Construct the wrapper from an operation object.
  explicit constexpr Fixed(Op op) noexcept : Op(op) {}
  /// 允许拷贝传给 MakeSync 等适配器 / Allow copying into adapters such as MakeSync.
  constexpr Fixed(const Fixed&) noexcept = default;
  Fixed& operator=(const Fixed&) = delete;
};

/**
 * @brief 轻量级异步提交回执与取消句柄 / Lightweight async receipt & cancel handle.
 *
 * ARM32 占 8 字节，零堆、零隐藏线程。
 * 8 bytes on ARM32, zero heap, zero hidden threads.
 *
 * `target_ == nullptr` 表示惰性回执（提交被拒或已内联完成），`word_` 低 8 位携带
 * `ErrorCode`（默认 `ErrorCode::EMPTY`），`Cancel()` 为空操作。
 * `target_ != nullptr` 表示提交已受理并携带取消票据，请求可能已经完成；
 * `SubmitResult()` 恒为 `ErrorCode::OK`，不表示当前仍在飞，
 * `word_` 高 4 位为取消域 `Kind`，低 28 位为非零代次号（`1..0x0FFFFFFF`）。
 * When `target_ == nullptr`, the receipt is inert (rejected or completed inline), the
 * low byte of `word_` holds `ErrorCode` (default `ErrorCode::EMPTY`), and `Cancel()`
 * is a no-op. A non-null target denotes an accepted submission with a cancellation
 * ticket; the request may already have completed, and `SubmitResult()` is always
 * `ErrorCode::OK` for such a receipt. The top 4 bits of `word_` encode `Kind` and the
 * low 28 bits encode a nonzero generation ticket (`1..0x0FFFFFFF`).
 */
class AsyncRequest
{
 private:
  /// 外部取消域后端分发函数签名 / External cancel-domain backend dispatch signature.
  using CancelBackendFun = void (*)(void* target, uint32_t gen, CancelReason reason,
                                    bool in_isr) noexcept;

  /// 取消句柄分发域 / Dispatch domain encoded in the high 4 bits of `word_`.
  enum class Kind : uint32_t
  {
    READ_PORT = 0U,  ///< 读端口取消域 / ReadPort cancellation domain.
    EXTERNAL = 1U,   ///< 外部注册取消域 / Externally registered cancellation domain.
  };

  static constexpr uint32_t KIND_SHIFT = 28U;        ///< 域字段位偏移 / Domain bit shift.
  static constexpr uint32_t GEN_MASK = 0x0FFFFFFFU;  ///< 28 位代次掩码 / 28-bit gen mask.

  /// 将错误码编码进低 8 位 / Encode an ErrorCode into the low byte.
  static constexpr uint32_t EncodeError(ErrorCode ec) noexcept
  {
    return static_cast<uint32_t>(static_cast<uint8_t>(static_cast<int8_t>(ec)));
  }

  /// 从低 8 位解码错误码 / Decode an ErrorCode from the low byte.
  static constexpr ErrorCode DecodeError(uint32_t word) noexcept
  {
    return static_cast<ErrorCode>(
        static_cast<int8_t>(static_cast<uint8_t>(word & 0xFFU)));
  }

  /// 构造携带非零代次号的在飞句柄 / Construct a live handle carrying a nonzero ticket.
  constexpr AsyncRequest(void* target, Kind kind, uint32_t gen) noexcept
      : target_(target),
        word_((static_cast<uint32_t>(kind) << KIND_SHIFT) | (gen & GEN_MASK))
  {
  }

  /**
   * @brief 注册外部取消域后端处理函数 / Register the external cancel-domain backend.
   * @param fun 处理 `Kind::EXTERNAL` 取消请求的函数指针，使用 release 语义发布。
   *        Handler for `Kind::EXTERNAL` cancel requests, published with release order.
   */
  static void RegisterExternalCancel(CancelBackendFun fun) noexcept;

  friend class ReadPort;
  friend class Bus;

 public:
  /// 默认构造为 ErrorCode::EMPTY 惰性回执 / Default inert receipt with ErrorCode::EMPTY.
  constexpr AsyncRequest() noexcept = default;

  /// 构造终态提交结果惰性回执 / Construct an inert receipt carrying a submit result.
  explicit constexpr AsyncRequest(ErrorCode terminal_submit_result) noexcept
      : target_(nullptr), word_(EncodeError(terminal_submit_result))
  {
  }

  /**
   * @brief 获取提交结果 / Return the submission outcome.
   * @return 在飞句柄恒返回 `ErrorCode::OK`；惰性回执返回其携带的终态错误码。
   *         Always `ErrorCode::OK` for live handles; stored terminal code otherwise.
   */
  [[nodiscard]] constexpr ErrorCode SubmitResult() const noexcept
  {
    return target_ == nullptr ? DecodeError(word_) : ErrorCode::OK;
  }

  /// 提交是否成功（含内联完成与已入队）/ True when submission succeeded (inline or
  /// queued).
  [[nodiscard]] constexpr bool Ok() const noexcept
  {
    return SubmitResult() == ErrorCode::OK;
  }

  /**
   * @brief 按代次请求软件取消 / Request generation-checked software cancellation.
   * @param reason 取消原因 / Cancellation reason.
   * @param in_isr 当前调用是否位于中断 / Whether the caller is in an ISR.
   * @pre 在飞句柄的目标对象（`ReadPort`/`Bus` 节点）须在 `Cancel()` 返回前保持有效。
   *      Target object (`ReadPort`/`Bus` node) must outlive any `Cancel()` call.
   * @note 惰性回执、代次为零或代次已失效时为空操作。代次为 28 位（跳过 0），同一目标
   *       须经过 `2^28 - 1` 次代次推进后才会复用代次号（如 `Bus::Acquire()` 二次检查
   *       返回 `BUSY` 也会推进代次）；陈旧取消句柄不得跨越完整代次周期。
   *       No-op for inert receipts, zero generation, or stale tickets. Generations are
   *       28-bit (skipping 0); ticket reuse requires `2^28 - 1` generation advances on
   *       the same target (e.g. a `BUSY` fallback in `Bus::Acquire()` also advances it),
   *       and stale cancel handles must not span a full generation cycle.
   */
  void Cancel(CancelReason reason = CancelReason::ABORTED,
              bool in_isr = false) const noexcept;

  /// 便捷重载，默认使用 `CancelReason::ABORTED` / Convenience overload defaulting to
  /// ABORTED.
  void Cancel(bool in_isr) const noexcept { Cancel(CancelReason::ABORTED, in_isr); }

 private:
  void* target_ =
      nullptr;  ///< 在飞目标对象，惰性时为空 / Live target, or null when inert.
  uint32_t word_ =
      EncodeError(ErrorCode::EMPTY);  ///< 域+代次或错误码 / Kind+gen or error.
};

static_assert(sizeof(AsyncRequest) == 2U * sizeof(void*),
              "AsyncRequest must be 2 pointer widths (8 B on ARM32)");
static_assert(std::is_trivially_copyable_v<AsyncRequest>,
              "AsyncRequest must be trivially copyable");
static_assert(std::is_trivially_destructible_v<AsyncRequest>,
              "AsyncRequest must be trivially destructible");

}  // namespace LibXR
