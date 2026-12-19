#pragma once

#include <atomic>
#include <cstdint>

#include "daplink_v2_def.hpp"
#include "daplink_v2_framing.hpp"
#include "debug/swd.hpp"
#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "timebase.hpp"

namespace LibXR::USB::Detail
{

/**
 * @brief CMSIS-DAP v2 SWD 后端协议执行器 / CMSIS-DAP v2 SWD backend protocol handler
 *
 * 保留 SwdPort 模板参数以维持热路径静态派发与去虚化。
 * Preserves the SwdPort template parameter to keep hot-path static dispatch and
 * devirtualization intact.
 */
template <typename SwdPort>
class DapLinkV2Swd
{
 public:
  /// @brief 构造 SWD 协议执行器 / Construct SWD protocol handler
  explicit DapLinkV2Swd(SwdPort& swd_link) : swd_(swd_link) {}

  /// @brief 获取底层 SWD 链路引用 / Access underlying SWD port
  SwdPort& Link() { return swd_; }
  /// @brief 获取只读底层 SWD 链路引用 / Read-only access to underlying SWD port
  const SwdPort& Link() const { return swd_; }

  /// @brief 将 SWD ACK 枚举映射为 CMSIS-DAP 响应码 / Map SWD ACK enum to CMSIS-DAP byte
  static constexpr uint8_t MapSwdAck(LibXR::Debug::SwdProtocol::Ack ack)
  {
    constexpr uint8_t ACK_MAP[8] = {7u, 1u, 2u, 7u, 4u, 7u, 7u, 7u};
    return ACK_MAP[static_cast<uint8_t>(ack) & 0x07u];
  }

  /// @brief 处理 SWD 模式 DAP_WriteABORT 请求 / Handle SWD-mode DAP_WriteABORT
  ErrorCode HandleWriteAbort(const std::atomic<uint32_t>& abort_state, const uint8_t* req,
                             uint16_t req_len, uint8_t* resp, uint16_t resp_cap,
                             uint16_t& out_len)
  {
    if (resp_cap < 2u)
    {
      out_len = 0u;
      return ErrorCode::NOT_FOUND;
    }
    resp[0] = DapToU8(DapLinkV2Def::CommandId::WRITE_ABORT);
    if (req_len < 6u)
    {
      resp[1] = DapToU8(DapLinkV2Def::Status::ERROR);
      out_len = 2u;
      return ErrorCode::ARG_ERR;
    }
    const uint32_t flags = LoadU32Le(&req[2]);
    const auto swd_req = LibXR::Debug::SwdProtocol::MakeDpWriteRequest(
        LibXR::Debug::SwdProtocol::DpWriteReg::ABORT, flags);
    LibXR::Debug::SwdProtocol::Response swd_resp = {};
    const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
    resp[1] = (ec == ErrorCode::OK && swd_resp.ack == LibXR::Debug::SwdProtocol::Ack::OK)
                  ? DapToU8(DapLinkV2Def::Status::OK)
                  : DapToU8(DapLinkV2Def::Status::ERROR);
    out_len = 2u;
    return ErrorCode::OK;
  }

  /// @brief 处理 DAP_SWD_Sequence 请求 / Handle DAP_SWD_Sequence command
  ErrorCode HandleSWDSequence(const uint8_t* req, uint16_t req_len, uint8_t* resp,
                              uint16_t resp_cap, uint16_t& out_len)
  {
    if (!req || !resp || resp_cap < 2u)
    {
      out_len = 0u;
      return ErrorCode::ARG_ERR;
    }

    resp[0] = DapToU8(DapLinkV2Def::CommandId::SWD_SEQUENCE);
    resp[1] = DAP_OK_STATUS;
    out_len = 2u;

    if (req_len < 2u)
    {
      resp[1] = DAP_ERROR_STATUS;
      return ErrorCode::ARG_ERR;
    }

    const uint8_t seq_cnt = req[1];
    uint16_t req_off = 2u;
    uint16_t resp_off = 2u;

    for (uint32_t s = 0; s < seq_cnt; ++s)
    {
      if (req_off >= req_len)
      {
        resp[1] = DAP_ERROR_STATUS;
        out_len = 2u;
        return ErrorCode::ARG_ERR;
      }

      const uint8_t info = req[req_off++];
      uint32_t cycles = static_cast<uint32_t>(info & 0x3Fu);
      if (cycles == 0u)
      {
        cycles = 64u;
      }

      const bool mode_in = ((info & 0x80u) != 0u);
      const uint16_t bytes = static_cast<uint16_t>((cycles + 7u) / 8u);

      if (!mode_in)
      {
        if (req_off + bytes > req_len)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::ARG_ERR;
        }
        const uint8_t* data = &req[req_off];
        req_off = static_cast<uint16_t>(req_off + bytes);
        if (swd_.SeqWriteBits(cycles, data) != ErrorCode::OK)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::OK;
        }
      }
      else
      {
        if (resp_off + bytes > resp_cap)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::NOT_FOUND;
        }
        Memory::FastSet(&resp[resp_off], 0, bytes);
        if (swd_.SeqReadBits(cycles, &resp[resp_off]) != ErrorCode::OK)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::OK;
        }
        resp_off = static_cast<uint16_t>(resp_off + bytes);
      }
    }

    out_len = resp_off;
    return ErrorCode::OK;
  }

  /// @brief 处理 SWD 模式 DAP_Transfer 请求 / Handle SWD-mode DAP_Transfer
  ErrorCode HandleTransfer(const DapLinkV2Def::TransferConfig& transfer_cfg,
                           const std::atomic<uint32_t>& abort_state, uint32_t& match_mask,
                           const uint8_t* req, uint16_t req_len, uint8_t* resp,
                           uint16_t resp_cap, uint16_t& out_len)
  {
    out_len = 0u;
    if (!req || !resp || resp_cap < 3u)
    {
      return ErrorCode::ARG_ERR;
    }

    resp[0] = DapToU8(DapLinkV2Def::CommandId::TRANSFER);
    resp[1] = 0u;
    resp[2] = 0u;

    if (req_len < 3u)
    {
      resp[2] = DapLinkV2Def::DAP_TRANSFER_ERROR;
      out_len = 3u;
      return ErrorCode::ARG_ERR;
    }

    // Abort state is owned by ExecuteCurrent/ExecuteExternal so aborts latched
    // during an earlier command in EXECUTE_COMMANDS remain visible here.
    TransferCtx ctx{resp, resp_cap};
    const uint8_t count = req[2];
    uint16_t req_off = 3u;

    bool aborted = false;
    for (uint32_t i = 0; i < count; ++i)
    {
      if (IsAbortRequested(abort_state))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        aborted = true;
        break;
      }
      if (req_off >= req_len)
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
        break;
      }

      const uint8_t rq = req[req_off++];
      const bool ap = DapLinkV2Def::ReqIsAp(rq);
      const bool rnw = DapLinkV2Def::ReqIsRead(rq);
      const uint8_t addr2b = DapLinkV2Def::ReqAddr2b(rq);
      const bool ts = DapLinkV2Def::ReqNeedTimestamp(rq);
      const bool is_match_value = ((rq & DapLinkV2Def::DAP_TRANSFER_MATCH_VALUE) != 0u);
      const bool is_match_mask = ((rq & DapLinkV2Def::DAP_TRANSFER_MATCH_MASK) != 0u);

      if (ts && (is_match_value || is_match_mask))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
        break;
      }

      bool ok = false;
      if (!rnw)
      {
        ok = ProcessWrite(ctx, abort_state, match_mask, req, req_len, req_off, ap, addr2b,
                          ts, is_match_mask);
      }
      else if (is_match_value)
      {
        ok = ProcessMatchValue(ctx, transfer_cfg, abort_state, match_mask, req, req_len,
                               req_off, ap, addr2b);
      }
      else
      {
        ok = ProcessRead(ctx, abort_state, ap, addr2b, ts);
      }
      if (!ok)
      {
        aborted = ctx.aborted;
        break;
      }

      if (IsAbortRequested(abort_state))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        aborted = true;
        break;
      }
    }

    if (!aborted && !IsAbortRequested(abort_state) && ctx.pending_read_valid)
    {
      const uint8_t prior_fail = ctx.response_value;
      const bool ok_tail = CompletePendingApRead(abort_state, ctx);
      if (ok_tail || ctx.aborted)
      {
        if (prior_fail != 0u && prior_fail != DapLinkV2Def::DAP_TRANSFER_OK)
        {
          ctx.response_value = prior_fail;
        }
        else if (ctx.aborted)
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
          aborted = true;
        }
      }
    }

    if (!aborted && !IsAbortRequested(abort_state) &&
        ctx.response_value == DapLinkV2Def::DAP_TRANSFER_OK)
    {
      (void)CheckPostedApWriteIfPending(abort_state, ctx);
    }

    resp[1] = ctx.response_count;
    resp[2] = ctx.response_value;
    out_len = ctx.resp_off;
    return ErrorCode::OK;
  }

  /// @brief 处理 SWD 模式 DAP_TransferBlock 请求 / Handle SWD-mode DAP_TransferBlock
  ErrorCode HandleTransferBlock(const std::atomic<uint32_t>& abort_state,
                                const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                uint16_t resp_cap, uint16_t& out_len)
  {
    if (!req || !resp || resp_cap < 4u)
    {
      out_len = 0u;
      return ErrorCode::ARG_ERR;
    }

    resp[0] = DapToU8(DapLinkV2Def::CommandId::TRANSFER_BLOCK);
    resp[1] = 0u;
    resp[2] = 0u;
    resp[3] = 0u;
    out_len = 4u;

    if (req_len < 5u)
    {
      resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return ErrorCode::ARG_ERR;
    }

    const uint16_t count = LoadU16Le(&req[2]);
    const uint8_t dap_rq = req[4];

    if ((dap_rq & (DapLinkV2Def::DAP_TRANSFER_MATCH_VALUE |
                   DapLinkV2Def::DAP_TRANSFER_MATCH_MASK)) != 0u ||
        DapLinkV2Def::ReqNeedTimestamp(dap_rq))
    {
      resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return ErrorCode::NOT_SUPPORT;
    }

    if (count == 0u)
    {
      StoreU16Le(&resp[1], 0u);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
      return ErrorCode::OK;
    }

    const bool ap = DapLinkV2Def::ReqIsAp(dap_rq);
    const bool rnw = DapLinkV2Def::ReqIsRead(dap_rq);
    const uint8_t add_r2_b = DapLinkV2Def::ReqAddr2b(dap_rq);

    if (!rnw)
    {
      return ExecuteBlockWrite(abort_state, req, req_len, count, ap, add_r2_b, resp,
                               out_len);
    }
    if (!ap)
    {
      return ExecuteBlockDpRead(abort_state, count, add_r2_b, resp, resp_cap, out_len);
    }
    return ExecuteBlockApRead(abort_state, count, add_r2_b, resp, resp_cap, out_len);
  }

 private:
  struct TransferCtx
  {
    uint8_t* resp;
    uint16_t resp_cap;
    uint16_t resp_off = 3u;
    uint8_t response_count = 0u;
    uint8_t response_value = 0u;
    bool aborted = false;
    bool pending_ap_write = false;
    bool pending_read_valid = false;
    bool pending_read_need_ts = false;

    bool EnsureSpace(uint16_t bytes) const { return (resp_off + bytes) <= resp_cap; }

    bool PushU32(uint32_t v)
    {
      if (resp_off + 4u > resp_cap)
      {
        return false;
      }
      StoreU32Le(&resp[resp_off], v);
      resp_off = static_cast<uint16_t>(resp_off + 4u);
      return true;
    }

    bool EmitReadWithTs(bool need_ts, uint32_t data)
    {
      if (need_ts && !PushU32(static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds())))
      {
        return false;
      }
      if (!PushU32(data))
      {
        return false;
      }
      ++response_count;
      return true;
    }
  };

  static bool IsAbortRequested(const std::atomic<uint32_t>& abort_state)
  {
    return (abort_state.load(std::memory_order_acquire) &
            DapLinkV2Def::DAP_EXEC_ABORT_BIT) != 0u;
  }

  static bool EvalSwdOutcome(const std::atomic<uint32_t>& abort_state,
                             LibXR::Debug::SwdProtocol::Ack ack, ErrorCode ec,
                             bool parity_ok, uint8_t& out_resp, bool& out_aborted)
  {
    if (ack == LibXR::Debug::SwdProtocol::Ack::WAIT && ec == ErrorCode::OK &&
        IsAbortRequested(abort_state))
    {
      out_resp = DapLinkV2Def::DAP_TRANSFER_OK;
      out_aborted = true;
      return false;
    }
    out_aborted = false;
    out_resp = MapSwdAck(ack);
    if (ack != LibXR::Debug::SwdProtocol::Ack::OK)
    {
      if (ec != ErrorCode::OK)
      {
        out_resp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
      }
      return false;
    }
    if (ec != ErrorCode::OK || !parity_ok)
    {
      out_resp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    return true;
  }

  ErrorCode TransferTxnFast(const std::atomic<uint32_t>& abort_state,
                            const LibXR::Debug::SwdProtocol::Request& req,
                            LibXR::Debug::SwdProtocol::Response& resp)
  {
    return swd_.TransferWithRetryAbortable(req, resp, &abort_state,
                                           DapLinkV2Def::DAP_EXEC_ABORT_BIT);
  }

  ErrorCode DpReadRdbuffFast(const std::atomic<uint32_t>& abort_state, uint32_t& val,
                             LibXR::Debug::SwdProtocol::Ack& ack_out)
  {
    LibXR::Debug::SwdProtocol::Response swd_resp = {};
    const auto req = LibXR::Debug::SwdProtocol::MakeDpReadRequest(
        LibXR::Debug::SwdProtocol::DpReadReg::RDBUFF);
    const ErrorCode ec = TransferTxnFast(abort_state, req, swd_resp);
    ack_out = swd_resp.ack;
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
    if (swd_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK)
    {
      return ErrorCode::OK;
    }
    if (!swd_resp.parity_ok)
    {
      return ErrorCode::FAILED;
    }
    val = swd_resp.rdata;
    return ErrorCode::OK;
  }

  ErrorCode CheckPostedApWriteFast(const std::atomic<uint32_t>& abort_state,
                                   LibXR::Debug::SwdProtocol::Ack& ack_out)
  {
    uint32_t value = 0u;
    return DpReadRdbuffFast(abort_state, value, ack_out);
  }

  ErrorCode ApReadPostedFast(const std::atomic<uint32_t>& abort_state, uint8_t addr2b,
                             uint32_t& posted, LibXR::Debug::SwdProtocol::Ack& ack_out)
  {
    LibXR::Debug::SwdProtocol::Response swd_resp = {};
    const auto req = LibXR::Debug::SwdProtocol::MakeApReadRequest(addr2b);
    const ErrorCode ec = TransferTxnFast(abort_state, req, swd_resp);
    ack_out = swd_resp.ack;
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
    if (swd_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK)
    {
      return ErrorCode::OK;
    }
    if (!swd_resp.parity_ok)
    {
      return ErrorCode::FAILED;
    }
    posted = swd_resp.rdata;
    return ErrorCode::OK;
  }

  bool CompletePendingApRead(const std::atomic<uint32_t>& abort_state, TransferCtx& ctx)
  {
    if (!ctx.pending_read_valid)
    {
      return true;
    }
    if (!ctx.EnsureSpace(static_cast<uint16_t>(ctx.pending_read_need_ts ? 8u : 4u)))
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      ctx.aborted = false;
      return false;
    }
    uint32_t rdata = 0u;
    LibXR::Debug::SwdProtocol::Ack ack = LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
    const ErrorCode ec = DpReadRdbuffFast(abort_state, rdata, ack);
    if (!EvalSwdOutcome(abort_state, ack, ec, true, ctx.response_value, ctx.aborted))
    {
      return false;
    }
    if (!ctx.EmitReadWithTs(ctx.pending_read_need_ts, rdata))
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    ctx.pending_read_valid = false;
    ctx.pending_read_need_ts = false;
    ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
    return true;
  }

  bool CheckPostedApWriteIfPending(const std::atomic<uint32_t>& abort_state,
                                   TransferCtx& ctx)
  {
    if (!ctx.pending_ap_write)
    {
      return true;
    }
    LibXR::Debug::SwdProtocol::Ack check_ack = LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
    const ErrorCode check_ec = CheckPostedApWriteFast(abort_state, check_ack);
    if (!EvalSwdOutcome(abort_state, check_ack, check_ec, true, ctx.response_value,
                        ctx.aborted))
    {
      return false;
    }
    ctx.pending_ap_write = false;
    return true;
  }

  bool ClosePostedState(const std::atomic<uint32_t>& abort_state, TransferCtx& ctx)
  {
    return CompletePendingApRead(abort_state, ctx) &&
           CheckPostedApWriteIfPending(abort_state, ctx);
  }

  bool ProcessWrite(TransferCtx& ctx, const std::atomic<uint32_t>& abort_state,
                    uint32_t& match_mask, const uint8_t* req, uint16_t req_len,
                    uint16_t& req_off, bool ap, uint8_t addr2b, bool ts,
                    bool match_mask_op)
  {
    if (!CompletePendingApRead(abort_state, ctx))
    {
      return false;
    }
    if (req_off + 4u > req_len)
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    const uint32_t wdata = LoadU32Le(&req[req_off]);
    req_off = static_cast<uint16_t>(req_off + 4u);

    if (match_mask_op)
    {
      match_mask = wdata;
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
      ++ctx.response_count;
      return true;
    }

    const auto swd_req =
        ap ? LibXR::Debug::SwdProtocol::MakeApWriteRequest(addr2b, wdata)
           : LibXR::Debug::SwdProtocol::MakeDpWriteRequest(
                 static_cast<LibXR::Debug::SwdProtocol::DpWriteReg>(addr2b), wdata);
    LibXR::Debug::SwdProtocol::Response swd_resp = {};
    const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
    if (!EvalSwdOutcome(abort_state, swd_resp.ack, ec, true, ctx.response_value,
                        ctx.aborted))
    {
      return false;
    }
    if (ts && !ctx.PushU32(static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds())))
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    ++ctx.response_count;
    if (ap)
    {
      ctx.pending_ap_write = true;
    }
    return true;
  }

  bool ProcessMatchValue(TransferCtx& ctx, const DapLinkV2Def::TransferConfig& cfg,
                         const std::atomic<uint32_t>& abort_state, uint32_t match_mask,
                         const uint8_t* req, uint16_t req_len, uint16_t& req_off, bool ap,
                         uint8_t addr2b)
  {
    if (!ClosePostedState(abort_state, ctx))
    {
      return false;
    }
    if (req_off + 4u > req_len)
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    const uint32_t match_val = LoadU32Le(&req[req_off]);
    req_off = static_cast<uint16_t>(req_off + 4u);

    uint32_t retry = cfg.match_retry;
    bool matched = false;
    while (true)
    {
      if (IsAbortRequested(abort_state))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        ctx.aborted = true;
        return false;
      }
      uint32_t rdata = 0u;
      if (ap)
      {
        LibXR::Debug::SwdProtocol::Ack ack = LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
        uint32_t dummy_posted = 0u;
        ErrorCode ec = ApReadPostedFast(abort_state, addr2b, dummy_posted, ack);
        if (!EvalSwdOutcome(abort_state, ack, ec, true, ctx.response_value, ctx.aborted))
        {
          return false;
        }
        ec = DpReadRdbuffFast(abort_state, rdata, ack);
        if (!EvalSwdOutcome(abort_state, ack, ec, true, ctx.response_value, ctx.aborted))
        {
          return false;
        }
      }
      else
      {
        LibXR::Debug::SwdProtocol::Response swd_resp = {};
        const auto swd_req = LibXR::Debug::SwdProtocol::MakeDpReadRequest(
            static_cast<LibXR::Debug::SwdProtocol::DpReadReg>(addr2b));
        const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
        if (!EvalSwdOutcome(abort_state, swd_resp.ack, ec, swd_resp.parity_ok,
                            ctx.response_value, ctx.aborted))
        {
          return false;
        }
        rdata = swd_resp.rdata;
      }
      if ((rdata & match_mask) == (match_val & match_mask))
      {
        matched = true;
        break;
      }
      if (IsAbortRequested(abort_state))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        ctx.aborted = true;
        return false;
      }
      if (retry == 0u)
      {
        break;
      }
      --retry;
    }

    if (!matched)
    {
      ctx.response_value = static_cast<uint8_t>(DapLinkV2Def::DAP_TRANSFER_OK |
                                                DapLinkV2Def::DAP_TRANSFER_MISMATCH);
      return false;
    }
    ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
    ++ctx.response_count;
    return true;
  }

  bool ProcessRead(TransferCtx& ctx, const std::atomic<uint32_t>& abort_state, bool ap,
                   uint8_t addr2b, bool ts)
  {
    if (!ap)
    {
      if (!ClosePostedState(abort_state, ctx))
      {
        return false;
      }
      if (!ctx.EnsureSpace(static_cast<uint16_t>(ts ? 8u : 4u)))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
        return false;
      }
      LibXR::Debug::SwdProtocol::Response swd_resp = {};
      const auto swd_req = LibXR::Debug::SwdProtocol::MakeDpReadRequest(
          static_cast<LibXR::Debug::SwdProtocol::DpReadReg>(addr2b));
      const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
      if (!EvalSwdOutcome(abort_state, swd_resp.ack, ec, swd_resp.parity_ok,
                          ctx.response_value, ctx.aborted))
      {
        return false;
      }
      if (!ctx.EmitReadWithTs(ts, swd_resp.rdata))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
        return false;
      }
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
      return true;
    }

    if (!CheckPostedApWriteIfPending(abort_state, ctx))
    {
      return false;
    }

    if (!ctx.pending_read_valid)
    {
      uint32_t dummy_posted = 0u;
      LibXR::Debug::SwdProtocol::Ack ack = LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
      const ErrorCode ec = ApReadPostedFast(abort_state, addr2b, dummy_posted, ack);
      if (!EvalSwdOutcome(abort_state, ack, ec, true, ctx.response_value, ctx.aborted))
      {
        return false;
      }
      ctx.pending_read_valid = true;
      ctx.pending_read_need_ts = ts;
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
      return true;
    }

    if (!ctx.EnsureSpace(static_cast<uint16_t>(ctx.pending_read_need_ts ? 8u : 4u)))
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }

    LibXR::Debug::SwdProtocol::Response swd_resp = {};
    const ErrorCode ec = TransferTxnFast(
        abort_state, LibXR::Debug::SwdProtocol::MakeApReadRequest(addr2b), swd_resp);
    uint8_t cur_resp = 0u;
    if (!EvalSwdOutcome(abort_state, swd_resp.ack, ec, swd_resp.parity_ok, cur_resp,
                        ctx.aborted))
    {
      if (ctx.aborted)
      {
        ctx.pending_read_valid = false;
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        return false;
      }
      // The 2nd AP read shifts out the 1st read's data; a parity error means that
      // buffered value is corrupt, so do not commit it via RDBUFF.
      if (swd_resp.ack == LibXR::Debug::SwdProtocol::Ack::OK && ec == ErrorCode::OK &&
          !swd_resp.parity_ok)
      {
        ctx.pending_read_valid = false;
        ctx.response_value = cur_resp;
        return false;
      }
      const uint8_t prior_fail = cur_resp;
      if (IsAbortRequested(abort_state))
      {
        ctx.pending_read_valid = false;
        ctx.response_value = prior_fail;
        return false;
      }
      if (!CompletePendingApRead(abort_state, ctx))
      {
        if (ctx.aborted)
        {
          ctx.response_value = prior_fail;
          ctx.aborted = false;
        }
        return false;
      }
      ctx.response_value = prior_fail;
      return false;
    }

    if (!ctx.EmitReadWithTs(ctx.pending_read_need_ts, swd_resp.rdata))
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    ctx.pending_read_valid = true;
    ctx.pending_read_need_ts = ts;
    ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
    return true;
  }

  ErrorCode ExecuteBlockWrite(const std::atomic<uint32_t>& abort_state,
                              const uint8_t* req, uint16_t req_len, uint16_t count,
                              bool ap, uint8_t addr2b, uint8_t* resp, uint16_t& out_len)
  {
    uint16_t done = 0u;
    uint8_t xresp = 0u;
    uint16_t req_off = 5u;
    const uint32_t req_need =
        static_cast<uint32_t>(req_off) + (static_cast<uint32_t>(count) * 4u);
    if (req_need > req_len)
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
      out_len = 4u;
      return ErrorCode::OK;
    }

    if (ap)
    {
      auto swd_req = LibXR::Debug::SwdProtocol::MakeApWriteRequest(addr2b, 0u);
      LibXR::Debug::SwdProtocol::Response swd_resp = {};
      bool aborted = false;
      for (uint32_t i = 0; i < count; ++i)
      {
        if (IsAbortRequested(abort_state))
        {
          xresp = DapLinkV2Def::DAP_TRANSFER_OK;
          aborted = true;
          break;
        }
        swd_req.wdata = LoadU32Le(&req[req_off]);
        req_off = static_cast<uint16_t>(req_off + 4u);
        const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
        if (!EvalSwdOutcome(abort_state, swd_resp.ack, ec, true, xresp, aborted))
        {
          break;
        }
        done = static_cast<uint16_t>(i + 1u);
      }
      if (!aborted && IsAbortRequested(abort_state))
      {
        aborted = true;
      }
      if (!aborted && xresp == DapLinkV2Def::DAP_TRANSFER_OK && done != 0u)
      {
        LibXR::Debug::SwdProtocol::Ack check_ack =
            LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
        const ErrorCode check_ec = CheckPostedApWriteFast(abort_state, check_ack);
        bool tail_aborted = false;
        (void)EvalSwdOutcome(abort_state, check_ack, check_ec, true, xresp, tail_aborted);
      }
    }
    else
    {
      auto swd_req = LibXR::Debug::SwdProtocol::MakeDpWriteRequest(
          static_cast<LibXR::Debug::SwdProtocol::DpWriteReg>(addr2b), 0u);
      LibXR::Debug::SwdProtocol::Response swd_resp = {};
      bool dp_aborted = false;
      for (uint32_t i = 0; i < count; ++i)
      {
        if (IsAbortRequested(abort_state))
        {
          xresp = DapLinkV2Def::DAP_TRANSFER_OK;
          break;
        }
        swd_req.wdata = LoadU32Le(&req[req_off]);
        req_off = static_cast<uint16_t>(req_off + 4u);
        const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
        if (!EvalSwdOutcome(abort_state, swd_resp.ack, ec, true, xresp, dp_aborted))
        {
          break;
        }
        done = static_cast<uint16_t>(i + 1u);
      }
    }

    StoreU16Le(&resp[1], done);
    resp[3] = xresp;
    out_len = 4u;
    return ErrorCode::OK;
  }

  ErrorCode ExecuteBlockDpRead(const std::atomic<uint32_t>& abort_state, uint16_t count,
                               uint8_t addr2b, uint8_t* resp, uint16_t resp_cap,
                               uint16_t& out_len)
  {
    uint16_t done = 0u;
    uint8_t xresp = 0u;
    uint16_t resp_off = 4u;
    const uint32_t resp_need =
        static_cast<uint32_t>(resp_off) + (static_cast<uint32_t>(count) * 4u);
    if (resp_need > resp_cap)
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    const auto swd_req = LibXR::Debug::SwdProtocol::MakeDpReadRequest(
        static_cast<LibXR::Debug::SwdProtocol::DpReadReg>(addr2b));
    LibXR::Debug::SwdProtocol::Response swd_resp = {};
    bool dp_aborted = false;
    for (uint32_t i = 0; i < count; ++i)
    {
      if (IsAbortRequested(abort_state))
      {
        xresp = DapLinkV2Def::DAP_TRANSFER_OK;
        break;
      }
      const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
      if (!EvalSwdOutcome(abort_state, swd_resp.ack, ec, swd_resp.parity_ok, xresp,
                          dp_aborted))
      {
        break;
      }
      StoreU32Le(&resp[resp_off], swd_resp.rdata);
      resp_off = static_cast<uint16_t>(resp_off + 4u);
      done = static_cast<uint16_t>(i + 1u);
    }

    StoreU16Le(&resp[1], done);
    resp[3] = xresp;
    out_len = resp_off;
    return ErrorCode::OK;
  }

  ErrorCode ExecuteBlockApRead(const std::atomic<uint32_t>& abort_state, uint16_t count,
                               uint8_t addr2b, uint8_t* resp, uint16_t resp_cap,
                               uint16_t& out_len)
  {
    uint16_t done = 0u;
    uint8_t xresp = 0u;
    uint16_t resp_off = 4u;
    const uint32_t resp_need =
        static_cast<uint32_t>(resp_off) + (static_cast<uint32_t>(count) * 4u);
    if (resp_need > resp_cap)
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    if (IsAbortRequested(abort_state))
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    auto ap_read_req = LibXR::Debug::SwdProtocol::MakeApReadRequest(addr2b);
    LibXR::Debug::SwdProtocol::Response ap_read_resp = {};
    ErrorCode ec = TransferTxnFast(abort_state, ap_read_req, ap_read_resp);
    bool first_aborted = false;
    if (!EvalSwdOutcome(abort_state, ap_read_resp.ack, ec, ap_read_resp.parity_ok, xresp,
                        first_aborted))
    {
      StoreU16Le(&resp[1], done);
      resp[3] = xresp;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    for (uint32_t i = 1; i < count; ++i)
    {
      if (IsAbortRequested(abort_state))
      {
        StoreU16Le(&resp[1], done);
        resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
        out_len = resp_off;
        return ErrorCode::OK;
      }
      ec = TransferTxnFast(abort_state, ap_read_req, ap_read_resp);
      uint8_t cur_resp = 0u;
      bool item_aborted = false;
      if (!EvalSwdOutcome(abort_state, ap_read_resp.ack, ec, ap_read_resp.parity_ok,
                          cur_resp, item_aborted))
      {
        if (item_aborted)
        {
          StoreU16Le(&resp[1], done);
          resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
          out_len = resp_off;
          return ErrorCode::OK;
        }
        if (ap_read_resp.ack == LibXR::Debug::SwdProtocol::Ack::OK &&
            ec == ErrorCode::OK && !ap_read_resp.parity_ok)
        {
          xresp = cur_resp;
          done = static_cast<uint16_t>(i - 1u);
          StoreU16Le(&resp[1], done);
          resp[3] = xresp;
          out_len = resp_off;
          return ErrorCode::OK;
        }
        const uint8_t prior_fail = cur_resp;
        if (IsAbortRequested(abort_state))
        {
          xresp = prior_fail;
        }
        else
        {
          uint32_t rdbuff_data = 0u;
          LibXR::Debug::SwdProtocol::Ack rdbuff_ack =
              LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
          const ErrorCode ec2 = DpReadRdbuffFast(abort_state, rdbuff_data, rdbuff_ack);
          uint8_t tail_resp = 0u;
          bool tail_aborted = false;
          if (EvalSwdOutcome(abort_state, rdbuff_ack, ec2, true, tail_resp, tail_aborted))
          {
            StoreU32Le(&resp[resp_off], rdbuff_data);
            resp_off = static_cast<uint16_t>(resp_off + 4u);
            done = static_cast<uint16_t>(i);
            xresp = prior_fail;
          }
          else
          {
            xresp = tail_aborted ? prior_fail : tail_resp;
          }
        }
        StoreU16Le(&resp[1], done);
        resp[3] = xresp;
        out_len = resp_off;
        return ErrorCode::OK;
      }

      StoreU32Le(&resp[resp_off], ap_read_resp.rdata);
      resp_off = static_cast<uint16_t>(resp_off + 4u);
      done = static_cast<uint16_t>(i);
      xresp = cur_resp;
    }

    if (IsAbortRequested(abort_state))
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    uint32_t rdbuff_data = 0u;
    LibXR::Debug::SwdProtocol::Ack rdbuff_ack = LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
    const ErrorCode ec2 = DpReadRdbuffFast(abort_state, rdbuff_data, rdbuff_ack);
    bool tail_aborted = false;
    if (EvalSwdOutcome(abort_state, rdbuff_ack, ec2, true, xresp, tail_aborted))
    {
      StoreU32Le(&resp[resp_off], rdbuff_data);
      resp_off = static_cast<uint16_t>(resp_off + 4u);
      done = count;
    }

    StoreU16Le(&resp[1], done);
    resp[3] = xresp;
    out_len = resp_off;
    return ErrorCode::OK;
  }

  SwdPort& swd_;
};

}  // namespace LibXR::USB::Detail
