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
    const ErrorCode EC = TransferTxnFast(abort_state, swd_req, swd_resp);
    resp[1] = (EC == ErrorCode::OK && swd_resp.ack == LibXR::Debug::SwdProtocol::Ack::OK)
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

    const uint8_t SEQ_CNT = req[1];
    uint16_t req_off = 2u;
    uint16_t resp_off = 2u;

    for (uint32_t s = 0; s < SEQ_CNT; ++s)
    {
      if (req_off >= req_len)
      {
        resp[1] = DAP_ERROR_STATUS;
        out_len = 2u;
        return ErrorCode::ARG_ERR;
      }

      const uint8_t INFO = req[req_off++];
      uint32_t cycles = static_cast<uint32_t>(INFO & 0x3Fu);
      if (cycles == 0u)
      {
        cycles = 64u;
      }

      const bool MODE_IN = ((INFO & 0x80u) != 0u);
      const uint16_t BYTES = static_cast<uint16_t>((cycles + 7u) / 8u);

      if (!MODE_IN)
      {
        if (req_off + BYTES > req_len)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::ARG_ERR;
        }
        const uint8_t* data = &req[req_off];
        req_off = static_cast<uint16_t>(req_off + BYTES);
        if (swd_.SeqWriteBits(cycles, data) != ErrorCode::OK)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::OK;
        }
      }
      else
      {
        if (resp_off + BYTES > resp_cap)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::NOT_FOUND;
        }
        Memory::FastSet(&resp[resp_off], 0, BYTES);
        if (swd_.SeqReadBits(cycles, &resp[resp_off]) != ErrorCode::OK)
        {
          resp[1] = DAP_ERROR_STATUS;
          out_len = 2u;
          return ErrorCode::OK;
        }
        resp_off = static_cast<uint16_t>(resp_off + BYTES);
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
    const uint8_t COUNT = req[2];
    uint16_t req_off = 3u;

    bool aborted = false;
    for (uint32_t i = 0; i < COUNT; ++i)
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

      const uint8_t RQ = req[req_off++];
      const bool AP = DapLinkV2Def::req_is_ap(RQ);
      const bool RNW = DapLinkV2Def::req_is_read(RQ);
      const uint8_t ADDR2B = DapLinkV2Def::req_addr2b(RQ);
      const bool TS = DapLinkV2Def::req_need_timestamp(RQ);
      const bool MATCH_VALUE = ((RQ & DapLinkV2Def::DAP_TRANSFER_MATCH_VALUE) != 0u);
      const bool MATCH_MASK = ((RQ & DapLinkV2Def::DAP_TRANSFER_MATCH_MASK) != 0u);

      if (TS && (MATCH_VALUE || MATCH_MASK))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
        break;
      }

      bool ok = false;
      if (!RNW)
      {
        ok = ProcessWrite(ctx, abort_state, match_mask, req, req_len, req_off, AP, ADDR2B,
                          TS, MATCH_MASK);
      }
      else if (MATCH_VALUE)
      {
        ok = ProcessMatchValue(ctx, transfer_cfg, abort_state, match_mask, req, req_len,
                               req_off, AP, ADDR2B);
      }
      else
      {
        ok = ProcessRead(ctx, abort_state, AP, ADDR2B, TS);
      }
      if (!ok)
      {
        if ((ctx.response_value == DapLinkV2Def::DAP_TRANSFER_WAIT ||
             ctx.response_value == DapLinkV2Def::DAP_TRANSFER_OK) &&
            IsAbortRequested(abort_state))
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
          aborted = true;
        }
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
      const uint8_t PRIOR_FAIL = ctx.response_value;
      const bool ok_tail = CompletePendingApRead(abort_state, ctx);
      if (!ok_tail)
      {
        if (ctx.response_value == DapLinkV2Def::DAP_TRANSFER_WAIT &&
            IsAbortRequested(abort_state))
        {
          ctx.response_value =
              (PRIOR_FAIL != 0u && PRIOR_FAIL != DapLinkV2Def::DAP_TRANSFER_OK)
                  ? PRIOR_FAIL
                  : DapLinkV2Def::DAP_TRANSFER_OK;
        }
      }
      else if (PRIOR_FAIL != 0u && PRIOR_FAIL != DapLinkV2Def::DAP_TRANSFER_OK)
      {
        ctx.response_value = PRIOR_FAIL;
      }
    }

    if (!aborted && !IsAbortRequested(abort_state) &&
        ctx.response_value == DapLinkV2Def::DAP_TRANSFER_OK)
    {
      if (!CheckPostedApWriteIfPending(abort_state, ctx) &&
          ctx.response_value == DapLinkV2Def::DAP_TRANSFER_WAIT &&
          IsAbortRequested(abort_state))
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
      }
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
    const uint8_t DAP_RQ = req[4];

    if ((DAP_RQ & (DapLinkV2Def::DAP_TRANSFER_MATCH_VALUE |
                   DapLinkV2Def::DAP_TRANSFER_MATCH_MASK)) != 0u ||
        DapLinkV2Def::req_need_timestamp(DAP_RQ))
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

    const bool AP = DapLinkV2Def::req_is_ap(DAP_RQ);
    const bool RNW = DapLinkV2Def::req_is_read(DAP_RQ);
    const uint8_t ADDR2B = DapLinkV2Def::req_addr2b(DAP_RQ);

    if (!RNW)
    {
      return ExecuteBlockWrite(abort_state, req, req_len, count, AP, ADDR2B, resp,
                               out_len);
    }
    if (!AP)
    {
      return ExecuteBlockDpRead(abort_state, count, ADDR2B, resp, resp_cap, out_len);
    }
    return ExecuteBlockApRead(abort_state, count, ADDR2B, resp, resp_cap, out_len);
  }

 private:
  struct TransferCtx
  {
    uint8_t* resp;
    uint16_t resp_cap;
    uint16_t resp_off = 3u;
    uint8_t response_count = 0u;
    uint8_t response_value = 0u;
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
    if (swd_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK || !swd_resp.parity_ok)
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
    if (swd_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK || !swd_resp.parity_ok)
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
      return false;
    }
    uint32_t rdata = 0u;
    LibXR::Debug::SwdProtocol::Ack ack = LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
    const ErrorCode EC = DpReadRdbuffFast(abort_state, rdata, ack);
    const uint8_t V = MapSwdAck(ack);
    if (V != DapLinkV2Def::DAP_TRANSFER_OK)
    {
      ctx.response_value = V;
      return false;
    }
    if (EC != ErrorCode::OK)
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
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
    ctx.response_value = MapSwdAck(check_ack);
    if (ctx.response_value != DapLinkV2Def::DAP_TRANSFER_OK)
    {
      return false;
    }
    if (check_ec != ErrorCode::OK)
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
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
    ctx.response_value = MapSwdAck(swd_resp.ack);
    if (ctx.response_value != DapLinkV2Def::DAP_TRANSFER_OK)
    {
      return false;
    }
    if (ec != ErrorCode::OK)
    {
      ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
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
        return false;
      }
      uint32_t rdata = 0u;
      if (ap)
      {
        LibXR::Debug::SwdProtocol::Ack ack = LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
        uint32_t dummy_posted = 0u;
        ErrorCode ec = ApReadPostedFast(abort_state, addr2b, dummy_posted, ack);
        if (IsAbortRequested(abort_state))
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
          return false;
        }
        ctx.response_value = MapSwdAck(ack);
        if (ctx.response_value != DapLinkV2Def::DAP_TRANSFER_OK)
        {
          return false;
        }
        if (ec != ErrorCode::OK)
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
          return false;
        }
        ec = DpReadRdbuffFast(abort_state, rdata, ack);
        if (IsAbortRequested(abort_state))
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
          return false;
        }
        ctx.response_value = MapSwdAck(ack);
        if (ctx.response_value != DapLinkV2Def::DAP_TRANSFER_OK)
        {
          return false;
        }
        if (ec != ErrorCode::OK)
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
          return false;
        }
      }
      else
      {
        LibXR::Debug::SwdProtocol::Response swd_resp = {};
        const auto swd_req = LibXR::Debug::SwdProtocol::MakeDpReadRequest(
            static_cast<LibXR::Debug::SwdProtocol::DpReadReg>(addr2b));
        const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
        if (IsAbortRequested(abort_state))
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
          return false;
        }
        ctx.response_value = MapSwdAck(swd_resp.ack);
        if (ctx.response_value != DapLinkV2Def::DAP_TRANSFER_OK)
        {
          return false;
        }
        if (ec != ErrorCode::OK || !swd_resp.parity_ok)
        {
          ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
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
      ctx.response_value = MapSwdAck(swd_resp.ack);
      if (ctx.response_value != DapLinkV2Def::DAP_TRANSFER_OK)
      {
        return false;
      }
      if (ec != ErrorCode::OK || !swd_resp.parity_ok)
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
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
      ctx.response_value = MapSwdAck(ack);
      if (ctx.response_value != DapLinkV2Def::DAP_TRANSFER_OK)
      {
        return false;
      }
      if (ec != ErrorCode::OK)
      {
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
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
    const uint8_t CUR_V = MapSwdAck(swd_resp.ack);
    // The 2nd AP read shifts out the 1st read's data; a parity error means that
    // buffered value is corrupt, so do not commit it via RDBUFF.
    if (swd_resp.ack == LibXR::Debug::SwdProtocol::Ack::OK && ec == ErrorCode::OK &&
        !swd_resp.parity_ok)
    {
      ctx.pending_read_valid = false;
      ctx.response_value = static_cast<uint8_t>(CUR_V | DapLinkV2Def::DAP_TRANSFER_ERROR);
      return false;
    }
    if (CUR_V != DapLinkV2Def::DAP_TRANSFER_OK || ec != ErrorCode::OK)
    {
      if (CUR_V == DapLinkV2Def::DAP_TRANSFER_WAIT && ec == ErrorCode::OK &&
          IsAbortRequested(abort_state))
      {
        ctx.pending_read_valid = false;
        ctx.response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        return false;
      }
      const uint8_t PRIOR_FAIL = (CUR_V != DapLinkV2Def::DAP_TRANSFER_OK)
                                     ? CUR_V
                                     : DapLinkV2Def::DAP_TRANSFER_ERROR;
      if (!CompletePendingApRead(abort_state, ctx))
      {
        return false;
      }
      ctx.response_value = PRIOR_FAIL;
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
    const uint32_t REQ_NEED =
        static_cast<uint32_t>(req_off) + (static_cast<uint32_t>(count) * 4u);
    if (REQ_NEED > req_len)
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
        xresp = MapSwdAck(swd_resp.ack);
        if (swd_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK)
        {
          if (swd_resp.ack == LibXR::Debug::SwdProtocol::Ack::WAIT &&
              ec == ErrorCode::OK && IsAbortRequested(abort_state))
          {
            xresp = DapLinkV2Def::DAP_TRANSFER_OK;
            aborted = true;
          }
          break;
        }
        if (ec != ErrorCode::OK)
        {
          xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
          break;
        }
        done = static_cast<uint16_t>(i + 1u);
      }
      if (!aborted && IsAbortRequested(abort_state))
      {
        xresp = DapLinkV2Def::DAP_TRANSFER_OK;
        aborted = true;
      }
      if (!aborted && xresp == DapLinkV2Def::DAP_TRANSFER_OK && done != 0u)
      {
        LibXR::Debug::SwdProtocol::Ack check_ack =
            LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
        const ErrorCode check_ec = CheckPostedApWriteFast(abort_state, check_ack);
        if (check_ack == LibXR::Debug::SwdProtocol::Ack::WAIT &&
            check_ec == ErrorCode::OK && IsAbortRequested(abort_state))
        {
          xresp = DapLinkV2Def::DAP_TRANSFER_OK;
        }
        else
        {
          xresp = MapSwdAck(check_ack);
          if (check_ack == LibXR::Debug::SwdProtocol::Ack::OK &&
              check_ec != ErrorCode::OK)
          {
            xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
          }
        }
      }
    }
    else
    {
      auto swd_req = LibXR::Debug::SwdProtocol::MakeDpWriteRequest(
          static_cast<LibXR::Debug::SwdProtocol::DpWriteReg>(addr2b), 0u);
      LibXR::Debug::SwdProtocol::Response swd_resp = {};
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
        xresp = MapSwdAck(swd_resp.ack);
        if (swd_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK)
        {
          if (swd_resp.ack == LibXR::Debug::SwdProtocol::Ack::WAIT &&
              ec == ErrorCode::OK && IsAbortRequested(abort_state))
          {
            xresp = DapLinkV2Def::DAP_TRANSFER_OK;
          }
          break;
        }
        if (ec != ErrorCode::OK)
        {
          xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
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
    const uint32_t RESP_NEED =
        static_cast<uint32_t>(resp_off) + (static_cast<uint32_t>(count) * 4u);
    if (RESP_NEED > resp_cap)
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    const auto swd_req = LibXR::Debug::SwdProtocol::MakeDpReadRequest(
        static_cast<LibXR::Debug::SwdProtocol::DpReadReg>(addr2b));
    LibXR::Debug::SwdProtocol::Response swd_resp = {};
    for (uint32_t i = 0; i < count; ++i)
    {
      if (IsAbortRequested(abort_state))
      {
        xresp = DapLinkV2Def::DAP_TRANSFER_OK;
        break;
      }
      const ErrorCode ec = TransferTxnFast(abort_state, swd_req, swd_resp);
      xresp = MapSwdAck(swd_resp.ack);
      if (swd_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK)
      {
        if (swd_resp.ack == LibXR::Debug::SwdProtocol::Ack::WAIT && ec == ErrorCode::OK &&
            IsAbortRequested(abort_state))
        {
          xresp = DapLinkV2Def::DAP_TRANSFER_OK;
        }
        break;
      }
      if (ec != ErrorCode::OK || !swd_resp.parity_ok)
      {
        xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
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
    const uint32_t RESP_NEED =
        static_cast<uint32_t>(resp_off) + (static_cast<uint32_t>(count) * 4u);
    if (RESP_NEED > resp_cap)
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
    xresp = MapSwdAck(ap_read_resp.ack);
    if (ap_read_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK || ec != ErrorCode::OK ||
        !ap_read_resp.parity_ok)
    {
      if (ap_read_resp.ack == LibXR::Debug::SwdProtocol::Ack::WAIT &&
          ec == ErrorCode::OK && IsAbortRequested(abort_state))
      {
        xresp = DapLinkV2Def::DAP_TRANSFER_OK;
      }
      else if (ap_read_resp.ack == LibXR::Debug::SwdProtocol::Ack::OK)
      {
        xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
      }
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
      const uint8_t CUR = MapSwdAck(ap_read_resp.ack);
      if (ap_read_resp.ack == LibXR::Debug::SwdProtocol::Ack::OK && ec == ErrorCode::OK &&
          !ap_read_resp.parity_ok)
      {
        xresp = static_cast<uint8_t>(CUR | DapLinkV2Def::DAP_TRANSFER_ERROR);
        done = static_cast<uint16_t>(i - 1u);
        StoreU16Le(&resp[1], done);
        resp[3] = xresp;
        out_len = resp_off;
        return ErrorCode::OK;
      }
      if (ap_read_resp.ack != LibXR::Debug::SwdProtocol::Ack::OK || ec != ErrorCode::OK)
      {
        if (ap_read_resp.ack == LibXR::Debug::SwdProtocol::Ack::WAIT &&
            ec == ErrorCode::OK && IsAbortRequested(abort_state))
        {
          StoreU16Le(&resp[1], done);
          resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
          out_len = resp_off;
          return ErrorCode::OK;
        }
        uint32_t rdbuff_data = 0u;
        LibXR::Debug::SwdProtocol::Ack rdbuff_ack =
            LibXR::Debug::SwdProtocol::Ack::PROTOCOL;
        const ErrorCode ec2 = DpReadRdbuffFast(abort_state, rdbuff_data, rdbuff_ack);
        const uint8_t v2 = MapSwdAck(rdbuff_ack);
        if (v2 == DapLinkV2Def::DAP_TRANSFER_OK && ec2 == ErrorCode::OK)
        {
          StoreU32Le(&resp[resp_off], rdbuff_data);
          resp_off = static_cast<uint16_t>(resp_off + 4u);
          done = static_cast<uint16_t>(i);
          xresp = CUR;
          if (ec != ErrorCode::OK)
          {
            xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
          }
        }
        else
        {
          xresp = v2;
          if (ec2 != ErrorCode::OK)
          {
            xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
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
      xresp = CUR;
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
    if (rdbuff_ack == LibXR::Debug::SwdProtocol::Ack::WAIT && ec2 == ErrorCode::OK &&
        IsAbortRequested(abort_state))
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
      out_len = resp_off;
      return ErrorCode::OK;
    }
    const uint8_t v2 = MapSwdAck(rdbuff_ack);
    xresp = v2;
    if (v2 == DapLinkV2Def::DAP_TRANSFER_OK && ec2 == ErrorCode::OK)
    {
      StoreU32Le(&resp[resp_off], rdbuff_data);
      resp_off = static_cast<uint16_t>(resp_off + 4u);
      done = count;
    }
    else if (ec2 != ErrorCode::OK)
    {
      xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
    }

    StoreU16Le(&resp[1], done);
    resp[3] = xresp;
    out_len = resp_off;
    return ErrorCode::OK;
  }

  SwdPort& swd_;
};

}  // namespace LibXR::USB::Detail
