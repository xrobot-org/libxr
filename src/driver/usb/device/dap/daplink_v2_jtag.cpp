#include "daplink_v2_jtag.hpp"

#include "debug/swd_protocol.hpp"
#include "libxr_mem.hpp"
#include "timebase.hpp"

namespace LibXR::USB::Detail
{
namespace
{

bool IsAbortRequested(const std::atomic<uint32_t>& abort_state)
{
  return (abort_state.load(std::memory_order_acquire) &
          DapLinkV2Def::DAP_EXEC_ABORT_BIT) != 0u;
}

constexpr uint8_t MapJtagAckToDapResp(LibXR::Debug::JtagProtocol::Ack ack)
{
  switch (ack)
  {
    case LibXR::Debug::JtagProtocol::Ack::OK:
      return 1u;
    case LibXR::Debug::JtagProtocol::Ack::WAIT:
      return 2u;
    case LibXR::Debug::JtagProtocol::Ack::FAULT:
      return 4u;
    case LibXR::Debug::JtagProtocol::Ack::NO_ACK:
    case LibXR::Debug::JtagProtocol::Ack::PROTOCOL:
    default:
      return 7u;
  }
}

bool EvalJtagOutcome(const std::atomic<uint32_t>& abort_state,
                     LibXR::Debug::JtagProtocol::Ack ack, ErrorCode ec, uint8_t& out_resp,
                     bool& out_aborted)
{
  if (ack == LibXR::Debug::JtagProtocol::Ack::WAIT && ec == ErrorCode::OK &&
      IsAbortRequested(abort_state))
  {
    out_resp = DapLinkV2Def::DAP_TRANSFER_OK;
    out_aborted = true;
    return false;
  }
  out_aborted = false;
  out_resp = MapJtagAckToDapResp(ack);
  if (out_resp == 0u || ack != LibXR::Debug::JtagProtocol::Ack::OK)
  {
    if (ec != ErrorCode::OK)
    {
      out_resp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
    }
    return false;
  }
  if (ec != ErrorCode::OK)
  {
    out_resp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
    return false;
  }
  return true;
}

struct JtagTxnEnv
{
  LibXR::Debug::Jtag& jtag;
  LibXR::Debug::JtagDp& dp;
  const DapLinkV2Def::TransferConfig& cfg;
  const std::atomic<uint32_t>& abort_flag;

  void IdleAfterAttempt() const
  {
    if (cfg.idle_cycles != 0u)
    {
      jtag.IdleClocks(cfg.idle_cycles);
    }
  }

  ErrorCode TransferRetry(const LibXR::Debug::JtagProtocol::Request& req,
                          LibXR::Debug::JtagProtocol::Response& resp,
                          LibXR::Debug::JtagProtocol::Ack& ack) const
  {
    if (IsAbortRequested(abort_flag))
    {
      ack = LibXR::Debug::JtagProtocol::Ack::WAIT;
      return ErrorCode::OK;
    }
    ErrorCode ec = ErrorCode::OK;
    uint32_t retry = cfg.retry_count;
    while (true)
    {
      ec = dp.Transfer(req, resp);
      ack = resp.ack;
      IdleAfterAttempt();
      if (ec != ErrorCode::OK || ack != LibXR::Debug::JtagProtocol::Ack::WAIT ||
          retry == 0u || IsAbortRequested(abort_flag))
      {
        return ec;
      }
      --retry;
    }
  }

  ErrorCode ReadWithStage2Retry(const LibXR::Debug::JtagProtocol::Request& stage1_req,
                                bool is_dp0, uint32_t& val,
                                LibXR::Debug::JtagProtocol::Ack& ack) const
  {
    LibXR::Debug::JtagProtocol::Response resp{};
    ErrorCode ec = TransferRetry(stage1_req, resp, ack);
    if (ec != ErrorCode::OK || ack != LibXR::Debug::JtagProtocol::Ack::OK)
    {
      return ec;
    }

    const auto rdbuff_req = LibXR::Debug::JtagProtocol::MakeDpRequest(true, 3u, 0u);
    ec = TransferRetry(rdbuff_req, resp, ack);
    if (ec != ErrorCode::OK)
    {
      return ec;
    }

    val = resp.rdata;
    if (is_dp0 && ack == LibXR::Debug::JtagProtocol::Ack::OK && val == 0u &&
        !IsAbortRequested(abort_flag))
    {
      uint32_t idcode = 0u;
      if (dp.ReadIdCode(idcode) == ErrorCode::OK && idcode != 0u &&
          idcode != 0xFFFF'FFFFu)
      {
        val = idcode;
      }
    }
    return ErrorCode::OK;
  }

  ErrorCode DpReadRetry(uint8_t addr2b, uint32_t& val,
                        LibXR::Debug::JtagProtocol::Ack& ack) const
  {
    return ReadWithStage2Retry(
        LibXR::Debug::JtagProtocol::MakeDpRequest(true, addr2b, 0u),
        (addr2b & 0x03u) == 0u, val, ack);
  }

  ErrorCode DpWriteRetry(uint8_t addr2b, uint32_t val,
                         LibXR::Debug::JtagProtocol::Ack& ack) const
  {
    if (IsAbortRequested(abort_flag))
    {
      ack = LibXR::Debug::JtagProtocol::Ack::WAIT;
      return ErrorCode::OK;
    }
    uint32_t retry = cfg.retry_count;
    while (true)
    {
      const ErrorCode ec = dp.DpWriteTxn(addr2b, val, ack);
      IdleAfterAttempt();
      if (ack != LibXR::Debug::JtagProtocol::Ack::WAIT || retry == 0u ||
          IsAbortRequested(abort_flag))
      {
        return ec;
      }
      --retry;
    }
  }

  ErrorCode ApReadRetry(uint8_t addr2b, uint32_t& val,
                        LibXR::Debug::JtagProtocol::Ack& ack) const
  {
    return ReadWithStage2Retry(
        LibXR::Debug::JtagProtocol::MakeApRequest(true, addr2b, 0u), false, val, ack);
  }

  ErrorCode ApWriteRetry(uint8_t addr2b, uint32_t val,
                         LibXR::Debug::JtagProtocol::Ack& ack) const
  {
    if (IsAbortRequested(abort_flag))
    {
      ack = LibXR::Debug::JtagProtocol::Ack::WAIT;
      return ErrorCode::OK;
    }
    uint32_t retry = cfg.retry_count;
    while (true)
    {
      const ErrorCode ec = dp.ApWriteTxn(addr2b, val, ack);
      IdleAfterAttempt();
      if (ack != LibXR::Debug::JtagProtocol::Ack::WAIT || retry == 0u ||
          IsAbortRequested(abort_flag))
      {
        return ec;
      }
      --retry;
    }
  }

  ErrorCode CheckPostedApWrite(LibXR::Debug::JtagProtocol::Ack& ack) const
  {
    uint32_t ctrl_stat = 0u;
    return DpReadRetry(
        static_cast<uint8_t>(LibXR::Debug::SwdProtocol::DpReadReg::CTRL_STAT), ctrl_stat,
        ack);
  }
};

struct JtagTransferCtx
{
  uint8_t* resp;
  uint16_t resp_cap;
  uint16_t resp_off = 3u;
  uint8_t response_count = 0u;
  uint8_t response_value = 0u;
  bool aborted = false;
  bool pending_ap_write = false;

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

  bool CheckPostedApWriteIfPending(const JtagTxnEnv& env)
  {
    if (!pending_ap_write)
    {
      return true;
    }
    LibXR::Debug::JtagProtocol::Ack ack = LibXR::Debug::JtagProtocol::Ack::PROTOCOL;
    const ErrorCode ec = env.CheckPostedApWrite(ack);
    if (!EvalJtagOutcome(env.abort_flag, ack, ec, response_value, aborted))
    {
      return false;
    }
    pending_ap_write = false;
    return true;
  }

  bool ProcessWrite(const JtagTxnEnv& env, uint32_t& match_mask, const uint8_t* req,
                    uint16_t req_len, uint16_t& req_off, bool ap, uint8_t addr2b, bool ts,
                    bool match_mask_op)
  {
    if (req_off + 4u > req_len)
    {
      response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    const uint32_t wdata = LoadU32Le(&req[req_off]);
    req_off = static_cast<uint16_t>(req_off + 4u);

    if (match_mask_op)
    {
      match_mask = wdata;
      response_value = DapLinkV2Def::DAP_TRANSFER_OK;
      ++response_count;
      return true;
    }

    LibXR::Debug::JtagProtocol::Ack ack = LibXR::Debug::JtagProtocol::Ack::PROTOCOL;
    const ErrorCode ec =
        ap ? env.ApWriteRetry(addr2b, wdata, ack) : env.DpWriteRetry(addr2b, wdata, ack);
    if (!EvalJtagOutcome(env.abort_flag, ack, ec, response_value, aborted))
    {
      return false;
    }
    if (ts && !PushU32(static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds())))
    {
      response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    ++response_count;
    if (ap)
    {
      pending_ap_write = true;
    }
    return true;
  }

  bool ProcessMatchValue(const JtagTxnEnv& env, uint32_t match_mask, const uint8_t* req,
                         uint16_t req_len, uint16_t& req_off, bool ap, uint8_t addr2b)
  {
    if (!CheckPostedApWriteIfPending(env))
    {
      return false;
    }
    if (req_off + 4u > req_len)
    {
      response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    const uint32_t match_val = LoadU32Le(&req[req_off]);
    req_off = static_cast<uint16_t>(req_off + 4u);

    uint32_t retry = env.cfg.match_retry;
    bool matched = false;
    while (true)
    {
      if (IsAbortRequested(env.abort_flag))
      {
        response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        aborted = true;
        return false;
      }
      LibXR::Debug::JtagProtocol::Ack ack = LibXR::Debug::JtagProtocol::Ack::PROTOCOL;
      uint32_t rdata = 0u;
      const ErrorCode ec =
          ap ? env.ApReadRetry(addr2b, rdata, ack) : env.DpReadRetry(addr2b, rdata, ack);
      if (!EvalJtagOutcome(env.abort_flag, ack, ec, response_value, aborted))
      {
        return false;
      }
      if ((rdata & match_mask) == (match_val & match_mask))
      {
        matched = true;
        break;
      }
      if (IsAbortRequested(env.abort_flag))
      {
        response_value = DapLinkV2Def::DAP_TRANSFER_OK;
        aborted = true;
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
      response_value = static_cast<uint8_t>(DapLinkV2Def::DAP_TRANSFER_OK |
                                            DapLinkV2Def::DAP_TRANSFER_MISMATCH);
      return false;
    }
    ++response_count;
    return true;
  }

  bool ProcessRead(const JtagTxnEnv& env, bool ap, uint8_t addr2b, bool ts)
  {
    if (!CheckPostedApWriteIfPending(env))
    {
      return false;
    }
    LibXR::Debug::JtagProtocol::Ack ack = LibXR::Debug::JtagProtocol::Ack::PROTOCOL;
    uint32_t rdata = 0u;
    const ErrorCode ec =
        ap ? env.ApReadRetry(addr2b, rdata, ack) : env.DpReadRetry(addr2b, rdata, ack);
    if (!EvalJtagOutcome(env.abort_flag, ack, ec, response_value, aborted))
    {
      return false;
    }
    if (!EnsureSpace(static_cast<uint16_t>(ts ? 8u : 4u)) || !EmitReadWithTs(ts, rdata))
    {
      response_value = DapLinkV2Def::DAP_TRANSFER_ERROR;
      return false;
    }
    response_value = DapLinkV2Def::DAP_TRANSFER_OK;
    return true;
  }
};

}  // namespace

void DapLinkV2Jtag::SetJtag(LibXR::Debug::Jtag* jtag, uint32_t clock_hz)
{
  jtag_ = jtag;
  jtag_chain_.ir_length = jtag_ir_len_;
  ResetChainState();
  if (jtag_ != nullptr)
  {
    (void)jtag_->SetClockHz(clock_hz);
  }
}

void DapLinkV2Jtag::ResetChainState()
{
  jtag_chain_.ir_length = jtag_ir_len_;
  jtag_chain_.count = 0u;
  jtag_chain_.index = 0u;
  jtag_chain_.ir_before_bits_len = 0u;
  jtag_chain_.ir_after_bits_len = 0u;
  jtag_chain_.dr_before_bits_len = 0u;
  jtag_chain_.dr_after_bits_len = 0u;
  Memory::FastSet(jtag_ir_len_, 0, sizeof(jtag_ir_len_));
}

void DapLinkV2Jtag::Close()
{
  if (jtag_ != nullptr)
  {
    jtag_->Close();
  }
}

void DapLinkV2Jtag::SetClockHz(uint32_t hz)
{
  if (jtag_ != nullptr)
  {
    (void)jtag_->SetClockHz(hz);
  }
}

void DapLinkV2Jtag::ResetTap()
{
  if (jtag_ != nullptr)
  {
    (void)jtag_->ResetTap();
  }
}

ErrorCode DapLinkV2Jtag::RunSwjSequence(uint32_t bit_count, const uint8_t* data)
{
  uint32_t bit_idx = 0u;
  while (bit_idx < bit_count)
  {
    const bool tms_bit = (((data[bit_idx / 8u] >> (bit_idx & 7u)) & 0x01u) != 0u);
    uint32_t run = 1u;
    while ((bit_idx + run) < bit_count)
    {
      const uint32_t next_i = bit_idx + run;
      const bool next_bit = (((data[next_i / 8u] >> (next_i & 7u)) & 0x01u) != 0u);
      if (next_bit != tms_bit)
      {
        break;
      }
      ++run;
    }
    const ErrorCode ec = jtag_->Sequence(run, tms_bit, nullptr, nullptr);
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
    bit_idx += run;
  }
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Jtag::HandleSequence(const uint8_t* req, uint16_t req_len,
                                        uint8_t* resp, uint16_t resp_cap,
                                        uint16_t& out_len)
{
  if (!req || !resp || resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::ARG_ERR;
  }

  resp[0] = DapToU8(DapLinkV2Def::CommandId::JTAG_SEQUENCE);
  resp[1] = DAP_OK_STATUS;
  out_len = 2u;

  if (jtag_ == nullptr)
  {
    resp[1] = DAP_ERROR_STATUS;
    return ErrorCode::OK;
  }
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

    const bool tms = ((info & Debug::JtagProtocol::JTAG_SEQUENCE_TMS) != 0u);
    const bool capture = ((info & Debug::JtagProtocol::JTAG_SEQUENCE_TDO) != 0u);
    const uint16_t bytes = static_cast<uint16_t>((cycles + 7u) / 8u);

    if (req_off + bytes > req_len)
    {
      resp[1] = DAP_ERROR_STATUS;
      out_len = 2u;
      return ErrorCode::ARG_ERR;
    }
    if (capture && (resp_off + bytes > resp_cap))
    {
      resp[1] = DAP_ERROR_STATUS;
      out_len = 2u;
      return ErrorCode::NOT_FOUND;
    }

    const uint8_t* data = &req[req_off];
    uint8_t* out = capture ? &resp[resp_off] : nullptr;
    if (capture)
    {
      Memory::FastSet(out, 0, bytes);
    }

    const ErrorCode ec = jtag_->Sequence(cycles, tms, data, out);
    if (ec != ErrorCode::OK)
    {
      resp[1] = DAP_ERROR_STATUS;
      out_len = 2u;
      return ErrorCode::OK;
    }

    req_off = static_cast<uint16_t>(req_off + bytes);
    if (capture)
    {
      resp_off = static_cast<uint16_t>(resp_off + bytes);
    }
  }

  out_len = resp_off;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Jtag::HandleConfigure(const uint8_t* req, uint16_t req_len,
                                         uint8_t* resp, uint16_t resp_cap,
                                         uint16_t& out_len)
{
  if (!req || !resp || resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::ARG_ERR;
  }

  resp[0] = DapToU8(DapLinkV2Def::CommandId::JTAG_CONFIGURE);
  resp[1] = DAP_OK_STATUS;
  out_len = 2u;

  if (jtag_ == nullptr)
  {
    resp[1] = DAP_ERROR_STATUS;
    return ErrorCode::OK;
  }
  if (req_len < 2u)
  {
    resp[1] = DAP_ERROR_STATUS;
    return ErrorCode::ARG_ERR;
  }

  const uint8_t count = req[1];
  if (count > MAX_DEVICES || req_len < static_cast<uint16_t>(2u + count))
  {
    resp[1] = DAP_ERROR_STATUS;
    return ErrorCode::ARG_ERR;
  }

  uint32_t total_ir_bits = 0u;
  for (uint32_t i = 0; i < count; ++i)
  {
    const uint8_t ir_len = req[static_cast<uint16_t>(2u + i)];
    if (ir_len < 1u || ir_len > 32u)
    {
      resp[1] = DAP_ERROR_STATUS;
      return ErrorCode::OK;
    }
    total_ir_bits += ir_len;
  }
  if (total_ir_bits > Debug::JtagDp::MAX_BITS)
  {
    resp[1] = DAP_ERROR_STATUS;
    return ErrorCode::OK;
  }

  Memory::FastSet(jtag_ir_len_, 0, sizeof(jtag_ir_len_));
  for (uint32_t i = 0; i < count; ++i)
  {
    jtag_ir_len_[i] = req[static_cast<uint16_t>(2u + i)];
  }

  jtag_chain_.count = count;
  if (jtag_chain_.index >= jtag_chain_.count)
  {
    jtag_chain_.index = 0u;
  }
  jtag_chain_.ir_before_bits_len = 0u;
  jtag_chain_.ir_after_bits_len = 0u;
  jtag_chain_.dr_before_bits_len = 0u;
  jtag_chain_.dr_after_bits_len = 0u;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Jtag::HandleIdCode(DapLinkV2Def::DebugPort debug_port,
                                      const uint8_t* req, uint16_t req_len, uint8_t* resp,
                                      uint16_t resp_cap, uint16_t& out_len)
{
  if (!req || !resp || resp_cap < 6u)
  {
    out_len = 0u;
    return ErrorCode::ARG_ERR;
  }

  resp[0] = DapToU8(DapLinkV2Def::CommandId::JTAG_IDCODE);
  resp[1] = DAP_ERROR_STATUS;
  out_len = 2u;

  if (jtag_ == nullptr || debug_port != DapLinkV2Def::DebugPort::JTAG)
  {
    return ErrorCode::OK;
  }
  if (req_len < 2u)
  {
    return ErrorCode::ARG_ERR;
  }

  const uint8_t index = req[1];
  if (index >= jtag_chain_.count)
  {
    return ErrorCode::OK;
  }

  jtag_chain_.index = index;
  Debug::JtagProtocol::UpdateChainCache(jtag_chain_);

  Debug::JtagDp dp(*jtag_, &jtag_chain_);
  uint32_t idcode = 0u;
  ErrorCode ec = dp.ReadIdCode(idcode);
  if (ec == ErrorCode::OK &&
      (idcode == 0u || idcode == 0xFFFF'FFFFu || ((idcode & 0x1u) == 0u)) &&
      jtag_ir_len_[index] != 4u)
  {
    uint32_t fallback_idcode = 0u;
    ec = dp.ReadIdCodeWithIr(0x01u, fallback_idcode);
    if (ec != ErrorCode::OK)
    {
      return ec;
    }
    if (fallback_idcode != 0u && fallback_idcode != 0xFFFF'FFFFu &&
        ((fallback_idcode & 0x1u) != 0u))
    {
      idcode = fallback_idcode;
    }
  }
  if (ec != ErrorCode::OK)
  {
    return ec;
  }

  resp[1] = DAP_OK_STATUS;
  StoreU32Le(&resp[2], idcode);
  out_len = 6u;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Jtag::HandleWriteAbort(const std::atomic<uint32_t>& abort_state,
                                          const uint8_t* req, uint16_t req_len,
                                          uint8_t* resp, uint16_t resp_cap,
                                          uint16_t& out_len)
{
  if (!req || !resp || resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::ARG_ERR;
  }

  resp[0] = DapToU8(DapLinkV2Def::CommandId::WRITE_ABORT);
  resp[1] = DAP_ERROR_STATUS;
  out_len = 2u;

  if (req_len < 6u || jtag_ == nullptr || jtag_chain_.count == 0u)
  {
    return ErrorCode::ARG_ERR;
  }

  const uint8_t tap_index = req[1];
  if (tap_index >= jtag_chain_.count)
  {
    return ErrorCode::OK;
  }

  jtag_chain_.index = tap_index;
  Debug::JtagProtocol::UpdateChainCache(jtag_chain_);

  if (IsAbortRequested(abort_state))
  {
    return ErrorCode::OK;
  }

  Debug::JtagDp dp(*jtag_, &jtag_chain_);
  Debug::JtagProtocol::Ack ack = Debug::JtagProtocol::Ack::PROTOCOL;
  const ErrorCode ec = dp.WriteAbort(LoadU32Le(&req[2]), ack);
  if (ec == ErrorCode::OK && ack == Debug::JtagProtocol::Ack::OK)
  {
    resp[1] = DAP_OK_STATUS;
  }
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Jtag::HandleTransfer(const DapLinkV2Def::TransferConfig& transfer_cfg,
                                        const std::atomic<uint32_t>& abort_state,
                                        uint32_t& match_mask, const uint8_t* req,
                                        uint16_t req_len, uint8_t* resp,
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

  if (req_len < 3u || jtag_ == nullptr || jtag_chain_.count == 0u)
  {
    resp[2] = DapLinkV2Def::DAP_TRANSFER_ERROR;
    out_len = 3u;
    return ErrorCode::OK;
  }

  const uint8_t tap_index = req[1];
  if (tap_index >= jtag_chain_.count)
  {
    resp[2] = DapLinkV2Def::DAP_TRANSFER_ERROR;
    out_len = 3u;
    return ErrorCode::OK;
  }

  jtag_chain_.index = tap_index;
  Debug::JtagProtocol::UpdateChainCache(jtag_chain_);
  Debug::JtagDp dp(*jtag_, &jtag_chain_);

  JtagTxnEnv env{*jtag_, dp, transfer_cfg, abort_state};
  JtagTransferCtx ctx{resp, resp_cap};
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
      ok = ctx.ProcessWrite(env, match_mask, req, req_len, req_off, ap, addr2b, ts,
                            is_match_mask);
    }
    else if (is_match_value)
    {
      ok = ctx.ProcessMatchValue(env, match_mask, req, req_len, req_off, ap, addr2b);
    }
    else
    {
      ok = ctx.ProcessRead(env, ap, addr2b, ts);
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

  const bool check_tail =
      !aborted && !IsAbortRequested(abort_state) &&
      (ctx.response_value == DapLinkV2Def::DAP_TRANSFER_OK ||
       ctx.response_value == static_cast<uint8_t>(DapLinkV2Def::DAP_TRANSFER_OK |
                                                  DapLinkV2Def::DAP_TRANSFER_MISMATCH));
  if (ctx.pending_ap_write && check_tail)
  {
    const uint8_t prior_response = ctx.response_value;
    if (ctx.CheckPostedApWriteIfPending(env) || ctx.aborted)
    {
      ctx.response_value = prior_response;
    }
  }

  resp[1] = ctx.response_count;
  resp[2] = ctx.response_value;
  out_len = ctx.resp_off;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Jtag::HandleTransferBlock(
    const DapLinkV2Def::TransferConfig& transfer_cfg,
    const std::atomic<uint32_t>& abort_state, const uint8_t* req, uint16_t req_len,
    uint8_t* resp, uint16_t resp_cap, uint16_t& out_len)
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

  if (req_len < 5u || jtag_ == nullptr || jtag_chain_.count == 0u)
  {
    resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
    return ErrorCode::OK;
  }

  const uint8_t tap_index = req[1];
  if (tap_index >= jtag_chain_.count)
  {
    resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
    return ErrorCode::OK;
  }

  jtag_chain_.index = tap_index;
  Debug::JtagProtocol::UpdateChainCache(jtag_chain_);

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

  Debug::JtagDp dp(*jtag_, &jtag_chain_);
  JtagTxnEnv env{*jtag_, dp, transfer_cfg, abort_state};

  const bool ap = DapLinkV2Def::ReqIsAp(dap_rq);
  const bool rnw = DapLinkV2Def::ReqIsRead(dap_rq);
  const uint8_t addr2b = DapLinkV2Def::ReqAddr2b(dap_rq);

  uint16_t done = 0u;
  uint8_t xresp = 0u;
  uint16_t req_off = 5u;
  uint16_t resp_off = 4u;

  if (!rnw)
  {
    bool aborted = false;
    for (uint32_t i = 0; i < count; ++i)
    {
      if (IsAbortRequested(abort_state))
      {
        xresp = DapLinkV2Def::DAP_TRANSFER_OK;
        aborted = true;
        break;
      }
      if (req_off + 4u > req_len)
      {
        xresp |= DapLinkV2Def::DAP_TRANSFER_ERROR;
        break;
      }
      const uint32_t wdata = LoadU32Le(&req[req_off]);
      req_off = static_cast<uint16_t>(req_off + 4u);

      Debug::JtagProtocol::Ack ack = Debug::JtagProtocol::Ack::PROTOCOL;
      const ErrorCode ec = ap ? env.ApWriteRetry(addr2b, wdata, ack)
                              : env.DpWriteRetry(addr2b, wdata, ack);
      if (!EvalJtagOutcome(abort_state, ack, ec, xresp, aborted))
      {
        break;
      }
      done = static_cast<uint16_t>(i + 1u);
    }

    if (!aborted && IsAbortRequested(abort_state))
    {
      aborted = true;
    }
    if (!aborted && ap && xresp == DapLinkV2Def::DAP_TRANSFER_OK && done > 0u)
    {
      Debug::JtagProtocol::Ack ack = Debug::JtagProtocol::Ack::PROTOCOL;
      const ErrorCode ec = env.CheckPostedApWrite(ack);
      bool tail_aborted = false;
      (void)EvalJtagOutcome(abort_state, ack, ec, xresp, tail_aborted);
    }

    StoreU16Le(&resp[1], done);
    resp[3] = xresp;
    out_len = resp_off;
    return ErrorCode::OK;
  }

  // 读操作先做整包响应容量预检（与 SWD 一致）：容量不足时零目标副作用返回 0x08。
  // Upfront response-capacity check for reads (matches SWD): return 0x08 with zero
  // target side effects when the buffer cannot hold the full block.
  const uint32_t resp_need =
      static_cast<uint32_t>(resp_off) + (static_cast<uint32_t>(count) * 4u);
  if (resp_need > resp_cap)
  {
    StoreU16Le(&resp[1], 0u);
    resp[3] = DapLinkV2Def::DAP_TRANSFER_ERROR;
    out_len = resp_off;
    return ErrorCode::OK;
  }

  if (ap)
  {
    if (IsAbortRequested(abort_state))
    {
      StoreU16Le(&resp[1], 0u);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    // 管线化 AP 块读：先发 1 次预取 APACC（丢弃旧数据），再连续发 count-1 次
    // APACC（零 IR 切换），最后发 1 次 DPACC RDBUFF 取回末字。
    // 取消契约：done 为已交付字数；若在已接受的 APACC 后取消，目标可能多完成 1 次
    // posted 读，此处不无条件追加 RDBUFF 以保证及时取消，后续由主机重新同步 TAR。
    // Pipeline AP block reads: 1 prime APACC shift (discards stale data),
    // count-1 back-to-back APACC shifts (0 IR switches), and 1 trailing DPACC RDBUFF.
    // Abort contract: done counts delivered words; aborting after an accepted APACC may
    // leave one posted read on the target (no unconditional trailing RDBUFF so abort
    // stays timely; host re-syncs TAR/RDBUFF afterwards).
    const auto ap_read_req = LibXR::Debug::JtagProtocol::MakeApRequest(true, addr2b, 0u);
    LibXR::Debug::JtagProtocol::Response jresp{};
    LibXR::Debug::JtagProtocol::Ack ack = LibXR::Debug::JtagProtocol::Ack::PROTOCOL;
    bool read_aborted = false;
    ErrorCode ec = env.TransferRetry(ap_read_req, jresp, ack);
    if (!EvalJtagOutcome(abort_state, ack, ec, xresp, read_aborted))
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
      ec = env.TransferRetry(ap_read_req, jresp, ack);
      if (!EvalJtagOutcome(abort_state, ack, ec, xresp, read_aborted))
      {
        StoreU16Le(&resp[1], done);
        resp[3] = xresp;
        out_len = resp_off;
        return ErrorCode::OK;
      }
      StoreU32Le(&resp[resp_off], jresp.rdata);
      resp_off = static_cast<uint16_t>(resp_off + 4u);
      done = static_cast<uint16_t>(i);
    }

    if (IsAbortRequested(abort_state))
    {
      StoreU16Le(&resp[1], done);
      resp[3] = DapLinkV2Def::DAP_TRANSFER_OK;
      out_len = resp_off;
      return ErrorCode::OK;
    }

    ec = env.TransferRetry(LibXR::Debug::JtagProtocol::MakeDpRequest(true, 3u, 0u), jresp,
                           ack);
    if (EvalJtagOutcome(abort_state, ack, ec, xresp, read_aborted))
    {
      StoreU32Le(&resp[resp_off], jresp.rdata);
      resp_off = static_cast<uint16_t>(resp_off + 4u);
      done = count;
    }

    StoreU16Le(&resp[1], done);
    resp[3] = xresp;
    out_len = resp_off;
    return ErrorCode::OK;
  }

  bool read_aborted = false;
  for (uint32_t i = 0; i < count; ++i)
  {
    if (IsAbortRequested(abort_state))
    {
      xresp = DapLinkV2Def::DAP_TRANSFER_OK;
      break;
    }
    Debug::JtagProtocol::Ack ack = Debug::JtagProtocol::Ack::PROTOCOL;
    uint32_t rdata = 0u;
    const ErrorCode ec = env.DpReadRetry(addr2b, rdata, ack);
    if (!EvalJtagOutcome(abort_state, ack, ec, xresp, read_aborted))
    {
      break;
    }
    StoreU32Le(&resp[resp_off], rdata);
    resp_off = static_cast<uint16_t>(resp_off + 4u);
    done = static_cast<uint16_t>(i + 1u);
  }

  StoreU16Le(&resp[1], done);
  resp[3] = xresp;
  out_len = resp_off;
  return ErrorCode::OK;
}

}  // namespace LibXR::USB::Detail
