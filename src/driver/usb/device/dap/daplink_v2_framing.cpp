#include "daplink_v2_framing.hpp"

#include <algorithm>
#include <cstring>

#include "libxr_mem.hpp"
#include "timebase.hpp"

namespace LibXR::USB::Detail
{

bool DapLinkV2Framing::IsScannableCommand(uint8_t id) const
{
  if (IsVendorDapCommand(id))
  {
    return command_length_hook_ != nullptr;
  }
  switch (id)
  {
    case DapToU8(DapLinkV2Def::CommandId::INFO):
    case DapToU8(DapLinkV2Def::CommandId::HOST_STATUS):
    case DapToU8(DapLinkV2Def::CommandId::CONNECT):
    case DapToU8(DapLinkV2Def::CommandId::DISCONNECT):
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER_CONFIGURE):
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER_ABORT):
    case DapToU8(DapLinkV2Def::CommandId::WRITE_ABORT):
    case DapToU8(DapLinkV2Def::CommandId::DELAY):
    case DapToU8(DapLinkV2Def::CommandId::RESET_TARGET):
    case DapToU8(DapLinkV2Def::CommandId::SWJ_PINS):
    case DapToU8(DapLinkV2Def::CommandId::SWJ_CLOCK):
    case DapToU8(DapLinkV2Def::CommandId::SWD_CONFIGURE):
    case DapToU8(DapLinkV2Def::CommandId::JTAG_SEQUENCE):
    case DapToU8(DapLinkV2Def::CommandId::JTAG_CONFIGURE):
    case DapToU8(DapLinkV2Def::CommandId::JTAG_IDCODE):
    case DapToU8(DapLinkV2Def::CommandId::SWJ_SEQUENCE):
    case DapToU8(DapLinkV2Def::CommandId::SWD_SEQUENCE):
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER):
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER_BLOCK):
      return true;
    default:
      return false;
  }
}

bool DapLinkV2Framing::ParseQueuedCommandLength(const uint8_t* req, uint16_t avail,
                                                uint16_t& cmd_len) const
{
  cmd_len = 0u;
  if (!req || avail < 1u)
  {
    return false;
  }

  const uint8_t CMD = req[0];
  switch (CMD)
  {
    case DapToU8(DapLinkV2Def::CommandId::INFO):
    case DapToU8(DapLinkV2Def::CommandId::CONNECT):
    case DapToU8(DapLinkV2Def::CommandId::SWD_CONFIGURE):
    case DapToU8(DapLinkV2Def::CommandId::JTAG_IDCODE):
      cmd_len = 2u;
      return avail >= cmd_len;
    case DapToU8(DapLinkV2Def::CommandId::HOST_STATUS):
    case DapToU8(DapLinkV2Def::CommandId::DELAY):
      cmd_len = 3u;
      return avail >= cmd_len;
    case DapToU8(DapLinkV2Def::CommandId::DISCONNECT):
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER_ABORT):
    case DapToU8(DapLinkV2Def::CommandId::RESET_TARGET):
      cmd_len = 1u;
      return avail >= cmd_len;
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER_CONFIGURE):
    case DapToU8(DapLinkV2Def::CommandId::WRITE_ABORT):
      cmd_len = 6u;
      return avail >= cmd_len;
    case DapToU8(DapLinkV2Def::CommandId::SWJ_PINS):
      cmd_len = 7u;
      return avail >= cmd_len;
    case DapToU8(DapLinkV2Def::CommandId::SWJ_CLOCK):
      cmd_len = 5u;
      return avail >= cmd_len;
    case DapToU8(DapLinkV2Def::CommandId::SWJ_SEQUENCE):
    {
      if (avail < 2u)
      {
        return false;
      }
      const uint32_t BIT_COUNT = (req[1] == 0u) ? 256u : static_cast<uint32_t>(req[1]);
      const uint32_t BYTE_COUNT = (BIT_COUNT + 7u) / 8u;
      const uint32_t NEED = 2u + BYTE_COUNT;
      if (NEED > avail)
      {
        return false;
      }
      cmd_len = static_cast<uint16_t>(NEED);
      return true;
    }
    case DapToU8(DapLinkV2Def::CommandId::SWD_SEQUENCE):
    {
      if (avail < 2u)
      {
        return false;
      }
      const uint8_t SEQ_CNT = req[1];
      uint32_t off = 2u;
      for (uint32_t i = 0u; i < SEQ_CNT; ++i)
      {
        if (off >= avail)
        {
          return false;
        }
        const uint8_t INFO = req[off++];
        uint32_t cycles = static_cast<uint32_t>(INFO & 0x3Fu);
        if (cycles == 0u)
        {
          cycles = 64u;
        }
        const bool MODE_IN = ((INFO & 0x80u) != 0u);
        const uint32_t BYTES = (cycles + 7u) / 8u;
        if (!MODE_IN)
        {
          if (off + BYTES > avail)
          {
            return false;
          }
          off += BYTES;
        }
      }
      cmd_len = static_cast<uint16_t>(off);
      return true;
    }
    case DapToU8(DapLinkV2Def::CommandId::JTAG_CONFIGURE):
    {
      if (avail < 2u)
      {
        return false;
      }
      const uint32_t NEED = 2u + static_cast<uint32_t>(req[1]);
      if (NEED > avail)
      {
        return false;
      }
      cmd_len = static_cast<uint16_t>(NEED);
      return true;
    }
    case DapToU8(DapLinkV2Def::CommandId::JTAG_SEQUENCE):
    {
      if (avail < 2u)
      {
        return false;
      }
      const uint8_t SEQ_CNT = req[1];
      uint32_t off = 2u;
      for (uint32_t i = 0u; i < SEQ_CNT; ++i)
      {
        if (off >= avail)
        {
          return false;
        }
        const uint8_t INFO = req[off++];
        uint32_t cycles = static_cast<uint32_t>(INFO & 0x3Fu);
        if (cycles == 0u)
        {
          cycles = 64u;
        }
        const uint32_t BYTES = (cycles + 7u) / 8u;
        if (off + BYTES > avail)
        {
          return false;
        }
        off += BYTES;
      }
      cmd_len = static_cast<uint16_t>(off);
      return true;
    }
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER):
    {
      if (avail < 3u)
      {
        return false;
      }
      const uint8_t COUNT = req[2];
      uint32_t off = 3u;
      for (uint32_t i = 0u; i < COUNT; ++i)
      {
        if (off >= avail)
        {
          return false;
        }
        const uint8_t RQ = req[off++];
        const bool RNW = DapLinkV2Def::req_is_read(RQ);
        const bool MATCH_VALUE = ((RQ & DapLinkV2Def::DAP_TRANSFER_MATCH_VALUE) != 0u);
        if (!RNW || MATCH_VALUE)
        {
          if (off + 4u > avail)
          {
            return false;
          }
          off += 4u;
        }
      }
      cmd_len = static_cast<uint16_t>(off);
      return true;
    }
    case DapToU8(DapLinkV2Def::CommandId::TRANSFER_BLOCK):
    {
      if (avail < 5u)
      {
        return false;
      }
      const uint16_t count = LoadU16Le(&req[2]);
      const bool RNW = DapLinkV2Def::req_is_read(req[4]);
      uint32_t need = 5u;
      if (!RNW)
      {
        need += static_cast<uint32_t>(count) * 4u;
      }
      if (need > avail)
      {
        return false;
      }
      cmd_len = static_cast<uint16_t>(need);
      return true;
    }
    // 拒绝队列流中嵌套的 queue/execute / Reject nested queue/execute in queued stream.
    case DapToU8(DapLinkV2Def::CommandId::QUEUE_COMMANDS):
    case DapToU8(DapLinkV2Def::CommandId::EXECUTE_COMMANDS):
      return false;
    default:
      if (!IsVendorDapCommand(CMD) || command_length_hook_ == nullptr)
      {
        return false;
      }
      {
        uint16_t len = 0u;
        if (!command_length_hook_(command_hook_ctx_, req, avail, len) || len == 0u ||
            len > avail)
        {
          return false;
        }
        cmd_len = len;
        return true;
      }
  }
}

DapCommandScan DapLinkV2Framing::ScanCommand(const uint8_t* req, uint16_t avail,
                                             uint16_t& length) const
{
  length = 0u;
  if (avail < 1u)
  {
    return DapCommandScan::NEED_MORE;
  }
  const uint8_t id = req[0];
  if (id == DapToU8(DapLinkV2Def::CommandId::QUEUE_COMMANDS) ||
      id == DapToU8(DapLinkV2Def::CommandId::EXECUTE_COMMANDS))
  {
    if (avail < 2u)
    {
      return DapCommandScan::NEED_MORE;
    }
    uint16_t off = 2u;
    for (uint8_t i = 0u; i < req[1]; ++i)
    {
      if (off >= avail)
      {
        return DapCommandScan::NEED_MORE;
      }
      if (!IsScannableCommand(req[off]))
      {
        return DapCommandScan::UNKNOWN;
      }
      uint16_t sub = 0u;
      if (!ParseQueuedCommandLength(req + off, static_cast<uint16_t>(avail - off), sub))
      {
        return DapCommandScan::NEED_MORE;
      }
      off = static_cast<uint16_t>(off + sub);
    }
    length = off;
    return DapCommandScan::COMPLETE;
  }
  if (!IsScannableCommand(id))
  {
    return DapCommandScan::UNKNOWN;
  }
  return ParseQueuedCommandLength(req, avail, length) ? DapCommandScan::COMPLETE
                                                      : DapCommandScan::NEED_MORE;
}

bool DapLinkV2Framing::ValidateInlineCommands(const uint8_t* req, uint16_t req_len) const
{
  if (!req || req_len < 2u)
  {
    return false;
  }

  const uint8_t NUM = req[1];
  uint16_t req_off = 2u;
  for (uint32_t i = 0u; i < NUM; ++i)
  {
    if (req_off >= req_len)
    {
      return false;
    }
    uint16_t cmd_len = 0u;
    if (!ParseQueuedCommandLength(&req[req_off], static_cast<uint16_t>(req_len - req_off),
                                  cmd_len) ||
        cmd_len == 0u)
    {
      return false;
    }
    req_off = static_cast<uint16_t>(req_off + cmd_len);
  }
  return req_off <= req_len;
}

ErrorCode DapLinkV2Framing::HandleInfo(bool jtag_active, uint8_t packet_count,
                                       uint16_t dap_packet_size, const uint8_t* req,
                                       uint16_t req_len, uint8_t* resp, uint16_t resp_cap,
                                       uint16_t& out_len) const
{
  if (resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  if (req_len < 2u)
  {
    resp[0] = DapToU8(DapLinkV2Def::CommandId::INFO);
    resp[1] = 0u;
    out_len = 2u;
    return ErrorCode::ARG_ERR;
  }

  resp[0] = DapToU8(DapLinkV2Def::CommandId::INFO);
  switch (req[1])
  {
    case DapToU8(DapLinkV2Def::InfoId::VENDOR):
      return BuildInfoStringResponse(resp[0], info_.vendor, resp, resp_cap, out_len);
    case DapToU8(DapLinkV2Def::InfoId::PRODUCT):
      return BuildInfoStringResponse(resp[0], info_.product, resp, resp_cap, out_len);
    case DapToU8(DapLinkV2Def::InfoId::SERIAL_NUMBER):
      return BuildInfoStringResponse(resp[0], info_.serial, resp, resp_cap, out_len);
    case DapToU8(DapLinkV2Def::InfoId::FIRMWARE_VERSION):
      return BuildInfoStringResponse(resp[0], info_.firmware_ver, resp, resp_cap,
                                     out_len);
    case DapToU8(DapLinkV2Def::InfoId::DEVICE_VENDOR):
      return BuildInfoStringResponse(resp[0], info_.device_vendor, resp, resp_cap,
                                     out_len);
    case DapToU8(DapLinkV2Def::InfoId::DEVICE_NAME):
      return BuildInfoStringResponse(resp[0], info_.device_name, resp, resp_cap, out_len);
    case DapToU8(DapLinkV2Def::InfoId::BOARD_VENDOR):
      return BuildInfoStringResponse(resp[0], info_.board_vendor, resp, resp_cap,
                                     out_len);
    case DapToU8(DapLinkV2Def::InfoId::BOARD_NAME):
      return BuildInfoStringResponse(resp[0], info_.board_name, resp, resp_cap, out_len);
    case DapToU8(DapLinkV2Def::InfoId::PRODUCT_FIRMWARE_VERSION):
      return BuildInfoStringResponse(resp[0], info_.product_fw_ver, resp, resp_cap,
                                     out_len);
    case DapToU8(DapLinkV2Def::InfoId::CAPABILITIES):
    {
      uint8_t caps = DapLinkV2Def::DAP_CAP_SWD;
      if (jtag_active)
      {
        caps = static_cast<uint8_t>(caps | DapLinkV2Def::DAP_CAP_JTAG);
      }
      return BuildInfoU8Response(resp[0], caps, resp, resp_cap, out_len);
    }
    case DapToU8(DapLinkV2Def::InfoId::PACKET_COUNT):
      return BuildInfoU8Response(resp[0], packet_count, resp, resp_cap, out_len);
    case DapToU8(DapLinkV2Def::InfoId::PACKET_SIZE):
      return BuildInfoU16Response(resp[0], dap_packet_size, resp, resp_cap, out_len);
    case DapToU8(DapLinkV2Def::InfoId::TIMESTAMP_CLOCK):
      return BuildInfoU32Response(resp[0], 1000000U, resp, resp_cap, out_len);
    default:
      resp[1] = 0u;
      out_len = 2u;
      return ErrorCode::OK;
  }
}

ErrorCode DapLinkV2Framing::BuildInfoStringResponse(uint8_t cmd, const char* str,
                                                    uint8_t* resp, uint16_t resp_cap,
                                                    uint16_t& out_len)
{
  if (resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = cmd;
  resp[1] = 0u;
  if (!str)
  {
    out_len = 2u;
    return ErrorCode::OK;
  }
  const size_t N_WITH_NUL = std::strlen(str) + 1u;
  const size_t MAX_PAYLOAD = std::min<size_t>(resp_cap - 2u, 255u);
  if (MAX_PAYLOAD == 0u)
  {
    out_len = 2u;
    return ErrorCode::OK;
  }
  const size_t COPY_N = (N_WITH_NUL > MAX_PAYLOAD) ? MAX_PAYLOAD : N_WITH_NUL;
  Memory::FastCopy(&resp[2], str, COPY_N);
  resp[2 + COPY_N - 1] = 0x00u;
  resp[1] = static_cast<uint8_t>(COPY_N);
  out_len = static_cast<uint16_t>(2u + COPY_N);
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Framing::BuildInfoU8Response(uint8_t cmd, uint8_t val, uint8_t* resp,
                                                uint16_t resp_cap, uint16_t& out_len)
{
  if (resp_cap < 3u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = cmd;
  resp[1] = 1u;
  resp[2] = val;
  out_len = 3u;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Framing::BuildInfoU16Response(uint8_t cmd, uint16_t val, uint8_t* resp,
                                                 uint16_t resp_cap, uint16_t& out_len)
{
  if (resp_cap < 4u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = cmd;
  resp[1] = 2u;
  StoreU16Le(&resp[2], val);
  out_len = 4u;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Framing::BuildInfoU32Response(uint8_t cmd, uint32_t val, uint8_t* resp,
                                                 uint16_t resp_cap, uint16_t& out_len)
{
  if (resp_cap < 6u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = cmd;
  resp[1] = 4u;
  StoreU32Le(&resp[2], val);
  out_len = 6u;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Framing::HandleHostStatus(const uint8_t* /*req*/, uint16_t /*req_len*/,
                                             uint8_t* resp, uint16_t resp_cap,
                                             uint16_t& out_len)
{
  return BuildCmdStatusResponse(DapToU8(DapLinkV2Def::CommandId::HOST_STATUS),
                                DapToU8(DapLinkV2Def::Status::OK), resp, resp_cap,
                                out_len);
}

ErrorCode DapLinkV2Framing::HandleDelay(const uint8_t* req, uint16_t req_len,
                                        uint8_t* resp, uint16_t resp_cap,
                                        uint16_t& out_len)
{
  if (resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = DapToU8(DapLinkV2Def::CommandId::DELAY);
  if (req_len < 3u)
  {
    resp[1] = DapToU8(DapLinkV2Def::Status::ERROR);
    out_len = 2u;
    return ErrorCode::ARG_ERR;
  }
  LibXR::Timebase::DelayMicroseconds(LoadU16Le(&req[1]));
  resp[1] = DapToU8(DapLinkV2Def::Status::OK);
  out_len = 2u;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Framing::HandleSWDConfigure(DapLinkV2Def::SwdConfig& swd_cfg,
                                               const uint8_t* req, uint16_t req_len,
                                               uint8_t* resp, uint16_t resp_cap,
                                               uint16_t& out_len)
{
  if (resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = DapToU8(DapLinkV2Def::CommandId::SWD_CONFIGURE);
  if (req == nullptr || req_len < 2u)
  {
    resp[1] = DapToU8(DapLinkV2Def::Status::ERROR);
    out_len = 2u;
    return ErrorCode::ARG_ERR;
  }
  const uint8_t cfg = req[1];
  swd_cfg.turnaround = static_cast<uint8_t>((cfg & 0x03u) + 1u);
  swd_cfg.data_phase = ((cfg & 0x04u) != 0u);
  resp[1] = DapToU8(DapLinkV2Def::Status::OK);
  out_len = 2u;
  return ErrorCode::OK;
}

void DapLinkV2Framing::ResetSwjShadow(DapSwjPinState& pins)
{
  pins.shadow = static_cast<uint8_t>(DapLinkV2Def::DAP_SWJ_SWDIO_TMS |
                                     DapLinkV2Def::DAP_SWJ_NRESET);
}

void DapLinkV2Framing::UpdateSwjShadowAfterSeq(DapSwjPinState& pins, uint32_t bit_count,
                                               const uint8_t* data)
{
  pins.shadow = static_cast<uint8_t>(
      pins.shadow & static_cast<uint8_t>(~DapLinkV2Def::DAP_SWJ_SWCLK_TCK));
  bool last_swdio = false;
  if (bit_count != 0u)
  {
    const uint32_t LAST_I = bit_count - 1u;
    last_swdio = (((data[LAST_I / 8u] >> (LAST_I & 7u)) & 0x01u) != 0u);
  }
  if (last_swdio)
  {
    pins.shadow |= DapLinkV2Def::DAP_SWJ_SWDIO_TMS;
  }
  else
  {
    pins.shadow = static_cast<uint8_t>(
        pins.shadow & static_cast<uint8_t>(~DapLinkV2Def::DAP_SWJ_SWDIO_TMS));
  }
}

void DapLinkV2Framing::DriveReset(DapSwjPinState& pins, bool release)
{
  if (release)
  {
    pins.shadow |= DapLinkV2Def::DAP_SWJ_NRESET;
  }
  else
  {
    pins.shadow = static_cast<uint8_t>(
        pins.shadow & static_cast<uint8_t>(~DapLinkV2Def::DAP_SWJ_NRESET));
  }
  if (pins.nreset_gpio != nullptr)
  {
    (void)pins.nreset_gpio->Write(release);
  }
}

uint8_t DapLinkV2Framing::ReadSwjPins(const DapSwjPinState& pins)
{
  uint8_t pin_in = pins.shadow;
  if (pins.nreset_gpio != nullptr)
  {
    if (pins.nreset_gpio->Read())
    {
      pin_in |= DapLinkV2Def::DAP_SWJ_NRESET;
    }
    else
    {
      pin_in = static_cast<uint8_t>(pin_in &
                                    static_cast<uint8_t>(~DapLinkV2Def::DAP_SWJ_NRESET));
    }
  }
  return pin_in;
}

ErrorCode DapLinkV2Framing::HandleResetTarget(DapSwjPinState& pins, uint8_t* resp,
                                              uint16_t resp_cap, uint16_t& out_len)
{
  if (!resp || resp_cap < 3u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = DapToU8(DapLinkV2Def::CommandId::RESET_TARGET);
  uint8_t execute = 0u;
  if (pins.nreset_gpio != nullptr)
  {
    DriveReset(pins, false);
    LibXR::Timebase::DelayMicroseconds(1000u);
    DriveReset(pins, true);
    LibXR::Timebase::DelayMicroseconds(1000u);
    execute = 1u;
  }
  resp[1] = DAP_OK_STATUS;
  resp[2] = execute;
  out_len = 3u;
  return ErrorCode::OK;
}

ErrorCode DapLinkV2Framing::HandleSWJPins(DapSwjPinState& pins, const uint8_t* req,
                                          uint16_t req_len, uint8_t* resp,
                                          uint16_t resp_cap, uint16_t& out_len)
{
  if (!resp || resp_cap < 2u)
  {
    out_len = 0u;
    return ErrorCode::NOT_FOUND;
  }
  resp[0] = DapToU8(DapLinkV2Def::CommandId::SWJ_PINS);
  if (!req || req_len < 7u)
  {
    resp[1] = 0u;
    out_len = 2u;
    return ErrorCode::ARG_ERR;
  }

  const uint8_t PIN_OUT = req[1];
  const uint8_t PIN_SEL = req[2];
  const uint32_t wait_us = LoadU32Le(&req[3]);

  pins.shadow = static_cast<uint8_t>((pins.shadow & static_cast<uint8_t>(~PIN_SEL)) |
                                     (PIN_OUT & PIN_SEL));

  if ((PIN_SEL & DapLinkV2Def::DAP_SWJ_NRESET) != 0u)
  {
    const bool LEVEL_HIGH = ((PIN_OUT & DapLinkV2Def::DAP_SWJ_NRESET) != 0u);
    DriveReset(pins, LEVEL_HIGH);
  }

  const uint8_t EXPECT = static_cast<uint8_t>(PIN_OUT & PIN_SEL);
  uint8_t pin_in = ReadSwjPins(pins);
  if (wait_us != 0u && PIN_SEL != 0u)
  {
    const uint64_t START = LibXR::Timebase::GetMicroseconds();
    while ((pin_in & PIN_SEL) != EXPECT &&
           (static_cast<uint64_t>(LibXR::Timebase::GetMicroseconds()) - START) < wait_us)
    {
      pin_in = ReadSwjPins(pins);
    }
  }

  resp[1] = pin_in;
  out_len = 2u;
  return ErrorCode::OK;
}

}  // namespace LibXR::USB::Detail
