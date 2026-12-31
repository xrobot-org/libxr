#include "linux_can_error.hpp"

#include <cstdio>

#include "test_assert.hpp"

void test_linux_can_error()
{
  using ErrorID = LibXR::CAN::ErrorID;
  struct ProtocolCase
  {
    uint8_t bits;
    ErrorID expected;
  };
  const ProtocolCase cases[] = {
      {CAN_ERR_PROT_STUFF, ErrorID::CAN_ERROR_ID_STUFF},
      {CAN_ERR_PROT_FORM, ErrorID::CAN_ERROR_ID_FORM},
      {CAN_ERR_PROT_BIT0, ErrorID::CAN_ERROR_ID_BIT0},
      {CAN_ERR_PROT_BIT1, ErrorID::CAN_ERROR_ID_BIT1},
      {CAN_ERR_PROT_BIT, ErrorID::CAN_ERROR_ID_OTHER},
      {CAN_ERR_PROT_OVERLOAD, ErrorID::CAN_ERROR_ID_OTHER},
      {0, ErrorID::CAN_ERROR_ID_PROTOCOL},
      {CAN_ERR_PROT_STUFF | CAN_ERR_PROT_FORM, ErrorID::CAN_ERROR_ID_STUFF},
  };
  unsigned checks = 0;
  for (const auto& test : cases)
  {
    canfd_frame frame{};
    // 控制器状态与协议字段故意冲突，防止回归到读取 data[1]。
    // Conflicting controller/protocol fields catch accidental reads from data[1].
    frame.data[1] =
        test.bits == CAN_ERR_PROT_STUFF ? CAN_ERR_PROT_FORM : CAN_ERR_PROT_STUFF;
    frame.data[2] = test.bits;
    TEST_ASSERT(LibXR::LinuxCANDetail::ProtocolErrorID(frame, 3) == test.expected);
    ++checks;
  }
  for (uint8_t length = 0; length <= 3; ++length)
  {
    canfd_frame frame{};
    frame.data[1] = CAN_ERR_PROT_FORM;
    frame.data[2] = CAN_ERR_PROT_STUFF;
    const auto expected =
        length < 3 ? ErrorID::CAN_ERROR_ID_PROTOCOL : ErrorID::CAN_ERROR_ID_STUFF;
    TEST_ASSERT(LibXR::LinuxCANDetail::ProtocolErrorID(frame, length) == expected);
    ++checks;
  }

  struct LocationCase
  {
    uint8_t location;
    ErrorID expected;
  };
  const LocationCase locations[] = {
      {CAN_ERR_PROT_LOC_ACK, ErrorID::CAN_ERROR_ID_ACK},
      {CAN_ERR_PROT_LOC_CRC_SEQ, ErrorID::CAN_ERROR_ID_CRC},
  };
  for (const auto& test : locations)
  {
    for (uint8_t length = 0; length <= CAN_MAX_DLEN; ++length)
    {
      canfd_frame frame{};
      frame.data[2] = CAN_ERR_PROT_BIT | CAN_ERR_PROT_STUFF;
      frame.data[3] = test.location;
      const auto expected = length >= 4   ? test.expected
                            : length >= 3 ? ErrorID::CAN_ERROR_ID_STUFF
                                          : ErrorID::CAN_ERROR_ID_PROTOCOL;
      TEST_ASSERT(LibXR::LinuxCANDetail::ProtocolErrorID(frame, length) == expected);
      ++checks;
    }
  }

  struct FrameCase
  {
    canid_t classes;
    uint8_t controller, protocol, location, length;
    ErrorID expected;
  };
  const FrameCase frames[] = {
      {CAN_ERR_BUSOFF | CAN_ERR_CRTL | CAN_ERR_ACK | CAN_ERR_PROT,
       CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_WARNING, CAN_ERR_PROT_STUFF,
       CAN_ERR_PROT_LOC_CRC_SEQ, 8, ErrorID::CAN_ERROR_ID_BUS_OFF},
      {CAN_ERR_BUSOFF, 0, 0, 0, 0, ErrorID::CAN_ERROR_ID_BUS_OFF},
      {CAN_ERR_BUSOFF | CAN_ERR_CRTL, CAN_ERR_CRTL_RX_OVERFLOW, 0, 0, 8,
       ErrorID::CAN_ERROR_ID_BUS_OFF},
      {CAN_ERR_CRTL | CAN_ERR_PROT,
       CAN_ERR_CRTL_RX_OVERFLOW | CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_WARNING,
       CAN_ERR_PROT_FORM, CAN_ERR_PROT_LOC_ACK, 8, ErrorID::CAN_ERROR_ID_RX_OVERRUN},
      {CAN_ERR_CRTL, CAN_ERR_CRTL_RX_OVERFLOW, 0, 0, 1, ErrorID::CAN_ERROR_ID_GENERIC},
      {CAN_ERR_CRTL | CAN_ERR_ACK | CAN_ERR_PROT,
       CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_WARNING, CAN_ERR_PROT_FORM,
       CAN_ERR_PROT_LOC_ACK, 8, ErrorID::CAN_ERROR_ID_ERROR_PASSIVE},
      {CAN_ERR_CRTL, CAN_ERR_CRTL_TX_PASSIVE, 0, 0, 2,
       ErrorID::CAN_ERROR_ID_ERROR_PASSIVE},
      {CAN_ERR_CRTL | CAN_ERR_PROT, CAN_ERR_CRTL_RX_WARNING, 0, CAN_ERR_PROT_LOC_ACK, 8,
       ErrorID::CAN_ERROR_ID_ERROR_WARNING},
      {CAN_ERR_CRTL | CAN_ERR_PROT, CAN_ERR_CRTL_TX_WARNING, CAN_ERR_PROT_BIT,
       CAN_ERR_PROT_LOC_CRC_SEQ, 8, ErrorID::CAN_ERROR_ID_ERROR_WARNING},
      {CAN_ERR_CRTL, CAN_ERR_CRTL_RX_PASSIVE, 0, 0, 1, ErrorID::CAN_ERROR_ID_GENERIC},
      {CAN_ERR_PROT, CAN_ERR_CRTL_RX_PASSIVE, CAN_ERR_PROT_FORM, 0, 8,
       ErrorID::CAN_ERROR_ID_FORM},
      {CAN_ERR_ACK, 0, 0, 0, 0, ErrorID::CAN_ERROR_ID_ACK},
      {CAN_ERR_ACK | CAN_ERR_PROT, 0, 0, CAN_ERR_PROT_LOC_ACK, 8,
       ErrorID::CAN_ERROR_ID_ACK},
      {CAN_ERR_PROT, 0, 0, CAN_ERR_PROT_LOC_ACK, 8, ErrorID::CAN_ERROR_ID_ACK},
      {CAN_ERR_ACK | CAN_ERR_PROT, 0, CAN_ERR_PROT_BIT, CAN_ERR_PROT_LOC_CRC_SEQ, 8,
       ErrorID::CAN_ERROR_ID_ACK},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_STUFF, CAN_ERR_PROT_LOC_ACK, 8,
       ErrorID::CAN_ERROR_ID_ACK},
      {CAN_ERR_PROT, 0, 0, CAN_ERR_PROT_LOC_CRC_SEQ, 8, ErrorID::CAN_ERROR_ID_CRC},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_BIT, CAN_ERR_PROT_LOC_CRC_SEQ, 8,
       ErrorID::CAN_ERROR_ID_CRC},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_FORM, CAN_ERR_PROT_LOC_CRC_SEQ, 8,
       ErrorID::CAN_ERROR_ID_CRC},
      {CAN_ERR_TRX, 0, CAN_ERR_PROT_STUFF, CAN_ERR_PROT_LOC_ACK, 8,
       ErrorID::CAN_ERROR_ID_OTHER},
      {0, 0, CAN_ERR_PROT_BIT, CAN_ERR_PROT_LOC_CRC_SEQ, 8,
       ErrorID::CAN_ERROR_ID_GENERIC},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_FORM, CAN_ERR_PROT_LOC_ACK, 3,
       ErrorID::CAN_ERROR_ID_FORM},
      {CAN_ERR_PROT, 0, 0, CAN_ERR_PROT_LOC_CRC_SEQ, 3, ErrorID::CAN_ERROR_ID_PROTOCOL},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_FORM, CAN_ERR_PROT_LOC_ACK_DEL, 8,
       ErrorID::CAN_ERROR_ID_FORM},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_FORM, CAN_ERR_PROT_LOC_CRC_DEL, 8,
       ErrorID::CAN_ERROR_ID_FORM},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_STUFF | CAN_ERR_PROT_FORM, 0, 8,
       ErrorID::CAN_ERROR_ID_STUFF},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_FORM | CAN_ERR_PROT_BIT1, 0, 8,
       ErrorID::CAN_ERROR_ID_FORM},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_BIT1 | CAN_ERR_PROT_BIT0, 0, 8,
       ErrorID::CAN_ERROR_ID_BIT1},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_BIT0 | CAN_ERR_PROT_BIT, 0, 8,
       ErrorID::CAN_ERROR_ID_BIT0},
      {CAN_ERR_PROT | CAN_ERR_RESTARTED, 0, 0, 0, 8, ErrorID::CAN_ERROR_ID_PROTOCOL},
      {CAN_ERR_PROT | CAN_ERR_TRX, 0, 0, 0, 8, ErrorID::CAN_ERROR_ID_PROTOCOL},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_BIT, 0, 8, ErrorID::CAN_ERROR_ID_OTHER},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_OVERLOAD, 0, 8, ErrorID::CAN_ERROR_ID_OTHER},
      {CAN_ERR_PROT, 0, CAN_ERR_PROT_STUFF, 0, 2, ErrorID::CAN_ERROR_ID_PROTOCOL},
      {CAN_ERR_RESTARTED, 0, 0, 0, 8, ErrorID::CAN_ERROR_ID_OTHER},
      {CAN_ERR_TRX, 0, 0, 0, 8, ErrorID::CAN_ERROR_ID_OTHER},
      {CAN_ERR_LOSTARB, 0, 0, 0, 8, ErrorID::CAN_ERROR_ID_GENERIC},
      {0, 0, 0, 0, 0, ErrorID::CAN_ERROR_ID_GENERIC},
  };
  for (const auto& test : frames)
  {
    canfd_frame frame{};
    frame.can_id = CAN_ERR_FLAG | test.classes;
    frame.data[1] = test.controller;
    frame.data[2] = test.protocol;
    frame.data[3] = test.location;
    TEST_ASSERT(LibXR::LinuxCANDetail::FrameErrorID(frame, test.length) == test.expected);
    ++checks;
  }
  std::printf("linux_can_error: %u checks passed\n", checks);
}
