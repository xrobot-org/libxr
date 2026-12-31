/**
 * @file usb_sim.hpp
 * @brief DAP 仿真使用的最小 USB 仿真后端 / Minimal USB simulation backend for DAP
 *        simulation tests
 *
 * 只保留核心后端契约（Endpoint 硬件方法、DeviceService 中断与地址/启停控制）、
 * 单拥有者串行检查以及主机事务层，供随机与回放测试驱动真实设备核心与 DAP 类。
 * Implements only the core backend contract (Endpoint hardware hooks, DeviceService
 * interrupt/address/control hooks), single-owner serialization checks, and the host
 * transaction layer for fuzz and replay tests.
 */

#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <new>
#include <thread>
#include <vector>

#include "test_assert.hpp"
#include "usb/core/ep.hpp"
#include "usb/core/ep_pool.hpp"
#include "usb/core/usb_service.hpp"
#include "usb/device/dev_core.hpp"

namespace LibXR::USB::Sim
{

/// 主机看到的握手 / Handshake seen by the host
enum class Handshake : uint8_t
{
  ACK,
  NAK,
  STALL
};

/// 数据包 PID / Data packet PID
enum class Pid : uint8_t
{
  DATA0,
  DATA1
};

/// IN 令牌的结果 / Result of an IN token
struct InResult
{
  Handshake handshake = Handshake::NAK;
  std::vector<uint8_t> data;
  Pid pid = Pid::DATA0;
};

/// 一个数据端点号的硬件规格 / Hardware specification of one data endpoint number
struct EndpointSpec
{
  uint8_t number = 1;
  Endpoint::Direction direction = Endpoint::Direction::BOTH;
  size_t buffer = 1024;
  uint8_t slot_count = 0;
  size_t packet_limit = 0;
  uint8_t max_requests = 1;
};

/// 控制器的硬件限制 / Hardware limits of the controller
struct Profile
{
  std::vector<EndpointSpec> endpoints = {{1, Endpoint::Direction::BOTH, 1024, 0, 0, 1},
                                         {2, Endpoint::Direction::BOTH, 1024, 0, 0, 1}};
  size_t ep0_buffer = 64;
  size_t max_packet_limit = UINT16_MAX;
  size_t control_packet_limit = 64;
  size_t max_packets = SIZE_MAX;
  size_t max_bytes = SIZE_MAX;
  bool direct_memory = true;
  DeviceCore::AddressStage address_stage = DeviceCore::AddressStage::STATUS_COMPLETE;
};

class Controller;

/**
 * @class SimEndpoint
 * @brief 仿真端点 / Simulated endpoint
 */
class SimEndpoint : public PipelinedEndpoint
{
 public:
  SimEndpoint(Controller& controller, EPNumber number, Direction direction,
              RawData memory, const EndpointSpec& spec);

  /// 向核心报告；只在 ServiceHardware 中 / Report to the core; ServiceHardware only
  void Report(bool in_isr, size_t actual, ErrorCode result)
  {
    OnHardwareComplete(in_isr, actual, result);
  }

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
  friend class Controller;

  struct Request
  {
    uint8_t* data = nullptr;
    size_t length = 0;
    size_t progress = 0;
    bool done = false;
    ErrorCode result = ErrorCode::OK;
  };

  Request* Active();
  void QuiesceLocked();
  void ResetLocked();
  Handshake HostOutLocked(const std::vector<uint8_t>& data, Pid pid, bool& latched);
  InResult HostInLocked(bool& latched);
  HwLimits LimitsFor(Type type) const;

  Controller& controller_;
  const EndpointSpec spec_;
  const bool in_;

  std::deque<Request> hw_;
  bool enabled_ = false;
  bool stalled_ = false;
  bool quiesced_ = false;
  bool after_reset_ = false;
  uint8_t toggle_ = 0;
  Type type_ = Type::BULK;
  size_t packet_ = 0;
};

/**
 * @class Controller
 * @brief 仿真控制器硬件部分 / Simulated controller hardware
 */
class Controller
{
 public:
  explicit Controller(const Profile& profile);
  virtual ~Controller() = default;
  Controller(const Controller&) = delete;
  Controller& operator=(const Controller&) = delete;

  void Plug();
  void Unplug();
  void BusReset(Speed speed = Speed::FULL);
  void Setup(const SetupPacket& setup);
  Handshake OutToken(uint8_t number, const std::vector<uint8_t>& data,
                     Pid pid = Pid::DATA0);
  InResult InToken(uint8_t number);
  uint8_t Address() const;
  Speed BusSpeed() const;

 protected:
  virtual void RaiseLine() = 0;

  struct Event
  {
    enum class Kind : uint8_t
    {
      NONE,
      ENDPOINT,
      RESET,
      SETUP,
      DISCONNECT
    } kind = Kind::NONE;
    SimEndpoint* ep = nullptr;
    size_t actual = 0;
    ErrorCode result = ErrorCode::OK;
    SetupPacket setup{};
    Speed speed = Speed::FULL;
  };

  Event NextEvent();
  void HardwareReset(bool reattach);
  void SetPullup(bool on);
  void WriteAddress(uint8_t address);
  bool HardwareIdle() const;
  SimEndpoint* In(uint8_t number) const { return ep_in_[number]; }
  SimEndpoint* Out(uint8_t number) const { return ep_out_[number]; }
  const Profile& GetProfile() const { return profile_; }

  EndpointPool sim_pool_;

 private:
  friend class SimEndpoint;

  struct AlignedDelete
  {
    void operator()(uint8_t* p) const { ::operator delete[](p, std::align_val_t(64)); }
  };

  SimEndpoint* Make(uint8_t number, Endpoint::Direction direction,
                    const EndpointSpec& spec);
  void Flush();

  const Profile profile_;
  mutable std::mutex mutex_;
  std::vector<std::unique_ptr<uint8_t, AlignedDelete>> memory_;
  std::vector<std::unique_ptr<SimEndpoint>> all_;
  SimEndpoint* ep_in_[16] = {};
  SimEndpoint* ep_out_[16] = {};

  bool vbus_ = true;
  bool pullup_ = false;
  bool sources_on_ = false;
  bool setup_flag_ = false;
  SetupPacket setup_{};
  bool reset_latched_ = false;
  Speed reset_speed_ = Speed::FULL;
  Speed speed_ = Speed::FULL;
  bool disconnect_latched_ = false;
  bool disconnect_first_ = false;
  uint8_t address_ = 0;
  bool latched_ = false;
};

/**
 * @class OwnerCheck
 * @brief 后端串行调用检查 / Backend single-owner serialization check
 */
class OwnerCheck
{
 public:
  void Enter()
  {
    const std::thread::id me = std::this_thread::get_id();
    if (thread_.load() == me)
    {
      ++depth_;
      return;
    }
    std::thread::id none{};
    TEST_ASSERT(thread_.compare_exchange_strong(none, me));
    depth_ = 1;
  }
  void Leave()
  {
    if (--depth_ == 0)
    {
      thread_.store(std::thread::id{});
    }
  }

 private:
  std::atomic<std::thread::id> thread_{};
  int depth_ = 0;
};

/**
 * @class SimDevice
 * @brief 仿真控制器加设备服务和设备核心 / Simulated controller, service, and core
 */
class SimDevice : public Controller, public DeviceService, public DeviceCore
{
 public:
  SimDevice(
      const Profile& profile, DeviceDescriptor::PacketSize0 packet_size, uint16_t vid,
      uint16_t pid, uint16_t bcd,
      const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
      const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
      Speed speed = Speed::FULL, ConstRawData uid = {nullptr, 0});

  OwnerCheck owner_check;

 protected:
  void ServiceHardware(bool in_isr) override;
  void MaskInterrupt() override;
  void UnmaskInterrupt() override;
  bool PendInterrupt() override { return false; }
  void SetAddress(uint8_t address, AddressStage stage) override;
  void StartController(bool in_isr) override;
  HaltResult HaltController(bool in_isr) override;
  void RaiseLine() override;

 private:
  void TryFire();

  std::atomic<bool> line_pending_{false};
  std::atomic<bool> line_masked_{false};
  std::atomic<bool> isr_active_{false};
};

class BackendScope
{
 public:
  explicit BackendScope(OwnerCheck& check) : check_(check) { check_.Enter(); }
  ~BackendScope() { check_.Leave(); }
  BackendScope(const BackendScope&) = delete;
  BackendScope& operator=(const BackendScope&) = delete;

 private:
  OwnerCheck& check_;
};

inline SimEndpoint::SimEndpoint(Controller& controller, EPNumber number,
                                Direction direction, RawData memory,
                                const EndpointSpec& spec)
    : PipelinedEndpoint(number, direction, memory, spec.slot_count),
      controller_(controller),
      spec_(spec),
      in_(direction == Direction::IN)
{
}

inline Endpoint::HwLimits SimEndpoint::LimitsFor(Type type) const
{
  const Profile& profile = controller_.profile_;
  HwLimits limits;
  size_t packet = profile.max_packet_limit;
  if (spec_.packet_limit != 0U)
  {
    packet = std::min(packet, spec_.packet_limit);
  }
  limits.direct_memory = profile.direct_memory;
  if (type == Type::CONTROL)
  {
    limits.max_packet_size = std::min(packet, profile.control_packet_limit);
    limits.max_packets = 1U;
    limits.max_bytes = limits.max_packet_size;
    return limits;
  }
  limits.max_packet_size = packet;
  limits.max_packets = profile.max_packets;
  limits.max_bytes = std::max(profile.max_bytes, packet);
  limits.max_requests = spec_.max_requests;
  return limits;
}

inline Endpoint::HwLimits SimEndpoint::HardwareLimits(Direction, Type type) const
{
  return LimitsFor(type);
}

inline ErrorCode SimEndpoint::CheckHardware(const Config& cfg) const
{
  auto& device = static_cast<SimDevice&>(controller_);
  BackendScope scope(device.owner_check);
  return cfg.type == Type::ISOCHRONOUS ? ErrorCode::NOT_SUPPORT : ErrorCode::OK;
}

inline void SimEndpoint::ConfigureHardware(const Config& cfg)
{
  auto& device = static_cast<SimDevice&>(controller_);
  BackendScope scope(device.owner_check);
  std::lock_guard<std::mutex> lock(controller_.mutex_);
  TEST_ASSERT(hw_.empty());
  TEST_ASSERT(cfg.direction == (in_ ? Direction::IN : Direction::OUT));
  enabled_ = true;
  stalled_ = false;
  quiesced_ = false;
  after_reset_ = false;
  toggle_ = 0;
  type_ = cfg.type;
  packet_ = cfg.max_packet_size;
}

inline void SimEndpoint::CloseHardware(bool)
{
  auto& device = static_cast<SimDevice&>(controller_);
  BackendScope scope(device.owner_check);
  std::lock_guard<std::mutex> lock(controller_.mutex_);
  TEST_ASSERT(hw_.empty());
  enabled_ = false;
  stalled_ = false;
}

inline ErrorCode SimEndpoint::StartHardware(const HwRequest& request, bool)
{
  auto& device = static_cast<SimDevice&>(controller_);
  BackendScope scope(device.owner_check);
  std::lock_guard<std::mutex> lock(controller_.mutex_);
  TEST_ASSERT((enabled_ || quiesced_) && !after_reset_);
  TEST_ASSERT(!stalled_);
  const HwLimits limits = LimitsFor(type_);
  const size_t max_requests = type_ == Type::CONTROL ? 1U : limits.max_requests;
  TEST_ASSERT(hw_.size() < max_requests);
  TEST_ASSERT(request.data != nullptr);
  TEST_ASSERT(request.length <= limits.max_bytes);
  if (!in_)
  {
    TEST_ASSERT(packet_ != 0U && request.length % packet_ == 0U);
    TEST_ASSERT(request.length != 0U || type_ == Type::CONTROL);
  }
  Request r;
  r.data = request.data;
  r.length = request.length;
  hw_.push_back(r);
  return ErrorCode::OK;
}

inline Endpoint::StopOutcome SimEndpoint::StopHardware(bool)
{
  auto& device = static_cast<SimDevice&>(controller_);
  BackendScope scope(device.owner_check);
  std::lock_guard<std::mutex> lock(controller_.mutex_);
  if (after_reset_)
  {
    hw_.clear();
    return {ErrorCode::ABORTED, 0U};
  }
  TEST_ASSERT(!hw_.empty());
  const Request r = hw_.front();
  hw_.pop_front();
  return {r.done ? r.result : ErrorCode::ABORTED, r.progress};
}

inline ErrorCode SimEndpoint::StallHardware(bool)
{
  auto& device = static_cast<SimDevice&>(controller_);
  BackendScope scope(device.owner_check);
  std::lock_guard<std::mutex> lock(controller_.mutex_);
  TEST_ASSERT(hw_.empty());
  stalled_ = true;
  return ErrorCode::OK;
}

inline ErrorCode SimEndpoint::ClearStallHardware(bool)
{
  auto& device = static_cast<SimDevice&>(controller_);
  BackendScope scope(device.owner_check);
  std::lock_guard<std::mutex> lock(controller_.mutex_);
  stalled_ = false;
  toggle_ = 0;
  return ErrorCode::OK;
}

inline SimEndpoint::Request* SimEndpoint::Active()
{
  for (Request& r : hw_)
  {
    if (!r.done)
    {
      return &r;
    }
  }
  return nullptr;
}

inline void SimEndpoint::QuiesceLocked()
{
  quiesced_ = true;
  enabled_ = false;
  stalled_ = false;
}

inline void SimEndpoint::ResetLocked()
{
  hw_.clear();
  after_reset_ = true;
  quiesced_ = false;
  enabled_ = false;
  stalled_ = false;
}

inline Handshake SimEndpoint::HostOutLocked(const std::vector<uint8_t>& data, Pid pid,
                                            bool& latched)
{
  latched = false;
  const bool control = GetNumber() == EPNumber::EP0;
  if (!enabled_)
  {
    return Handshake::NAK;
  }
  if (stalled_)
  {
    return Handshake::STALL;
  }
  if ((control && controller_.setup_flag_) || quiesced_)
  {
    return Handshake::NAK;
  }
  Request* r = Active();
  if (r == nullptr)
  {
    return Handshake::NAK;
  }
  TEST_ASSERT(data.size() <= packet_);
  if (!control)
  {
    if (static_cast<uint8_t>(pid) != toggle_)
    {
      return Handshake::ACK;
    }
    toggle_ ^= 1U;
  }
  const size_t room = r->length - r->progress;
  const size_t take = std::min(room, data.size());
  if (take != 0U)
  {
    std::memcpy(r->data + r->progress, data.data(), take);
  }
  r->progress += take;
  if (data.size() > room)
  {
    r->done = true;
    r->result = ErrorCode::OUT_OF_RANGE;
  }
  else if (data.size() < packet_ || r->progress >= r->length)
  {
    r->done = true;
  }
  latched = r->done;
  return Handshake::ACK;
}

inline InResult SimEndpoint::HostInLocked(bool& latched)
{
  latched = false;
  InResult result;
  const bool control = GetNumber() == EPNumber::EP0;
  if (!enabled_)
  {
    return result;
  }
  if (stalled_)
  {
    result.handshake = Handshake::STALL;
    return result;
  }
  if ((control && controller_.setup_flag_) || quiesced_)
  {
    return result;
  }
  Request* r = Active();
  if (r == nullptr)
  {
    return result;
  }
  const size_t rest = r->length - r->progress;
  const size_t give = std::min(rest, packet_);
  result.data.assign(r->data + r->progress, r->data + r->progress + give);
  result.pid = toggle_ == 0U ? Pid::DATA0 : Pid::DATA1;
  result.handshake = Handshake::ACK;
  if (!control)
  {
    toggle_ ^= 1U;
  }
  r->progress += give;
  if (r->progress >= r->length)
  {
    r->done = true;
    latched = true;
  }
  return result;
}

inline Controller::Controller(const Profile& profile) : profile_(profile)
{
  EndpointSpec ep0;
  ep0.number = 0;
  ep0.buffer = profile_.ep0_buffer;
  SimEndpoint* out0 = Make(0, Endpoint::Direction::OUT, ep0);
  SimEndpoint* in0 = Make(0, Endpoint::Direction::IN, ep0);
  sim_pool_.SetEndpoint0(in0, out0);
  for (const EndpointSpec& spec : profile_.endpoints)
  {
    TEST_ASSERT(spec.number >= 1U && spec.number < 16U);
    if (spec.direction != Endpoint::Direction::IN)
    {
      TEST_ASSERT(sim_pool_.Put(Make(spec.number, Endpoint::Direction::OUT, spec)) ==
                  ErrorCode::OK);
    }
    if (spec.direction != Endpoint::Direction::OUT)
    {
      TEST_ASSERT(sim_pool_.Put(Make(spec.number, Endpoint::Direction::IN, spec)) ==
                  ErrorCode::OK);
    }
  }
}

inline SimEndpoint* Controller::Make(uint8_t number, Endpoint::Direction direction,
                                     const EndpointSpec& spec)
{
  const size_t size = (spec.buffer + 63U) / 64U * 64U;
  auto* memory = static_cast<uint8_t*>(::operator new[](size, std::align_val_t(64)));
  std::memset(memory, 0, size);
  memory_.emplace_back(memory);
  all_.emplace_back(new SimEndpoint(*this, static_cast<Endpoint::EPNumber>(number),
                                    direction, RawData{memory, size}, spec));
  SimEndpoint* ep = all_.back().get();
  (direction == Endpoint::Direction::IN ? ep_in_ : ep_out_)[number] = ep;
  return ep;
}

inline void Controller::Flush()
{
  bool raise = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    raise = latched_ && sources_on_;
    latched_ = false;
  }
  if (raise)
  {
    RaiseLine();
  }
}

inline void Controller::Plug()
{
  std::lock_guard<std::mutex> lock(mutex_);
  vbus_ = true;
}

inline void Controller::Unplug()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    vbus_ = false;
    setup_flag_ = false;
    address_ = 0;
    for (auto& ep : all_)
    {
      ep->QuiesceLocked();
    }
    disconnect_latched_ = true;
    latched_ = true;
  }
  Flush();
}

inline void Controller::BusReset(Speed speed)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    TEST_ASSERT(vbus_ && pullup_);
    setup_flag_ = false;
    address_ = 0;
    speed_ = speed;
    for (auto& ep : all_)
    {
      ep->QuiesceLocked();
    }
    disconnect_first_ = disconnect_latched_;
    reset_latched_ = true;
    reset_speed_ = speed;
    latched_ = true;
  }
  Flush();
}

inline void Controller::Setup(const SetupPacket& setup)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    TEST_ASSERT(vbus_ && pullup_);
    setup_ = setup;
    setup_flag_ = true;
    ep_in_[0]->stalled_ = false;
    ep_out_[0]->stalled_ = false;
    latched_ = true;
  }
  Flush();
}

inline Handshake Controller::OutToken(uint8_t number, const std::vector<uint8_t>& data,
                                      Pid pid)
{
  Handshake handshake = Handshake::NAK;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    TEST_ASSERT(vbus_ && pullup_);
    SimEndpoint* ep = ep_out_[number];
    TEST_ASSERT(ep != nullptr);
    bool latched = false;
    handshake = ep->HostOutLocked(data, pid, latched);
    latched_ = latched_ || latched;
  }
  Flush();
  return handshake;
}

inline InResult Controller::InToken(uint8_t number)
{
  InResult result;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    TEST_ASSERT(vbus_ && pullup_);
    SimEndpoint* ep = ep_in_[number];
    TEST_ASSERT(ep != nullptr);
    bool latched = false;
    result = ep->HostInLocked(latched);
    latched_ = latched_ || latched;
  }
  Flush();
  return result;
}

inline uint8_t Controller::Address() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return address_;
}

inline Speed Controller::BusSpeed() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return speed_;
}

inline Controller::Event Controller::NextEvent()
{
  std::lock_guard<std::mutex> lock(mutex_);
  Event event;
  if (disconnect_latched_ && disconnect_first_)
  {
    disconnect_latched_ = disconnect_first_ = false;
    event.kind = Event::Kind::DISCONNECT;
    return event;
  }
  if (reset_latched_)
  {
    reset_latched_ = false;
    event.kind = Event::Kind::RESET;
    event.speed = reset_speed_;
    return event;
  }
  for (auto& ep : all_)
  {
    if (!ep->hw_.empty() && ep->hw_.front().done)
    {
      const SimEndpoint::Request r = ep->hw_.front();
      ep->hw_.pop_front();
      event.kind = Event::Kind::ENDPOINT;
      event.ep = ep.get();
      event.actual = r.progress;
      event.result = r.result;
      return event;
    }
  }
  if (setup_flag_)
  {
    setup_flag_ = false;
    event.kind = Event::Kind::SETUP;
    event.setup = setup_;
    return event;
  }
  if (disconnect_latched_)
  {
    disconnect_latched_ = false;
    event.kind = Event::Kind::DISCONNECT;
    return event;
  }
  return event;
}

inline void Controller::HardwareReset(bool reattach)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (auto& ep : all_)
  {
    ep->ResetLocked();
  }
  setup_flag_ = false;
  reset_latched_ = disconnect_first_ = disconnect_latched_ = false;
  address_ = 0;
  pullup_ = reattach;
  sources_on_ = reattach;
  latched_ = false;
}

inline void Controller::SetPullup(bool on)
{
  std::lock_guard<std::mutex> lock(mutex_);
  pullup_ = on;
  sources_on_ = on;
}

inline void Controller::WriteAddress(uint8_t address)
{
  std::lock_guard<std::mutex> lock(mutex_);
  address_ = address;
}

inline bool Controller::HardwareIdle() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& ep : all_)
  {
    if (!ep->hw_.empty())
    {
      return false;
    }
  }
  return true;
}

inline SimDevice::SimDevice(
    const Profile& profile, DeviceDescriptor::PacketSize0 packet_size, uint16_t vid,
    uint16_t pid, uint16_t bcd,
    const std::initializer_list<const DescriptorStrings::LanguagePack*>& languages,
    const std::initializer_list<const std::initializer_list<DeviceClass*>>& configs,
    Speed speed, ConstRawData uid)
    : Controller(profile),
      DeviceService(),
      DeviceCore(*this, sim_pool_, USBSpec::USB_2_1, speed, packet_size, vid, pid, bcd,
                 languages, configs, uid)
{
  for (uint8_t n = 0; n < 16; ++n)
  {
    if (Out(n) != nullptr)
    {
      TEST_ASSERT(Register(*Out(n)) == ErrorCode::OK);
    }
    if (In(n) != nullptr)
    {
      TEST_ASSERT(Register(*In(n)) == ErrorCode::OK);
    }
  }
}

inline void SimDevice::RaiseLine()
{
  line_pending_.store(true);
  TryFire();
}

inline void SimDevice::TryFire()
{
  while (line_pending_.load() && !line_masked_.load())
  {
    bool idle = false;
    if (!isr_active_.compare_exchange_strong(idle, true))
    {
      return;
    }
    OnControllerInterrupt();
    isr_active_.store(false);
  }
}

inline void SimDevice::MaskInterrupt() { line_masked_.store(true); }

inline void SimDevice::UnmaskInterrupt()
{
  line_masked_.store(false);
  TryFire();
}

inline void SimDevice::ServiceHardware(bool in_isr)
{
  BackendScope scope(owner_check);
  line_pending_.store(false);
  while (true)
  {
    const Event event = NextEvent();
    switch (event.kind)
    {
      case Event::Kind::NONE:
        return;
      case Event::Kind::ENDPOINT:
        event.ep->Report(in_isr, event.actual, event.result);
        break;
      case Event::Kind::RESET:
        OnBusReset(in_isr, event.speed);
        break;
      case Event::Kind::SETUP:
        OnSetup(in_isr, event.setup);
        break;
      case Event::Kind::DISCONNECT:
        OnDisconnect(in_isr);
        break;
    }
  }
}

inline void SimDevice::SetAddress(uint8_t address, AddressStage stage)
{
  BackendScope scope(owner_check);
  if (stage == GetProfile().address_stage)
  {
    WriteAddress(address);
  }
}

inline void SimDevice::StartController(bool in_isr)
{
  UNUSED(in_isr);
  BackendScope scope(owner_check);
  SetPullup(true);
}

inline HaltResult SimDevice::HaltController(bool in_isr)
{
  UNUSED(in_isr);
  BackendScope scope(owner_check);
  TEST_ASSERT(HardwareIdle());
  HardwareReset(false);
  return HaltResult::QUIESCENT;
}

inline SetupPacket MakeSetup(uint8_t type, uint8_t request, uint16_t value,
                             uint16_t index, uint16_t length)
{
  SetupPacket packet{};
  packet.bmRequestType = type;
  packet.bRequest = request;
  packet.wValue = value;
  packet.wIndex = index;
  packet.wLength = length;
  return packet;
}

/**
 * @class Host
 * @brief 主机的事务层 / Host transaction layer
 */
class Host
{
 public:
  static constexpr unsigned RETRIES = 16;

  explicit Host(Controller& device, uint16_t ep0_packet = 64)
      : device_(device), ep0_packet_(ep0_packet)
  {
  }

  std::vector<uint8_t> ControlIn(const SetupPacket& setup, bool& ok)
  {
    device_.Setup(setup);
    ok = false;
    std::vector<uint8_t> data;
    while (data.size() < setup.wLength)
    {
      InResult in = In(0);
      if (in.handshake != Handshake::ACK)
      {
        return data;
      }
      data.insert(data.end(), in.data.begin(), in.data.end());
      if (in.data.size() < ep0_packet_)
      {
        break;
      }
    }
    ok = Out(0, {}) == Handshake::ACK;
    return data;
  }

  bool ControlOut(const SetupPacket& setup, const std::vector<uint8_t>& data = {})
  {
    device_.Setup(setup);
    for (size_t off = 0; off < data.size(); off += ep0_packet_)
    {
      const size_t n = std::min<size_t>(ep0_packet_, data.size() - off);
      if (Out(0, std::vector<uint8_t>(data.begin() + off, data.begin() + off + n)) !=
          Handshake::ACK)
      {
        return false;
      }
    }
    InResult in = In(0);
    return in.handshake == Handshake::ACK && in.data.empty();
  }

  bool Enumerate(uint8_t address = 1, uint8_t configuration = 1,
                 Speed speed = Speed::FULL)
  {
    device_.BusReset(speed);
    ResetToggles();
    bool ok = false;
    auto dev = ControlIn(MakeSetup(0x80, 6, 0x0100, 0, 18), ok);
    if (!ok || dev.size() != 18)
    {
      return false;
    }
    if (!ControlOut(MakeSetup(0x00, 5, address, 0, 0)))
    {
      return false;
    }
    const auto set_at = std::chrono::steady_clock::now();
    while (device_.Address() != address &&
           std::chrono::steady_clock::now() - set_at < RETRY_TIME)
    {
      std::this_thread::yield();
    }
    if (device_.Address() != address)
    {
      return false;
    }
    auto head = ControlIn(MakeSetup(0x80, 6, 0x0200, 0, 9), ok);
    if (!ok || head.size() != 9)
    {
      return false;
    }
    const uint16_t total = static_cast<uint16_t>(head[2] | (head[3] << 8));
    auto cfg = ControlIn(MakeSetup(0x80, 6, 0x0200, 0, total), ok);
    if (!ok || cfg.size() != total)
    {
      return false;
    }
    return configuration == 0U || SetConfiguration(configuration);
  }

  bool SetConfiguration(uint8_t value)
  {
    const bool ok = ControlOut(MakeSetup(0x00, 9, value, 0, 0));
    if (ok)
    {
      ResetToggles();
    }
    return ok;
  }

  Handshake TryOut(uint8_t number, const std::vector<uint8_t>& data)
  {
    const uint8_t pid = number == 0U ? 0U : Toggle(number);
    const Handshake hs = device_.OutToken(number, data, static_cast<Pid>(pid));
    if (hs == Handshake::ACK && number != 0U)
    {
      Toggle(number) ^= 1U;
    }
    return hs;
  }

  InResult TryIn(uint8_t number)
  {
    InResult in = device_.InToken(number);
    if (in.handshake == Handshake::ACK && number != 0U)
    {
      const uint8_t addr = static_cast<uint8_t>(number | 0x80U);
      if (static_cast<uint8_t>(in.pid) != Toggle(addr))
      {
        in.handshake = Handshake::NAK;
        in.data.clear();
      }
      else
      {
        Toggle(addr) ^= 1U;
      }
    }
    return in;
  }

  Handshake Out(uint8_t number, const std::vector<uint8_t>& data)
  {
    Handshake hs = Handshake::NAK;
    const auto start = std::chrono::steady_clock::now();
    for (unsigned i = 0;; ++i)
    {
      hs = TryOut(number, data);
      if (hs != Handshake::NAK || !KeepRetrying(i, start))
      {
        break;
      }
    }
    return hs;
  }

  InResult In(uint8_t number)
  {
    InResult in;
    const auto start = std::chrono::steady_clock::now();
    for (unsigned i = 0;; ++i)
    {
      in = TryIn(number);
      if (in.handshake != Handshake::NAK || !KeepRetrying(i, start))
      {
        break;
      }
    }
    return in;
  }

  bool BulkOut(uint8_t number, uint16_t packet, const std::vector<uint8_t>& data,
               bool zlp = true)
  {
    size_t off = 0;
    do
    {
      const size_t n = std::min<size_t>(packet, data.size() - off);
      if (Out(number, std::vector<uint8_t>(data.begin() + off, data.begin() + off + n)) !=
          Handshake::ACK)
      {
        return false;
      }
      off += n;
      if (n < packet)
      {
        return true;
      }
    } while (off < data.size());
    if (zlp && !data.empty())
    {
      return Out(number, {}) == Handshake::ACK;
    }
    return true;
  }

  std::vector<uint8_t> BulkIn(uint8_t number, uint16_t packet, size_t max)
  {
    std::vector<uint8_t> data;
    while (data.size() < max)
    {
      InResult in = In(number);
      if (in.handshake != Handshake::ACK)
      {
        break;
      }
      data.insert(data.end(), in.data.begin(), in.data.end());
      if (in.data.size() < packet)
      {
        break;
      }
    }
    return data;
  }

  static constexpr std::chrono::milliseconds RETRY_TIME{200};

 private:
  uint8_t& Toggle(uint8_t ep_addr)
  {
    return toggles_[(ep_addr & 0x80U) != 0U ? 1 : 0][ep_addr & 0x0FU];
  }

  void ResetToggles()
  {
    for (auto& dir : toggles_)
    {
      for (uint8_t& t : dir)
      {
        t = 0;
      }
    }
  }

  bool KeepRetrying(unsigned attempt, std::chrono::steady_clock::time_point start)
  {
    if (attempt + 1U < RETRIES)
    {
      return true;
    }
    if (std::chrono::steady_clock::now() - start >= RETRY_TIME)
    {
      return false;
    }
    std::this_thread::yield();
    return true;
  }

  Controller& device_;
  uint16_t ep0_packet_;
  uint8_t toggles_[2][16] = {};
};

}  // namespace LibXR::USB::Sim
