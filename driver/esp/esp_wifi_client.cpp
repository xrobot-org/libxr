#include "esp_wifi_client.hpp"

#if (defined(CONFIG_ESP_WIFI_ENABLED) && CONFIG_ESP_WIFI_ENABLED) ||           \
    (defined(CONFIG_ESP_HOST_WIFI_ENABLED) && CONFIG_ESP_HOST_WIFI_ENABLED) || \
    (defined(CONFIG_ESP_WIFI_REMOTE_ENABLED) && CONFIG_ESP_WIFI_REMOTE_ENABLED)

#include <cstring>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "nvs_flash.h"

namespace
{
ESP_EVENT_DEFINE_BASE(LIBXR_ESP_WIFI_SYNC_EVENT);
}

namespace LibXR
{
namespace
{
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000U;
constexpr uint32_t WIFI_DHCP_TIMEOUT_MS = 15000U;
constexpr uint32_t WIFI_DISCONNECT_TIMEOUT_MS = 5000U;
constexpr uint16_t MAX_SCAN_RESULTS = 20U;

template <typename Predicate>
bool WaitForPredicate(Semaphore& semaphore, uint32_t timeout_ms, Predicate&& predicate)
{
  if (predicate())
  {
    return true;
  }

  if (timeout_ms == UINT32_MAX)
  {
    while (!predicate())
    {
      (void)semaphore.Wait(UINT32_MAX);
    }
    return true;
  }

  const int64_t start_us = esp_timer_get_time();
  const int64_t timeout_us = static_cast<int64_t>(timeout_ms) * 1000LL;
  while (!predicate())
  {
    const int64_t remaining_us = timeout_us - (esp_timer_get_time() - start_us);
    if (remaining_us <= 0)
    {
      return predicate();
    }

    const uint32_t wait_ms = static_cast<uint32_t>((remaining_us + 999LL) / 1000LL);
    if ((semaphore.Wait(wait_ms) != ErrorCode::OK) && !predicate())
    {
      return false;
    }
  }
  return true;
}

size_t BoundedStringLength(const char* text, size_t max_len)
{
  if (text == nullptr) return 0;
  size_t len = 0;
  while (len < max_len && text[len] != '\0')
  {
    ++len;
  }
  return len;
}

void CopyToCharField(char* dst, size_t dst_size, const char* src)
{
  if (dst_size == 0) return;
  const size_t copy_len = BoundedStringLength(src, dst_size - 1);
  if (copy_len > 0)
  {
    std::memcpy(dst, src, copy_len);
  }
  dst[copy_len] = '\0';
}

bool ValidateAndCopyString(uint8_t* dst, size_t dst_cap, const char* src,
                           size_t src_buf_size, size_t min_len)
{
  const size_t len = BoundedStringLength(src, src_buf_size);
  if ((len >= src_buf_size) || (len > dst_cap) || (len < min_len))
  {
    return false;
  }
  std::memset(dst, 0, dst_cap);
  if (len > 0U)
  {
    std::memcpy(dst, src, len);
  }
  return true;
}

bool ApplyIpConfiguration(esp_netif_t* netif, const WifiClient::Config& config)
{
  if (netif == nullptr)
  {
    return false;
  }
  if (config.use_dhcp)
  {
    const esp_err_t err = esp_netif_dhcpc_start(netif);
    return (err == ESP_OK) || (err == ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED);
  }
  if (config.static_ip_config == nullptr)
  {
    return false;
  }
  const auto& sc = *config.static_ip_config;
  if ((sc.ip == IPAddressRaw{}) || (sc.netmask == IPAddressRaw{}))
  {
    return false;
  }

  esp_netif_dhcp_status_t prev_dhcp_status = ESP_NETIF_DHCP_INIT;
  (void)esp_netif_dhcpc_get_status(netif, &prev_dhcp_status);
  esp_netif_ip_info_t old_ip_info{};
  const bool has_old_ip = (esp_netif_get_ip_info(netif, &old_ip_info) == ESP_OK);

  const esp_err_t stop_err = esp_netif_dhcpc_stop(netif);
  if ((stop_err != ESP_OK) && (stop_err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED))
  {
    return false;
  }

  auto rollback_ip = [&]()
  {
    if (has_old_ip)
    {
      (void)esp_netif_set_ip_info(netif, &old_ip_info);
    }
    if (prev_dhcp_status == ESP_NETIF_DHCP_STARTED)
    {
      (void)esp_netif_dhcpc_start(netif);
    }
  };

  esp_netif_ip_info_t ip_info{};
  esp_netif_set_ip4_addr(&ip_info.ip, sc.ip.bytes[0], sc.ip.bytes[1], sc.ip.bytes[2],
                         sc.ip.bytes[3]);
  esp_netif_set_ip4_addr(&ip_info.gw, sc.gateway.bytes[0], sc.gateway.bytes[1],
                         sc.gateway.bytes[2], sc.gateway.bytes[3]);
  esp_netif_set_ip4_addr(&ip_info.netmask, sc.netmask.bytes[0], sc.netmask.bytes[1],
                         sc.netmask.bytes[2], sc.netmask.bytes[3]);
  if (esp_netif_set_ip_info(netif, &ip_info) != ESP_OK)
  {
    rollback_ip();
    return false;
  }
  if (sc.dns != IPAddressRaw{})
  {
    esp_netif_dns_info_t dns_info{};
    dns_info.ip.type = ESP_IPADDR_TYPE_V4;
    esp_netif_set_ip4_addr(&dns_info.ip.u_addr.ip4, sc.dns.bytes[0], sc.dns.bytes[1],
                           sc.dns.bytes[2], sc.dns.bytes[3]);
    if (esp_netif_set_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns_info) != ESP_OK)
    {
      rollback_ip();
      return false;
    }
  }
  return true;
}

}  // namespace

ESP32WifiClient::ESP32WifiClient()
{
  if (is_initialized_)
  {
    if (!RegisterHandlers())
    {
      return;
    }
    init_ok_ = true;
    return;
  }

  esp_err_t err = nvs_flash_init();
  if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND))
  {
    if (nvs_flash_erase() != ESP_OK)
    {
      return;
    }
    err = nvs_flash_init();
  }
  if (err != ESP_OK)
  {
    return;
  }

  err = esp_netif_init();
  if ((err != ESP_OK) && (err != ESP_ERR_INVALID_STATE))
  {
    return;
  }

  err = esp_event_loop_create_default();
  if ((err != ESP_OK) && (err != ESP_ERR_INVALID_STATE))
  {
    return;
  }

  if (netif_ == nullptr)
  {
    netif_ = esp_netif_create_default_wifi_sta();
    if (netif_ == nullptr)
    {
      return;
    }
  }

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  err = esp_wifi_init(&cfg);
  if ((err != ESP_OK) && (err != ESP_ERR_INVALID_STATE))
  {
    return;
  }

  is_initialized_ = true;
  if (!RegisterHandlers())
  {
    return;
  }

  init_ok_ = true;
}

ESP32WifiClient::~ESP32WifiClient()
{
  Disable();
  UnregisterHandlers();
}

bool ESP32WifiClient::Enable()
{
  Mutex::LockGuard op_lock(op_mutex_);
  if (enabled_) return true;

  if (!init_ok_ || !handlers_registered_)
  {
    return false;
  }

  if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK)
  {
    return false;
  }

  ResetConnectionState();
  DrainEvents();
  if (esp_wifi_start() != ESP_OK)
  {
    return false;
  }
  {
    Mutex::LockGuard state_lock(state_mutex_);
    enabled_ = true;
  }
  return true;
}

void ESP32WifiClient::Disable()
{
  Mutex::LockGuard op_lock(op_mutex_);
  if (!enabled_) return;

  (void)CancelPendingConnect();
  (void)esp_wifi_stop();
  {
    Mutex::LockGuard state_lock(state_mutex_);
    enabled_ = false;
  }
  ResetConnectionState();
}

WifiClient::WifiError ESP32WifiClient::Connect(const Config& config)
{
  Mutex::LockGuard op_lock(op_mutex_);
  if (!enabled_) return WifiError::NOT_ENABLED;

  if ((config.security == Security::WPA2_ENTERPRISE) ||
      (config.security == Security::UNKNOWN) || (config.enterprise_config != nullptr))
  {
    return WifiError::INVALID_CONFIG;
  }

  if (netif_ == nullptr)
  {
    return WifiError::INVALID_CONFIG;
  }
  if (!config.use_dhcp)
  {
    if ((config.static_ip_config == nullptr) ||
        (config.static_ip_config->ip == IPAddressRaw{}) ||
        (config.static_ip_config->netmask == IPAddressRaw{}))
    {
      return WifiError::INVALID_CONFIG;
    }
  }

  wifi_config_t wifi_config{};
  if (!ValidateAndCopyString(wifi_config.sta.ssid, sizeof(wifi_config.sta.ssid),
                             config.ssid, sizeof(config.ssid), 1U))
  {
    return WifiError::INVALID_CONFIG;
  }
  if (config.security != Security::OPEN)
  {
    if (!ValidateAndCopyString(wifi_config.sta.password, sizeof(wifi_config.sta.password),
                               config.password, sizeof(config.password), 8U))
    {
      return WifiError::INVALID_CONFIG;
    }
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
  }
  else
  {
    wifi_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
  }

  if (!CancelPendingConnect() || !SyncEventLoop(WIFI_DISCONNECT_TIMEOUT_MS))
  {
    return WifiError::UNKNOWN;
  }

  if (esp_wifi_set_config(WIFI_IF_STA, &wifi_config) != ESP_OK)
  {
    return WifiError::INVALID_CONFIG;
  }

  if (!ApplyIpConfiguration(netif_, config))
  {
    return WifiError::INVALID_CONFIG;
  }

  {
    Mutex::LockGuard state_lock(state_mutex_);
    connected_ = false;
    got_ip_ = false;
    ip_str_[0] = '\0';
    connect_phase_ = ConnectPhase::CONNECTING;
  }
  DrainEvents();

  if (esp_wifi_connect() != ESP_OK)
  {
    ResetConnectionState();
    return WifiError::HARDWARE_FAILURE;
  }

  auto read_flags = [&](bool& conn, bool& ip, ConnectPhase& phase)
  {
    Mutex::LockGuard state_lock(state_mutex_);
    conn = connected_;
    ip = got_ip_;
    phase = connect_phase_;
  };

  if (!WaitForPredicate(semaphore_, WIFI_CONNECT_TIMEOUT_MS,
                        [&]()
                        {
                          bool conn = false;
                          bool ip = false;
                          ConnectPhase phase = ConnectPhase::IDLE;
                          read_flags(conn, ip, phase);
                          return conn || (phase == ConnectPhase::IDLE);
                        }))
  {
    CancelPendingConnect();
    return WifiError::CONNECTION_TIMEOUT;
  }

  {
    bool conn = false;
    bool ip = false;
    ConnectPhase phase = ConnectPhase::IDLE;
    read_flags(conn, ip, phase);
    if (!conn)
    {
      CancelPendingConnect();
      return WifiError::CONNECTION_TIMEOUT;
    }
  }

  if (!WaitForPredicate(semaphore_, WIFI_DHCP_TIMEOUT_MS,
                        [&]()
                        {
                          bool conn = false;
                          bool ip = false;
                          ConnectPhase phase = ConnectPhase::IDLE;
                          read_flags(conn, ip, phase);
                          return ip || !conn;
                        }))
  {
    CancelPendingConnect();
    return WifiError::DHCP_FAILED;
  }
  bool conn = false;
  bool ip = false;
  ConnectPhase phase = ConnectPhase::IDLE;
  read_flags(conn, ip, phase);
  if (!conn)
  {
    CancelPendingConnect();
    return WifiError::CONNECTION_TIMEOUT;
  }
  if (!ip)
  {
    CancelPendingConnect();
    return WifiError::DHCP_FAILED;
  }

  return WifiError::NONE;
}

WifiClient::WifiError ESP32WifiClient::Disconnect()
{
  Mutex::LockGuard op_lock(op_mutex_);
  if (!enabled_) return WifiError::NOT_ENABLED;

  {
    Mutex::LockGuard state_lock(state_mutex_);
    if (!connected_ && (connect_phase_ == ConnectPhase::IDLE))
    {
      return WifiError::NONE;
    }
    connect_phase_ = ConnectPhase::DISCONNECTING;
  }
  DrainEvents();
  const esp_err_t disc_err = esp_wifi_disconnect();
  if (disc_err != ESP_OK)
  {
    const bool synced = SyncEventLoop(100U);
    if (!ProbeDisconnectTimeout(synced))
    {
      return WifiError::HARDWARE_FAILURE;
    }
    return (disc_err == ESP_ERR_WIFI_NOT_CONNECT) ? WifiError::NONE
                                                  : WifiError::HARDWARE_FAILURE;
  }

  if (!WaitForPredicate(semaphore_, WIFI_DISCONNECT_TIMEOUT_MS,
                        [&]()
                        {
                          Mutex::LockGuard state_lock(state_mutex_);
                          return connect_phase_ == ConnectPhase::IDLE;
                        }))
  {
    const bool synced = SyncEventLoop(100U);
    return ProbeDisconnectTimeout(synced) ? WifiError::NONE : WifiError::UNKNOWN;
  }

  return WifiError::NONE;
}

bool ESP32WifiClient::IsConnected() const
{
  Mutex::LockGuard state_lock(state_mutex_);
  return connected_;
}

IPAddressRaw ESP32WifiClient::GetIPAddress() const
{
  char ip_copy[sizeof(ip_str_)] = {};
  {
    Mutex::LockGuard state_lock(state_mutex_);
    std::memcpy(ip_copy, ip_str_, sizeof(ip_copy));
  }
  return IPAddressRaw::FromString(ip_copy);
}

MACAddressRaw ESP32WifiClient::GetMACAddress() const
{
  uint8_t mac[6] = {};
  esp_wifi_get_mac(WIFI_IF_STA, mac);
  MACAddressRaw result;
  std::memcpy(result.bytes, mac, 6);
  return result;
}

WifiClient::WifiError ESP32WifiClient::Scan(ScanResult* out_list, size_t max_count,
                                            size_t& out_found)
{
  out_found = 0;
  Mutex::LockGuard op_lock(op_mutex_);
  if (!enabled_)
  {
    return WifiError::NOT_ENABLED;
  }
  if ((out_list == nullptr) && (max_count != 0U))
  {
    return WifiError::INVALID_CONFIG;
  }

  wifi_scan_config_t scan_config = {};
  if (esp_wifi_scan_start(&scan_config, true) != ESP_OK)
  {
    return WifiError::SCAN_FAILED;
  }

  uint16_t ap_num = 0;
  if (esp_wifi_scan_get_ap_num(&ap_num) != ESP_OK)
  {
    (void)esp_wifi_clear_ap_list();
    return WifiError::SCAN_FAILED;
  }

  uint16_t copy_count = ap_num;
  if (copy_count > max_count)
  {
    copy_count = static_cast<uint16_t>(max_count);
  }
  if (copy_count > MAX_SCAN_RESULTS)
  {
    copy_count = MAX_SCAN_RESULTS;
  }

  if (copy_count == 0U)
  {
    (void)esp_wifi_clear_ap_list();
    return WifiError::NONE;
  }

  wifi_ap_record_t ap_records[MAX_SCAN_RESULTS] = {};
  if (esp_wifi_scan_get_ap_records(&copy_count, ap_records) != ESP_OK)
  {
    (void)esp_wifi_clear_ap_list();
    return WifiError::SCAN_FAILED;
  }

  out_found = copy_count;
  for (uint16_t i = 0; i < copy_count; ++i)
  {
    CopyToCharField(out_list[i].ssid, sizeof(out_list[i].ssid),
                    reinterpret_cast<const char*>(ap_records[i].ssid));
    out_list[i].rssi = ap_records[i].rssi;
    out_list[i].security = (ap_records[i].authmode == WIFI_AUTH_OPEN) ? Security::OPEN
                           : (ap_records[i].authmode == WIFI_AUTH_WPA2_PSK)
                               ? Security::WPA2_PSK
                               : Security::UNKNOWN;
  }

  return WifiError::NONE;
}

void ESP32WifiClient::EventHandler(void* arg, esp_event_base_t event_base,
                                   int32_t event_id, void* event_data)
{
  auto* self = static_cast<ESP32WifiClient*>(arg);

  if (event_base == LIBXR_ESP_WIFI_SYNC_EVENT)
  {
    const auto* seq = static_cast<const uint32_t*>(event_data);
    if (seq != nullptr)
    {
      Mutex::LockGuard state_lock(self->state_mutex_);
      self->sync_ack_ = *seq;
    }
    self->semaphore_.Post();
    return;
  }

  if (event_base == WIFI_EVENT)
  {
    switch (event_id)
    {
      case WIFI_EVENT_STA_CONNECTED:
      {
        Mutex::LockGuard state_lock(self->state_mutex_);
        if (self->enabled_ && (self->connect_phase_ == ConnectPhase::CONNECTING))
        {
          self->connected_ = true;
          self->connect_phase_ = ConnectPhase::CONNECTED;
        }
      }
        self->semaphore_.Post();
        break;
      case WIFI_EVENT_STA_DISCONNECTED:
      {
        Mutex::LockGuard state_lock(self->state_mutex_);
        self->connected_ = false;
        self->got_ip_ = false;
        self->ip_str_[0] = '\0';
        self->connect_phase_ = ConnectPhase::IDLE;
      }
        self->semaphore_.Post();
        break;
      default:
        break;
    }
  }

  if (event_base == IP_EVENT)
  {
    switch (event_id)
    {
      case IP_EVENT_STA_GOT_IP:
      {
        ip_event_got_ip_t* event = reinterpret_cast<ip_event_got_ip_t*>(event_data);
        if ((event == nullptr) || (event->esp_netif != self->netif_))
        {
          break;
        }
        {
          Mutex::LockGuard state_lock(self->state_mutex_);
          if (self->enabled_ && (self->connect_phase_ == ConnectPhase::CONNECTED) &&
              self->connected_)
          {
            self->got_ip_ = true;
            esp_ip4addr_ntoa(&event->ip_info.ip, self->ip_str_, sizeof(self->ip_str_));
          }
        }
        self->semaphore_.Post();
        break;
      }
      case IP_EVENT_STA_LOST_IP:
      {
        ip_event_got_ip_t* event = reinterpret_cast<ip_event_got_ip_t*>(event_data);
        if ((event != nullptr) && (event->esp_netif != self->netif_))
        {
          break;
        }
        {
          Mutex::LockGuard state_lock(self->state_mutex_);
          self->got_ip_ = false;
          self->ip_str_[0] = '\0';
        }
        self->semaphore_.Post();
        break;
      }
      default:
        break;
    }
  }
}

int ESP32WifiClient::GetRSSI() const
{
  if (!IsConnected()) return -127;

  wifi_ap_record_t ap_info;
  if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK)
  {
    return ap_info.rssi;
  }
  return -127;
}

bool ESP32WifiClient::RegisterHandlers()
{
  if (handlers_registered_)
  {
    return true;
  }

  if ((esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_STA_CONNECTED,
                                           &EventHandler, this,
                                           &wifi_connected_handler_) != ESP_OK) ||
      (esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                           &EventHandler, this,
                                           &wifi_disconnected_handler_) != ESP_OK) ||
      (esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &EventHandler,
                                           this, &got_ip_handler_) != ESP_OK) ||
      (esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_LOST_IP, &EventHandler,
                                           this, &lost_ip_handler_) != ESP_OK) ||
      (esp_event_handler_instance_register(LIBXR_ESP_WIFI_SYNC_EVENT, ESP_EVENT_ANY_ID,
                                           &EventHandler, this,
                                           &sync_handler_) != ESP_OK))
  {
    UnregisterHandlers();
    return false;
  }

  handlers_registered_ = true;
  return true;
}

void ESP32WifiClient::UnregisterHandlers()
{
  if ((wifi_connected_handler_ == nullptr) && (wifi_disconnected_handler_ == nullptr) &&
      (got_ip_handler_ == nullptr) && (lost_ip_handler_ == nullptr) &&
      (sync_handler_ == nullptr))
  {
    handlers_registered_ = false;
    return;
  }

  if (wifi_connected_handler_ != nullptr)
  {
    (void)esp_event_handler_instance_unregister(WIFI_EVENT, WIFI_EVENT_STA_CONNECTED,
                                                wifi_connected_handler_);
    wifi_connected_handler_ = nullptr;
  }
  if (wifi_disconnected_handler_ != nullptr)
  {
    (void)esp_event_handler_instance_unregister(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                                wifi_disconnected_handler_);
    wifi_disconnected_handler_ = nullptr;
  }
  if (got_ip_handler_ != nullptr)
  {
    (void)esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                got_ip_handler_);
    got_ip_handler_ = nullptr;
  }
  if (lost_ip_handler_ != nullptr)
  {
    (void)esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_LOST_IP,
                                                lost_ip_handler_);
    lost_ip_handler_ = nullptr;
  }
  if (sync_handler_ != nullptr)
  {
    (void)esp_event_handler_instance_unregister(LIBXR_ESP_WIFI_SYNC_EVENT,
                                                ESP_EVENT_ANY_ID, sync_handler_);
    sync_handler_ = nullptr;
  }
  handlers_registered_ = false;
}

void ESP32WifiClient::ResetConnectionState()
{
  Mutex::LockGuard state_lock(state_mutex_);
  connected_ = false;
  got_ip_ = false;
  ip_str_[0] = '\0';
  connect_phase_ = ConnectPhase::IDLE;
}

bool ESP32WifiClient::SyncEventLoop(uint32_t timeout_ms)
{
  if (!handlers_registered_)
  {
    return false;
  }

  uint32_t target_seq = next_sync_seq_.fetch_add(1U, std::memory_order_relaxed) + 1U;
  if (target_seq == 0U)
  {
    target_seq = next_sync_seq_.fetch_add(1U, std::memory_order_relaxed) + 1U;
  }

  const int64_t deadline_us =
      esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000LL;
  DrainEvents();
  if (esp_event_post(LIBXR_ESP_WIFI_SYNC_EVENT, 0, &target_seq, sizeof(target_seq),
                     pdMS_TO_TICKS(timeout_ms)) != ESP_OK)
  {
    return false;
  }

  const int64_t remaining_us = deadline_us - esp_timer_get_time();
  if (remaining_us <= 0)
  {
    return false;
  }
  const uint32_t wait_ms = static_cast<uint32_t>((remaining_us + 999LL) / 1000LL);
  return WaitForPredicate(semaphore_, wait_ms,
                          [&]()
                          {
                            Mutex::LockGuard state_lock(state_mutex_);
                            return sync_ack_ == target_seq;
                          });
}

bool ESP32WifiClient::ProbeDisconnectTimeout(bool allow_idle_if_disconnected)
{
  wifi_ap_record_t ap_info{};
  const esp_err_t ap_err = esp_wifi_sta_get_ap_info(&ap_info);
  bool already_idle = false;
  bool recovered_idle = false;
  {
    Mutex::LockGuard state_lock(state_mutex_);
    if (connect_phase_ == ConnectPhase::IDLE)
    {
      already_idle = true;
    }
    else if (ap_err == ESP_ERR_WIFI_NOT_CONNECT)
    {
      connected_ = false;
      got_ip_ = false;
      ip_str_[0] = '\0';
      if (allow_idle_if_disconnected)
      {
        connect_phase_ = ConnectPhase::IDLE;
        recovered_idle = true;
      }
    }
    else if (ap_err == ESP_OK)
    {
      connect_phase_ = ConnectPhase::CONNECTED;
      connected_ = true;
    }
  }
  if (recovered_idle && (netif_ != nullptr))
  {
    // If WIFI_EVENT_STA_DISCONNECTED was dropped, invoke IDF's canonical
    // netif disconnect action so DHCP resets to INIT and link-down completes.
    esp_netif_action_disconnected(netif_, WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED,
                                  nullptr);
  }
  return already_idle || recovered_idle;
}

bool ESP32WifiClient::CancelPendingConnect()
{
  bool need_wait = false;
  {
    Mutex::LockGuard state_lock(state_mutex_);
    if ((connect_phase_ != ConnectPhase::IDLE) || connected_)
    {
      connect_phase_ = ConnectPhase::DISCONNECTING;
      need_wait = true;
    }
  }
  if (!need_wait)
  {
    return true;
  }

  DrainEvents();
  const esp_err_t disc_err = esp_wifi_disconnect();
  if (disc_err != ESP_OK)
  {
    const bool synced = SyncEventLoop(100U);
    return ProbeDisconnectTimeout(synced);
  }

  if (!WaitForPredicate(semaphore_, WIFI_DISCONNECT_TIMEOUT_MS,
                        [&]()
                        {
                          Mutex::LockGuard state_lock(state_mutex_);
                          return connect_phase_ == ConnectPhase::IDLE;
                        }))
  {
    const bool synced = SyncEventLoop(100U);
    return ProbeDisconnectTimeout(synced);
  }

  ResetConnectionState();
  return true;
}

void ESP32WifiClient::DrainEvents()
{
  while (semaphore_.Wait(0) == ErrorCode::OK)
  {
  }
}

}  // namespace LibXR

#endif
