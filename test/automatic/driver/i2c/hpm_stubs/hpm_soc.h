#pragma once

#include <cstdint>

#define HPMSOC_HAS_HPMSDK_I2C 1
#define HPM_CORE0 0U
#define HPM_IP_FEATURE_I2C_SUPPORT_RESET 1

using hpm_stat_t = int32_t;

enum : hpm_stat_t
{
  status_success = 0,
  status_fail = 1,
  status_invalid_argument = 2,
  status_timeout = 3,
  status_dma_mgr_no_resource = 4,
  status_i2c_bus_busy = 5,
  status_i2c_not_supported = 6,
  status_i2c_no_ack = 7,
  status_i2c_invalid_data = 8,
  status_i2c_no_addr_hit = 9,
  status_i2c_transmit_not_completed = 10,
};

struct I2C_Type
{
  volatile uint32_t SETUP = 0U;
  volatile uint32_t TPM = 0U;
  volatile uint32_t INTEN = 0U;
  volatile uint32_t CTRL = 0U;
  volatile uint32_t DATA = 0U;
  volatile uint32_t STATUS = 0U;
  volatile uint32_t DATA_COUNT = 0U;
  bool dma_enabled = false;
};

struct DMA_Type
{
  uint32_t channel_status[8] = {};
};

struct PLIC_Type
{
  volatile uint32_t PRIORITY[72] = {};
  volatile uint32_t INFO = (31U << 16);
};

#define PLIC_INFO_MAX_PRIORITY_MASK (0xFFFF0000UL)
#define PLIC_INFO_MAX_PRIORITY_SHIFT (16U)
#define PLIC_INFO_MAX_PRIORITY_GET(x) \
  (((uint32_t)(x) & PLIC_INFO_MAX_PRIORITY_MASK) >> PLIC_INFO_MAX_PRIORITY_SHIFT)

extern I2C_Type g_stub_hpm_i2c0;
extern I2C_Type g_stub_hpm_i2c1;
extern DMA_Type g_stub_hpm_hdma;
extern PLIC_Type g_stub_hpm_plic;

#define HPM_I2C0 (&g_stub_hpm_i2c0)
#define HPM_I2C1 (&g_stub_hpm_i2c1)
#define HPM_HDMA (&g_stub_hpm_hdma)
#define HPM_PLIC (&g_stub_hpm_plic)

#define IRQn_I2C0 10
#define IRQn_I2C1 11
#define IRQn_HDMA 20
#define HPM_DMA_SRC_I2C0 1
#define HPM_DMA_SRC_I2C1 2

static inline uint32_t core_local_mem_to_sys_address(uint32_t core_id, uint32_t addr)
{
  (void)core_id;
  return addr;
}

static inline uint32_t hpm_csr_get_core_cycle(void) { return 0U; }
