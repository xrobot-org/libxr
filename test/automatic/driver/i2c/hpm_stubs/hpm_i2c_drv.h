#pragma once

#include <cstdint>

#include "hpm_soc.h"

#define I2C_RD 0x0001U
#define I2C_ADDR_10BIT 0x0002U
#define I2C_NO_START 0x0004U
#define I2C_NO_ADDRESS 0x0008U
#define I2C_NO_READ_ACK 0x0010U
#define I2C_NO_STOP 0x0020U
#define I2C_WRITE_CHECK_ACK 0x0040U
#define I2C_SOC_TRANSFER_COUNT_MAX 256U

#define I2C_CTRL_PHASE_STOP_MASK 0x01U

#define I2C_STATUS_BUSBUSY_MASK 0x0001U
#define I2C_STATUS_CMPL_MASK 0x0002U
#define I2C_STATUS_ADDRHIT_MASK 0x0004U
#define I2C_STATUS_ARBLOSE_MASK 0x0008U
#define I2C_STATUS_BYTETRANS_MASK 0x0010U
#define I2C_STATUS_FIFOFULL_MASK 0x0020U
#define I2C_STATUS_FIFOEMPTY_MASK 0x0040U
#define I2C_STATUS_ACK_MASK 0x0080U
#define I2C_STATUS_ACK_GET(x) (((x) & I2C_STATUS_ACK_MASK) != 0U)

#define I2C_EVENT_TRANSACTION_COMPLETE 0x01U
#define I2C_EVENT_LOSS_ARBITRATION 0x02U
#define I2C_EVENT_BYTE_RECEIVED 0x04U

#define I2C_DIR_MASTER_WRITE 0U
#define I2C_DIR_MASTER_READ 1U

enum i2c_mode_t
{
  i2c_mode_normal = 0,
  i2c_mode_fast = 1,
  i2c_mode_fast_plus = 2,
};

enum i2c_seq_transfer_opt_t
{
  i2c_frist_frame = 0,
  i2c_next_frame = 1,
  i2c_last_frame = 2,
};

struct i2c_config_t
{
  i2c_mode_t i2c_mode = i2c_mode_normal;
  bool is_10bit_addressing = false;
};

static inline hpm_stat_t i2c_init_master(I2C_Type* ptr, uint32_t src_clk_hz,
                                         i2c_config_t* cfg)
{
  (void)src_clk_hz;
  (void)cfg;
  return ptr != nullptr ? status_success : status_invalid_argument;
}

static inline void i2c_reset(I2C_Type* ptr)
{
  if (ptr != nullptr)
  {
    ptr->INTEN = 0U;
    ptr->STATUS = 0U;
    ptr->CTRL = 0U;
    ptr->dma_enabled = false;
  }
}

static inline uint32_t i2c_get_status(I2C_Type* ptr) { return ptr->STATUS; }

static inline void i2c_clear_status(I2C_Type* ptr, uint32_t mask)
{
  ptr->STATUS &= ~mask;
}

static inline void i2c_enable_irq(I2C_Type* ptr, uint32_t mask) { ptr->INTEN |= mask; }

static inline void i2c_disable_irq(I2C_Type* ptr, uint32_t mask) { ptr->INTEN &= ~mask; }

static inline void i2c_clear_fifo(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_dma_enable(I2C_Type* ptr) { ptr->dma_enabled = true; }
static inline void i2c_dma_disable(I2C_Type* ptr) { ptr->dma_enabled = false; }
static inline uint32_t i2c_get_data_count(I2C_Type* ptr) { return ptr->DATA_COUNT; }
static inline void i2c_set_data_count(I2C_Type* ptr, uint32_t count)
{
  ptr->DATA_COUNT = count;
}
static inline void i2c_master_set_slave_address(I2C_Type* ptr, uint16_t addr)
{
  (void)ptr;
  (void)addr;
}
static inline void i2c_set_direction(I2C_Type* ptr, uint32_t dir)
{
  (void)ptr;
  (void)dir;
}
static inline void i2c_master_enable_start_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_disable_start_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_enable_addr_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_disable_addr_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_enable_data_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_disable_data_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_enable_stop_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_disable_stop_phase(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_master_issue_data_transmission(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_enable_10bit_address_mode(I2C_Type* ptr, bool en)
{
  (void)ptr;
  (void)en;
}
static inline bool i2c_get_line_scl_status(I2C_Type* ptr)
{
  (void)ptr;
  return true;
}
static inline bool i2c_get_line_sda_status(I2C_Type* ptr)
{
  (void)ptr;
  return true;
}
static inline void i2c_gen_reset_signal(I2C_Type* ptr, uint32_t clocks)
{
  (void)ptr;
  (void)clocks;
}
static inline uint8_t i2c_read_byte(I2C_Type* ptr)
{
  (void)ptr;
  return 0U;
}
static inline void i2c_write_byte(I2C_Type* ptr, uint8_t byte)
{
  (void)ptr;
  (void)byte;
}
static inline void i2c_respond_ack(I2C_Type* ptr) { (void)ptr; }
static inline void i2c_respond_Nack(I2C_Type* ptr) { (void)ptr; }

static inline hpm_stat_t i2c_master_write(I2C_Type* ptr, uint16_t addr, uint8_t* buf,
                                          uint32_t size)
{
  (void)ptr;
  (void)addr;
  (void)buf;
  (void)size;
  return status_success;
}

static inline hpm_stat_t i2c_master_read(I2C_Type* ptr, uint16_t addr, uint8_t* buf,
                                         uint32_t size)
{
  (void)ptr;
  (void)addr;
  (void)buf;
  (void)size;
  return status_success;
}

static inline hpm_stat_t i2c_master_address_write(I2C_Type* ptr, uint16_t addr,
                                                  uint8_t* addr_buf, uint32_t addr_size,
                                                  uint8_t* buf, uint32_t size)
{
  (void)ptr;
  (void)addr;
  (void)addr_buf;
  (void)addr_size;
  (void)buf;
  (void)size;
  return status_success;
}

static inline hpm_stat_t i2c_master_address_read(I2C_Type* ptr, uint16_t addr,
                                                 uint8_t* addr_buf, uint32_t addr_size,
                                                 uint8_t* buf, uint32_t size)
{
  (void)ptr;
  (void)addr;
  (void)addr_buf;
  (void)addr_size;
  (void)buf;
  (void)size;
  return status_success;
}

static inline hpm_stat_t i2c_master_seq_transmit_check_ack(I2C_Type* ptr, uint16_t addr,
                                                           uint8_t* buf, uint32_t size,
                                                           i2c_seq_transfer_opt_t opt,
                                                           bool check_ack)
{
  (void)ptr;
  (void)addr;
  (void)buf;
  (void)size;
  (void)opt;
  (void)check_ack;
  return status_success;
}

static inline hpm_stat_t i2c_master_seq_receive(I2C_Type* ptr, uint16_t addr,
                                                uint8_t* buf, uint32_t size,
                                                i2c_seq_transfer_opt_t opt)
{
  (void)ptr;
  (void)addr;
  (void)buf;
  (void)size;
  (void)opt;
  return status_success;
}

static inline hpm_stat_t i2c_master_start_dma_write(I2C_Type* ptr, uint16_t addr,
                                                    uint32_t size)
{
  (void)addr;
  ptr->DATA_COUNT = size;
  return status_success;
}

static inline hpm_stat_t i2c_master_start_dma_read(I2C_Type* ptr, uint16_t addr,
                                                   uint32_t size)
{
  (void)addr;
  ptr->DATA_COUNT = size;
  return status_success;
}
