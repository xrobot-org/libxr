#pragma once

#include <cstdint>

#include "hpm_interrupt.h"
#include "hpm_soc.h"

#define DMA_MGR_HANDSHAKE_MODE_NORMAL 0U
#define DMA_MGR_HANDSHAKE_MODE_HANDSHAKE 1U
#define DMA_MGR_ADDRESS_CONTROL_INCREMENT 0U
#define DMA_MGR_ADDRESS_CONTROL_FIXED 1U
#define DMA_MGR_TRANSFER_WIDTH_BYTE 0U

#define DMA_MGR_INTERRUPT_MASK_TC 0x01U
#define DMA_MGR_INTERRUPT_MASK_ERROR 0x02U
#define DMA_MGR_INTERRUPT_MASK_ABORT 0x04U
#define DMA_MGR_INTERRUPT_MASK_ALL 0xFFU

typedef void (*dma_mgr_chn_cb_t)(DMA_Type* base, uint32_t channel, void* cb_data_ptr);

struct dma_resource_t
{
  DMA_Type* base;
  uint32_t channel;
  int32_t irq_num;
};

struct dma_mgr_chn_conf_t
{
  uint32_t src_width;
  uint32_t dst_width;
  bool en_dmamux;
  uint32_t dmamux_src;
  uint32_t interrupt_mask;
};

void dma_mgr_init(void);
hpm_stat_t dma_mgr_request_resource(dma_resource_t* resource);
hpm_stat_t dma_mgr_release_resource(const dma_resource_t* resource);
void dma_mgr_get_default_chn_config(dma_mgr_chn_conf_t* config);
hpm_stat_t dma_mgr_setup_channel(const dma_resource_t* resource,
                                 const dma_mgr_chn_conf_t* config);
hpm_stat_t dma_mgr_install_chn_tc_callback(const dma_resource_t* resource,
                                           dma_mgr_chn_cb_t cb, void* cb_data_ptr);
hpm_stat_t dma_mgr_install_chn_error_callback(const dma_resource_t* resource,
                                              dma_mgr_chn_cb_t cb, void* cb_data_ptr);
hpm_stat_t dma_mgr_install_chn_abort_callback(const dma_resource_t* resource,
                                              dma_mgr_chn_cb_t cb, void* cb_data_ptr);
hpm_stat_t dma_mgr_enable_chn_irq(const dma_resource_t* resource, uint32_t irq_mask);
hpm_stat_t dma_mgr_enable_dma_irq_with_priority(const dma_resource_t* resource,
                                                uint32_t priority);
hpm_stat_t dma_mgr_enable_channel(const dma_resource_t* resource);
hpm_stat_t dma_mgr_disable_channel(const dma_resource_t* resource);
hpm_stat_t dma_mgr_set_chn_src_addr(const dma_resource_t* resource, uint32_t addr);
hpm_stat_t dma_mgr_set_chn_dst_addr(const dma_resource_t* resource, uint32_t addr);
hpm_stat_t dma_mgr_set_chn_src_work_mode(const dma_resource_t* resource, uint32_t mode);
hpm_stat_t dma_mgr_set_chn_dst_work_mode(const dma_resource_t* resource, uint32_t mode);
hpm_stat_t dma_mgr_set_chn_src_addr_ctrl(const dma_resource_t* resource, uint32_t ctrl);
hpm_stat_t dma_mgr_set_chn_dst_addr_ctrl(const dma_resource_t* resource, uint32_t ctrl);
hpm_stat_t dma_mgr_set_chn_src_width(const dma_resource_t* resource, uint32_t width);
hpm_stat_t dma_mgr_set_chn_dst_width(const dma_resource_t* resource, uint32_t width);
hpm_stat_t dma_mgr_set_chn_transize(const dma_resource_t* resource, uint32_t size);
void dma_clear_transfer_status(DMA_Type* base, uint32_t channel);
