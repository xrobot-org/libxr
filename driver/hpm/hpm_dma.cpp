#include "hpm_dma.hpp"

#include <atomic>
#include <cstdint>

#include "hpm_interrupt.h"
#include "libxr_def.hpp"

using namespace LibXR;

namespace
{

constexpr uint32_t DMA_MGR_UNINITIALIZED = 0U;
constexpr uint32_t DMA_MGR_INITIALIZING = 1U;
constexpr uint32_t DMA_MGR_INITIALIZED = 2U;

constinit std::atomic<uint32_t> g_dma_mgr_init_state{DMA_MGR_UNINITIALIZED};

}  // namespace

void HPMDmaManager::EnsureInitialized()
{
  if (g_dma_mgr_init_state.load(std::memory_order_acquire) == DMA_MGR_INITIALIZED)
  {
    return;
  }

  // Mask local interrupts while claiming initialization ownership so a higher-priority
  // task on the same core cannot preempt the winner mid-dma_mgr_init() and spin.
  const uint32_t irq_state =
      disable_global_irq(CSR_MSTATUS_MIE_MASK) & CSR_MSTATUS_MIE_MASK;
  std::atomic_signal_fence(std::memory_order_acq_rel);

  uint32_t expected = DMA_MGR_UNINITIALIZED;
  if (g_dma_mgr_init_state.compare_exchange_strong(expected, DMA_MGR_INITIALIZING,
                                                   std::memory_order_acq_rel,
                                                   std::memory_order_acquire))
  {
    dma_mgr_init();
    DEV_ASSERT((read_csr(CSR_MSTATUS) & CSR_MSTATUS_MIE_MASK) == 0U);
    g_dma_mgr_init_state.store(DMA_MGR_INITIALIZED, std::memory_order_release);
    std::atomic_signal_fence(std::memory_order_acq_rel);
    restore_global_irq(irq_state);
    return;
  }

  std::atomic_signal_fence(std::memory_order_acq_rel);
  restore_global_irq(irq_state);

  if (expected == DMA_MGR_INITIALIZED)
  {
    return;
  }

  while (g_dma_mgr_init_state.load(std::memory_order_acquire) != DMA_MGR_INITIALIZED)
  {
  }
}
