#include "main.h"

#if defined(STM32F0) || defined(STM32G0) || defined(STM32L0)

static inline uint32_t AtomicEnter(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  __DMB();
  return primask;
}

static inline void AtomicExit(uint32_t primask)
{
  __DMB();
  __set_PRIMASK(primask);
}

/* GCC 定长运行时接口有五个参数，使用独立名称避开六参数内建声明。
 * Name the five-argument runtime helper separately from the six-argument builtin. */
__attribute__((weak, used)) _Bool libxr_atomic_compare_exchange_4(
    volatile void* ptr, void* expected, unsigned int desired, int success_memorder,
    int failure_memorder) __asm__("__atomic_compare_exchange_4");

__attribute__((weak, used)) _Bool libxr_atomic_compare_exchange_4(volatile void* ptr,
                                                                  void* expected,
                                                                  unsigned int desired,
                                                                  int success_memorder,
                                                                  int failure_memorder)
{
  UNUSED(success_memorder);
  UNUSED(failure_memorder);

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int expected_val = *(unsigned int*)expected;
  int result;

  const uint32_t primask = AtomicEnter();
  if (*addr == expected_val)
  {
    *addr = desired;
    result = 1;
  }
  else
  {
    *(unsigned int*)expected = *addr;
    result = 0;
  }
  AtomicExit(primask);
  return result;
}

__attribute__((weak, used)) void __atomic_store_4(volatile void* ptr, unsigned int val,
                                                  int memorder)
{
  UNUSED(memorder);

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  const uint32_t primask = AtomicEnter();
  *addr = val;
  AtomicExit(primask);
}

__attribute__((weak, used)) unsigned int __atomic_load_4(const volatile void* ptr,
                                                         int memorder)
{
  UNUSED(memorder);

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int val;
  const uint32_t primask = AtomicEnter();
  val = *addr;
  AtomicExit(primask);
  return val;
}

__attribute__((weak, used)) unsigned int __atomic_exchange_4(volatile void* ptr,
                                                             unsigned int val,
                                                             int memorder)
{
  UNUSED(memorder);

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int old_val;
  const uint32_t primask = AtomicEnter();
  old_val = *addr;
  *addr = val;
  AtomicExit(primask);
  return old_val;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_add_4(volatile void* ptr,
                                                              unsigned int val,
                                                              int memorder)
{
  UNUSED(memorder);

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int old_val;
  const uint32_t primask = AtomicEnter();
  old_val = *addr;
  *addr = old_val + val;
  AtomicExit(primask);
  return old_val;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_sub_4(volatile void* ptr,
                                                              unsigned int val,
                                                              int memorder)
{
  UNUSED(memorder);

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int old_val;
  const uint32_t primask = AtomicEnter();
  old_val = *addr;
  *addr = old_val - val;
  AtomicExit(primask);
  return old_val;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_or_4(volatile void* ptr,
                                                             unsigned int val,
                                                             int memorder)
{
  UNUSED(memorder);
  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  const uint32_t primask = AtomicEnter();
  const unsigned int old_val = *addr;
  *addr = old_val | val;
  AtomicExit(primask);
  return old_val;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_and_4(volatile void* ptr,
                                                              unsigned int val,
                                                              int memorder)
{
  UNUSED(memorder);
  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  const uint32_t primask = AtomicEnter();
  const unsigned int old_val = *addr;
  *addr = old_val & val;
  AtomicExit(primask);
  return old_val;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_xor_4(volatile void* ptr,
                                                              unsigned int val,
                                                              int memorder)
{
  UNUSED(memorder);
  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  const uint32_t primask = AtomicEnter();
  const unsigned int old_val = *addr;
  *addr = old_val ^ val;
  AtomicExit(primask);
  return old_val;
}

#endif
