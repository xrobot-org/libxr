#pragma once

#include <stdint.h>

/* 需在平台 CMSIS 头文件之后包含，以提供 __get_PRIMASK / __set_PRIMASK / __disable_irq /
 * __DMB。 Include after the platform CMSIS header providing __get_PRIMASK, __set_PRIMASK,
 * __disable_irq, and __DMB. */

/**
 * @brief 保存中断状态并进入原子操作 / Save interrupt state and enter an atomic operation.
 * @return 进入前的 PRIMASK / PRIMASK before entry.
 */
static inline uint32_t AtomicEnter(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  __DMB();
  return primask;
}

/**
 * @brief 完成原子操作并恢复中断状态 / Finish an atomic operation and restore interrupts.
 * @param primask 进入前的 PRIMASK / PRIMASK saved on entry.
 */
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

/**
 * @brief 提供单核 32 位强比较交换 / Provide single-core 32-bit strong compare-exchange.
 * @param ptr 目标字地址 / Target word address.
 * @param expected 预期值地址，失败时写回实际值 / Expected value, updated on failure.
 * @param desired 成功时写入的新值 / New value on success.
 * @param success_memorder 成功时内存顺序 / Success memory order (ignored).
 * @param failure_memorder 失败时内存顺序 / Failure memory order (ignored).
 * @return 比较相等时返回 1，否则返回 0 / Returns 1 on success, 0 on failure.
 */
__attribute__((weak, used)) _Bool libxr_atomic_compare_exchange_4(volatile void* ptr,
                                                                  void* expected,
                                                                  unsigned int desired,
                                                                  int success_memorder,
                                                                  int failure_memorder)
{
  (void)success_memorder;
  (void)failure_memorder;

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

/**
 * @brief  模拟实现 __atomic_store_4 函数 / Simulate the __atomic_store_4 function
 * @param  ptr 指向原子变量的指针 / Pointer to the atomic variable
 * @param  val 需要存储的新值 / The new value to be stored
 * @param  memorder 内存顺序标志 / Memory order (ignored)
 */
__attribute__((weak, used)) void __atomic_store_4(volatile void* ptr, unsigned int val,
                                                  int memorder)
{
  (void)memorder;

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  const uint32_t primask = AtomicEnter();
  *addr = val;
  AtomicExit(primask);
}

/**
 * @brief  模拟实现 __atomic_load_4 函数 / Simulate the __atomic_load_4 function
 * @param  ptr 指向原子变量的指针 / Pointer to the atomic variable
 * @param  memorder 内存顺序标志 / Memory order (ignored)
 * @return 当前值 / Returns the current value
 */
__attribute__((weak, used)) unsigned int __atomic_load_4(const volatile void* ptr,
                                                         int memorder)
{
  (void)memorder;

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int val;
  const uint32_t primask = AtomicEnter();
  val = *addr;
  AtomicExit(primask);
  return val;
}

/**
 * @brief  模拟实现 __atomic_exchange_4 函数 / Simulate the __atomic_exchange_4 function
 * @param  ptr 指向原子变量的指针 / Pointer to the atomic variable
 * @param  val 需要存储的新值 / The new value to be stored
 * @param  memorder 内存顺序标志 / Memory order (ignored)
 * @return 交换前的旧值 / Returns the old value before exchange
 */
__attribute__((weak, used)) unsigned int __atomic_exchange_4(volatile void* ptr,
                                                             unsigned int val,
                                                             int memorder)
{
  (void)memorder;

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int old_val;
  const uint32_t primask = AtomicEnter();
  old_val = *addr;
  *addr = val;
  AtomicExit(primask);
  return old_val;
}

/**
 * @brief  模拟实现 __atomic_fetch_add_4 函数 / Simulate the __atomic_fetch_add_4 function
 * @param  ptr 指向原子变量的指针 / Pointer to the atomic variable
 * @param  val 需要相加的值 / The value to add
 * @param  memorder 内存顺序标志 / Memory order (ignored)
 * @return 加法前的旧值 / Returns the old value before addition
 */
__attribute__((weak, used)) unsigned int __atomic_fetch_add_4(volatile void* ptr,
                                                              unsigned int val,
                                                              int memorder)
{
  (void)memorder;

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int old_val;
  const uint32_t primask = AtomicEnter();
  old_val = *addr;
  *addr = old_val + val;
  AtomicExit(primask);
  return old_val;
}

/**
 * @brief  模拟实现 __atomic_fetch_sub_4 函数 / Simulate the __atomic_fetch_sub_4 function
 * @param  ptr 指向原子变量的指针 / Pointer to the atomic variable
 * @param  val 需要相减的值 / The value to subtract
 * @param  memorder 内存顺序标志 / Memory order (ignored)
 * @return 减法前的旧值 / Returns the old value before subtraction
 */
__attribute__((weak, used)) unsigned int __atomic_fetch_sub_4(volatile void* ptr,
                                                              unsigned int val,
                                                              int memorder)
{
  (void)memorder;

  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  unsigned int old_val;
  const uint32_t primask = AtomicEnter();
  old_val = *addr;
  *addr = old_val - val;
  AtomicExit(primask);
  return old_val;
}

/**
 * @brief 原子置位并返回原值 / Atomically set bits and return the previous value.
 * @param ptr 目标字地址 / Target word address.
 * @param val 待置位的掩码 / Bits to set.
 * @param memorder 内存顺序，本实现统一使用屏障 / Memory order (always uses barriers).
 * @return 更新前的值 / Value before the update.
 */
__attribute__((weak, used)) unsigned int __atomic_fetch_or_4(volatile void* ptr,
                                                             unsigned int val,
                                                             int memorder)
{
  (void)memorder;
  volatile unsigned int* addr = (volatile unsigned int*)ptr;
  const uint32_t primask = AtomicEnter();
  const unsigned int old_val = *addr;
  *addr = old_val | val;
  AtomicExit(primask);
  return old_val;
}
