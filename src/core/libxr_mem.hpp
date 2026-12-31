#pragma once
#include <cstdint>
#include <cstdio>

namespace LibXR
{
/**
 * @class Memory
 * @brief 静态内存操作工具 / Static memory-operation utilities
 */
class Memory
{
 public:
  /// 快速内存拷贝 / Fast memory copy
  static void FastCopy(void* dst, const void* src, size_t size);

  /**
   * @brief 内存搬移（支持重叠区间） / Memory move (safe for overlapping ranges)
   * @param dst 目标地址 / Destination address
   * @param src 源地址 / Source address
   * @param size 搬移大小 / Move size
   */
  static void FastMove(void* dst, const void* src, size_t size);

  /// 快速内存填充 / Fast memory fill
  static void FastSet(void* dst, uint8_t value, size_t size);

  /// 快速内存比较 / Fast memory comparison
  static int FastCmp(const void* a, const void* b, size_t size);
};
}  // namespace LibXR
