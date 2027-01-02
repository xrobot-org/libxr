#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "libxr_assert.hpp"
#include "libxr_type.hpp"  // RawData

namespace LibXR
{
/**
 * @brief 双缓冲区管理（DMA/USB 流水线发送） / Double buffer manager (DMA/USB
 *        pipelined TX)
 */
class DoubleBuffer
{
 public:
  /// @brief 默认构造未初始化的双缓冲 / Default-construct uninitialized double buffer
  DoubleBuffer() = default;

  /**
   * @brief 从连续内存构造两个等长缓冲区 / Construct from one contiguous memory block
   * @pre 同 `Init()`（空缓冲允许 `nullptr + 0`） / Same as `Init()` (`nullptr + 0`
   *      allowed for empty buffer)
   */
  explicit DoubleBuffer(const LibXR::RawData& raw_data);

  /**
   * @brief 绑定连续存储并重置状态（空缓冲允许 `nullptr + 0`） / Bind backing storage
   *        and reset state (`nullptr + 0` allowed for empty buffer)
   * @pre 非空时 `addr_` 非空且按 `alignof(size_t)` 对齐，`size_` 为
   *      `2 * alignof(size_t)` 的正整数倍，且底层存储在绑定期间持续有效。
   *      When non-empty, `addr_` must be non-null and `alignof(size_t)`-aligned,
   *      `size_` must be a positive multiple of `2 * alignof(size_t)`, and storage
   *      must remain valid while bound.
   */
  void Init(const LibXR::RawData& raw_data);

  /// @brief 重置 active/pending 状态，保留已绑定存储 / Reset state, keep backing
  void Reset();

  /// @brief 获取当前活动缓冲区指针 / Get active buffer pointer
  uint8_t* ActiveBuffer() const;

  /// @brief 获取备用缓冲区指针 / Get pending buffer pointer
  uint8_t* PendingBuffer() const;

  /// @brief 获取指定块 (0 或 1) 缓冲区指针 / Get pointer to block 0 or 1
  uint8_t* Buffer(int block) const;

  /// @brief 获取单个缓冲区字节数 / Get size of each buffer in bytes
  size_t Size() const;

  /// @brief 若 pending 有效则切换到备用缓冲区 / Switch to pending buffer if valid
  void Switch();

  /// @brief 是否有待切换的 pending 数据 / Whether pending buffer is valid
  bool HasPending() const;

  /// @brief 手动标记 pending 有效 / Manually mark pending buffer as ready
  void EnablePending();

  /// @brief 获取 pending 缓冲区有效字节数 / Get valid pending length
  size_t GetPendingLength() const;

  /// @brief 获取 active 缓冲区有效字节数 / Get valid active length
  size_t GetActiveLength() const { return active_len_; }

  /// @brief 设置 pending 缓冲区有效字节数 / Set pending buffer length
  void SetPendingLength(size_t length) { pending_len_ = length; }

  /// @brief 设置 active 缓冲区有效字节数 / Set active buffer length
  void SetActiveLength(size_t length) { active_len_ = length; }

  /// @brief 翻转活动块编号 / Flip active block index
  void FlipActiveBlock() { active_ ^= 1; }

  /// @brief 获取当前活动块编号 / Get active block index
  int ActiveBlock() const { return active_; }

  /// @brief 设置活动块（true: 1, false: 0） / Set active block (true: 1, false: 0)
  void SetActiveBlock(bool block) { active_ = block ? 1 : 0; }

 private:
  uint8_t* buffer_[2] = {nullptr, nullptr};  ///< 双缓冲区指针 / Double buffer pointers
  size_t size_ = 0;                          ///< 单个缓冲区大小 / Size of each buffer
  int active_ = 0;  ///< 当前活动缓冲区编号 / Index of active buffer
  bool pending_valid_ =
      false;                ///< 标记备用区是否准备好 / Whether pending buffer is ready
  size_t active_len_ = 0;   ///< 当前活动缓冲区有效数据长度 / Length of active data
  size_t pending_len_ = 0;  ///< 备用缓冲区有效数据长度 / Length of pending data
};
}  // namespace LibXR
