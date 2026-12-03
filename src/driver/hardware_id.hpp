#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "libxr_type.hpp"

namespace LibXR
{

/**
 * @brief 硬件唯一标识值类型基类（零堆分配、无虚表、固定容量按值拷贝） /
 *        Fixed-capacity value base class for hardware unique identifiers (zero-heap,
 *        vtable-free, trivially copyable).
 *
 * @note  对象内部固定保留 `MAX_SIZE`（16 B）对齐存储，构造后只读且不持有任何外部指针；
 *        超过 `MAX_SIZE` 或空输入会置为空状态（`Empty() == true`）。
 *        Holds up to `MAX_SIZE` (16 bytes) inline without heap allocation or external
 *        pointers; empty or oversized inputs reset the identifier to empty.
 */
class HardwareID
{
 public:
  /// \cond
  using LibXRDisableRawView = void;
  /// \endcond

  /// 支持的最大原始标识字节数 / Maximum supported raw identifier length in bytes
  static constexpr size_t MAX_SIZE = 16U;

  /**
   * @brief 构造空硬件标识 / Construct an empty hardware identifier
   */
  constexpr HardwareID() noexcept = default;

  /**
   * @brief 从只读原始字节拷贝构造硬件标识 / Construct by copying raw identifier bytes
   * @param raw 原始字节视图；空指针、零长度或超过 `MAX_SIZE` 时构造为空标识 /
   *            Raw byte view; resets to empty if null, zero-sized, or larger than
   * `MAX_SIZE`
   */
  explicit HardwareID(ConstRawData raw) noexcept { Assign(raw.addr_, raw.size_); }

  /// @brief 默认拷贝构造 / Default copy constructor
  HardwareID(const HardwareID&) noexcept = default;
  /// @brief 默认拷贝赋值 / Default copy assignment
  HardwareID& operator=(const HardwareID&) noexcept = default;
  /// @brief 默认移动构造 / Default move constructor
  HardwareID(HardwareID&&) noexcept = default;
  /// @brief 默认移动赋值 / Default move assignment
  HardwareID& operator=(HardwareID&&) noexcept = default;
  /// @brief 默认析构函数 / Default destructor
  ~HardwareID() = default;

  /**
   * @brief 获取只读原始字节视图 / Get a read-only view of the identifier bytes
   * @return 非空时指向当前对象内部存储（仅在 `*this` 存活期间有效）；为空时返回
   * `{nullptr, 0U}` / Points to `*this` storage while valid (only while `*this` remains
   * alive); returns `{nullptr, 0U}` when empty
   */
  [[nodiscard]] ConstRawData Data() const noexcept
  {
    return (size_ > 0U) ? ConstRawData{data_, size_} : ConstRawData{nullptr, 0U};
  }

  /**
   * @brief 获取标识字节长度 / Get identifier length in bytes
   * @return 有效字节数（0..`MAX_SIZE`） / Valid byte count (0..`MAX_SIZE`)
   */
  [[nodiscard]] size_t Size() const noexcept { return size_; }

  /**
   * @brief 检查标识是否为空 / Check whether the identifier is empty
   * @return true 表示无有效标识 / true if empty
   */
  [[nodiscard]] bool Empty() const noexcept { return size_ == 0U; }

 protected:
  /**
   * @brief 从调用方缓冲区拷贝并设置标识内容 / Copy identifier bytes from caller buffer
   * @param addr 源字节地址 / Source buffer address
   * @param size 源字节长度（1..`MAX_SIZE`） / Source byte count (1..`MAX_SIZE`)
   */
  void Assign(const void* addr, size_t size) noexcept
  {
    if (addr == nullptr || size == 0U || size > MAX_SIZE)
    {
      Reset();
      return;
    }
    std::memcpy(data_, addr, size);
    size_ = static_cast<uint8_t>(size);
  }

  /**
   * @brief 清空当前标识 / Reset identifier to empty
   */
  void Reset() noexcept { size_ = 0U; }

 private:
  alignas(4) uint8_t data_[MAX_SIZE]{};
  uint8_t size_ = 0U;
};

}  // namespace LibXR
