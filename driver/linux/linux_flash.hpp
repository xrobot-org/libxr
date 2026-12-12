#pragma once

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "flash.hpp"
#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "libxr_type.hpp"

namespace LibXR
{
/**
 * @brief Linux 二进制文件闪存实现 / Linux binary-file flash implementation
 *
 * @tparam FLASH_SIZE 闪存容量（字节） / Flash size in bytes
 * @note
 * 指向同一底层镜像文件的写/擦操作须由单一所有者串行发起；构造时解析既有符号链接并固定
 *       父目录描述符。仅支持普通本地常规文件或指向既有常规文件的符号链接（不支持悬空符号链接、
 *       非文件目标及并发写入同一镜像）。`Write()`/`Erase()` 使用同目录临时文件配合
 * `fsync(fd)` 与 `renameat()` 原子替换目标文件，保留基础 POSIX
 * 权限位（`fchmod`）并在权限允许时 尽力保留原属组（属组已匹配或非特权遇 `EPERM`
 * 时跳过）。明确不保留异主 UID 属主、POSIX
 *       ACL、扩展属性（`xattr`）、同一底层文件的独立硬链接及绑定旧 inode
 * 的内核租约/标签； 父目录 `fsync` 仅尽力执行，返回 `OK` 不保证目录项在断电后已持久化。
 *       Concurrent write/erase calls against the same backing image must be serialized by
 *       a single owner. Construction resolves existing symlinks and pins the target's
 *       parent-directory descriptor. Only local regular files (or existing symlinks to
 *       regular files) are supported; dangling symlinks, non-regular targets, and
 *       concurrent writers on the same image are unsupported. `Write()`/`Erase()` use
 *       same-directory temp-file + `fsync(fd)` + `renameat()` atomic replacement,
 *       preserving basic POSIX mode bits (`fchmod`) and best-effort group ownership
 *       (`fchown`, skipping when already matched or on `EPERM`). Foreign UID ownership,
 *       POSIX ACLs, extended attributes (`xattr`), independent hard links, and old-inode
 *       kernel leases/labels are explicitly not preserved. Parent-directory `fsync` is
 *       best-effort; returning `OK` does not guarantee directory-entry power-loss
 *       durability.
 */
template <size_t FLASH_SIZE>
class LinuxBinaryFileFlash : public Flash
{
 public:
  /**
   * @brief 构造 Linux 文件闪存对象 / Construct Linux file-backed flash
   *
   * @param file_path 二进制文件路径 / Binary file path
   * @param min_erase_size 最小擦除块大小 / Minimum erase block size
   * @param min_write_size 最小写入块大小 / Minimum write block size
   * @param write_order_check 写入顺序检查开关 / Enable write order check
   * @param write_as_one_check 写入一致性检查开关 / Enable write consistency check
   */
  LinuxBinaryFileFlash(const std::string& file_path,
                       size_t min_erase_size = FLASH_SIZE / 2,
                       size_t min_write_size = sizeof(uint8_t),
                       bool write_order_check = false, bool write_as_one_check = false)
      : Flash(min_erase_size, min_write_size, RawData(&flash_area_, sizeof(flash_area_))),
        write_order_check_(write_order_check),
        write_as_one_check_(write_as_one_check)
  {
    ASSERT(min_erase_size > 0U);
    ASSERT(min_write_size > 0U);
    ResolveAndPinTarget(file_path);
    if (parent_dir_fd_ >= 0 && !target_base_.empty())
    {
      LoadExistingImage();
    }
  }

  /**
   * @brief 析构并关闭固定的父目录描述符 / Destruct and close pinned parent-directory fd
   */
  ~LinuxBinaryFileFlash() { ClosePinnedTarget(); }

  /// 禁止拷贝构造 / Copy construction disabled.
  LinuxBinaryFileFlash(const LinuxBinaryFileFlash&) = delete;
  /// 禁止拷贝赋值 / Copy assignment disabled.
  LinuxBinaryFileFlash& operator=(const LinuxBinaryFileFlash&) = delete;
  /// 禁止移动构造（基类持有内部缓冲区地址） / Move construction disabled.
  LinuxBinaryFileFlash(LinuxBinaryFileFlash&&) = delete;
  /// 禁止移动赋值（基类持有内部缓冲区地址） / Move assignment disabled.
  LinuxBinaryFileFlash& operator=(LinuxBinaryFileFlash&&) = delete;

  /**
   * @brief 从内存缓存读取闪存数据 / Read flash data from in-memory buffer
   *
   * @param offset 相对闪存起始地址的偏移 / Offset from flash base
   * @param data 接收读取数据的缓冲区 / Buffer receiving read data
   * @return ErrorCode 初始化/加载成功时返回 `Flash::Read()` 结果，否则返回 `FAILED` /
   *         `Flash::Read()` result when initialized, or `FAILED` if init/load failed
   */
  ErrorCode Read(size_t offset, RawData data) override
  {
    if (parent_dir_fd_ < 0 || target_base_.empty())
    {
      return ErrorCode::FAILED;
    }
    return Flash::Read(offset, data);
  }

  /**
   * @brief 擦除闪存区域 / Erase flash area
   *
   * @param offset 相对闪存起始地址的偏移 / Offset from flash base
   * @param size 擦除长度 / Erase size
   * @return ErrorCode 错误码 / Error code
   */
  ErrorCode Erase(size_t offset, size_t size) override
  {
    ASSERT(offset % MinEraseSize() == 0);
    ASSERT(size % MinEraseSize() == 0);

    if (offset > flash_area_.size() || size > flash_area_.size() - offset)
    {
      return ErrorCode::OUT_OF_RANGE;
    }

    if (WriteImageToFile(offset, size, nullptr) != ErrorCode::OK)
    {
      return ErrorCode::FAILED;
    }

    if (size > 0)
    {
      Memory::FastSet(flash_area_.data() + offset, 0xFF, size);
    }
    return ErrorCode::OK;
  }

  /**
   * @brief 写入闪存数据 / Write flash data
   *
   * @param offset 相对闪存起始地址的偏移 / Offset from flash base
   * @param data 写入数据 / Data to write
   * @return ErrorCode 错误码 / Error code
   */
  ErrorCode Write(size_t offset, ConstRawData data) override
  {
    if (offset > flash_area_.size() || data.size_ > flash_area_.size() - offset)
    {
      return ErrorCode::OUT_OF_RANGE;
    }

    if (data.size_ > 0 && data.addr_ == nullptr)
    {
      return ErrorCode::ARG_ERR;
    }

    if (offset % MinWriteSize() != 0 || data.size_ % MinWriteSize() != 0)
    {
      return ErrorCode::FAILED;
    }

    if (write_order_check_)
    {
      ASSERT(offset % MinEraseSize() == 0);
    }

    uint8_t* dst = flash_area_.data() + offset;
    const uint8_t* src = static_cast<const uint8_t*>(data.addr_);

    if (write_as_one_check_)
    {
      for (size_t i = 0; i < data.size_; ++i)
      {
        if ((~dst[i] & src[i]))
        {
          return ErrorCode::FAILED;
        }
      }
    }

    if (WriteImageToFile(offset, data.size_, src) != ErrorCode::OK)
    {
      return ErrorCode::FAILED;
    }

    if (data.size_ > 0)
    {
      Memory::FastCopy(dst, src, data.size_);
    }
    return ErrorCode::OK;
  }

 private:
#ifdef O_PATH
  static constexpr int kDirPinFlags = O_PATH | O_DIRECTORY | O_CLOEXEC;
#else
  static constexpr int kDirPinFlags = O_RDONLY | O_DIRECTORY | O_CLOEXEC;
#endif

  int parent_dir_fd_ = -1;
  std::string target_base_;
  std::array<uint8_t, FLASH_SIZE> flash_area_ = {};
  bool write_order_check_;
  bool write_as_one_check_;

  void ClosePinnedTarget()
  {
    if (parent_dir_fd_ >= 0)
    {
      (void)::close(parent_dir_fd_);
      parent_dir_fd_ = -1;
    }
    target_base_.clear();
  }

  void ResolveAndPinTarget(const std::string& path)
  {
    if (path.empty() || path.size() >= PATH_MAX || path.back() == '/')
    {
      return;
    }

    std::string target_path;
    struct stat lst{};
    if (::lstat(path.c_str(), &lst) == 0)
    {
      if (S_ISLNK(lst.st_mode))
      {
        char resolved[PATH_MAX];
        if (::realpath(path.c_str(), resolved) == nullptr)
        {
          return;
        }
        struct stat tst{};
        if (::lstat(resolved, &tst) != 0 || !S_ISREG(tst.st_mode))
        {
          return;
        }
        target_path = resolved;
      }
      else if (S_ISREG(lst.st_mode))
      {
        target_path = path;
      }
      else
      {
        return;
      }
    }
    else if (errno == ENOENT)
    {
      target_path = path;
    }
    else
    {
      return;
    }

    const size_t slash = target_path.find_last_of('/');
    const std::string dir_path =
        (slash == std::string::npos)
            ? std::string(".")
            : ((slash == 0U) ? std::string("/") : target_path.substr(0U, slash));
    const std::string base =
        (slash == std::string::npos) ? target_path : target_path.substr(slash + 1U);
    if (base.empty() || base == "." || base == "..")
    {
      return;
    }

    target_base_ = base;
    const int dir_fd = ::open(dir_path.c_str(), kDirPinFlags);
    if (dir_fd < 0)
    {
      target_base_.clear();
      return;
    }
    parent_dir_fd_ = dir_fd;
  }

  void LoadExistingImage()
  {
    const int fd =
        ::openat(parent_dir_fd_, target_base_.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0)
    {
      if (errno != ENOENT)
      {
        ClosePinnedTarget();
      }
      return;
    }

    struct stat st{};
    if (::fstat(fd, &st) != 0 || !S_ISREG(st.st_mode))
    {
      (void)::close(fd);
      ClosePinnedTarget();
      return;
    }

    size_t total = 0U;
    while (total < flash_area_.size())
    {
      const ssize_t rc =
          ::read(fd, flash_area_.data() + total, flash_area_.size() - total);
      if (rc > 0)
      {
        total += static_cast<size_t>(rc);
      }
      else if (rc == 0)
      {
        break;
      }
      else if (errno == EINTR)
      {
        continue;
      }
      else
      {
        flash_area_.fill(0);
        ClosePinnedTarget();
        break;
      }
    }
    (void)::close(fd);
  }

  static bool WriteAll(int fd, const uint8_t* buf, size_t len)
  {
    size_t written = 0U;
    while (written < len)
    {
      const ssize_t rc = ::write(fd, buf + written, len - written);
      if (rc > 0)
      {
        written += static_cast<size_t>(rc);
      }
      else if (rc < 0 && errno == EINTR)
      {
        continue;
      }
      else
      {
        return false;
      }
    }
    return true;
  }

  static bool WriteEraseFill(int fd, size_t len)
  {
    std::array<uint8_t, 256> ff_chunk;
    ff_chunk.fill(0xFFU);
    size_t remaining = len;
    while (remaining > 0U)
    {
      const size_t chunk = (remaining < ff_chunk.size()) ? remaining : ff_chunk.size();
      if (!WriteAll(fd, ff_chunk.data(), chunk))
      {
        return false;
      }
      remaining -= chunk;
    }
    return true;
  }

  ErrorCode WriteImageToFile(size_t op_offset, size_t op_size, const uint8_t* write_data)
  {
    if (parent_dir_fd_ < 0 || target_base_.empty())
    {
      return ErrorCode::FAILED;
    }

    mode_t target_mode = 0666;
    gid_t target_gid = 0;
    bool preserve_attrs = false;
    struct stat target_st{};
    if (::fstatat(parent_dir_fd_, target_base_.c_str(), &target_st,
                  AT_SYMLINK_NOFOLLOW) == 0)
    {
      if (!S_ISREG(target_st.st_mode) ||
          ::faccessat(parent_dir_fd_, target_base_.c_str(), W_OK, AT_EACCESS) != 0)
      {
        return ErrorCode::FAILED;
      }
      target_mode = target_st.st_mode & 07777;
      target_gid = target_st.st_gid;
      preserve_attrs = true;
    }
    else if (errno != ENOENT)
    {
      return ErrorCode::FAILED;
    }

    int fd = -1;
    static std::atomic<uint32_t> tmp_seq{0U};
    const unsigned long pid = static_cast<unsigned long>(::getpid());
    char base_buf[64];
    for (int attempt = 0; attempt < 128; ++attempt)
    {
      const uint32_t seq = tmp_seq.fetch_add(1U, std::memory_order_relaxed);
      const int bn = std::snprintf(base_buf, sizeof(base_buf), ".libxr_flash_tmp.%lu.%u",
                                   pid, static_cast<unsigned>(seq));
      if (bn <= 0 || static_cast<size_t>(bn) >= sizeof(base_buf))
      {
        return ErrorCode::FAILED;
      }
      if (target_base_ == base_buf)
      {
        continue;
      }
      fd = ::openat(parent_dir_fd_, base_buf, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC,
                    preserve_attrs ? static_cast<mode_t>(0600) : target_mode);
      if (fd >= 0 || errno != EEXIST)
      {
        break;
      }
    }
    if (fd < 0)
    {
      return ErrorCode::FAILED;
    }

    bool ok = true;
    if (preserve_attrs)
    {
      struct stat tmp_st{};
      if (::fstat(fd, &tmp_st) != 0)
      {
        ok = false;
      }
      else if (tmp_st.st_gid != target_gid &&
               ::fchown(fd, static_cast<uid_t>(-1), target_gid) != 0 && errno != EPERM)
      {
        ok = false;
      }
      if (ok && ::fchmod(fd, target_mode) != 0)
      {
        ok = false;
      }
    }

    const size_t suffix_offset = op_offset + op_size;
    const size_t suffix_size = flash_area_.size() - suffix_offset;

    if (ok)
    {
      ok = WriteAll(fd, flash_area_.data(), op_offset);
    }
    if (ok)
    {
      ok = (write_data != nullptr) ? WriteAll(fd, write_data, op_size)
                                   : WriteEraseFill(fd, op_size);
    }
    if (ok)
    {
      ok = WriteAll(fd, flash_area_.data() + suffix_offset, suffix_size);
    }
    while (ok && ::fsync(fd) < 0)
    {
      if (errno != EINTR)
      {
        ok = false;
      }
    }

    const int close_rc = ::close(fd);
    fd = -1;
    if (!ok || close_rc < 0 ||
        ::renameat(parent_dir_fd_, base_buf, parent_dir_fd_, target_base_.c_str()) != 0)
    {
      (void)::unlinkat(parent_dir_fd_, base_buf, 0);
      return ErrorCode::FAILED;
    }

    // renameat 成功后新镜像已原子生效；父目录 fsync 为尽力而为以增强目录项掉电持久性，
    // 不回滚或误报失败以保持 flash_area_ 与磁盘镜像一致。
    // After renameat succeeds the new image is committed; parent directory fsync is
    // best-effort for directory-entry durability so flash_area_ stays consistent.
    const int sync_dir_fd =
        ::openat(parent_dir_fd_, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (sync_dir_fd >= 0)
    {
      while (::fsync(sync_dir_fd) < 0 && errno == EINTR)
      {
      }
      (void)::close(sync_dir_fd);
    }

    return ErrorCode::OK;
  }
};
}  // namespace LibXR
