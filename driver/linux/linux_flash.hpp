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
#include <utility>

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
 * @note 指向同一镜像的写/擦须由单一所有者串行发起；仅支持本地常规文件或指向常规文件的
 *       符号链接（不支持悬空链接与非文件目标），构造时固定父目录描述符。`Write()`/`Erase()`
 *       通过同目录临时文件 + `fsync(fd)` + `renameat()` 原子替换，保留基础 POSIX 权限位
 *       （`fchmod`，特殊位受内核写入规则约束）并尽力保留属组（`fchown`，已匹配或
 *       `EPERM` 跳过）；不保留异主 UID、ACL、`xattr`、硬链接及旧 inode 租约，父目录
 *       `fsync` 尽力而为。
 *       Write/erase calls on one image must be serialized by a single owner. Supports
 *       local regular files or existing symlinks to them (dangling/non-regular targets
 *       fail), pinning the parent-dir fd on construction. `Write()`/`Erase()` atomically
 *       replace via temp file + `fsync(fd)` + `renameat()`, preserving basic POSIX mode
 *       bits (`fchmod`; special bits follow kernel write rules) and best-effort group
 *       (`fchown`, skip if matched/`EPERM`); foreign UID/ACL/`xattr`/hard-links/
 *       old-inode leases are not preserved; parent `fsync` is best-effort.
 */
template <size_t FLASH_SIZE>
class LinuxBinaryFileFlash : public Flash
{
 public:
  /// @brief 构造 Linux 文件闪存对象 / Construct Linux file-backed flash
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
    if (IsInitialized())
    {
      LoadExistingImage();
    }
  }

  /// 析构并关闭固定的父目录描述符 / Destruct and close pinned parent-directory fd
  ~LinuxBinaryFileFlash() = default;

  /// 禁止拷贝构造 / Copy construction disabled.
  LinuxBinaryFileFlash(const LinuxBinaryFileFlash&) = delete;
  /// 禁止拷贝赋值 / Copy assignment disabled.
  LinuxBinaryFileFlash& operator=(const LinuxBinaryFileFlash&) = delete;
  /// 禁止移动构造（基类持有内部缓冲区地址） / Move construction disabled.
  LinuxBinaryFileFlash(LinuxBinaryFileFlash&&) = delete;
  /// 禁止移动赋值（基类持有内部缓冲区地址） / Move assignment disabled.
  LinuxBinaryFileFlash& operator=(LinuxBinaryFileFlash&&) = delete;

  /// @brief 初始化成功时检查边界并从内存缓存读取数据 /
  ///        Validate bounds and read from in-memory buffer when initialized
  ErrorCode Read(size_t offset, RawData data) override
  {
    if (!IsInitialized())
    {
      return ErrorCode::FAILED;
    }
    if (!InRange(offset, data.size_))
    {
      return ErrorCode::OUT_OF_RANGE;
    }
    if (data.size_ > 0 && data.addr_ == nullptr)
    {
      return ErrorCode::ARG_ERR;
    }
    return (data.size_ == 0U) ? ErrorCode::OK : Flash::Read(offset, data);
  }

  /// @brief 擦除闪存区域并原子落盘 / Erase flash area and commit atomically
  ErrorCode Erase(size_t offset, size_t size) override
  {
    ASSERT(offset % MinEraseSize() == 0);
    ASSERT(size % MinEraseSize() == 0);

    if (!InRange(offset, size))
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

  /// @brief 写入闪存数据并原子落盘 / Write flash data and commit atomically
  ErrorCode Write(size_t offset, ConstRawData data) override
  {
    if (!InRange(offset, data.size_))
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
        if ((~dst[i] & src[i]) != 0U)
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
  static constexpr int DIR_PIN_FLAGS = O_PATH | O_DIRECTORY | O_CLOEXEC;
#else
  static constexpr int DIR_PIN_FLAGS = O_RDONLY | O_DIRECTORY | O_CLOEXEC;
#endif

  struct ScopedFd
  {
    int fd = -1;
    explicit ScopedFd(int f = -1) : fd(f) {}
    ~ScopedFd() { Reset(); }
    ScopedFd(const ScopedFd&) = delete;
    ScopedFd& operator=(const ScopedFd&) = delete;

    void Reset(int next = -1)
    {
      const int prev = std::exchange(fd, next);
      if (prev >= 0)
      {
        (void)::close(prev);
      }
    }

    int Release() { return std::exchange(fd, -1); }
    explicit operator bool() const { return fd >= 0; }
  };

  ScopedFd parent_dir_fd_;
  std::string target_base_;
  std::array<uint8_t, FLASH_SIZE> flash_area_ = {};
  bool write_order_check_;
  bool write_as_one_check_;

  bool IsInitialized() const
  {
    return static_cast<bool>(parent_dir_fd_) && !target_base_.empty();
  }

  bool InRange(size_t offset, size_t size) const
  {
    return offset <= flash_area_.size() && size <= flash_area_.size() - offset;
  }

  void ResetPinnedTarget()
  {
    parent_dir_fd_.Reset();
    target_base_.clear();
  }

  void ResolveAndPinTarget(const std::string& path)
  {
    if (path.empty() || path.size() >= PATH_MAX || path.back() == '/')
    {
      return;
    }

    std::string target_path = path;
    struct stat lst{};
    if (::lstat(path.c_str(), &lst) == 0)
    {
      if (S_ISLNK(lst.st_mode))
      {
        char resolved[PATH_MAX];
        struct stat tst{};
        if (::realpath(path.c_str(), resolved) == nullptr ||
            ::lstat(resolved, &tst) != 0 || !S_ISREG(tst.st_mode))
        {
          return;
        }
        target_path = resolved;
      }
      else if (!S_ISREG(lst.st_mode))
      {
        return;
      }
    }
    else if (errno != ENOENT)
    {
      return;
    }

    const size_t slash = target_path.find_last_of('/');
    std::string dir_path = ".";
    if (slash != std::string::npos)
    {
      dir_path = target_path.substr(0U, (slash == 0U) ? 1U : slash);
    }
    const std::string base =
        (slash == std::string::npos) ? target_path : target_path.substr(slash + 1U);
    if (base.empty() || base == "." || base == "..")
    {
      return;
    }

    const int dir_fd = ::open(dir_path.c_str(), DIR_PIN_FLAGS);
    if (dir_fd >= 0)
    {
      parent_dir_fd_.Reset(dir_fd);
      target_base_ = base;
    }
  }

  void LoadExistingImage()
  {
    ScopedFd fd(::openat(parent_dir_fd_.fd, target_base_.c_str(),
                         O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
    if (!fd && errno == ENOENT)
    {
      return;
    }

    struct stat st{};
    if (!fd || ::fstat(fd.fd, &st) != 0 || !S_ISREG(st.st_mode))
    {
      ResetPinnedTarget();
      return;
    }

    size_t total = 0U;
    while (total < flash_area_.size())
    {
      const ssize_t rc =
          ::read(fd.fd, flash_area_.data() + total, flash_area_.size() - total);
      if (rc > 0)
      {
        total += static_cast<size_t>(rc);
      }
      else if (rc == 0)
      {
        break;
      }
      else if (errno != EINTR)
      {
        flash_area_.fill(0);
        ResetPinnedTarget();
        return;
      }
    }
  }

  static bool FsyncFd(int fd)
  {
    while (::fsync(fd) < 0)
    {
      if (errno != EINTR)
      {
        return false;
      }
    }
    return true;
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
      else if (rc == 0 || errno != EINTR)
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
    for (size_t rem = len; rem > 0U;)
    {
      const size_t chunk = (rem < ff_chunk.size()) ? rem : ff_chunk.size();
      if (!WriteAll(fd, ff_chunk.data(), chunk))
      {
        return false;
      }
      rem -= chunk;
    }
    return true;
  }

  ErrorCode WriteImageToFile(size_t op_offset, size_t op_size, const uint8_t* write_data)
  {
    if (!IsInitialized())
    {
      return ErrorCode::FAILED;
    }

    mode_t target_mode = 0666;
    gid_t target_gid = 0;
    bool preserve_attrs = false;
    struct stat target_st{};
    if (::fstatat(parent_dir_fd_.fd, target_base_.c_str(), &target_st,
                  AT_SYMLINK_NOFOLLOW) == 0)
    {
      if (!S_ISREG(target_st.st_mode) ||
          ::faccessat(parent_dir_fd_.fd, target_base_.c_str(), W_OK, AT_EACCESS) != 0)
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

    ScopedFd fd;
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
      const mode_t mode = preserve_attrs ? static_cast<mode_t>(0600) : target_mode;
      const int opened = ::openat(parent_dir_fd_.fd, base_buf,
                                  O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, mode);
      if (opened >= 0 || errno != EEXIST)
      {
        fd.Reset(opened);
        break;
      }
    }
    if (!fd)
    {
      return ErrorCode::FAILED;
    }

    bool ok = true;
    if (preserve_attrs)
    {
      struct stat tmp_st{};
      const bool stat_ok = (::fstat(fd.fd, &tmp_st) == 0);
      const bool gid_ok =
          stat_ok &&
          (tmp_st.st_gid == target_gid ||
           ::fchown(fd.fd, static_cast<uid_t>(-1), target_gid) == 0 || errno == EPERM);
      ok = gid_ok && (::fchmod(fd.fd, target_mode) == 0);
    }

    const size_t suffix_offset = op_offset + op_size;
    ok = ok && WriteAll(fd.fd, flash_area_.data(), op_offset) &&
         ((write_data != nullptr) ? WriteAll(fd.fd, write_data, op_size)
                                  : WriteEraseFill(fd.fd, op_size)) &&
         WriteAll(fd.fd, flash_area_.data() + suffix_offset,
                  flash_area_.size() - suffix_offset) &&
         FsyncFd(fd.fd);

    const int close_rc = ::close(fd.Release());
    if (!ok || close_rc < 0 ||
        ::renameat(parent_dir_fd_.fd, base_buf, parent_dir_fd_.fd,
                   target_base_.c_str()) != 0)
    {
      (void)::unlinkat(parent_dir_fd_.fd, base_buf, 0);
      return ErrorCode::FAILED;
    }

    // renameat 成功后新镜像已原子生效；父目录 fsync 为尽力而为。
    // Image is committed after renameat; parent-dir fsync is best-effort.
    ScopedFd sync_dir_fd(
        ::openat(parent_dir_fd_.fd, ".", O_RDONLY | O_DIRECTORY | O_CLOEXEC));
    if (sync_dir_fd)
    {
      (void)FsyncFd(sync_dir_fd.fd);
    }
    return ErrorCode::OK;
  }
};
}  // namespace LibXR
