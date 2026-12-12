#pragma once

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/xattr.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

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
 * @note 指向同一底层镜像文件的写/擦操作须由单一所有者串行发起；构造时固定父目录描述符，
 *       `Write()`/`Erase()` 使用同目录临时文件配合 `renameat()` 原子替换目标目录项的
 *       inode（在权限允许时保留既有属主与属组；若非特权进程无法还原异主文件原属主，仅当原文件
 *       无扩展访问 ACL、原权限含属主读写位且能保留原属组时才以当前有效 UID 提交新
 * inode，同时 保留权限位、POSIX 访问 ACL `system.posix_acl_access` 与 `user.*`
 * 扩展属性；同一底层 文件上的其他独立硬链接及绑定旧 inode
 * 的特权内核标签/租约不会被同步更新）；`fsync(fd)` 确保文件内容落盘，父目录 `fsync`
 * 仅尽力执行，返回 `OK` 不保证目录项在断电后已持久化。 Concurrent write/erase calls
 * against the same backing image must be serialized by a single owner. Construction pins
 * the target's parent-directory descriptor, and `Write()`/`Erase()` use atomic temp-file
 * + `renameat()` replacement (preserving existing owner and group when permitted; if an
 * unprivileged caller cannot restore a foreign owner, replacement proceeds under the
 * caller's effective UID only when the original file has no extended access ACL, grants
 * owner read/write mode bits, and its group can be preserved, while preserving mode bits,
 * `system.posix_acl_access`, and `user.*` xattrs; independent hard links and old-inode
 * kernel leases/MAC state are not updated). File data is flushed via `fsync(fd)`, whereas
 * parent-directory `fsync` is best-effort and returning `OK` does not guarantee
 * directory-entry durability across power loss.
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
    if (path.empty() || path.size() >= PATH_MAX)
    {
      return;
    }

    std::string cur = path;
    int dir_fd = ::open((cur[0] == '/') ? "/" : ".", kDirPinFlags);
    if (dir_fd < 0)
    {
      return;
    }

    for (int hop = 0; hop <= 40; ++hop)
    {
      if (cur.empty() || cur.back() == '/')
      {
        (void)::close(dir_fd);
        return;
      }

      std::vector<std::string> parts;
      size_t pos = 0U;
      while (pos < cur.size())
      {
        while (pos < cur.size() && cur[pos] == '/')
        {
          ++pos;
        }
        if (pos >= cur.size())
        {
          break;
        }
        const size_t next = cur.find('/', pos);
        const size_t len =
            (next == std::string::npos) ? (cur.size() - pos) : (next - pos);
        parts.emplace_back(cur, pos, len);
        pos = (next == std::string::npos) ? cur.size() : (next + 1U);
      }

      if (parts.empty())
      {
        (void)::close(dir_fd);
        return;
      }

      const std::string& base = parts.back();
      if (base == "." || base == "..")
      {
        (void)::close(dir_fd);
        return;
      }

      for (size_t i = 0U; i + 1U < parts.size(); ++i)
      {
        if (parts[i] == ".")
        {
          continue;
        }
        const int next_fd = ::openat(dir_fd, parts[i].c_str(), kDirPinFlags);
        (void)::close(dir_fd);
        if (next_fd < 0)
        {
          return;
        }
        dir_fd = next_fd;
      }

      struct stat st{};
      if (::fstatat(dir_fd, base.c_str(), &st, AT_SYMLINK_NOFOLLOW) != 0)
      {
        if (errno == ENOENT)
        {
          parent_dir_fd_ = dir_fd;
          target_base_ = base;
          return;
        }
        (void)::close(dir_fd);
        return;
      }

      if (S_ISLNK(st.st_mode))
      {
        if (hop == 40)
        {
          (void)::close(dir_fd);
          return;
        }
        char link_buf[PATH_MAX];
        const ssize_t len =
            ::readlinkat(dir_fd, base.c_str(), link_buf, sizeof(link_buf) - 1U);
        if (len <= 0 || static_cast<size_t>(len) >= sizeof(link_buf))
        {
          (void)::close(dir_fd);
          return;
        }
        link_buf[len] = '\0';
        cur.assign(link_buf, static_cast<size_t>(len));
        if (cur[0] == '/')
        {
          (void)::close(dir_fd);
          dir_fd = ::open("/", kDirPinFlags);
          if (dir_fd < 0)
          {
            return;
          }
        }
        continue;
      }

      if (S_ISREG(st.st_mode))
      {
        parent_dir_fd_ = dir_fd;
        target_base_ = base;
        return;
      }

      (void)::close(dir_fd);
      return;
    }

    (void)::close(dir_fd);
  }

  void LoadExistingImage()
  {
    const int fd = ::openat(parent_dir_fd_, target_base_.c_str(), O_RDONLY | O_CLOEXEC);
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

  static bool HasExtendedAccessAcl(int fd, bool& ok_out)
  {
    ok_out = true;
    const ssize_t n = ::fgetxattr(fd, "system.posix_acl_access", nullptr, 0U);
    if (n >= 0)
    {
      return true;
    }
    if (errno == ENODATA || errno == ENOTSUP || errno == EOPNOTSUPP || errno == ENOSYS)
    {
      return false;
    }
    ok_out = false;
    return false;
  }

  static bool RemoveXattrIfPresent(int dst_fd, const char* name, bool required)
  {
    if (::fremovexattr(dst_fd, name) == 0 || errno == ENODATA || errno == ENOTSUP ||
        errno == EOPNOTSUPP || errno == ENOSYS)
    {
      return true;
    }
    return !required && (errno == EPERM || errno == EACCES);
  }

  static bool CopySingleXattr(int src_fd, int dst_fd, const char* name, bool required)
  {
    std::array<char, 256> small_buf{};
    const ssize_t n = ::fgetxattr(src_fd, name, small_buf.data(), small_buf.size());
    if (n >= 0)
    {
      if (::fsetxattr(dst_fd, name, small_buf.data(), static_cast<size_t>(n), 0) == 0)
      {
        return true;
      }
      return !required && (errno == ENOTSUP || errno == EOPNOTSUPP || errno == EPERM ||
                           errno == EACCES);
    }
    if (errno != ERANGE)
    {
      if (errno == ENODATA)
      {
        return RemoveXattrIfPresent(dst_fd, name, required);
      }
      if (errno == ENOTSUP || errno == EOPNOTSUPP || errno == ENOSYS)
      {
        return true;
      }
      return !required && (errno == EPERM || errno == EACCES);
    }
    const ssize_t needed = ::fgetxattr(src_fd, name, nullptr, 0U);
    if (needed < 0)
    {
      if (errno == ENODATA)
      {
        return RemoveXattrIfPresent(dst_fd, name, required);
      }
      if (errno == ENOTSUP || errno == EOPNOTSUPP || errno == ENOSYS)
      {
        return true;
      }
      return !required && (errno == EPERM || errno == EACCES);
    }
    std::vector<char> buf(static_cast<size_t>(needed) + 1U);
    const ssize_t got = ::fgetxattr(src_fd, name, buf.data(), buf.size());
    if (got < 0)
    {
      if (errno == ENODATA)
      {
        return RemoveXattrIfPresent(dst_fd, name, required);
      }
      if (errno == ENOTSUP || errno == EOPNOTSUPP || errno == ENOSYS)
      {
        return true;
      }
      return !required && (errno == EPERM || errno == EACCES);
    }
    if (::fsetxattr(dst_fd, name, buf.data(), static_cast<size_t>(got), 0) == 0)
    {
      return true;
    }
    return !required &&
           (errno == ENOTSUP || errno == EOPNOTSUPP || errno == EPERM || errno == EACCES);
  }

  static bool PreserveExtendedAttributes(int src_fd, int dst_fd, mode_t target_mode,
                                         bool has_access_acl)
  {
    if (::fchmod(dst_fd, target_mode) != 0)
    {
      return false;
    }

    ssize_t list_len = ::flistxattr(src_fd, nullptr, 0U);
    if (list_len > 0)
    {
      std::vector<char> names(static_cast<size_t>(list_len) + 1U);
      list_len = ::flistxattr(src_fd, names.data(), names.size());
      if (list_len < 0)
      {
        if (errno != ENOTSUP && errno != EOPNOTSUPP && errno != ENOSYS)
        {
          return false;
        }
      }
      else
      {
        size_t off = 0U;
        const size_t total = static_cast<size_t>(list_len);
        while (off < total)
        {
          const char* attr_name = names.data() + off;
          const size_t name_len = std::strlen(attr_name);
          off += name_len + 1U;
          if (name_len == 0U || std::strcmp(attr_name, "system.posix_acl_access") == 0)
          {
            continue;
          }
          const bool is_user_attr = (std::strncmp(attr_name, "user.", 5U) == 0);
          if (!CopySingleXattr(src_fd, dst_fd, attr_name, is_user_attr))
          {
            return false;
          }
        }
      }
    }
    else if (list_len < 0 && errno != ENOTSUP && errno != EOPNOTSUPP && errno != ENOSYS)
    {
      return false;
    }

    if (!CopySingleXattr(src_fd, dst_fd, "system.posix_acl_access", true))
    {
      return false;
    }

    if (!has_access_acl)
    {
      struct stat check_st{};
      if (::fstat(dst_fd, &check_st) != 0)
      {
        return false;
      }
      if ((check_st.st_mode & 07777) != target_mode && ::fchmod(dst_fd, target_mode) != 0)
      {
        return false;
      }
    }
    return true;
  }

  static bool WriteAll(int fd, const uint8_t* buf, size_t len)
  {
    size_t written = 0;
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
    ff_chunk.fill(0xFF);
    size_t remaining = len;
    while (remaining > 0)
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
    uid_t target_uid = 0;
    gid_t target_gid = 0;
    bool preserve_attrs = false;
    bool has_access_acl = false;
    int orig_fd = -1;
    struct stat target_st{};
    if (::fstatat(parent_dir_fd_, target_base_.c_str(), &target_st, 0) == 0)
    {
      if (!S_ISREG(target_st.st_mode) ||
          ::faccessat(parent_dir_fd_, target_base_.c_str(), W_OK, AT_EACCESS) != 0)
      {
        return ErrorCode::FAILED;
      }
      orig_fd = ::openat(parent_dir_fd_, target_base_.c_str(), O_RDONLY | O_CLOEXEC);
      if (orig_fd < 0)
      {
        return ErrorCode::FAILED;
      }
      if (::fstat(orig_fd, &target_st) != 0 || !S_ISREG(target_st.st_mode))
      {
        (void)::close(orig_fd);
        return ErrorCode::FAILED;
      }
      bool acl_probe_ok = true;
      has_access_acl = HasExtendedAccessAcl(orig_fd, acl_probe_ok);
      if (!acl_probe_ok)
      {
        (void)::close(orig_fd);
        return ErrorCode::FAILED;
      }
      target_mode = target_st.st_mode & 07777;
      target_uid = target_st.st_uid;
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
        if (orig_fd >= 0)
        {
          (void)::close(orig_fd);
        }
        return ErrorCode::FAILED;
      }
      if (target_base_ == base_buf)
      {
        continue;
      }
      fd = ::openat(parent_dir_fd_, base_buf, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC,
                    target_mode);
      if (fd >= 0 || errno != EEXIST)
      {
        break;
      }
    }
    if (fd < 0)
    {
      if (orig_fd >= 0)
      {
        (void)::close(orig_fd);
      }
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
      else if (tmp_st.st_uid != target_uid)
      {
        if (::fchown(fd, target_uid, target_gid) != 0)
        {
          if (errno != EPERM || has_access_acl ||
              (target_mode & (S_IRUSR | S_IWUSR)) != (S_IRUSR | S_IWUSR))
          {
            ok = false;
          }
          else if (tmp_st.st_gid != target_gid &&
                   ::fchown(fd, static_cast<uid_t>(-1), target_gid) != 0)
          {
            ok = false;
          }
        }
      }
      else if (tmp_st.st_gid != target_gid &&
               ::fchown(fd, static_cast<uid_t>(-1), target_gid) != 0)
      {
        ok = false;
      }
      if (ok && !PreserveExtendedAttributes(orig_fd, fd, target_mode, has_access_acl))
      {
        ok = false;
      }
      (void)::close(orig_fd);
      orig_fd = -1;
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

    if (ok)
    {
      const int verify_rfd = ::openat(parent_dir_fd_, base_buf, O_RDONLY | O_CLOEXEC);
      if (verify_rfd < 0)
      {
        ok = false;
      }
      else
      {
        (void)::close(verify_rfd);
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
