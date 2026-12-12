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
#include <cstring>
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
 * @note 指向同一底层镜像文件的写/擦操作须由单一所有者串行发起；`Write()`/`Erase()`
 *       使用同目录临时文件配合 `renameat()` 原子替换目标目录项的
 * inode（以保证写入安全）， 同一底层文件上的其他独立硬链接不会被同步更新；`fsync(fd)`
 * 确保文件内容落盘， 父目录 `fsync(sync_dir_fd)` 仅尽力执行，返回 `OK`
 * 不保证目录项在断电后已持久化。 Concurrent write/erase calls against the same backing
 * image must be serialized by a single owner. `Write()`/`Erase()` use atomic temp-file +
 * `renameat()` replacement, which replaces the target directory entry's inode and
 * therefore does not update independent hard links. File data is flushed via `fsync(fd)`,
 * whereas parent-directory `fsync(sync_dir_fd)` is best-effort and `OK` does not
 * guarantee directory-entry durability across power loss.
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
        target_path_(ResolveTargetPath(file_path)),
        parent_dir_(ParentDirOf(target_path_)),
        write_order_check_(write_order_check),
        write_as_one_check_(write_as_one_check)
  {
    if (!target_path_.empty())
    {
      LoadExistingImage();
    }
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
  std::string target_path_;
  std::string parent_dir_;

  static std::string ParentDirOf(const std::string& path)
  {
    const size_t slash = path.rfind('/');
    if (slash == std::string::npos)
    {
      return ".";
    }
    if (slash == 0)
    {
      return "/";
    }
    return path.substr(0, slash);
  }
  std::array<uint8_t, FLASH_SIZE> flash_area_ = {};
  bool write_order_check_;
  bool write_as_one_check_;

  static std::string CollapseDotSegments(const std::string& p)
  {
    if (p.empty())
    {
      return {};
    }
    const bool trailing_dir =
        (p.back() == '/') || (p == ".") ||
        (p.size() >= 2U && p[p.size() - 2U] == '/' && p.back() == '.');
    const bool is_abs = (p[0] == '/');
    std::string out;
    out.reserve(p.size());
    if (is_abs)
    {
      out.push_back('/');
    }
    size_t pos = 0U;
    while (pos < p.size())
    {
      while (pos < p.size() && p[pos] == '/')
      {
        ++pos;
      }
      if (pos >= p.size())
      {
        break;
      }
      const size_t next = p.find('/', pos);
      const size_t len = (next == std::string::npos) ? (p.size() - pos) : (next - pos);
      if (!(len == 1U && p[pos] == '.'))
      {
        if (!out.empty() && out.back() != '/')
        {
          out.push_back('/');
        }
        out.append(p, pos, len);
      }
      pos = (next == std::string::npos) ? p.size() : (next + 1U);
    }
    if (out.empty())
    {
      return ".";
    }
    if (trailing_dir && out != "/" && out != ".")
    {
      out.push_back('/');
    }
    return out;
  }

  static std::string ResolveTargetPath(const std::string& path)
  {
    if (path.empty())
    {
      return {};
    }
    std::string initial = path;
    if (initial[0] != '/')
    {
      char cwd_buf[PATH_MAX];
      if (::getcwd(cwd_buf, sizeof(cwd_buf)) == nullptr)
      {
        return {};
      }
      const size_t cwd_len = std::strlen(cwd_buf);
      if (cwd_len == 0U)
      {
        return {};
      }
      std::string abs_path;
      abs_path.reserve(cwd_len + 1U + initial.size());
      abs_path.assign(cwd_buf, cwd_len);
      if (abs_path.back() != '/')
      {
        abs_path.push_back('/');
      }
      abs_path.append(initial);
      initial.swap(abs_path);
    }
    std::string cur = CollapseDotSegments(initial);
    for (int hop = 0; hop < 40; ++hop)
    {
      if (cur.empty() || cur.size() >= PATH_MAX)
      {
        return {};
      }
      struct stat st{};
      if (::lstat(cur.c_str(), &st) != 0)
      {
        return (errno == ENOENT) ? cur : std::string{};
      }
      if (!S_ISLNK(st.st_mode))
      {
        return S_ISDIR(st.st_mode) ? std::string{} : cur;
      }
      char resolved[PATH_MAX];
      if (::realpath(cur.c_str(), resolved) != nullptr)
      {
        struct stat target_st{};
        if (::stat(resolved, &target_st) != 0 || S_ISDIR(target_st.st_mode))
        {
          return {};
        }
        return std::string(resolved);
      }
      if (errno != ENOENT && errno != ENAMETOOLONG)
      {
        return {};
      }
      char link_buf[PATH_MAX];
      const ssize_t len = ::readlink(cur.c_str(), link_buf, sizeof(link_buf) - 1);
      if (len <= 0 || static_cast<size_t>(len) >= sizeof(link_buf))
      {
        return {};
      }
      link_buf[len] = '\0';
      if (link_buf[0] == '/')
      {
        cur.assign(link_buf, static_cast<size_t>(len));
      }
      else
      {
        const size_t slash = cur.find_last_of('/');
        if (slash == std::string::npos)
        {
          cur.assign(link_buf, static_cast<size_t>(len));
        }
        else
        {
          cur.resize(slash + 1U);
          cur.append(link_buf, static_cast<size_t>(len));
        }
      }
      cur = CollapseDotSegments(cur);
    }
    if (cur.empty() || cur.size() >= PATH_MAX)
    {
      return {};
    }
    struct stat st{};
    if (::lstat(cur.c_str(), &st) != 0)
    {
      return (errno == ENOENT) ? cur : std::string{};
    }
    if (!S_ISLNK(st.st_mode) && !S_ISDIR(st.st_mode))
    {
      return cur;
    }
    return {};
  }

  void LoadExistingImage()
  {
    const size_t target_slash = target_path_.find_last_of('/');
    const std::string target_base = (target_slash == std::string::npos)
                                        ? target_path_
                                        : target_path_.substr(target_slash + 1U);
    if (target_base.empty() || target_base == "." || target_base == "..")
    {
      target_path_.clear();
      return;
    }

#ifdef O_PATH
    constexpr int kDirLookupFlags = O_PATH | O_DIRECTORY;
#else
    constexpr int kDirLookupFlags = O_RDONLY | O_DIRECTORY;
#endif
    const int dir_fd = ::open(parent_dir_.c_str(), kDirLookupFlags);
    if (dir_fd < 0)
    {
      if (errno != ENOENT)
      {
        target_path_.clear();
      }
      return;
    }

    const int fd = ::openat(dir_fd, target_base.c_str(), O_RDONLY);
    (void)::close(dir_fd);
    if (fd < 0)
    {
      if (errno != ENOENT)
      {
        target_path_.clear();
      }
      return;
    }

    struct stat st{};
    if (::fstat(fd, &st) != 0 || S_ISDIR(st.st_mode))
    {
      (void)::close(fd);
      target_path_.clear();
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
        target_path_.clear();
        break;
      }
    }
    (void)::close(fd);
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
    if (target_path_.empty() || target_path_.size() >= PATH_MAX)
    {
      return ErrorCode::FAILED;
    }

    const size_t target_slash = target_path_.find_last_of('/');
    const std::string target_base = (target_slash == std::string::npos)
                                        ? target_path_
                                        : target_path_.substr(target_slash + 1U);
    if (target_base.empty() || target_base == "." || target_base == "..")
    {
      return ErrorCode::FAILED;
    }

#ifdef O_PATH
    constexpr int kDirLookupFlags = O_PATH | O_DIRECTORY;
#else
    constexpr int kDirLookupFlags = O_RDONLY | O_DIRECTORY;
#endif
    const int dir_fd = ::open(parent_dir_.c_str(), kDirLookupFlags);
    if (dir_fd < 0)
    {
      return ErrorCode::FAILED;
    }

    // 保留既有文件可写检查、属主/属组与权限；新建文件沿用 0666 & ~umask（与 std::ofstream
    // 一致）。 Enforce write permission on existing target and preserve its uid/gid/mode
    // across renameat; newly created files use 0666 & ~umask.
    mode_t target_mode = 0666;
    uid_t target_uid = 0;
    gid_t target_gid = 0;
    bool preserve_attrs = false;
    struct stat target_st{};
    if (::fstatat(dir_fd, target_base.c_str(), &target_st, 0) == 0)
    {
      if (S_ISDIR(target_st.st_mode) ||
          ::faccessat(dir_fd, target_base.c_str(), W_OK, AT_EACCESS) != 0)
      {
        (void)::close(dir_fd);
        return ErrorCode::FAILED;
      }
      target_mode = target_st.st_mode & 07777;
      target_uid = target_st.st_uid;
      target_gid = target_st.st_gid;
      preserve_attrs = true;
    }
    else if (errno != ENOENT)
    {
      (void)::close(dir_fd);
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
        (void)::close(dir_fd);
        return ErrorCode::FAILED;
      }
      if (target_base == base_buf)
      {
        continue;
      }
      fd = ::openat(dir_fd, base_buf, O_WRONLY | O_CREAT | O_EXCL, target_mode);
      if (fd >= 0 || errno != EEXIST)
      {
        break;
      }
    }
    if (fd < 0)
    {
      (void)::close(dir_fd);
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
          if ((target_mode & (S_IRUSR | S_IWUSR)) != (S_IRUSR | S_IWUSR))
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

    if (ok)
    {
      const int verify_rfd = ::openat(dir_fd, base_buf, O_RDONLY);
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
        ::renameat(dir_fd, base_buf, dir_fd, target_base.c_str()) != 0)
    {
      (void)::unlinkat(dir_fd, base_buf, 0);
      (void)::close(dir_fd);
      return ErrorCode::FAILED;
    }
    (void)::close(dir_fd);

    // renameat 成功后新镜像已原子生效；父目录 fsync 为尽力而为以增强目录项掉电持久性，
    // 不回滚或误报失败以保持 flash_area_ 与磁盘镜像一致。
    // After renameat succeeds the new image is committed; parent directory fsync is
    // best-effort for directory-entry durability so flash_area_ stays consistent.
    const int sync_dir_fd = ::open(parent_dir_.c_str(), O_RDONLY | O_DIRECTORY);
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
