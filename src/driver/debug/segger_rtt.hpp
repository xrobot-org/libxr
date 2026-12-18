// Portions of LibXR's RTT support are derived from SEGGER RTT.
// https://github.com/SEGGERMicro/RTT
//
// Copyright (c) 2026 SEGGER Microcontroller GmbH All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following condition is met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    condition and the following disclaimer.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS AND CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "libxr_def.hpp"

#ifndef LIBXR_RTT_MAX_NUM_UP_BUFFERS
/// \brief 上行通道最大数量（目标到主机） / Maximum number of up-buffers (target to host)
#define LIBXR_RTT_MAX_NUM_UP_BUFFERS 3u
#endif

#ifndef LIBXR_RTT_MAX_NUM_DOWN_BUFFERS
/// \brief 下行通道最大数量（主机到目标） / Maximum number of down-buffers (host to
/// target)
#define LIBXR_RTT_MAX_NUM_DOWN_BUFFERS 3u
#endif

#ifndef LIBXR_RTT_UP0_BUFFER_SIZE
/// \brief 通道 0 默认上行缓冲区大小（字节） / Default channel-0 up-buffer size in bytes
#define LIBXR_RTT_UP0_BUFFER_SIZE 1024u
#endif

#ifndef LIBXR_RTT_DOWN0_BUFFER_SIZE
/// \brief 通道 0 默认下行缓冲区大小（字节） / Default channel-0 down-buffer size in bytes
#define LIBXR_RTT_DOWN0_BUFFER_SIZE 16u
#endif

#ifndef LIBXR_RTT_CACHE_LINE_SIZE
/// \brief 控制块与默认通道缓冲区的缓存行对齐字节数 / Cache-line alignment for control
///        block and default channel-0 buffers
#define LIBXR_RTT_CACHE_LINE_SIZE 32u
#endif

#ifndef LIBXR_RTT_ENABLE_CACHE_OPS
/// \brief 是否启用运行时 CacheOps 回调支持（设为 0 可编译期裁剪） /
///        Enable runtime CacheOps callback support (set to 0 to compile out checks)
#define LIBXR_RTT_ENABLE_CACHE_OPS 1
#endif

#if (defined(__GNUC__) || defined(__clang__)) && defined(LIBXR_RTT_BUFFER_SECTION)
/// \brief RTT 缓冲区可选段属性，配合 `alignas(LIBXR_RTT_CACHE_LINE_SIZE)` 使用，
///        如 `alignas(LIBXR_RTT_CACHE_LINE_SIZE) static char buf[128]
///        LIBXR_RTT_BUFFER_SECTION_ATTR;` / Optional section attribute for RTT default or
///        external buffers, paired with `alignas(LIBXR_RTT_CACHE_LINE_SIZE)`.
#define LIBXR_RTT_BUFFER_SECTION_ATTR __attribute__((section(LIBXR_RTT_BUFFER_SECTION)))
#else
/// \brief RTT 缓冲区可选段属性（未定义 LIBXR_RTT_BUFFER_SECTION 时展开为空） /
///        Optional section attribute for RTT buffers (empty when
///        `LIBXR_RTT_BUFFER_SECTION` is unset).
#define LIBXR_RTT_BUFFER_SECTION_ATTR
#endif

namespace LibXR::Debug
{

/**
 * @struct UpBufferDesc
 * @brief SEGGER RTT 上行环形缓冲描述符（Target -> Host），严格匹配二进制 ABI。
 *        SEGGER RTT up-buffer ring descriptor (Target -> Host) matching binary ABI.
 */
struct UpBufferDesc
{
  const char* name;  ///< 通道名称指针 / Optional channel name pointer.
  char* buffer;      ///< 环形缓冲区首地址 / Ring buffer base address.
  uint32_t size;     ///< 缓冲区总字节数（有效容量为 size - 1） / Total buffer bytes.
  uint32_t wr_off;   ///< 目标侧写入偏移量 / Target-owned write offset.
  volatile uint32_t rd_off;  ///< 主机侧读取偏移量 / Host-owned read offset.
  uint32_t flags;  ///< 通道标志位（低 2 位为模式，高 8 位必须为 0） / Channel flags.
};

/**
 * @struct DownBufferDesc
 * @brief SEGGER RTT 下行环形缓冲描述符（Host -> Target），严格匹配二进制 ABI。
 *        SEGGER RTT down-buffer ring descriptor (Host -> Target) matching binary ABI.
 */
struct DownBufferDesc
{
  const char* name;  ///< 通道名称指针 / Optional channel name pointer.
  char* buffer;      ///< 环形缓冲区首地址 / Ring buffer base address.
  uint32_t size;     ///< 缓冲区总字节数（有效容量为 size - 1） / Total buffer bytes.
  volatile uint32_t wr_off;  ///< 主机侧写入偏移量 / Host-owned write offset.
  uint32_t rd_off;           ///< 目标侧读取偏移量 / Target-owned read offset.
  uint32_t flags;  ///< 通道标志位（低 2 位为模式，高 8 位必须为 0） / Channel flags.
};

/**
 * @struct ControlBlock
 * @brief SEGGER RTT 控制块，供调试探针扫描并读写上下行通道偏移量。
 *        SEGGER RTT control block scanned by debug probes to access ring buffers.
 */
struct ControlBlock
{
  char id[16];                   ///< 魔数标识，初始化为 "SEGGER RTT" / Magic identifier.
  int32_t max_num_up_buffers;    ///< 上行通道总数 / Maximum number of up-buffers.
  int32_t max_num_down_buffers;  ///< 下行通道总数 / Maximum number of down-buffers.
  UpBufferDesc up[LIBXR_RTT_MAX_NUM_UP_BUFFERS];  ///< 上行通道表 / Up-buffer table.
  DownBufferDesc
      down[LIBXR_RTT_MAX_NUM_DOWN_BUFFERS];  ///< 下行通道表 / Down-buffer table.
};

static_assert(LIBXR_RTT_MAX_NUM_UP_BUFFERS >= 1u,
              "LIBXR_RTT_MAX_NUM_UP_BUFFERS must be at least 1");
static_assert(LIBXR_RTT_MAX_NUM_DOWN_BUFFERS >= 1u,
              "LIBXR_RTT_MAX_NUM_DOWN_BUFFERS must be at least 1");
static_assert((LIBXR_RTT_UP0_BUFFER_SIZE == 0u || LIBXR_RTT_UP0_BUFFER_SIZE >= 2u),
              "LIBXR_RTT_UP0_BUFFER_SIZE must be zero or at least 2");
static_assert((LIBXR_RTT_DOWN0_BUFFER_SIZE == 0u || LIBXR_RTT_DOWN0_BUFFER_SIZE >= 2u),
              "LIBXR_RTT_DOWN0_BUFFER_SIZE must be zero or at least 2");
static_assert((LIBXR_RTT_CACHE_LINE_SIZE != 0u) &&
                  ((LIBXR_RTT_CACHE_LINE_SIZE & (LIBXR_RTT_CACHE_LINE_SIZE - 1u)) == 0u),
              "LIBXR_RTT_CACHE_LINE_SIZE must be a non-zero power of two");

static_assert(std::is_standard_layout_v<UpBufferDesc>);
static_assert(std::is_standard_layout_v<DownBufferDesc>);
static_assert(std::is_standard_layout_v<ControlBlock>);

static_assert(offsetof(UpBufferDesc, name) == 0u);
static_assert(offsetof(UpBufferDesc, buffer) == sizeof(void*));
static_assert(offsetof(UpBufferDesc, size) == 2u * sizeof(void*));
static_assert(offsetof(UpBufferDesc, wr_off) == 2u * sizeof(void*) + 4u);
static_assert(offsetof(UpBufferDesc, rd_off) == 2u * sizeof(void*) + 8u);
static_assert(offsetof(UpBufferDesc, flags) == 2u * sizeof(void*) + 12u);
static_assert(sizeof(UpBufferDesc) == 2u * sizeof(void*) + 16u);

static_assert(offsetof(DownBufferDesc, name) == 0u);
static_assert(offsetof(DownBufferDesc, buffer) == sizeof(void*));
static_assert(offsetof(DownBufferDesc, size) == 2u * sizeof(void*));
static_assert(offsetof(DownBufferDesc, wr_off) == 2u * sizeof(void*) + 4u);
static_assert(offsetof(DownBufferDesc, rd_off) == 2u * sizeof(void*) + 8u);
static_assert(offsetof(DownBufferDesc, flags) == 2u * sizeof(void*) + 12u);
static_assert(sizeof(DownBufferDesc) == 2u * sizeof(void*) + 16u);

static_assert(offsetof(ControlBlock, id) == 0u);
static_assert(offsetof(ControlBlock, max_num_up_buffers) == 16u);
static_assert(offsetof(ControlBlock, max_num_down_buffers) == 20u);
static_assert(offsetof(ControlBlock, up) == 24u);
static_assert(offsetof(ControlBlock, down) ==
              24u + sizeof(UpBufferDesc) * LIBXR_RTT_MAX_NUM_UP_BUFFERS);
static_assert(sizeof(ControlBlock) ==
              24u + sizeof(UpBufferDesc) * LIBXR_RTT_MAX_NUM_UP_BUFFERS +
                  sizeof(DownBufferDesc) * LIBXR_RTT_MAX_NUM_DOWN_BUFFERS);

static_assert(sizeof(void*) != 4u || sizeof(UpBufferDesc) == 24u,
              "32-bit SEGGER RTT ABI requires 24-byte UpBufferDesc");
static_assert(sizeof(void*) != 4u || sizeof(DownBufferDesc) == 24u,
              "32-bit SEGGER RTT ABI requires 24-byte DownBufferDesc");
static_assert(sizeof(void*) != 4u ||
                  sizeof(ControlBlock) == 24u + (LIBXR_RTT_MAX_NUM_UP_BUFFERS +
                                                 LIBXR_RTT_MAX_NUM_DOWN_BUFFERS) *
                                                    24u,
              "32-bit SEGGER RTT ABI ControlBlock size mismatch");

/**
 * @class SeggerRtt
 * @brief 现代 C++20 SEGGER RTT 协议核心（严格非阻塞、纯无锁 SPSC、零动态分配）。
 *        Modern C++20 SEGGER RTT protocol core (strictly non-blocking, lock-free SPSC,
 *        zero dynamic allocation).
 *
 * @pre 在启用中断或多线程并发访问任意通道（包括按通道分离的无锁用法）之前，须先在单线程
 *      启动阶段完成 `SeggerRtt::Init()`；懒初始化不保证并发首次初始化安全。
 *      Complete `SeggerRtt::Init()` during single-threaded startup before enabling
 *      interrupts or concurrent multi-threaded access to any channel (including lock-free
 *      per-channel separation); lazy initialization is not safe for concurrent first use.
 * @note 所有上行写入接口假定每个上行通道同一时刻仅由单个生产者访问，所有下行读取接口
 *       假定每个下行通道同一时刻仅由单个消费者访问；跨任务/ISR 串行化由上层适配器
 *       （如 `RttUart` 中的
 * `SerializedService`）或外部原语负责，本类不关闭中断、不自旋等待。 Each up-channel
 * assumes a single active writer and each down-channel assumes a single active reader;
 * cross-context serialization belongs to upper adapters such as `RttUart` or caller
 * synchronization. This core never disables interrupts and never spin-waits.
 * @note 未配置通道指 buffer == nullptr 或 size < 2；容量、计数与字节传输返回 0，
 *       HasData/HasDataUp/PutCharNoLock 返回 false，GetKeyNoLock/TerminalOut 返回 -1。
 *       An unconfigured channel has buffer == nullptr or size < 2. Capacity, count and
 *       byte-transfer APIs return 0; HasData/HasDataUp/PutCharNoLock return false;
 *       GetKeyNoLock/TerminalOut return -1. No channel cache maintenance is performed.
 * @note CMake 可使用 `-DLIBXR_RTT_SECTION=.rtt` 放置控制块 `_SEGGER_RTT`，使用
 *       `-DLIBXR_RTT_BUFFER_SECTION=.rtt_buf`（或如 `.axi_ram`）对称放置默认通道 0
 *       缓冲区（底层使用 `alignas(LIBXR_RTT_CACHE_LINE_SIZE)` 与
 *       `LIBXR_RTT_BUFFER_SECTION_ATTR`，展开等价于
 *       `__attribute__((section(...)))`）。外部通道缓冲区同样可按
 *       `alignas(LIBXR_RTT_CACHE_LINE_SIZE) static char buf[N]
 *       LIBXR_RTT_BUFFER_SECTION_ATTR;`（或显式
 *       `__attribute__((section(".axi_ram")))`）声明。两者均接受带双引号的值并统一规范化为
 *       C 字符串字面量；空 CMake 值不定义对应宏。直接定义编译器宏时须传入字符串字面量。
 *       自定义 RAM 段应在链接脚本中标记 `(NOLOAD)`；仅设置 `LIBXR_RTT_SECTION`
 *       时默认通道 0 缓冲区仍位于 `.bss`，在带 D-Cache 的 MCU 上建议同时设置
 *       `LIBXR_RTT_BUFFER_SECTION`，或将 `LIBXR_RTT_UP0_BUFFER_SIZE` /
 *       `LIBXR_RTT_DOWN0_BUFFER_SIZE` 设为 `0` 并绑定调用方显式放置的外部缓冲区。
 *       With CMake, use `-DLIBXR_RTT_SECTION=.rtt` for `_SEGGER_RTT` and
 *       `-DLIBXR_RTT_BUFFER_SECTION=.rtt_buf` (e.g. `.axi_ram`) symmetrically for default
 *       channel-0 rings (emitted with `alignas(LIBXR_RTT_CACHE_LINE_SIZE)` and
 *       `LIBXR_RTT_BUFFER_SECTION_ATTR`, expanding to `__attribute__((section(...)))`).
 *       External channel buffers can reuse `alignas(LIBXR_RTT_CACHE_LINE_SIZE) static
 *       char buf[N] LIBXR_RTT_BUFFER_SECTION_ATTR;` or an explicit
 *       `__attribute__((section(".axi_ram")))`. Surrounding double quotes are accepted
 *       and normalized to C string literals; empty values leave the macros undefined.
 *       Direct compiler definitions must already be string literals. Mark custom RAM
 *       output sections `(NOLOAD)` in the linker script. Setting only `LIBXR_RTT_SECTION`
 *       leaves default channel-0 rings in `.bss`; on D-Cache MCUs also set
 *       `LIBXR_RTT_BUFFER_SECTION`, or set `LIBXR_RTT_UP0_BUFFER_SIZE` /
 *       `LIBXR_RTT_DOWN0_BUFFER_SIZE` to `0` and bind caller-placed buffers.
 */
class SeggerRtt
{
 public:
  SeggerRtt() = delete;

  /// \brief 上行通道最大数量 / Maximum number of up-buffer channels.
  static constexpr uint32_t MAX_NUM_UP_BUFFERS = LIBXR_RTT_MAX_NUM_UP_BUFFERS;
  /// \brief 下行通道最大数量 / Maximum number of down-buffer channels.
  static constexpr uint32_t MAX_NUM_DOWN_BUFFERS = LIBXR_RTT_MAX_NUM_DOWN_BUFFERS;
  /// \brief 通道 0 默认上行缓冲区大小（字节） / Default channel-0 up-buffer size in
  /// bytes.
  static constexpr uint32_t UP0_BUFFER_SIZE = LIBXR_RTT_UP0_BUFFER_SIZE;
  /// \brief 通道 0 默认下行缓冲区大小（字节） / Default channel-0 down-buffer size in
  /// bytes.
  static constexpr uint32_t DOWN0_BUFFER_SIZE = LIBXR_RTT_DOWN0_BUFFER_SIZE;
  /// \brief 支持的最大虚拟终端编号（0..15） / Maximum virtual terminal ID (0..15).
  static constexpr uint8_t MAX_TERMINAL_ID = 15u;
  /// \brief 通道 flags 中的模式位掩码 / Bitmask for mode bits in channel flags.
  static constexpr uint32_t MODE_MASK = 0x3u;

  /**
   * @enum Mode
   * @brief 上行缓冲满时的非阻塞写入模式。
   *        Non-blocking write behavior when the target up-buffer is full.
   */
  enum class Mode : uint32_t
  {
    NO_BLOCK_SKIP = 0u,  ///< 空间不足时整批跳过并返回 0 / Skip entire write and return 0.
    NO_BLOCK_TRIM = 1u,  ///< 空间不足时写入可用前缀 / Write as many bytes as fit.
  };

  /**
   * @brief 查询上行通道是否有未读数据 / Check an up-channel for unread data.
   * @param up_index 上行通道索引 / Up-channel index.
   * @return 是否有有效未读数据 / Whether valid unread data exists.
   */
  [[nodiscard]] static bool HasDataUp(uint32_t up_index = 0u) noexcept;

  /**
   * @brief 仅更新上行模式位，保留数据与偏移 / Update only up-channel mode bits.
   * @param up_index 上行通道索引 / Up-channel index.
   * @param mode 非阻塞模式 / Non-blocking mode.
   * @pre 无并发配置或写入 / No concurrent configuration or writes.
   * @return OK、OUT_OF_RANGE、ARG_ERR 或 STATE_ERR / Status code.
   */
  static ErrorCode SetUpBufferMode(uint32_t up_index, Mode mode) noexcept;

  /**
   * @brief 仅更新下行模式位，保留数据与偏移 / Update only down-channel mode bits.
   * @param down_index 下行通道索引 / Down-channel index.
   * @param mode 非阻塞模式 / Non-blocking mode.
   * @pre 无并发配置或写入 / No concurrent configuration or writes.
   * @return OK、OUT_OF_RANGE、ARG_ERR 或 STATE_ERR / Status code.
   */
  static ErrorCode SetDownBufferMode(uint32_t down_index, Mode mode) noexcept;

  /**
   * @brief 覆盖最旧数据并保留最新窗口 / Overwrite oldest data with the newest window.
   * @param up_index 上行通道索引 / Up-channel index.
   * @param data 源字节指针；空指针返回零 / Source bytes; null returns zero.
   * @param size 源字节数 / Source size in bytes.
   * @return 实际保留的新字节数，最多为环的有效容量 / New bytes retained, up to capacity.
   * @pre 每通道仅一个写者，源数据不与环重叠 / Single writer; source does not alias ring.
   * @warning 本接口从目标侧推进 up.rd_off；实时探针并发轮询同一上行通道时不安全，
   * 存在 ABA、更新丢失和撕裂读取。仅用于离线飞行记录或故障后通道，在停机后导出，
   * 或通过 ReadUpBufferNoLock 排空，且与本接口串行化。
   * This API advances up.rd_off from the target side and is NOT safe when a live debug
   * probe concurrently polls the same up-channel (ABA / lost update / torn read).
   * Use strictly for offline flight-recorder / post-mortem channels dumped after halt
   * or drained via ReadUpBufferNoLock, serialized with overwrite writes.
   */
  static size_t WriteWithOverwriteNoLock(uint32_t up_index, const void* data,
                                         size_t size) noexcept;

  /**
   * @brief 目标模拟主机读取上行数据 / Read up-data with the target acting as host.
   * @param up_index 上行通道索引 / Up-channel index.
   * @param buffer 目标字节指针；空指针返回零 / Destination bytes; null returns zero.
   * @param size 最大读取字节数 / Maximum byte count.
   * @return 实际读取字节数 / Bytes read.
   * @warning 严禁实时探针并发访问同一通道，仅用于转发、导出或回环。
   * Strictly for forwarding/export/loopback channels with NO concurrent live debug
   * probe accessing the same channel; only one reader per channel.
   * CPU 线程间访问须由外部同步建立先行关系 / CPU threads require external
   * synchronization.
   */
  static size_t ReadUpBufferNoLock(uint32_t up_index, void* buffer, size_t size) noexcept;

  /**
   * @brief 目标模拟主机写入下行数据 / Write down-data with the target acting as host.
   * @param down_index 下行通道索引 / Down-channel index.
   * @param data 源字节指针；空指针返回零 / Source bytes; null returns zero.
   * @param size 源字节数 / Source byte count.
   * @param mode 本次写入策略，独立于通道标志 / Per-write policy independent of flags.
   * @return 实际写入字节数 / Bytes written.
   * @warning 严禁实时探针并发访问同一通道，仅用于转发、导出或回环。
   * Strictly for forwarding/export/loopback channels with NO concurrent live debug
   * probe accessing the same channel; only one writer per channel.
   * CPU 线程间访问须由外部同步建立先行关系 / CPU threads require external
   * synchronization.
   */
  static size_t WriteDownBufferNoLock(uint32_t down_index, const void* data, size_t size,
                                      Mode mode = Mode::NO_BLOCK_TRIM) noexcept;

  /**
   * @struct CacheOps
   * @brief 可选的缓存维护回调（默认全空、零开销）。
   *        Optional cache maintenance callbacks (default no-op).
   *
   * @note 强烈建议将 `_SEGGER_RTT` 与通道缓冲区置于非缓存内存（如 DTCMRAM、MPU
   *       非缓存区，或通过 `LIBXR_RTT_SECTION` / `LIBXR_RTT_BUFFER_SECTION` 显式放置）。
   *       在固定 SEGGER RTT 二进制 ABI 中，同一描述符内的 `wr_off` 与 `rd_off` 位于同一
   *       32 字节缓存行（如 32 位下 `up[0]` 的 Line 1 与 `down[0]` 的 Line 3）；在写回
   *       （Write-Back）D-Cache 区域中即使仅启用单通道，对 `wr_off`/`rd_off` 执行 Clean
   *       也可能用旧缓存行覆盖主机刚更新的对端偏移，而 Invalidate 可能丢弃同缓存行脏写。
   *       因此只要启用 D-Cache，均须将 `_SEGGER_RTT` 置于非缓存或写透（Write-Through）
   *       内存；`CacheOps` 回调接收精确的子区间 `(addr, size)`（未必按缓存行对齐），
   *       调用方在封装 CMSIS 等接口时须自行向下对齐起始地址并向上取整长度。
   *       Placing `_SEGGER_RTT` and ring buffers in uncached memory (DTCMRAM, MPU
   *       non-cacheable region, or via `LIBXR_RTT_SECTION` / `LIBXR_RTT_BUFFER_SECTION`)
   *       is strongly recommended. Because the fixed SEGGER RTT binary ABI places
   *       `wr_off` and `rd_off` within the same 32-byte cache line (even for a single
   *       channel), `_SEGGER_RTT` must reside in uncached or write-through memory
   *       whenever D-Cache is enabled. `CacheOps` callbacks receive exact sub-ranges
   *       `(addr, size)` that may be unaligned, so implementations wrapping CMSIS helpers
   *       must align down the base address and round up the length to cache-line
   *       boundaries. Default channel-0 buffers are cache-line aligned and padded so ring
   *       maintenance never aliases adjacent globals.
   */
  struct CacheOps
  {
    /// \brief 将目标写入的数据刷回主存 / Clean dirty target writes out to RAM.
    void (*clean)(const void* addr, size_t size) = nullptr;
    /// \brief 在读取主机写入的数据前使缓存行失效 / Invalidate cache before reading host
    /// data.
    void (*invalidate)(const void* addr, size_t size) = nullptr;
  };

  /**
   * @brief 幂等初始化 SEGGER RTT 控制块与通道 0。
   *        Idempotently initialize the SEGGER RTT control block and channel 0.
   *
   * @pre 在启用中断或多线程并发访问任意通道（包括按通道分离的无锁用法）之前，须先在单线程
   *      启动阶段完成 `SeggerRtt::Init()`；懒初始化不保证并发首次初始化安全。
   *      Complete `SeggerRtt::Init()` during single-threaded startup before enabling
   *      interrupts or concurrent multi-threaded access to any channel (including
   *      lock-free per-channel separation); lazy initialization is not concurrency-safe.
   * @note 首次初始化重建控制块，忽略 NOLOAD 段残留的标识与指针。启动代码须清零普通
   *       .bss。此后重复调用保留通道配置和偏移，除非标识首字节已失效。
   *       First use rebuilds the control block even if a NOLOAD section retains a valid
   *       ID and stale pointers. Startup must clear ordinary .bss. Later calls preserve
   *       channels and offsets unless the first ID byte has been invalidated.
   */
  static void Init() noexcept;

  /**
   * @brief 无条件重置控制块与默认通道 0（适用于 RAM 目标重启或宿主机测试隔离）。
   *        Unconditionally reinitialize the control block and default channel 0.
   *
   * @pre 无并发探针或通道访问 / No concurrent probe or channel operations are active.
   * @note 不清除已注册的 `CacheOps` / Preserves any registered `CacheOps`.
   */
  static void Reset() noexcept;

  /**
   * @brief 查询控制块是否已完成初始化。
   *        Check whether the control block has been initialized.
   * @return true 已初始化 / Initialized; false 尚未初始化 / Not yet initialized.
   */
  [[nodiscard]] static bool IsInitialized() noexcept;

  /**
   * @brief 获取全局 SEGGER RTT 控制块引用。
   *        Return a reference to the global SEGGER RTT control block.
   * @return ControlBlock& 控制块引用 / Reference to `_SEGGER_RTT`.
   */
  [[nodiscard]] static ControlBlock& GetControlBlock() noexcept;

  /**
   * @brief 注册可选的缓存维护回调（传入空回调恢复默认零开销无操作模式）。
   *        Install optional cache maintenance callbacks (null pointers restore no-op).
   * @param ops 缓存维护回调集 / Cache maintenance callback pair.
   * @pre 须在无并发通道读写时调用 / Call when no channel I/O is concurrently active.
   */
  static void SetCacheOps(const CacheOps& ops) noexcept;

  /**
   * @brief 获取当前缓存维护回调集。
   *        Return the currently installed cache maintenance callbacks.
   * @return CacheOps 当前回调集 / Active cache maintenance callback pair.
   */
  [[nodiscard]] static CacheOps GetCacheOps() noexcept;

  /**
   * @brief 配置指定索引的上行通道。
   *        Configure a specific up-buffer channel.
   *
   * @param index 通道索引（`0` 到 `MAX_NUM_UP_BUFFERS - 1`） / Channel index.
   * @param name 通道名称指针（生命周期须覆盖通道存活期） / Channel name pointer.
   * @param buffer 外部环形缓冲区地址；当 `index == 0` 且 `buffer == nullptr && size == 0`
   *               时仅更新已配置通道 0 的标志位（及非空 `name`）；未配置时返回
   * STATE_ERR。 Ring storage; null with index/size zero updates flags and a non-null name
   * only if channel 0 is configured, otherwise returns STATE_ERR.
   * @param size 缓冲区字节数（有效容量为 `size - 1`，需 `>= 2`） / Buffer size in bytes.
   * @param mode 上行满策略 / Non-blocking full-buffer mode.
   * @return ErrorCode `OK`、`OUT_OF_RANGE`、`PTR_NULL`、`ARG_ERR` 或 `STATE_ERR` / Status
   * code.
   */
  static ErrorCode ConfigUpBuffer(uint32_t index, const char* name, void* buffer,
                                  uint32_t size,
                                  Mode mode = Mode::NO_BLOCK_SKIP) noexcept;

  /**
   * @brief 配置指定索引的下行通道。
   *        Configure a specific down-buffer channel.
   *
   * @param index 通道索引（`0` 到 `MAX_NUM_DOWN_BUFFERS - 1`） / Channel index.
   * @param name 通道名称指针（生命周期须覆盖通道存活期） / Channel name pointer.
   * @param buffer 外部环形缓冲区地址；当 `index == 0` 且 `buffer == nullptr && size == 0`
   *               时仅更新已配置通道 0 的标志位（及非空 `name`）；未配置时返回
   * STATE_ERR。 Ring storage; null with index/size zero updates flags and a non-null name
   * only if channel 0 is configured, otherwise returns STATE_ERR.
   * @param size 缓冲区字节数（有效容量为 `size - 1`，需 `>= 2`） / Buffer size in bytes.
   * @param mode 通道标志位模式 / Channel mode flags.
   * @return ErrorCode `OK`、`OUT_OF_RANGE`、`PTR_NULL`、`ARG_ERR` 或 `STATE_ERR` / Status
   * code.
   */
  static ErrorCode ConfigDownBuffer(uint32_t index, const char* name, void* buffer,
                                    uint32_t size,
                                    Mode mode = Mode::NO_BLOCK_SKIP) noexcept;

  /**
   * @brief 分配并配置下一个空闲的上行通道。
   *        Allocate and configure the next unused up-buffer slot.
   *
   * @param name 通道名称指针 / Optional channel name pointer.
   * @param buffer 外部环形缓冲区地址（不得为空） / External ring buffer pointer.
   * @param size 缓冲区字节数（需 `>= 2`） / Buffer size in bytes.
   * @param mode 上行满策略 / Non-blocking full-buffer mode.
   * @return int32_t 成功返回通道索引（`>= 0`），无空槽或参数无效返回 `-1` / Channel index
   *                 on success, or `-1` on failure.
   * @note LIBXR_RTT_UP0_BUFFER_SIZE == 0 时，通道 0 初始未配置，可通过
   *       ConfigUpBuffer(0, ...) 配置，或由本接口分配。
   *       When LIBXR_RTT_UP0_BUFFER_SIZE == 0, slot 0 starts unconfigured and can be
   *       configured with ConfigUpBuffer(0, ...) or allocated by this API.
   */
  static int32_t AllocUpBuffer(const char* name, void* buffer, uint32_t size,
                               Mode mode = Mode::NO_BLOCK_SKIP) noexcept;

  /**
   * @brief 分配并配置下一个空闲的下行通道。
   *        Allocate and configure the next unused down-buffer slot.
   *
   * @param name 通道名称指针 / Optional channel name pointer.
   * @param buffer 外部环形缓冲区地址（不得为空） / External ring buffer pointer.
   * @param size 缓冲区字节数（需 `>= 2`） / Buffer size in bytes.
   * @param mode 通道标志位模式 / Channel mode flags.
   * @return int32_t 成功返回通道索引（`>= 0`），无空槽或参数无效返回 `-1` / Channel index
   *                 on success, or `-1` on failure.
   * @note LIBXR_RTT_DOWN0_BUFFER_SIZE == 0 时，通道 0 初始未配置，可通过
   *       ConfigDownBuffer(0, ...) 配置，或由本接口分配。
   *       When LIBXR_RTT_DOWN0_BUFFER_SIZE == 0, slot 0 starts unconfigured and can be
   *       configured with ConfigDownBuffer(0, ...) or allocated by this API.
   */
  static int32_t AllocDownBuffer(const char* name, void* buffer, uint32_t size,
                                 Mode mode = Mode::NO_BLOCK_SKIP) noexcept;

  /**
   * @brief 查询指定上行通道的有效总容量（`size - 1`）。
   *        Return effective byte capacity (`size - 1`) of an up-buffer channel.
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @return size_t 有效容量字节数；未配置或越界时返回 0 / Effective capacity, or 0.
   */
  [[nodiscard]] static size_t GetUpBufferCapacity(uint32_t up_index) noexcept;

  /**
   * @brief 查询指定下行通道的有效总容量（`size - 1`）。
   *        Return effective byte capacity (`size - 1`) of a down-buffer channel.
   * @param down_index 下行通道索引 / Down-buffer channel index.
   * @return size_t 有效容量字节数；未配置或越界时返回 0 / Effective capacity, or 0.
   */
  [[nodiscard]] static size_t GetDownBufferCapacity(uint32_t down_index) noexcept;

  /**
   * @brief 查询指定上行通道当前可无阻塞写入的空闲字节数。
   *        Return currently available free write bytes in an up-buffer channel.
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @return size_t 可写空闲字节数 / Free writable bytes.
   */
  [[nodiscard]] static size_t GetAvailWriteSpace(uint32_t up_index) noexcept;

  /**
   * @brief 查询指定上行通道中尚未被主机读取的字节数。
   *        Return unread bytes currently buffered in an up-buffer channel.
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @return size_t 待主机读取的字节数 / Pending unread bytes.
   */
  [[nodiscard]] static size_t GetBytesInUpBuffer(uint32_t up_index) noexcept;

  /**
   * @brief 查询指定下行通道中主机已写入、待目标读取的字节数。
   *        Return unread bytes written by the host in a down-buffer channel.
   * @param down_index 下行通道索引 / Down-buffer channel index.
   * @return size_t 待目标读取的字节数 / Pending readable bytes.
   */
  [[nodiscard]] static size_t GetBytesInDownBuffer(uint32_t down_index) noexcept;

  /**
   * @brief 快速检查指定下行通道是否存在待读取数据（`wr_off != rd_off`）。
   *        Fast check whether a down-buffer channel currently holds unread host bytes.
   * @param down_index 下行通道索引（默认 0） / Down-buffer channel index (default 0).
   * @return true 至少有 1 字节可读 / At least one byte is available; false 否则 /
   * Otherwise.
   */
  [[nodiscard]] static bool HasData(uint32_t down_index = 0u) noexcept;

  /**
   * @brief 将两段连续源数据零中转写入上行环形缓冲区，并按 release 屏障发布 `wr_off`。
   *        Zero-copy write of up to two source spans into an up-buffer ring with a
   *        release fence before publishing `wr_off`.
   *
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @param first 第一段源数据首地址（`first_size == 0` 时允许为空） / First span pointer.
   * @param first_size 第一段字节数 / First span length in bytes.
   * @param second 第二段源数据首地址（`second_size == 0` 时允许为空） / Second span
   * pointer.
   * @param second_size 第二段字节数 / Second span length in bytes.
   * @param mode `NO_BLOCK_SKIP`（整批放不下返回 0）或 `NO_BLOCK_TRIM`（尽量写入前缀） /
   *             Write mode when buffer space is insufficient.
   * @return size_t 实际写入上行缓冲区的字节数 / Number of bytes written.
   * @pre 调用方保证同一上行通道仅有一个活动写者 / Caller guarantees single writer on
   *      `up_index`.
   */
  static size_t WriteUpSpans(uint32_t up_index, const uint8_t* first, size_t first_size,
                             const uint8_t* second, size_t second_size,
                             Mode mode) noexcept;

  /**
   * @brief 从下行环形缓冲区零中转读取数据至最多两段目标缓冲，并按 acquire/release
   *        屏障同步。
   *        Zero-copy read from a down-buffer ring into up to two destination spans using
   *        acquire/release fences around payload copies and `rd_off` publication.
   *
   * @param down_index 下行通道索引 / Down-buffer channel index.
   * @param first 第一段目标缓冲首地址（`first_size == 0` 时允许为空） / First destination
   * span.
   * @param first_size 第一段可容纳字节数 / First destination capacity in bytes.
   * @param second 第二段目标缓冲首地址（`second_size == 0` 时允许为空） / Second
   * destination span.
   * @param second_size 第二段可容纳字节数 / Second destination capacity in bytes.
   * @return size_t 实际读取的字节数 / Number of bytes read.
   * @pre 调用方保证同一下行通道仅有一个活动读者 / Caller guarantees single reader on
   *      `down_index`.
   */
  static size_t ReadDownToSpans(uint32_t down_index, uint8_t* first, size_t first_size,
                                uint8_t* second, size_t second_size) noexcept;

  /**
   * @brief 按通道当前配置的非阻塞模式执行单段无锁上行写入。
   *        Single-span lock-free up-buffer write using the channel's configured mode.
   *
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @param data 源数据指针 / Source payload pointer.
   * @param size 待写入字节数 / Payload size in bytes.
   * @return size_t 实际写入字节数 / Number of bytes written.
   * @pre 调用方保证同一上行通道仅有一个活动写者 / Caller guarantees single writer on
   *      `up_index`.
   */
  static size_t WriteNoLock(uint32_t up_index, const void* data, size_t size) noexcept;

  /**
   * @brief 以 `NO_BLOCK_SKIP` 模式执行单段无锁上行写入（不依赖通道 flags 模式位）。
   *        Single-span lock-free up-buffer write forced to `NO_BLOCK_SKIP` semantics.
   *
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @param data 源数据指针 / Source payload pointer.
   * @param size 待写入字节数 / Payload size in bytes.
   * @return size_t 全部写入时返回 `size`，空间不足或参数无效时返回 0 /
   *                `size` when fully written, or 0 when skipped/invalid.
   * @pre 调用方保证同一上行通道仅有一个活动写者 / Caller guarantees single writer on
   *      `up_index`.
   */
  static size_t WriteSkipNoLock(uint32_t up_index, const void* data,
                                size_t size) noexcept;

  /**
   * @brief 以 `NO_BLOCK_TRIM` 模式执行单段无锁上行写入（不依赖通道 flags 模式位）。
   *        Single-span lock-free up-buffer write forced to `NO_BLOCK_TRIM` semantics.
   *
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @param data 源数据指针 / Source payload pointer.
   * @param size 待写入字节数 / Payload size in bytes.
   * @return size_t 实际写入的字节前缀长度（空间不足时截断，满或参数无效返回 0） /
   *                Number of prefix bytes written, or 0 when full/invalid.
   * @pre 调用方保证同一上行通道仅有一个活动写者 / Caller guarantees single writer on
   *      `up_index`.
   */
  static size_t WriteTrimNoLock(uint32_t up_index, const void* data,
                                size_t size) noexcept;

  /**
   * @brief 执行单段无锁下行读取。
   *        Single-span lock-free down-buffer read.
   *
   * @param down_index 下行通道索引 / Down-buffer channel index.
   * @param buffer 目标缓冲指针 / Destination buffer pointer.
   * @param size 最大读取字节数 / Maximum bytes to read.
   * @return size_t 实际读取字节数 / Number of bytes read.
   * @pre 调用方保证同一下行通道仅有一个活动读者 / Caller guarantees single reader on
   *      `down_index`.
   */
  static size_t ReadNoLock(uint32_t down_index, void* buffer, size_t size) noexcept;

  /**
   * @brief 无锁写入单个字符到上行通道。
   *        Lock-free single-character write to an up-buffer channel.
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @param ch 待写入字符 / Character to write.
   * @return true 写入成功 / Written; false 缓冲满或通道无效 / Full or invalid channel.
   * @pre 调用方保证同一上行通道仅有一个活动写者 / Caller guarantees single writer on
   *      `up_index`.
   */
  static bool PutCharNoLock(uint32_t up_index, char ch) noexcept;

  /**
   * @brief 无锁写入以 `\0` 结尾的 C 字符串到上行通道（遵循通道当前配置模式）。
   *        Lock-free write of a null-terminated C string using the channel's configured
   *        mode.
   * @param up_index 上行通道索引 / Up-buffer channel index.
   * @param str 以 `\0` 结尾的字符串指针 / Null-terminated C string.
   * @return size_t 实际写入字节数 / Number of bytes written.
   * @pre 调用方保证同一上行通道仅有一个活动写者 / Caller guarantees single writer on
   *      `up_index`.
   */
  static size_t WriteStringNoLock(uint32_t up_index, const char* str) noexcept;

  /**
   * @brief 非阻塞无锁从下行通道读取 1 字节。
   *        Non-blocking lock-free read of one byte from a down-buffer channel.
   * @param down_index 下行通道索引（默认 0） / Down-buffer channel index (default 0).
   * @return int32_t 读到的无符号字节值（`0..255`），无数据或无效通道返回 `-1` /
   *                 Byte value (`0..255`), or `-1` when empty or invalid.
   * @pre 调用方保证同一下行通道仅有一个活动读者 / Caller guarantees single reader on
   *      `down_index`.
   */
  static int32_t GetKeyNoLock(uint32_t down_index = 0u) noexcept;

  /**
   * @brief 切换通道 0 的虚拟终端编号（`0..15`），向通道 0 写入 2 字节切换序列。
   *        Switch active virtual terminal on channel 0 (`0..15`) by emitting the 2-byte
   *        RTT terminal switch escape sequence.
   *
   * @param terminal_id 目标虚拟终端编号（`0` 到 `15`） / Virtual terminal ID (`0..15`).
   * @return ErrorCode 成功返回 `OK`，编号越界返回 `OUT_OF_RANGE`，未配置返回
   *                   `STATE_ERR`，空间不足返回 `FULL` / OK, OUT_OF_RANGE, STATE_ERR
   *                   if channel 0 is unconfigured, or FULL.
   * @pre 调用方保证通道 0 上行仅有一个活动写者 / Caller guarantees single writer on
   *      channel 0.
   */
  static ErrorCode SetTerminal(uint8_t terminal_id) noexcept;

  /**
   * @brief 向指定虚拟终端临时输出以 `\0` 结尾的字符串，并在单次发布中切回当前活动终端。
   *        Write a null-terminated string to a virtual terminal on channel 0 and restore
   *        the active terminal within one atomic write-offset publication.
   *
   * @param terminal_id 虚拟终端编号（`0` 到 `15`） / Virtual terminal ID (`0..15`).
   * @param str 以 `\0` 结尾的字符串指针 / Null-terminated C string.
   * @return int32_t 实际写入的字符串字节数（不含 4 字节切换序列）；参数无效、通道 0
   * 未配置或 TRIM 模式下 剩余空间不足 4 字节时返回 `-1` / Payload bytes written, or `-1`
   * on error.
   * @pre 调用方保证通道 0 上行仅有一个活动写者 / Caller guarantees single writer on
   *      channel 0.
   */
  static int32_t TerminalOut(uint8_t terminal_id, const char* str) noexcept;
};

}  // namespace LibXR::Debug

/// \brief 供 J-Link / OpenOCD / probe-rs 识别的全局 SEGGER RTT 控制块符号
/// Global SEGGER RTT control block symbol exported with C linkage.
extern "C" alignas(LIBXR_RTT_CACHE_LINE_SIZE) LibXR::Debug::ControlBlock _SEGGER_RTT;
