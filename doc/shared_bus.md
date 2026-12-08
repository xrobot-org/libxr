# Shared SPI and I2C buses / 共享 SPI、I2C 总线

This page describes the Device API and migration from raw `Operation` calls.
本页说明多设备接口以及从旧 raw Bus + Operation 接口的迁移。

## Registration and lifetime / 注册与生命周期

Create devices once, during initialization. `RegisterDevice` allocates a permanent
bus-owned node and returns a small handle. Copying a handle shares the same node and
request slot; it does not register a second device. There is no runtime unregister.

```cpp
LibXR::SPIDevice imu = spi.RegisterDevice(&imu_cs);       // select low
LibXR::SPIDevice adc = spi.RegisterDevice(&adc_cs, true); // select high
LibXR::SPIDevice manual = spi.RegisterDevice();          // no automatic select
LibXR::I2CDevice magnetometer = i2c.RegisterDevice(0x1e);  // unshifted address
```

初始化阶段注册一次，Bus 拥有永久节点；句柄副本共享一个请求槽。SPI 可选片选 GPIO，
有效电平默认低。I2C 注册地址不包含 R/W 位，7/10 位寻址模式仍由物理后端配置决定。

A Device has one outstanding request. A second request to that same Device returns
`BUSY`, without altering the existing request or its completion object. Another
Device may submit while the bus is in use; its request waits in its own node.
Scheduling walks the permanent device ring, skipping idle nodes. It is round-robin
by registration position, **not submission-time FIFO**. There is no fixed-size
pending queue and no scheduler queue-full result. An idle submission drives progress
immediately; no worker thread is required.

每设备仅一个未完成请求。同设备重叠返回 `BUSY`，不修改旧请求；不同设备的请求可以并发
提交。普通完成后从刚执行节点的下一位置继续轮转，跳过空闲节点。回调中重新提交不会插队。
DRDY、转换等待和定时等待由模块处理，不是未完成的 Bus 操作。

## Ordinary operations / 普通操作

`SPIDevice` provides `Read`, `Write`, `ReadAndWrite`, and the locked shared-slot
`Transfer`. `I2CDevice` provides `Read`, `Write`, `MemRead`, and `MemWrite`.

```cpp
LibXR::Semaphore completed;
LibXR::SPI::OperationRW operation(completed, 100);
uint8_t tx[4] = {0x80, 0, 0, 0};
uint8_t rx[4] = {};
LibXR::ErrorCode result = imu.ReadAndWrite(rx, tx, operation);
```

Operations retain the public `Operation<ErrorCode>` completion modes. CALLBACK and
POLLING return `OK` for admission, not for transfer success. A completion can happen
before the initiating call returns. Polling status is `RUNNING` during pending or
active work, then `DONE` or `ERROR`; the scheduler never spins waiting for a polling
caller. Rejected requests do not send completion notifications.

BLOCK 的 timeout **仅限制等待执行权的时间**。PENDING 阶段取消成功返回 `TIMEOUT`；
调度器若先取得 ACTIVE 执行权，则调用必须等到真实物理事务结束，返回其结果。原 timeout
不是硬件执行时间上限，不能据此保证故障硬件上的有界等待。后端的硬件错误/超时恢复是
另一层机制，恢复到安全状态后通过完成回调报告。不存在 ACTIVE 后提前返回的 detached 请求。

TX and RX are borrowed. For asynchronous calls, keep storage valid and do not modify
TX or access RX until completion. For BLOCK calls, storage is safe to reuse once the
call returns, including a successful pending cancellation. There is no admission-time
payload-copy guarantee. Backends may still stage data for DMA after selection.

## Exclusive scopes / 独占范围

Lock requests use the same Device node and round-robin scheduling. A granted lock
frees its acquisition request slot before notifying the caller. Ownership itself is
held by the bus, independently of an active physical transfer.

```cpp
void Configure(LibXR::SPIDevice& device, LibXR::SPI::Configuration config)
{
  auto guard = device.Lock(100);
  if (guard.Error() != LibXR::ErrorCode::OK)
  {
    return;
  }
  // Hardware is idle and this scope owns the bus.
  LibXR::ErrorCode result = device.GetBus().SetConfig(config);
  (void)result;
} // guard unlocks
```

同步 `Lock()` 返回 RAII guard，以 `guard.Error() == ErrorCode::OK` 判断结果，不使用隐式 bool。传输通过 `guard.GetLock()` 借用权限。每个永久 Device node 在注册期创建并持有一个同步锁等待 semaphore，运行期复用，不为每次 `Lock()` 创建或销毁 semaphore；这兼容 FreeRTOS `heap_1` 等只分配不释放的配置。
A synchronous `Lock()` returns an RAII guard and is checked with `guard.Error() == ErrorCode::OK`. Each permanent Device node owns one lock-wait semaphore created at registration and reused for the life of the node; `Lock()` does not create or destroy a semaphore per call. This is compatible with allocation-only RTOS heaps such as FreeRTOS `heap_1`.

The callback form is `device.Lock(Callback<BusLock&>, in_isr)`. Use the standard
`Callback::Create(function, bound_context)` API. It has no polling or timeout mode.
Returning from the lock callback **does not unlock**. Keep bound context alive through
callback completion, and release in the last transfer's callback with
`lock.Unlock(in_isr)`. A prepared callback may execute inside `Lock()` itself.

Ordinary calls omit the optional `BusLock*`. To execute inside the exclusive scope,
pass its permission explicitly. Before using another Device on the same bus, call
`lock.Migrate(other, in_isr)` and check the result. Migration is allowed only between
physical transfers and to an idle target. It never overwrites another caller's pending
request. Unlock resumes normal round-robin after the latest anchor.

权限持有者串行化自身的提交、迁移和解锁。锁不递归。没有下一笔事务时仍保持独占，直到
显式解锁。其他模块可在各自 Device 上继续提交，但不能执行。迁移/请求遇到目标已被占用时，
由调用方解锁后重新协调，框架不抢占或覆盖旧请求。

A `BusLock` reference is valid only for its acquired scope. Do not use stale references
after Unlock. When using a synchronous guard, release early through `guard.Unlock()`;
do not separately unlock its borrowed token and leave the guard armed. A guard does not
extend an asynchronous caller's payload/context lifetime. Managed-active `Unlock`
requests handoff after that transfer; raw users must finish their physical work before
unlocking because raw operations intentionally bypass the scheduler.

## SPI shared slots and select / SPI 共享槽与片选

Only the physical SPI bus exposes buffers. Devices do not have private RX/TX storage.
`IsDoubleBuffer() == false` exposes one TX/RX pair; `true` splits configured storage into
two fixed pairs. `false` selects slot zero and `true` selects slot one. No implicit
active/pending rotation occurs, and completion never changes an address returned for a
slot. Configuring double buffering requires even storage sizes; DMA/cache platforms
also require each slot to satisfy that platform's address, size and cache-line isolation
requirements.

```cpp
LibXR::ErrorCode ExchangeSlot(LibXR::SPIDevice& device)
{
  auto guard = device.Lock(100);
  if (guard.Error() != LibXR::ErrorCode::OK)
  {
    return guard.Error();
  }
  auto& bus = device.GetBus();
  auto tx = bus.GetTxBuffer(false);
  auto rx = bus.GetRxBuffer(false);
  if (tx.size_ < 2 || rx.size_ < 2)
  {
    return LibXR::ErrorCode::SIZE_ERR;
  }
  static_cast<uint8_t*>(tx.addr_)[0] = 0x80;
  static_cast<uint8_t*>(tx.addr_)[1] = 0;
  LibXR::Semaphore completed;
  LibXR::SPI::OperationRW operation(completed, 100);
  return device.Transfer(false, 2, operation, guard.GetLock());
}
```

先取得 Bus lock，再访问共享 buffer。允许在一槽进行 DMA 时准备另一槽，但不能修改当前
TX，也不能读写硬件正在写的 RX。两个槽如果共用 cache line，同样不安全。高级 raw 接口
不运行时检查 ownership 或槽保护；这些是调用者前置条件。

`device.Transfer(second, size, op, lock)` uses the shared slot and automatic select.
`bus.Transfer(second, size, callback, in_isr)` is raw and does not control select.
`device.Select()` / `device.Deselect()` are direct GPIO helpers under a matching
acquired lock; no GPIO returns `NOT_SUPPORT`. Registration establishes the inactive
select level. Bus locking alone never holds or changes select.

For raw asynchronous transfers, assert select only after acquisition and deassert it
in the actual completion callback, before unlock. Do not deselect immediately after a
raw call merely returned `OK`.

## Physical backend contract / 物理后端契约

Raw Bus APIs stay public for advanced callers. Ordinary raw transfers take caller
buffers; the SPI slot API takes an explicit slot. Both use
`Callback<ErrorCode>` rather than `Operation`. Copies of that callback are lightweight
handles to the same callback block/context; keep that context alive through invocation.

- Non-`OK` start return: rejected; no callback and no subsequent access to request storage.
- `OK`: accepted; exactly one terminal callback, possibly before the start call returns.
- Terminal errors are reported through the same callback after hardware/DMA cleanup.

Raw calls require existing ownership, idle hardware, correct alignment/capacity and
caller-managed select. They do not check ownership, queue, wait for arbitration, or
interpret BLOCK/POLLING. `SetConfig` is an immediate raw operation under already-acquired
ownership and idle hardware. Configuration is one persistent bus setting, never
switched automatically per Device. ISR configuration support depends on the backend.

Common scheduling uses `SerializedService`. It retains actual work in Device nodes,
not in coalescible event bits. Completion result publication is separate from a wake
hint. User callbacks can enqueue nonblocking work, migrate or unlock, but must not
block on work that needs the current serialized callback to return.

完成顺序：物理终结/清理 → 自动取消片选 → 释放 Device 请求槽 → 用户完成通知 → 正常轮转。
Start 拒绝也按此完成已接纳的 Device 请求；硬件错误不自动重试。无错误的最终授锁不保证
有界进展：故障硬件或永不解锁的持有者可以阻塞后续请求。

## Context / 调用上下文

BLOCK transfer and synchronous Lock are task-only. CALLBACK/POLLING submission and
callback-form Lock may come from ISR. Unlock, Migrate and select helpers support ISR
when their own ownership/idle preconditions hold. The callback `in_isr` describes the
context actually executing that callback, not the original submitter.

## Migration checklist / 迁移说明

1. Register a permanent Device during module initialization, then use its `Operation`
   APIs. Existing raw Bus `Operation` arguments are intentionally removed.
2. SPI `MemRead/MemWrite` are removed. Encode device-specific command, address and dummy
   bytes in the module and use `ReadAndWrite`, or a locked shared-slot transfer.
3. I2C `MemRead/MemWrite` retain 8/16-bit address prefixes (16-bit MSB first). MemRead
   uses repeated START, not a STOP followed by an independent Read. No 24-bit generic
   register framing is added. Address format/meaning remains device-specific.
4. Replace implicit SPI buffer switching and active-length state with explicit
   `GetTxBuffer(second)`, `GetRxBuffer(second)`, and `Transfer(second, size, ...)`.
5. Manual SPI/I2C helpers now take registered Device handles. Configure under a scoped
   lock, not through an unowned raw call. Old BLOCK timeout expectations must be changed
   to pending-only cancellation.

The native tests validate scheduling and API behavior. Real-SDK object builds validate
backend integration, not physical timing, bus fault injection or board wiring. Board
acceptance is a separate gate for the exact firmware and connected peripherals.
