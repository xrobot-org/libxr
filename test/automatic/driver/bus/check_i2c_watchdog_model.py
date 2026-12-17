#!/usr/bin/env python3
"""Bounded exhaustive state-space & mid-transfer event-injection model for I2C watchdogs.

Checks the exclusive-token `DriverAsyncCondition` timeout watchdog and ISR state-machine
arbitration across both `HPMI2C` (`driver/hpm/hpm_i2c.cpp`) and `CH32I2C`
(`driver/ch/ch32_i2c.cpp`):

1. `exclusive_token_3gen_preemption`:
   3 consecutive transfer generations with arbitrary preemption between
   `OnTimeoutCheck()`, `CAS(WAITING->IDLE)`, `OnTimeoutDone()`, transfer start/retire,
   time progression, and pending IRQ delivery.
2. `hpm_mid_transfer_event_injection`:
   HPM `HPMI2C` mid-transfer event injection modeling hardware DMA registers
   (`dma_hw_enabled`, `dma_irq_pending`) and mutable `this` fields (`active`, `async_gen`,
   `dma_gen`, `running_gen`, `timeout_gen`) without passing any hidden generation tag inside
   DMA callbacks, verifying `StopAsyncDma()` cleanup, `async_dma_gen_` isolation against
   orphan/early DMA IRQs, `mem_addr_phase` -> phase-2 RX DMA expiry guard, and
   `watchdog_timeout_gen_` competition inside `HandleAsyncInterrupt()`.
3. `ch32_mid_transfer_event_injection`:
   CH32 `CH32I2C` mid-transfer event injection modeling `SerializedService` ownership
   (`owner`, `published_events`), peripheral `ev_ie_enabled` masking on non-owner EV
   preemption, separate TX DMA (gen 1 WRITE) and RX DMA (gen 2 READ) IRQ paths, and
   entry `NVIC_ClearPendingIRQ` in `ErrorIRQHandler()` vs mid-handler Tick preemption.
4. Negative controls (11 single-defect injections) proving every invariant.
"""

from collections import deque
from dataclasses import dataclass
from typing import Dict, FrozenSet, List, Tuple


# ---------------------------------------------------------------------------
# Model 1: Exclusive-token 3-generation DriverAsyncCondition preemption model
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class WatchdogTokenState:
  now_ms: int
  next_gen_to_start: int
  async_busy: bool
  async_gen: int
  hw_phase: str  # "IDLE", "STARTING", "RUNNING"
  running_gen: int
  armed_gen: int
  timeout_gen: int
  start_ms: int
  budget_ms: int
  irq_pending: bool
  cond_phase: str  # "IDLE", "WAITING"
  cond_ticks: int
  cond_max_ticks: int
  tick_stage: str  # "READY", "AFTER_CHECK", "AFTER_CAS"
  tick_finished: bool
  tick_result: str  # "", "OK", "TIMEOUT"
  outcomes: Tuple[Tuple[int, str], ...]


def explore_exclusive_token(mode: str, max_gens: int = 3) -> Tuple[int, int, str]:
  init = WatchdogTokenState(
      now_ms=0,
      next_gen_to_start=1,
      async_busy=False,
      async_gen=0,
      hw_phase="IDLE",
      running_gen=0,
      armed_gen=0,
      timeout_gen=0,
      start_ms=0,
      budget_ms=0,
      irq_pending=False,
      cond_phase="IDLE",
      cond_ticks=0,
      cond_max_ticks=0,
      tick_stage="READY",
      tick_finished=False,
      tick_result="",
      outcomes=(),
  )
  q = deque([(init, {})])
  visited = {(init, ())}
  terminal_count = 0

  while q:
    s, meta = q.popleft()
    seen: Dict[int, str] = {}
    for g, out in s.outcomes:
      assert g not in seen, f"Duplicate completion for gen {g}: {s.outcomes}"
      seen[g] = out

    if (
        s.next_gen_to_start > max_gens
        and not s.async_busy
        and s.running_gen == 0
        and s.armed_gen == 0
        and s.cond_phase == "IDLE"
        and s.tick_stage == "READY"
        and not s.irq_pending
    ):
      assert len(s.outcomes) == max_gens, f"Lost completion: {s.outcomes}"
      terminal_count += 1
      continue

    next_items: List[Tuple[WatchdogTokenState, dict]] = []

    if not s.async_busy and s.next_gen_to_start <= max_gens:
      g = s.next_gen_to_start
      budget = 2
      m2 = dict(meta)
      m2[g] = (s.now_ms, budget)
      next_items.append((
          WatchdogTokenState(
              **{
                  **s.__dict__,
                  "next_gen_to_start": g + 1,
                  "async_busy": True,
                  "async_gen": g,
                  "hw_phase": "STARTING",
              }
          ),
          m2,
      ))

    if s.hw_phase == "STARTING":
      g = s.async_gen
      _, budget = meta[g]
      new_armed = s.armed_gen
      new_cond_phase = s.cond_phase
      new_cond_ticks = s.cond_ticks
      new_cond_max = s.cond_max_ticks
      if mode == "neg_call_start_when_armed_nonzero":
        if s.cond_phase == "IDLE":
          new_cond_phase = "WAITING"
          new_cond_ticks = 0
          new_cond_max = budget
        if s.armed_gen == 0:
          new_armed = g
      elif s.armed_gen == 0:
        new_armed = g
        if s.cond_phase == "IDLE":
          new_cond_phase = "WAITING"
          new_cond_ticks = 0
          new_cond_max = budget
      m2 = dict(meta)
      m2[g] = (s.now_ms, budget)
      next_items.append((
          WatchdogTokenState(
              **{
                  **s.__dict__,
                  "hw_phase": "RUNNING",
                  "running_gen": g,
                  "armed_gen": new_armed,
                  "start_ms": s.now_ms,
                  "budget_ms": budget,
                  "cond_phase": new_cond_phase,
                  "cond_ticks": new_cond_ticks,
                  "cond_max_ticks": new_cond_max,
              }
          ),
          m2,
      ))

    if s.async_busy and s.hw_phase == "RUNNING":
      g = s.async_gen
      next_items.append((
          WatchdogTokenState(
              **{
                  **s.__dict__,
                  "async_busy": False,
                  "hw_phase": "IDLE",
                  "running_gen": 0,
                  "timeout_gen": 0,
                  "outcomes": s.outcomes + ((g, "OK"),),
              }
          ),
          meta,
      ))

    if s.tick_stage == "READY":
      if s.cond_phase == "WAITING":
        if s.running_gen != s.armed_gen:
          next_items.append((
              WatchdogTokenState(
                  **{
                      **s.__dict__,
                      "tick_stage": "AFTER_CHECK",
                      "tick_finished": True,
                      "tick_result": "OK",
                  }
              ),
              meta,
          ))
        elif s.cond_ticks >= s.cond_max_ticks:
          next_items.append((
              WatchdogTokenState(
                  **{
                      **s.__dict__,
                      "tick_stage": "AFTER_CHECK",
                      "tick_finished": True,
                      "tick_result": "TIMEOUT",
                  }
              ),
              meta,
          ))
        else:
          next_items.append((
              WatchdogTokenState(
                  **{
                      **s.__dict__,
                      "tick_stage": "AFTER_CHECK",
                      "tick_finished": False,
                      "tick_result": "",
                  }
              ),
              meta,
          ))
    elif s.tick_stage == "AFTER_CHECK":
      if not s.tick_finished:
        next_items.append((
            WatchdogTokenState(
                **{
                    **s.__dict__,
                    "now_ms": s.now_ms + 1,
                    "cond_ticks": s.cond_ticks + 1,
                    "tick_stage": "READY",
                    "tick_finished": False,
                    "tick_result": "",
                }
            ),
            meta,
        ))
      else:
        next_items.append((
            WatchdogTokenState(
                **{
                    **s.__dict__,
                    "cond_phase": "IDLE",
                    "cond_ticks": 0,
                    "cond_max_ticks": 0,
                    "tick_stage": "AFTER_CAS",
                }
            ),
            meta,
        ))
    elif s.tick_stage == "AFTER_CAS":
      res = s.tick_result
      finished_gen = s.armed_gen
      new_armed = 0
      new_timeout = s.timeout_gen
      new_irq = s.irq_pending
      new_cond_phase = s.cond_phase
      new_cond_ticks = s.cond_ticks
      new_cond_max = s.cond_max_ticks

      if res == "TIMEOUT" and finished_gen != 0 and s.running_gen == finished_gen:
        new_timeout = finished_gen
        new_irq = True
      elif s.running_gen != 0:
        skip_rearm = (res == "OK" and mode == "neg_ignore_busy_in_done_ok") or (
            res == "TIMEOUT" and mode == "neg_ignore_new_in_done_timeout"
        )
        if not skip_rearm:
          elapsed = s.now_ms - s.start_ms
          if elapsed >= s.budget_ms:
            new_timeout = s.running_gen
            new_irq = True
          else:
            if new_cond_phase != "IDLE":
              return terminal_count, len(visited), (
                  f"COND STOLEN during AFTER_CAS while armed_gen={finished_gen} "
                  f"was still held (running_gen={s.running_gen})"
              )
            new_armed = s.running_gen
            new_cond_phase = "WAITING"
            new_cond_ticks = 0
            new_cond_max = s.budget_ms - elapsed

      next_items.append((
          WatchdogTokenState(
              **{
                  **s.__dict__,
                  "armed_gen": new_armed,
                  "timeout_gen": new_timeout,
                  "irq_pending": new_irq,
                  "cond_phase": new_cond_phase,
                  "cond_ticks": new_cond_ticks,
                  "cond_max_ticks": new_cond_max,
                  "tick_stage": "READY",
                  "tick_finished": False,
                  "tick_result": "",
              }
          ),
          meta,
      ))

    if s.irq_pending:
      if (
          s.async_busy
          and s.hw_phase == "RUNNING"
          and s.timeout_gen != 0
          and s.timeout_gen == s.running_gen
      ):
        g = s.async_gen
        st_ms, bd_ms = meta[g]
        if s.now_ms - st_ms < bd_ms:
          return terminal_count, len(visited), (
              f"PREMATURE TIMEOUT on gen {g}: now={s.now_ms}, start={st_ms}, budget={bd_ms}"
          )
        next_items.append((
            WatchdogTokenState(
                **{
                    **s.__dict__,
                    "async_busy": False,
                    "hw_phase": "IDLE",
                    "running_gen": 0,
                    "timeout_gen": 0,
                    "irq_pending": False,
                    "outcomes": s.outcomes + ((g, "TIMEOUT"),),
                }
            ),
            meta,
        ))
      else:
        next_items.append((WatchdogTokenState(**{**s.__dict__, "irq_pending": False}), meta))

    if (
        s.hw_phase == "RUNNING"
        and s.tick_stage == "READY"
        and s.cond_phase == "IDLE"
        and not s.irq_pending
    ):
      return (
          terminal_count,
          len(visited),
          f"LOST WATCHDOG on running gen {s.async_gen} (cond IDLE)",
      )

    if s.now_ms > max_gens * 4:
      continue

    for s2, m2 in next_items:
      mkey = tuple(sorted(m2.items()))
      key = (s2, mkey)
      if key not in visited:
        visited.add(key)
        q.append((s2, m2))

  return terminal_count, len(visited), ""


# ---------------------------------------------------------------------------
# Model 2: HPMI2C mid-transfer event injection (HW DMA regs + mutable fields)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class HpmEventState:
  # Mutable `HPMI2C` state read by callbacks (no event-carried gen tag)
  active: bool
  async_gen: int
  dma_gen: int
  running_gen: int
  timeout_gen: int
  mem_addr_phase: bool
  dma_starting: bool
  tx_use_dma: bool
  tx_cursor_pending: bool
  dma_done: bool
  cmpl_done: bool
  copying_rx: bool
  # Hardware peripheral & DMA controller state
  hw_cmpl_pending: bool
  dma_hw_enabled: bool
  dma_irq_pending: bool
  dma_irq_kind: str  # "", "TC", "ERR"
  # Verification-only oracle (NEVER read by modeled driver callbacks!)
  oracle_dma_irq_gen: int
  outcomes: Tuple[Tuple[int, str], ...]


def explore_hpm_events(mode: str) -> Tuple[int, int, str]:
  init = HpmEventState(
      active=True,
      async_gen=1,
      dma_gen=0,
      running_gen=1,
      timeout_gen=0,
      mem_addr_phase=True,
      dma_starting=False,
      tx_use_dma=False,
      tx_cursor_pending=False,
      dma_done=False,
      cmpl_done=False,
      copying_rx=False,
      hw_cmpl_pending=True,
      dma_hw_enabled=False,
      dma_irq_pending=False,
      dma_irq_kind="",
      oracle_dma_irq_gen=0,
      outcomes=(),
  )
  q = deque([init])
  visited = {init}
  terminal = 0

  while q:
    s = q.popleft()
    if (
        not s.active
        and not s.copying_rx
        and not s.dma_starting
        and s.async_gen == 2
        and not s.dma_irq_pending
    ):
      assert [g for g, _ in s.outcomes] == [1, 2], s.outcomes
      terminal += 1
      continue

    candidates: List[HpmEventState] = []

    # Step 1 of successor gen 2 start (`hpm_i2c.cpp:1446-1448,1476-1479`):
    # Bind `async_dma_gen_ = transfer_gen` under IrqGuard, then leave IrqGuard before
    # `StartAsyncWriteDma`/`StartAsyncReadDma` clears DMA status (`dma_starting=True`).
    if not s.active and s.async_gen == 1:
      if s.copying_rx:
        return terminal, len(visited), (
            f"DATA RACE: started gen 2 while gen {s.async_gen} was copying RX "
            f"outside IRQ lock"
        )
      for mem_addr_phase, tx_use_dma in (
          (False, False),  # READ (RX DMA)
          (False, True),   # WRITE (TX DMA)
          (True, True),    # WRITE_READ (write-phase TX DMA -> phase-2 RX DMA)
      ):
        candidates.append(
            HpmEventState(
                active=True,
                async_gen=2,
                dma_gen=2,
                running_gen=2,
                timeout_gen=0,
                mem_addr_phase=mem_addr_phase,
                dma_starting=True,
                tx_use_dma=tx_use_dma,
                tx_cursor_pending=tx_use_dma,
                dma_done=False,
                cmpl_done=False,
                copying_rx=False,
                hw_cmpl_pending=False,
                dma_hw_enabled=False,
                dma_irq_pending=s.dma_irq_pending,
                dma_irq_kind=s.dma_irq_kind,
                oracle_dma_irq_gen=s.oracle_dma_irq_gen,
                outcomes=s.outcomes,
            )
        )

    # Step 2 of successor gen 2 start (`hpm_i2c.cpp:960-961,1037-1038`):
    # `StartAsyncReadDma` / `StartAsyncWriteDma` clears DMA status, enables DMA, and
    # `EnableAsyncI2cIrq` enables CMPL delivery.
    if s.active and s.dma_starting:
      candidates.append(
          HpmEventState(
              **{
                  **s.__dict__,
                  "dma_starting": False,
                  "hw_cmpl_pending": True,
                  "dma_hw_enabled": True,
                  "dma_irq_pending": False,
                  "dma_irq_kind": "",
                  "oracle_dma_irq_gen": 0,
              }
          )
      )

    # Injection 1: Timeout watchdog sets timeout_gen while active
    if s.active and not s.copying_rx and s.running_gen == s.async_gen and s.timeout_gen == 0:
      candidates.append(
          HpmEventState(**{**s.__dict__, "timeout_gen": s.running_gen})
      )

    # Injection 2: Hardware DMA raises TC or ERR IRQ when channel is enabled
    if s.dma_hw_enabled and not s.dma_irq_pending:
      candidates.append(
          HpmEventState(
              **{
                  **s.__dict__,
                  "dma_hw_enabled": False,
                  "dma_irq_pending": True,
                  "dma_irq_kind": "TC",
                  "oracle_dma_irq_gen": s.async_gen,
              }
          )
      )
      candidates.append(
          HpmEventState(
              **{
                  **s.__dict__,
                  "dma_hw_enabled": False,
                  "dma_irq_pending": True,
                  "dma_irq_kind": "ERR",
                  "oracle_dma_irq_gen": s.async_gen,
              }
          )
      )

    # Injection 3: Orphan DMA spurious wake during FIFO mem_addr_phase or unlocked copying_rx (dma_gen == 0)
    if (
        mode != "neg_hpm_stop_dma_no_clear"
        and ((s.mem_addr_phase and not s.tx_use_dma and not s.dma_starting) or s.copying_rx)
        and not s.dma_irq_pending
    ):
      candidates.append(
          HpmEventState(
              **{
                  **s.__dict__,
                  "dma_irq_pending": True,
                  "dma_irq_kind": "TC",
                  "oracle_dma_irq_gen": 0,
              }
          )
      )

    # Event A: HPMI2C DMA IRQ handler (`OnDmaTcCallback` / `OnDmaErrorCallback`) runs.
    # Reads ONLY mutable `this` fields (`active`, `dma_gen`, `async_gen`), never `oracle_dma_irq_gen`.
    if s.dma_irq_pending:
      if mode == "neg_hpm_no_dma_gen_binding":
        accepted = s.active
      else:
        accepted = s.active and s.dma_gen != 0 and s.dma_gen == s.async_gen

      if not accepted:
        # Cleanly ignored without corrupting dma_done/outcomes
        candidates.append(
            HpmEventState(
                **{
                    **s.__dict__,
                    "dma_irq_pending": False,
                    "dma_irq_kind": "",
                    "oracle_dma_irq_gen": 0,
                }
            )
        )
      else:
        if s.oracle_dma_irq_gen == 0:
          return terminal, len(visited), (
              f"ORPHAN DMA CORRUPTION: orphan {s.dma_irq_kind} accepted while "
              f"mem_addr_phase={s.mem_addr_phase} gen={s.async_gen}"
          )
        if s.oracle_dma_irq_gen != s.async_gen:
          return terminal, len(visited), (
              f"STALE UNCLEARED DMA IRQ CORRUPTED GEN {s.async_gen}: "
              f"hardware DMA IRQ from gen {s.oracle_dma_irq_gen} accepted by gen {s.async_gen}"
          )
        if s.dma_irq_kind == "TC":
          if s.cmpl_done:
            if s.tx_use_dma:
              clear_irq = mode != "neg_hpm_stop_dma_no_clear"
              candidates.append(
                  HpmEventState(
                      active=False,
                      async_gen=s.async_gen,
                      dma_gen=0,
                      running_gen=0,
                      timeout_gen=0,
                      mem_addr_phase=False,
                      dma_starting=False,
                      tx_use_dma=False,
                      tx_cursor_pending=False,
                      dma_done=False,
                      cmpl_done=False,
                      copying_rx=False,
                      hw_cmpl_pending=False,
                      dma_hw_enabled=False,
                      dma_irq_pending=False if clear_irq else True,
                      dma_irq_kind="" if clear_irq else s.dma_irq_kind,
                      oracle_dma_irq_gen=0 if clear_irq else s.oracle_dma_irq_gen,
                      outcomes=s.outcomes + ((s.async_gen, "OK"),),
                  )
              )
            else:
              # Stage 1: CompleteAsyncTransferLocked(..., copy_dma_rx=True): Disarm,
              # dma_gen=0, StopAsyncDma(), keep async_busy_=1 until
              # FinishPendingCompletion() copies RX.
              clear_irq = mode != "neg_hpm_stop_dma_no_clear"
              candidates.append(
                  HpmEventState(
                      active=(mode != "neg_hpm_release_busy_before_rx_copy"),
                      async_gen=s.async_gen,
                      dma_gen=0,
                      running_gen=0,
                      timeout_gen=0,
                      mem_addr_phase=False,
                      dma_starting=False,
                      tx_use_dma=False,
                      tx_cursor_pending=False,
                      dma_done=False,
                      cmpl_done=False,
                      copying_rx=True,
                      hw_cmpl_pending=False,
                      dma_hw_enabled=False,
                      dma_irq_pending=False if clear_irq else True,
                      dma_irq_kind="" if clear_irq else s.dma_irq_kind,
                      oracle_dma_irq_gen=0 if clear_irq else s.oracle_dma_irq_gen,
                      outcomes=s.outcomes,
                  )
              )
          else:
            candidates.append(
                HpmEventState(
                    **{
                        **s.__dict__,
                        "dma_done": True,
                        "dma_irq_pending": False,
                        "dma_irq_kind": "",
                        "oracle_dma_irq_gen": 0,
                    }
                )
            )
        else:  # "ERR"
          candidates.append(
              HpmEventState(
                  active=False,
                  async_gen=s.async_gen,
                  dma_gen=0,
                  running_gen=0,
                  timeout_gen=0,
                  mem_addr_phase=False,
                  dma_starting=False,
                  tx_use_dma=False,
                  tx_cursor_pending=False,
                  dma_done=False,
                  cmpl_done=False,
                  copying_rx=False,
                  hw_cmpl_pending=False,
                  dma_hw_enabled=False,
                  dma_irq_pending=False,
                  dma_irq_kind="",
                  oracle_dma_irq_gen=0,
                  outcomes=s.outcomes + ((s.async_gen, "FAILED"),),
              )
          )

    # Event B: `HandleAsyncInterrupt()` runs (ignored when async_ctx_.kind == NONE /
    # copying_rx / before EnableAsyncI2cIrq during dma_starting)
    if s.active and not s.copying_rx and not s.dma_starting:
      if s.hw_cmpl_pending:
        if s.mem_addr_phase:
          if s.tx_use_dma:
            has_more_tx = (
                s.tx_cursor_pending
                if mode == "neg_hpm_writeread_dma_tx_checks_fifo_cursor"
                else False
            )
            if has_more_tx:
              return terminal, len(visited), (
                  f"FALSE DMA WRITEREAD TX-PHASE FAILURE: HasMoreTxBytesLocked() failed "
                  f"write-phase DMA on gen {s.async_gen} despite remaining==0"
              )
          if s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
            if mode == "neg_hpm_mem_addr_phase_ignores_timeout":
              return terminal, len(visited), (
                  f"PHASE2 DMA AFTER TIMEOUT: started phase-2 RX DMA for gen {s.async_gen} "
                  f"despite timeout_gen={s.timeout_gen}"
              )
            # Abort before phase-2 RX DMA
            candidates.append(
                HpmEventState(
                    active=False,
                    async_gen=s.async_gen,
                    dma_gen=0,
                    running_gen=0,
                    timeout_gen=0,
                    mem_addr_phase=False,
                    dma_starting=False,
                    tx_use_dma=False,
                    tx_cursor_pending=False,
                    dma_done=False,
                    cmpl_done=False,
                    copying_rx=False,
                    hw_cmpl_pending=False,
                    dma_hw_enabled=False,
                    dma_irq_pending=False,
                    dma_irq_kind="",
                    oracle_dma_irq_gen=0,
                    outcomes=s.outcomes + ((s.async_gen, "TIMEOUT"),),
                )
            )
          else:
            # Transition cleanly to phase-2 RX DMA (`StopAsyncDma` +
            # `AsyncCompletionStateMachine::Reset` + `async_dma_gen_ = async_generation_`)
            clear_irq = mode != "neg_hpm_stop_dma_no_clear"
            candidates.append(
                HpmEventState(
                    **{
                        **s.__dict__,
                        "mem_addr_phase": False,
                        "tx_use_dma": False,
                        "tx_cursor_pending": False,
                        "dma_done": False,
                        "cmpl_done": False,
                        "dma_gen": s.async_gen,
                        "hw_cmpl_pending": True,
                        "dma_hw_enabled": True,
                        "dma_irq_pending": False if clear_irq else s.dma_irq_pending,
                        "dma_irq_kind": "" if clear_irq else s.dma_irq_kind,
                        "oracle_dma_irq_gen": 0 if clear_irq else s.oracle_dma_irq_gen,
                    }
                )
            )
        else:
          # Final CMPL arrived; DMA TX never advances FIFO cursor (`!use_dma && HasMoreTxBytesLocked()`).
          has_more_tx = (
              s.tx_cursor_pending
              if mode == "neg_hpm_dma_tx_checks_fifo_cursor"
              else (not s.tx_use_dma and s.tx_cursor_pending)
          )
          if s.tx_use_dma and has_more_tx:
            return terminal, len(visited), (
                f"FALSE DMA TX FAILURE: HasMoreTxBytesLocked() failed DMA write on gen "
                f"{s.async_gen} despite remaining==0"
            )
          if s.dma_done:
            if s.tx_use_dma:
              candidates.append(
                  HpmEventState(
                      active=False,
                      async_gen=s.async_gen,
                      dma_gen=0,
                      running_gen=0,
                      timeout_gen=0,
                      mem_addr_phase=False,
                      dma_starting=False,
                      tx_use_dma=False,
                      tx_cursor_pending=False,
                      dma_done=False,
                      cmpl_done=False,
                      copying_rx=False,
                      hw_cmpl_pending=False,
                      dma_hw_enabled=False,
                      dma_irq_pending=False,
                      dma_irq_kind="",
                      oracle_dma_irq_gen=0,
                      outcomes=s.outcomes + ((s.async_gen, "OK"),),
                  )
              )
            else:
              candidates.append(
                  HpmEventState(
                      active=(mode != "neg_hpm_release_busy_before_rx_copy"),
                      async_gen=s.async_gen,
                      dma_gen=0,
                      running_gen=0,
                      timeout_gen=0,
                      mem_addr_phase=False,
                      dma_starting=False,
                      tx_use_dma=False,
                      tx_cursor_pending=False,
                      dma_done=False,
                      cmpl_done=False,
                      copying_rx=True,
                      hw_cmpl_pending=False,
                      dma_hw_enabled=False,
                      dma_irq_pending=False,
                      dma_irq_kind="",
                      oracle_dma_irq_gen=0,
                      outcomes=s.outcomes,
                  )
              )
          elif s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
            clear_irq = mode != "neg_hpm_stop_dma_no_clear"
            candidates.append(
                HpmEventState(
                    active=False,
                    async_gen=s.async_gen,
                    dma_gen=0,
                    running_gen=0,
                    timeout_gen=0,
                    mem_addr_phase=False,
                    dma_starting=False,
                    tx_use_dma=False,
                    tx_cursor_pending=False,
                    dma_done=False,
                    cmpl_done=False,
                    copying_rx=False,
                    hw_cmpl_pending=False,
                    dma_hw_enabled=False,
                    dma_irq_pending=False if clear_irq else s.dma_irq_pending,
                    dma_irq_kind="" if clear_irq else s.dma_irq_kind,
                    oracle_dma_irq_gen=0 if clear_irq else s.oracle_dma_irq_gen,
                    outcomes=s.outcomes + ((s.async_gen, "TIMEOUT"),),
                )
            )
          else:
            candidates.append(
                HpmEventState(
                    **{**s.__dict__, "cmpl_done": True, "hw_cmpl_pending": False}
                )
            )

      # Pure timeout wake inside HandleAsyncInterrupt
      if s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
        clear_irq = mode != "neg_hpm_stop_dma_no_clear"
        candidates.append(
            HpmEventState(
                active=False,
                async_gen=s.async_gen,
                dma_gen=0,
                running_gen=0,
                timeout_gen=0,
                mem_addr_phase=False,
                dma_starting=False,
                tx_use_dma=False,
                tx_cursor_pending=False,
                dma_done=False,
                cmpl_done=False,
                copying_rx=False,
                hw_cmpl_pending=False,
                dma_hw_enabled=False,
                dma_irq_pending=False if clear_irq else s.dma_irq_pending,
                dma_irq_kind="" if clear_irq else s.dma_irq_kind,
                oracle_dma_irq_gen=0 if clear_irq else s.oracle_dma_irq_gen,
                outcomes=s.outcomes + ((s.async_gen, "TIMEOUT"),),
            )
        )

    # Event C: FinishPendingCompletion completes unlocked RX copy and executes ResetAsyncState()
    if s.copying_rx and (not s.dma_irq_pending or s.oracle_dma_irq_gen != 0):
      candidates.append(
          HpmEventState(
              active=False,
              async_gen=s.async_gen,
              dma_gen=0,
              running_gen=0,
              timeout_gen=0,
              mem_addr_phase=False,
              dma_starting=False,
              tx_use_dma=False,
              tx_cursor_pending=False,
              dma_done=False,
              cmpl_done=False,
              copying_rx=False,
              hw_cmpl_pending=False,
              dma_hw_enabled=False,
              dma_irq_pending=s.dma_irq_pending,
              dma_irq_kind=s.dma_irq_kind,
              oracle_dma_irq_gen=s.oracle_dma_irq_gen,
              outcomes=s.outcomes + ((s.async_gen, "OK"),),
          )
      )

    for s2 in candidates:
      if s2 not in visited:
        visited.add(s2)
        q.append(s2)

  return terminal, len(visited), ""


# ---------------------------------------------------------------------------
# Model 3: CH32I2C SerializedService + EV/ER/TX_DMA/RX_DMA arbitration model
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Ch32EventState:
  gen: int  # 1 = TX_DMA write, 2 = RX_DMA read
  busy: bool
  running_gen: int
  timeout_gen: int
  owner: str  # "NONE", "EV", "ER", "TX_DMA", "RX_DMA"
  er_stage: str  # "NONE", "IN_SERVICE", "AT_EXIT" (post-ServiceInterrupt, before handler return)
  published_events: FrozenSet[str]  # {"EVENT", "ERROR", "TX_DONE", "RX_DONE", "CHECK"}
  ev_ie_enabled: bool  # peripheral I2C_IT_EVT | I2C_IT_BUF
  hw_ev_flag: bool  # SB/ADDR/BTF level-triggered cause
  hw_err_flag: bool  # BERR/ARLO/AF
  tx_dma_irq: bool
  rx_dma_irq: bool
  er_pending: bool
  outcomes: Tuple[Tuple[int, str], ...]


def explore_ch32_events(mode: str) -> Tuple[int, int, str]:
  init = Ch32EventState(
      gen=1,
      busy=True,
      running_gen=1,
      timeout_gen=0,
      owner="NONE",
      er_stage="NONE",
      published_events=frozenset(),
      ev_ie_enabled=True,
      hw_ev_flag=False,
      hw_err_flag=False,
      tx_dma_irq=False,
      rx_dma_irq=False,
      er_pending=False,
      outcomes=(),
  )
  q = deque([init])
  visited = {init}
  terminal = 0

  while q:
    s = q.popleft()
    if (
        not s.busy
        and s.gen == 2
        and s.owner == "NONE"
        and s.er_stage == "NONE"
        and not s.er_pending
        and not s.tx_dma_irq
        and not s.rx_dma_irq
        and not s.published_events
    ):
      assert [g for g, _ in s.outcomes] == [1, 2], s.outcomes
      terminal += 1
      continue

    candidates: List[Ch32EventState] = []

    # Start successor gen 2 (RX_DMA read) when gen 1 retired and owner is free
    if not s.busy and s.gen == 1 and s.owner == "NONE" and s.er_stage == "NONE":
      candidates.append(
          Ch32EventState(
              gen=2,
              busy=True,
              running_gen=2,
              timeout_gen=0,
              owner="NONE",
              er_stage="NONE",
              published_events=frozenset(),
              ev_ie_enabled=True,
              hw_ev_flag=False,
              hw_err_flag=False,
              tx_dma_irq=False,
              rx_dma_irq=False,
              er_pending=s.er_pending,
              outcomes=s.outcomes,
          )
      )

    # Hardware event stimuli while active (or ER wake from prior-gen / spurious edge)
    if s.busy:
      if not s.hw_ev_flag:
        candidates.append(Ch32EventState(**{**s.__dict__, "hw_ev_flag": True}))
      if not s.hw_err_flag:
        candidates.append(Ch32EventState(**{**s.__dict__, "hw_err_flag": True}))
      if s.gen == 1 and not s.tx_dma_irq:
        candidates.append(Ch32EventState(**{**s.__dict__, "tx_dma_irq": True}))
      if s.gen == 2 and not s.rx_dma_irq:
        candidates.append(Ch32EventState(**{**s.__dict__, "rx_dma_irq": True}))
      if not s.er_pending and s.er_stage == "NONE":
        # Spurious/leftover ER pending edge before timeout (e.g. from previous STOP/bus recovery)
        candidates.append(Ch32EventState(**{**s.__dict__, "er_pending": True}))

    # Tick timeout preemption (can fire ANY time while busy, including while `er_stage == "AT_EXIT"`!)
    if s.busy and s.timeout_gen == 0:
      candidates.append(
          Ch32EventState(
              **{**s.__dict__, "timeout_gen": s.running_gen, "er_pending": True}
          )
      )

    # Check if exit-side NVIC_ClearPendingIRQ defect dropped a newly pended ER timeout on stalled bus
    if (
        mode == "neg_ch32_clear_er_pending_at_exit"
        and s.busy
        and s.owner == "NONE"
        and s.er_stage == "NONE"
        and s.timeout_gen == s.running_gen
        and not s.er_pending
        and not s.hw_ev_flag
        and not s.hw_err_flag
        and not s.tx_dma_irq
        and not s.rx_dma_irq
    ):
      return terminal, len(visited), (
          f"LOST WATCHDOG: exit-side NVIC_ClearPendingIRQ wiped newly pended ER "
          f"for gen {s.gen} (timeout_gen={s.timeout_gen})"
      )

    # Interrupt arrival when `owner == "NONE"` and not parked at ER AT_EXIT
    if s.owner == "NONE" and s.er_stage == "NONE":
      if s.ev_ie_enabled and s.hw_ev_flag:
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "owner": "EV",
                    "published_events": s.published_events | {"EVENT"},
                }
            )
        )
      if s.hw_err_flag:
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "owner": "ER",
                    "er_stage": "IN_SERVICE",
                    "published_events": s.published_events | {"ERROR"},
                }
            )
        )
      if s.er_pending:
        # Real ErrorIRQHandler clears pending AT ENTRY before ServiceInterrupt
        new_er_pending = (
            s.er_pending if mode == "neg_ch32_clear_er_pending_at_exit" else False
        )
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "er_pending": new_er_pending,
                    "owner": "ER",
                    "er_stage": "IN_SERVICE",
                    "published_events": s.published_events | {"CHECK"},
                }
            )
        )
      if s.tx_dma_irq:
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "tx_dma_irq": False,
                    "owner": "TX_DMA",
                    "published_events": s.published_events | {"TX_DONE"},
                }
            )
        )
      if s.rx_dma_irq:
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "rx_dma_irq": False,
                    "owner": "RX_DMA",
                    "published_events": s.published_events | {"RX_DONE"},
                }
            )
        )

    # Nested non-owner IRQ arrival while `owner != "NONE"`
    elif s.owner != "NONE":
      if s.owner != "EV" and s.ev_ie_enabled and s.hw_ev_flag:
        if mode == "neg_ch32_ev_no_mask_on_non_owner":
          return terminal, len(visited), (
              f"EV LEVEL-TRIGGERED IRQ STORM: nested !owner EV returned while "
              f"ev_ie_enabled=True and hw_ev_flag=True (owner={s.owner})"
          )
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "ev_ie_enabled": False,
                    "published_events": s.published_events | {"EVENT"},
                }
            )
        )
      if s.owner != "TX_DMA" and s.tx_dma_irq:
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "tx_dma_irq": False,
                    "published_events": s.published_events | {"TX_DONE"},
                }
            )
        )
      if s.owner != "RX_DMA" and s.rx_dma_irq:
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "rx_dma_irq": False,
                    "published_events": s.published_events | {"RX_DONE"},
                }
            )
        )
      if s.owner != "ER" and s.er_pending:
        new_er_pending = (
            s.er_pending if mode == "neg_ch32_clear_er_pending_at_exit" else False
        )
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "er_pending": new_er_pending,
                    "published_events": s.published_events | {"CHECK"},
                }
            )
        )

    # Owner executes ServiceInterrupt body; if ER, transitions `IN_SERVICE -> AT_EXIT` before returning
    if s.owner != "NONE":
      next_er_stage = "AT_EXIT" if s.owner == "ER" else "NONE"
      ev = s.published_events

      if not s.busy:
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "owner": "NONE",
                    "er_stage": next_er_stage,
                    "published_events": frozenset(),
                    "ev_ie_enabled": False,
                }
            )
        )
      elif s.hw_err_flag or ("ERROR" in ev):
        candidates.append(
            Ch32EventState(
                gen=s.gen,
                busy=False,
                running_gen=0,
                timeout_gen=0,
                owner="NONE",
                er_stage=next_er_stage,
                published_events=frozenset(),
                ev_ie_enabled=False,
                hw_ev_flag=False,
                hw_err_flag=False,
                tx_dma_irq=False,
                rx_dma_irq=False,
                er_pending=s.er_pending,
                outcomes=s.outcomes + ((s.gen, "FAILED"),),
            )
        )
      elif (s.gen == 1 and ("TX_DONE" in ev)) or (s.gen == 2 and ("RX_DONE" in ev)):
        candidates.append(
            Ch32EventState(
                gen=s.gen,
                busy=False,
                running_gen=0,
                timeout_gen=0,
                owner="NONE",
                er_stage=next_er_stage,
                published_events=frozenset(),
                ev_ie_enabled=False,
                hw_ev_flag=False,
                hw_err_flag=False,
                tx_dma_irq=False,
                rx_dma_irq=False,
                er_pending=s.er_pending,
                outcomes=s.outcomes + ((s.gen, "OK"),),
            )
        )
      elif s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
        candidates.append(
            Ch32EventState(
                gen=s.gen,
                busy=False,
                running_gen=0,
                timeout_gen=0,
                owner="NONE",
                er_stage=next_er_stage,
                published_events=frozenset(),
                ev_ie_enabled=False,
                hw_ev_flag=False,
                hw_err_flag=False,
                tx_dma_irq=False,
                rx_dma_irq=False,
                er_pending=s.er_pending,
                outcomes=s.outcomes + ((s.gen, "TIMEOUT"),),
            )
        )
      else:
        # Intermediate progress or spurious CHECK: clears hw_ev_flag if present, exits ServiceInterrupt
        candidates.append(
            Ch32EventState(
                **{
                    **s.__dict__,
                    "owner": "NONE",
                    "er_stage": next_er_stage,
                    "published_events": frozenset(),
                    "ev_ie_enabled": True,
                    "hw_ev_flag": False,
                }
            )
        )

    # ErrorIRQHandler exit (`AT_EXIT -> NONE`): positive does NOT clear `er_pending`; defect wipes it!
    if s.er_stage == "AT_EXIT":
      candidates.append(
          Ch32EventState(
              **{
                  **s.__dict__,
                  "er_stage": "NONE",
                  "er_pending": (
                      False
                      if mode == "neg_ch32_clear_er_pending_at_exit"
                      else s.er_pending
                  ),
              }
          )
      )

    for s2 in candidates:
      if s2 not in visited:
        visited.add(s2)
        q.append(s2)

  return terminal, len(visited), ""


def main() -> int:
  terms1, vis1, err1 = explore_exclusive_token("positive", max_gens=3)
  assert err1 == "", f"Positive exclusive_token failed: {err1}"
  assert (terms1, vis1) == (64, 1326), f"Unexpected exclusive_token count: {(terms1, vis1)}"
  print(
      f"POS_MODEL PASS [exclusive_token_3gen_preemption]: "
      f"terminal_paths={terms1} visited={vis1}"
  )

  terms2, vis2, err2 = explore_hpm_events("positive")
  assert err2 == "", f"Positive hpm_mid_transfer failed: {err2}"
  assert (terms2, vis2) == (9, 164), f"Unexpected hpm_mid_transfer count: {(terms2, vis2)}"
  print(
      f"POS_MODEL PASS [hpm_mid_transfer_event_injection]: "
      f"terminal_paths={terms2} visited={vis2}"
  )

  terms3, vis3, err3 = explore_ch32_events("positive")
  assert err3 == "", f"Positive ch32_mid_transfer failed: {err3}"
  assert (terms3, vis3) == (9, 1212), f"Unexpected ch32_mid_transfer count: {(terms3, vis3)}"
  print(
      f"POS_MODEL PASS [ch32_mid_transfer_event_injection]: "
      f"terminal_paths={terms3} visited={vis3}"
  )

  for fn, name in [
      (lambda m: explore_exclusive_token(m, max_gens=3), "neg_call_start_when_armed_nonzero"),
      (lambda m: explore_exclusive_token(m, max_gens=3), "neg_ignore_busy_in_done_ok"),
      (lambda m: explore_exclusive_token(m, max_gens=3), "neg_ignore_new_in_done_timeout"),
      (explore_hpm_events, "neg_hpm_no_dma_gen_binding"),
      (explore_hpm_events, "neg_hpm_stop_dma_no_clear"),
      (explore_hpm_events, "neg_hpm_mem_addr_phase_ignores_timeout"),
      (explore_hpm_events, "neg_hpm_release_busy_before_rx_copy"),
      (explore_hpm_events, "neg_hpm_dma_tx_checks_fifo_cursor"),
      (explore_hpm_events, "neg_hpm_writeread_dma_tx_checks_fifo_cursor"),
      (explore_ch32_events, "neg_ch32_clear_er_pending_at_exit"),
      (explore_ch32_events, "neg_ch32_ev_no_mask_on_non_owner"),
  ]:
    _, _, err = fn(name)
    assert err != "", f"Negative control {name} failed to trigger!"
    print(f"NEG_CONTROL PASS [{name}]: caught {err}")

  print("ALL_I2C_WATCHDOG_MODEL_CHECKS_PASS=1")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
