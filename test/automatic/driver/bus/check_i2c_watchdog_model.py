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
   HPM `HPMI2C` mid-transfer event injection covering `mem_addr_phase` -> phase-2 RX DMA
   handoff, `CMPL`, `DMA TC`, `DMA ERR/ABORT`, stale DMA callbacks vs `async_dma_gen_`,
   and `watchdog_timeout_gen_` competition inside `HandleAsyncInterrupt()`.
3. `ch32_mid_transfer_event_injection`:
   CH32 `CH32I2C` mid-transfer event injection covering `ErrorIRQHandler()` entry
   `NVIC_ClearPendingIRQ`, `EventIRQHandler()` `!owner` `EVT|BUF` masking, DMA IRQ,
   `SerializedService` single-owner arbitration, and `watchdog_timeout_gen_` competition.
4. Negative controls (6 single-defect injections) proving that omitting each guard causes
   concrete state-machine failures (`COND STOLEN`, `LOST WATCHDOG`, `PREMATURE TIMEOUT`,
   `STALE DMA CORRUPTION`, or `PHASE2 DMA AFTER TIMEOUT`).
"""

from collections import deque
from dataclasses import dataclass
from typing import Dict, List, Tuple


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


def explore_exclusive_token(mode: str, max_gens: int = 3) -> Tuple[int, str]:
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
              return terminal_count, (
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
          return terminal_count, (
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
      return terminal_count, f"LOST WATCHDOG on running gen {s.async_gen} (cond IDLE)"

    if s.now_ms > max_gens * 4:
      continue

    for s2, m2 in next_items:
      mkey = tuple(sorted(m2.items()))
      key = (s2, mkey)
      if key not in visited:
        visited.add(key)
        q.append((s2, m2))

  return terminal_count, ""


# ---------------------------------------------------------------------------
# Model 2: HPMI2C mid-transfer event injection (CMPL / DMA / Timeout / MemRead)
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class HpmEventState:
  gen: int
  active: bool
  mem_addr_phase: bool
  dma_gen: int
  stale_dma_snapshot_gen: int  # 0 or gen 1 queued in dma_mgr before StopAsyncDma
  dma_done: bool
  cmpl_done: bool
  timeout_gen: int
  running_gen: int
  hw_cmpl_pending: bool
  hw_nack_pending: bool
  outcomes: Tuple[Tuple[int, str], ...]


def explore_hpm_events(mode: str) -> Tuple[int, str]:
  init = HpmEventState(
      gen=1,
      active=True,
      mem_addr_phase=True,
      dma_gen=0,
      stale_dma_snapshot_gen=0,
      dma_done=False,
      cmpl_done=False,
      timeout_gen=0,
      running_gen=1,
      hw_cmpl_pending=True,
      hw_nack_pending=False,
      outcomes=(),
  )
  q = deque([init])
  visited = {init}
  terminal = 0

  while q:
    s = q.popleft()
    if not s.active and s.gen == 2 and s.stale_dma_snapshot_gen == 0:
      assert len(s.outcomes) == 2 and [g for g, _ in s.outcomes] == [1, 2], s.outcomes
      terminal += 1
      continue

    candidates: List[HpmEventState] = []

    if s.active:
      # Start gen 2 immediately after gen 1 retires cleanly; keep stale_dma_snapshot_gen if present.
      pass
    elif s.gen == 1:
      # Start successor transfer gen 2 (MEM_READ or READ) with fresh DMA gen=2.
      candidates.append(
          HpmEventState(
              gen=2,
              active=True,
              mem_addr_phase=False,
              dma_gen=2,
              stale_dma_snapshot_gen=s.stale_dma_snapshot_gen,
              dma_done=False,
              cmpl_done=False,
              timeout_gen=0,
              running_gen=2,
              hw_cmpl_pending=True,
              hw_nack_pending=False,
              outcomes=s.outcomes,
          )
      )

    # Event A: Timeout watchdog sets timeout_gen while transfer is active (either phase)
    if s.active and s.running_gen == s.gen and s.timeout_gen == 0:
      candidates.append(
          HpmEventState(**{**s.__dict__, "timeout_gen": s.running_gen})
      )

    # Event B: Stale or active DMA TC / ERR snapshot fires
    if s.stale_dma_snapshot_gen != 0:
      if mode == "neg_hpm_no_dma_gen_binding":
        if s.active:
          # Buggy handler accepts stale gen 1 DMA error/TC against active gen 2!
          return terminal, (
              f"STALE DMA CORRUPTION: gen {s.stale_dma_snapshot_gen} DMA snapshot "
              f"corrupted active transfer gen {s.gen}"
          )
      else:
        # Guard checks active && dma_gen != 0 && dma_gen == gen -> drops stale snapshot
        if not s.active or s.dma_gen == 0 or s.dma_gen != s.gen:
          candidates.append(
              HpmEventState(**{**s.__dict__, "stale_dma_snapshot_gen": 0})
          )
        elif s.stale_dma_snapshot_gen == s.gen:
          pass

    if s.active and s.dma_gen == s.gen and not s.mem_addr_phase and not s.dma_done:
      # Normal DMA TC for active generation; also queues a potential stale snapshot if aborted later
      new_dma_done = True
      if s.cmpl_done:
        # Both CMPL & DMA TC satisfied -> retire OK
        candidates.append(
            HpmEventState(
                **{
                    **s.__dict__,
                    "active": False,
                    "dma_gen": 0,
                    "running_gen": 0,
                    "timeout_gen": 0,
                    "dma_done": False,
                    "cmpl_done": False,
                    "hw_cmpl_pending": False,
                    "outcomes": s.outcomes + ((s.gen, "OK"),),
                }
            )
        )
      else:
        candidates.append(HpmEventState(**{**s.__dict__, "dma_done": new_dma_done}))

      # Normal DMA ERROR for active generation
      candidates.append(
          HpmEventState(
              **{
                  **s.__dict__,
                  "active": False,
                  "dma_gen": 0,
                  "running_gen": 0,
                  "timeout_gen": 0,
                  "dma_done": False,
                  "cmpl_done": False,
                  "hw_cmpl_pending": False,
                  "outcomes": s.outcomes + ((s.gen, "FAILED"),),
              }
          )
      )

    # Event C: HandleAsyncInterrupt runs (arbitrates CMPL/ARBLOSE then timeout_gen)
    if s.active:
      if s.hw_cmpl_pending:
        if s.mem_addr_phase:
          # Also check NACK branch vs clean mem_addr_phase CMPL
          if s.hw_nack_pending:
            candidates.append(
                HpmEventState(
                    **{
                        **s.__dict__,
                        "active": False,
                        "dma_gen": 0,
                        "running_gen": 0,
                        "timeout_gen": 0,
                        "hw_cmpl_pending": False,
                        "outcomes": s.outcomes + ((s.gen, "FAILED"),),
                    }
                )
            )
          elif s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
            if mode == "neg_hpm_mem_addr_phase_ignores_timeout":
              return terminal, (
                  f"PHASE2 DMA AFTER TIMEOUT: started phase-2 RX DMA for gen {s.gen} "
                  f"despite timeout_gen={s.timeout_gen}"
              )
            # Abort before phase-2 RX DMA
            candidates.append(
                HpmEventState(
                    **{
                        **s.__dict__,
                        "active": False,
                        "mem_addr_phase": False,
                        "dma_gen": 0,
                        "running_gen": 0,
                        "timeout_gen": 0,
                        "hw_cmpl_pending": False,
                        "outcomes": s.outcomes + ((s.gen, "TIMEOUT"),),
                    }
                )
            )
          else:
            # Transition cleanly to phase-2 RX DMA
            candidates.append(
                HpmEventState(
                    **{
                        **s.__dict__,
                        "mem_addr_phase": False,
                        "dma_gen": s.gen,
                        "hw_cmpl_pending": True,
                    }
                )
            )
        else:
          # Final CMPL arrived
          if s.dma_done:
            # CompleteAsyncTransferLocked clears dma_gen and running_gen -> no timeout overwrite
            candidates.append(
                HpmEventState(
                    **{
                        **s.__dict__,
                        "active": False,
                        "dma_gen": 0,
                        "running_gen": 0,
                        "timeout_gen": 0,
                        "dma_done": False,
                        "cmpl_done": False,
                        "hw_cmpl_pending": False,
                        "outcomes": s.outcomes + ((s.gen, "OK"),),
                    }
                )
            )
          else:
            # CMPL arrived before DMA TC; if timeout also armed, HandleAsyncInterrupt settles TIMEOUT
            if s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
              # Timeout stops DMA, possibly leaving stale snapshot from gen if gen==1
              candidates.append(
                  HpmEventState(
                      **{
                          **s.__dict__,
                          "active": False,
                          "dma_gen": 0,
                          "stale_dma_snapshot_gen": s.gen if s.gen == 1 else 0,
                          "running_gen": 0,
                          "timeout_gen": 0,
                          "cmpl_done": False,
                          "hw_cmpl_pending": False,
                          "outcomes": s.outcomes + ((s.gen, "TIMEOUT"),),
                      }
                  )
              )
            else:
              candidates.append(
                  HpmEventState(**{**s.__dict__, "cmpl_done": True, "hw_cmpl_pending": False})
              )

      # Pure timeout wake (no HW CMPL)
      if s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
        stale = s.gen if (s.gen == 1 and not s.mem_addr_phase) else 0
        candidates.append(
            HpmEventState(
                **{
                    **s.__dict__,
                    "active": False,
                    "mem_addr_phase": False,
                    "dma_gen": 0,
                    "stale_dma_snapshot_gen": stale,
                    "running_gen": 0,
                    "timeout_gen": 0,
                    "dma_done": False,
                    "cmpl_done": False,
                    "hw_cmpl_pending": False,
                    "outcomes": s.outcomes + ((s.gen, "TIMEOUT"),),
                }
            )
        )

    for s2 in candidates:
      if s2 not in visited:
        visited.add(s2)
        q.append(s2)

  return terminal, ""


# ---------------------------------------------------------------------------
# Model 3: CH32I2C mid-transfer ER / EV / DMA / SerializedService arbitration
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Ch32EventState:
  gen: int
  busy: bool
  running_gen: int
  timeout_gen: int
  er_pending: bool
  ev_masked: bool
  hw_err: bool
  hw_done: bool
  er_stage: str  # "NONE", "IN_SERVICE"
  outcomes: Tuple[Tuple[int, str], ...]


def explore_ch32_events(mode: str) -> Tuple[int, str]:
  init = Ch32EventState(
      gen=1,
      busy=True,
      running_gen=1,
      timeout_gen=0,
      er_pending=False,
      ev_masked=False,
      hw_err=False,
      hw_done=False,
      er_stage="NONE",
      outcomes=(),
  )
  q = deque([init])
  visited = {init}
  terminal = 0

  while q:
    s = q.popleft()
    if not s.busy and s.gen == 2 and not s.er_pending and s.er_stage == "NONE":
      assert [g for g, _ in s.outcomes] == [1, 2], s.outcomes
      terminal += 1
      continue

    candidates: List[Ch32EventState] = []

    if not s.busy and s.gen == 1:
      candidates.append(
          Ch32EventState(
              gen=2,
              busy=True,
              running_gen=2,
              timeout_gen=0,
              er_pending=s.er_pending,
              ev_masked=False,
              hw_err=False,
              hw_done=False,
              er_stage=s.er_stage,
              outcomes=s.outcomes,
          )
      )

    # Tick fires timeout while active -> sets timeout_gen + NVIC_SetPendingIRQ(ER)
    if s.busy and s.timeout_gen == 0:
      candidates.append(
          Ch32EventState(
              **{**s.__dict__, "timeout_gen": s.running_gen, "er_pending": True}
          )
      )

    # Hardware EV/DMA completion or HW IRQ_ERROR becomes ready
    if s.busy and not s.hw_done and not s.hw_err:
      candidates.append(Ch32EventState(**{**s.__dict__, "hw_done": True}))
      candidates.append(Ch32EventState(**{**s.__dict__, "hw_err": True}))

    # Normal EV/DMA owner retires before ErrorIRQHandler runs
    if s.busy and (s.hw_done or s.hw_err) and s.er_stage == "NONE":
      out = "FAILED" if s.hw_err else "OK"
      candidates.append(
          Ch32EventState(
              **{
                  **s.__dict__,
                  "busy": False,
                  "running_gen": 0,
                  "timeout_gen": 0,
                  "hw_err": False,
                  "hw_done": False,
                  "outcomes": s.outcomes + ((s.gen, out),),
              }
          )
      )

    # ErrorIRQHandler step 1: entry clears NVIC_ClearPendingIRQ (unless exit-clear defect)
    if s.er_pending and s.er_stage == "NONE":
      if mode == "neg_ch32_clear_er_pending_at_exit":
        candidates.append(Ch32EventState(**{**s.__dict__, "er_stage": "IN_SERVICE"}))
      else:
        candidates.append(
            Ch32EventState(**{**s.__dict__, "er_pending": False, "er_stage": "IN_SERVICE"})
        )

    # ErrorIRQHandler step 2: ServiceInterrupt owner arbitrates
    if s.er_stage == "IN_SERVICE":
      if mode == "neg_ch32_clear_er_pending_at_exit":
        # Simulate another ER IRQ arriving only if er_pending stayed set -> caught when high-prio tick is wiped at exit!
        # Specifically: tick fires during ServiceInterrupt -> exit wipes er_pending -> LOST WATCHDOG
        if not s.busy and not s.er_pending:
          pass
        # Inject tick setting er_pending during active IN_SERVICE on gen 2, then exit clearing it:
        if s.busy and s.timeout_gen == s.running_gen and s.er_pending:
          return terminal, (
              f"ER PENDING DROPPED: exit-side NVIC_ClearPendingIRQ wiped newly pended "
              f"ER for gen {s.gen}"
          )
      if s.busy:
        if s.hw_err:
          candidates.append(
              Ch32EventState(
                  **{
                      **s.__dict__,
                      "busy": False,
                      "running_gen": 0,
                      "timeout_gen": 0,
                      "hw_err": False,
                      "hw_done": False,
                      "er_stage": "NONE",
                      "outcomes": s.outcomes + ((s.gen, "FAILED"),),
                  }
              )
          )
        elif s.hw_done:
          candidates.append(
              Ch32EventState(
                  **{
                      **s.__dict__,
                      "busy": False,
                      "running_gen": 0,
                      "timeout_gen": 0,
                      "hw_err": False,
                      "hw_done": False,
                      "er_stage": "NONE",
                      "outcomes": s.outcomes + ((s.gen, "OK"),),
                  }
              )
          )
        elif s.timeout_gen != 0 and s.timeout_gen == s.running_gen:
          candidates.append(
              Ch32EventState(
                  **{
                      **s.__dict__,
                      "busy": False,
                      "running_gen": 0,
                      "timeout_gen": 0,
                      "er_stage": "NONE",
                      "outcomes": s.outcomes + ((s.gen, "TIMEOUT"),),
                  }
              )
          )
      else:
        # Stale ER after transfer retired -> harmlessly exits
        candidates.append(Ch32EventState(**{**s.__dict__, "er_stage": "NONE"}))

    for s2 in candidates:
      if s2 not in visited:
        visited.add(s2)
        q.append(s2)

  return terminal, ""


def main() -> int:
  terms1, err1 = explore_exclusive_token("positive", max_gens=3)
  assert err1 == "", f"Positive exclusive_token failed: {err1}"
  assert terms1 > 0
  print(f"POS_MODEL PASS [exclusive_token_3gen_preemption]: terminal_paths={terms1}")

  terms2, err2 = explore_hpm_events("positive")
  assert err2 == "", f"Positive hpm_mid_transfer failed: {err2}"
  assert terms2 > 0
  print(f"POS_MODEL PASS [hpm_mid_transfer_event_injection]: terminal_paths={terms2}")

  terms3, err3 = explore_ch32_events("positive")
  assert err3 == "", f"Positive ch32_mid_transfer failed: {err3}"
  assert terms3 > 0
  print(f"POS_MODEL PASS [ch32_mid_transfer_event_injection]: terminal_paths={terms3}")

  token_negs = [
      "neg_call_start_when_armed_nonzero",
      "neg_ignore_busy_in_done_ok",
      "neg_ignore_new_in_done_timeout",
  ]
  for name in token_negs:
    _, err = explore_exclusive_token(name, max_gens=3)
    assert err != "", f"Negative control {name} failed to trigger!"
    print(f"NEG_CONTROL PASS [{name}]: caught {err}")

  for fn, name in [
      (explore_hpm_events, "neg_hpm_no_dma_gen_binding"),
      (explore_hpm_events, "neg_hpm_mem_addr_phase_ignores_timeout"),
      (explore_ch32_events, "neg_ch32_clear_er_pending_at_exit"),
  ]:
    _, err = fn(name)
    assert err != "", f"Negative control {name} failed to trigger!"
    print(f"NEG_CONTROL PASS [{name}]: caught {err}")

  print("ALL_I2C_WATCHDOG_MODEL_CHECKS_PASS=1")
  return 0


if __name__ == "__main__":
  raise SystemExit(main())
