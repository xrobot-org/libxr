#!/usr/bin/env python3
"""Bounded exhaustive state-space model for the STM32I2C DriverAsyncCondition watchdog.

Verifies exclusive-token generation arbitration across `PrepareTransfer`,
`CompleteTransferStart`, `OnTimeoutCheck`, `OnTimeoutDone` (`NVIC_SetPendingIRQ`),
wrapped `HAL_I2C_EV/ER_IRQHandler` (`HandleWrappedIrq` + `irq_nesting` + expected-gen
retirement), two-step DMA completion preemption under the enforced DMA >= EV/ER
priority contract, `WriteRead` sequential TX->RX transition, and immediate start
failure recovery across 3 consecutive generations, plus negative controls and I2C v1/v2
long-transfer timeout budget bounds.
"""

from collections import deque
from dataclasses import dataclass
from typing import Dict, Tuple


@dataclass(frozen=True)
class Stm32I2cWatchdogState:
  next_gen: int
  active_gen: int
  armed_gen: int
  timeout_gen: int
  transfer_active: bool
  transfer_started: bool
  recovering: bool
  seq_phase: str  # "NONE", "TX", "RX"
  hw_phase: str  # "IDLE", "HAL_START", "RUNNING", "DMA_CPLT", "ER_ABORT", "HUNG"
  ev_pending: bool
  irq_nesting: int
  ev_irq_retire_gen: int
  dma_cplt_gen: int
  er_abort_cb_gen: int
  dma_abort_cb_valid: bool
  cond_state: str  # "IDLE", "WAITING"
  done_pending: str  # "", "CANCEL", "TIMEOUT"
  cond_ticks: int
  armed_ticks: int
  outcomes: Tuple[Tuple[int, str], ...]


def explore(mode: str, max_gens: int = 3) -> Tuple[int, int, int]:
  init = Stm32I2cWatchdogState(
      next_gen=1,
      active_gen=0,
      armed_gen=0,
      timeout_gen=0,
      transfer_active=False,
      transfer_started=False,
      recovering=False,
      seq_phase="NONE",
      hw_phase="IDLE",
      ev_pending=False,
      irq_nesting=0,
      ev_irq_retire_gen=0,
      dma_cplt_gen=0,
      er_abort_cb_gen=0,
      dma_abort_cb_valid=False,
      cond_state="IDLE",
      done_pending="",
      cond_ticks=0,
      armed_ticks=0,
      outcomes=(),
  )
  q = deque([init])
  visited = {init}
  terminals = 0
  max_nesting_seen = 0

  def push(ns: Stm32I2cWatchdogState, out_edges: list) -> None:
    out_edges.append(ns)
    if ns not in visited:
      visited.add(ns)
      q.append(ns)

  while q:
    s = q.popleft()
    if s.irq_nesting > max_nesting_seen:
      max_nesting_seen = s.irq_nesting

    seen: Dict[int, str] = {}
    for g, out in s.outcomes:
      assert g not in seen, f"Duplicate completion for gen {g}: {s.outcomes}"
      seen[g] = out

    assert not (
        s.cond_state == "WAITING" and s.done_pending != ""
    ), f"Orphaned WAITING condition while done_pending active in mode={mode}: {s}"
    assert not (
        s.cond_state == "WAITING" and s.armed_gen == 0
    ), f"WAITING condition with cleared armed_gen in mode={mode}: {s}"
    assert not (
        not s.transfer_started
        and s.active_gen != 0
        and (s.armed_gen == s.active_gen or s.timeout_gen == s.active_gen)
    ), f"Transfer armed or timed out before HAL start in mode={mode}: {s}"

    if (
        s.next_gen > max_gens
        and not s.transfer_active
        and not s.transfer_started
        and not s.recovering
        and s.active_gen == 0
        and s.armed_gen == 0
        and s.cond_state == "IDLE"
        and s.done_pending == ""
        and not s.ev_pending
        and s.irq_nesting == 0
        and s.ev_irq_retire_gen == 0
        and s.dma_cplt_gen == 0
        and s.er_abort_cb_gen == 0
    ):
      assert len(s.outcomes) == max_gens, f"Lost completion: {s.outcomes}"
      terminals += 1
      continue

    edges = []

    # 1. Start next transfer when controller is idle
    if (
        s.next_gen <= max_gens
        and not s.transfer_active
        and not s.recovering
        and s.hw_phase == "IDLE"
    ):
      g = s.next_gen
      assert g != s.armed_gen and g != s.timeout_gen, (
          f"Generation reused while watchdog token active in mode={mode}: {s}"
      )
      for phase in ("NONE", "TX"):
        push(
            Stm32I2cWatchdogState(
                next_gen=g + 1,
                active_gen=g,
                armed_gen=s.armed_gen,
                timeout_gen=0,
                transfer_active=True,
                transfer_started=False,
                recovering=False,
                seq_phase=phase,
                hw_phase="HAL_START",
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 2. HAL_I2C_Master_* finishes: HAL_OK -> CompleteTransferStart, or HAL_ERROR rollback
    if s.hw_phase == "HAL_START":
      new_armed = s.armed_gen
      new_cond = s.cond_state
      new_ticks = s.cond_ticks
      new_armed_ticks = s.armed_ticks
      can_arm = (
          s.cond_state == "IDLE"
          if mode == "clear_armed_in_finish"
          else (s.armed_gen == 0 and s.cond_state == "IDLE")
      )
      if can_arm:
        new_cond = "WAITING"
        new_ticks = 0
        new_armed_ticks = 0
        new_armed = s.active_gen
      for hw in ("RUNNING", "HUNG"):
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=new_armed,
                timeout_gen=s.timeout_gen,
                transfer_active=True,
                transfer_started=True,
                recovering=False,
                seq_phase=s.seq_phase,
                hw_phase=hw,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=new_cond,
                done_pending=s.done_pending,
                cond_ticks=new_ticks,
                armed_ticks=new_armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )
      push(
          Stm32I2cWatchdogState(
              next_gen=s.next_gen,
              active_gen=0,
              armed_gen=0 if mode == "clear_armed_in_finish" else s.armed_gen,
              timeout_gen=0,
              transfer_active=False,
              transfer_started=False,
              recovering=False,
              seq_phase="NONE",
              hw_phase="IDLE",
              ev_pending=s.ev_pending,
              irq_nesting=s.irq_nesting,
              ev_irq_retire_gen=s.ev_irq_retire_gen,
              dma_cplt_gen=s.dma_cplt_gen,
              er_abort_cb_gen=s.er_abort_cb_gen,
              dma_abort_cb_valid=s.dma_abort_cb_valid,
              cond_state=s.cond_state,
              done_pending=s.done_pending,
              cond_ticks=s.cond_ticks,
              armed_ticks=s.armed_ticks,
              outcomes=s.outcomes + ((s.active_gen, "START_ERR"),),
          ),
          edges,
      )

    # 3. OnTick: DriverAsyncCondition::Tick transitions WAITING -> IDLE before OnTimeoutDone
    if s.cond_state == "WAITING":
      check_hit = (
          not s.transfer_started
          or s.active_gen == 0
          or s.active_gen != s.armed_gen
      )
      if check_hit:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state="IDLE",
                done_pending="CANCEL",
                cond_ticks=0,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )
      elif s.cond_ticks < 1:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state="WAITING",
                done_pending=s.done_pending,
                cond_ticks=1,
                armed_ticks=s.armed_ticks + 1,
                outcomes=s.outcomes,
            ),
            edges,
        )
      else:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state="IDLE",
                done_pending="TIMEOUT",
                cond_ticks=0,
                armed_ticks=s.armed_ticks + 1,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 4. OnTimeoutDone runs (may be preempted between OnTick->IDLE and OnTimeoutDone entry)
    if s.done_pending != "":
      finished_gen = s.armed_gen
      can_timeout = (
          s.done_pending == "TIMEOUT"
          and finished_gen != 0
          and s.active_gen == finished_gen
          and (s.transfer_started or mode == "arm_before_hal_start")
      )
      can_rearm = (
          s.active_gen != 0
          and (s.transfer_started or mode == "arm_before_hal_start")
          and mode != "omit_rearm_on_busy"
      )
      if can_timeout:
        assert s.armed_ticks >= 2, (
            f"Premature timeout of gen {finished_gen} after {s.armed_ticks} ticks "
            f"in mode={mode}: {s}"
        )
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=0,
                timeout_gen=finished_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=True,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending="",
                cond_ticks=s.cond_ticks,
                armed_ticks=0,
                outcomes=s.outcomes,
            ),
            edges,
        )
      elif can_rearm:
        if s.cond_state == "IDLE":
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=s.active_gen,
                  armed_gen=s.active_gen,
                  timeout_gen=s.timeout_gen,
                  transfer_active=s.transfer_active,
                  transfer_started=s.transfer_started,
                  recovering=s.recovering,
                  seq_phase=s.seq_phase,
                  hw_phase=s.hw_phase,
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state="WAITING",
                  done_pending="",
                  cond_ticks=0,
                  armed_ticks=0,
                  outcomes=s.outcomes,
              ),
              edges,
          )
        else:
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=s.active_gen,
                  armed_gen=0,
                  timeout_gen=s.timeout_gen,
                  transfer_active=s.transfer_active,
                  transfer_started=s.transfer_started,
                  recovering=s.recovering,
                  seq_phase=s.seq_phase,
                  hw_phase=s.hw_phase,
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending="",
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes,
              ),
              edges,
          )
      else:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=0,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending="",
                cond_ticks=s.cond_ticks,
                armed_ticks=0,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 5a. Wrapped EV/ER IRQ enters HandleWrappedIrq (blocked while DMA IRQ or ER abort active unless violated)
    ev_can_run = (
        (s.dma_cplt_gen == 0 or mode == "allow_ev_preempt_dma")
        and s.er_abort_cb_gen == 0
    )
    if s.ev_pending and s.irq_nesting == 0 and s.ev_irq_retire_gen == 0 and ev_can_run:
      if (
          s.timeout_gen != 0
          and s.timeout_gen == s.active_gen
          and mode != "omit_timeout_check_in_irq"
      ):
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=False,
                irq_nesting=0,
                ev_irq_retire_gen=s.active_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )
      elif s.active_gen != 0:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=False,
                irq_nesting=1,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )
      else:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=s.armed_gen,
                timeout_gen=0,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=False,
                irq_nesting=0,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 5b. real_handler(hi2c) inside HandleWrappedIrq finishes and checks post-IRQ timeout
    if s.irq_nesting == 1 and ev_can_run:
      post_retire = (
          s.active_gen
          if (
              s.timeout_gen != 0
              and s.timeout_gen == s.active_gen
              and mode != "omit_timeout_check_in_irq"
          )
          else 0
      )
      push(
          Stm32I2cWatchdogState(
              next_gen=s.next_gen,
              active_gen=s.active_gen,
              armed_gen=s.armed_gen,
              timeout_gen=s.timeout_gen,
              transfer_active=s.transfer_active,
              transfer_started=s.transfer_started,
              recovering=s.recovering,
              seq_phase=s.seq_phase,
              hw_phase=s.hw_phase,
              ev_pending=s.ev_pending,
              irq_nesting=0,
              ev_irq_retire_gen=post_retire,
              dma_cplt_gen=s.dma_cplt_gen,
              er_abort_cb_gen=s.er_abort_cb_gen,
              dma_abort_cb_valid=s.dma_abort_cb_valid,
              cond_state=s.cond_state,
              done_pending=s.done_pending,
              cond_ticks=s.cond_ticks,
              armed_ticks=s.armed_ticks,
              outcomes=s.outcomes,
          ),
          edges,
      )

    # 5c. HandleWrappedIrq executes FinishTransfer(true, TIMEOUT, expected_gen) outside guard
    if s.ev_irq_retire_gen != 0 and ev_can_run:
      if mode == "omit_expected_gen_in_irq_retire":
        if s.active_gen != 0:
          assert s.timeout_gen == s.active_gen, (
              f"Cross-gen IRQ retire killed active gen {s.active_gen} without timeout: {s}"
          )
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=0,
                  armed_gen=s.armed_gen,
                  timeout_gen=0,
                  transfer_active=False,
                  transfer_started=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  ev_irq_retire_gen=0,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes + ((s.active_gen, "TIMEOUT"),),
              ),
              edges,
          )
        else:
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=s.active_gen,
                  armed_gen=s.armed_gen,
                  timeout_gen=s.timeout_gen,
                  transfer_active=s.transfer_active,
                  transfer_started=s.transfer_started,
                  recovering=s.recovering,
                  seq_phase=s.seq_phase,
                  hw_phase=s.hw_phase,
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  ev_irq_retire_gen=0,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes,
              ),
              edges,
          )
      elif s.active_gen == s.ev_irq_retire_gen:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=0 if mode == "clear_armed_in_finish" else s.armed_gen,
                timeout_gen=0,
                transfer_active=False,
                transfer_started=False,
                recovering=False,
                seq_phase="NONE",
                hw_phase="IDLE",
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=0,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes + ((s.active_gen, "TIMEOUT"),),
            ),
            edges,
        )
      else:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=0,
                dma_cplt_gen=s.dma_cplt_gen,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 6a. Hardware completion starts (EV/IT atomic or DMA IRQ pre-callback entry)
    if s.hw_phase == "RUNNING" and s.active_gen != 0:
      if s.seq_phase == "TX":
        if s.timeout_gen == s.active_gen and mode != "omit_timeout_check_before_phase2":
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=0,
                  armed_gen=0 if mode == "clear_armed_in_finish" else s.armed_gen,
                  timeout_gen=0,
                  transfer_active=False,
                  transfer_started=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=s.ev_pending,
                  irq_nesting=0,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes + ((s.active_gen, "TIMEOUT"),),
              ),
              edges,
          )
        else:
          assert s.timeout_gen != s.active_gen, (
              f"Phase-2 RX started after watchdog timeout in mode={mode}: {s}"
          )
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=s.active_gen,
                  armed_gen=s.armed_gen,
                  timeout_gen=s.timeout_gen,
                  transfer_active=True,
                  transfer_started=True,
                  recovering=False,
                  seq_phase="RX",
                  hw_phase="RUNNING",
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes,
              ),
              edges,
          )
      else:
        g = s.active_gen
        # Two-step DMA completion entry (Tick or misconfigured EV can preempt before FinishTransfer)
        if s.dma_cplt_gen == 0:
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=s.active_gen,
                  armed_gen=s.armed_gen,
                  timeout_gen=s.timeout_gen,
                  transfer_active=s.transfer_active,
                  transfer_started=s.transfer_started,
                  recovering=s.recovering,
                  seq_phase=s.seq_phase,
                  hw_phase="DMA_CPLT",
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=g,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes,
              ),
              edges,
          )
        # HAL ER I2C_ITError installs XferAbortCallback before HAL_DMA_Abort_IT()
        if s.er_abort_cb_gen == 0 and s.dma_cplt_gen == 0:
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=s.active_gen,
                  armed_gen=s.armed_gen,
                  timeout_gen=s.timeout_gen,
                  transfer_active=s.transfer_active,
                  transfer_started=s.transfer_started,
                  recovering=s.recovering,
                  seq_phase=s.seq_phase,
                  hw_phase="ER_ABORT",
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=0,
                  er_abort_cb_gen=g,
                  dma_abort_cb_valid=True,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes,
              ),
              edges,
          )
        if s.timeout_gen == g and mode != "omit_timeout_override_in_finish":
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=0,
                  armed_gen=0 if mode == "clear_armed_in_finish" else s.armed_gen,
                  timeout_gen=0,
                  transfer_active=False,
                  transfer_started=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=s.ev_pending,
                  irq_nesting=0,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes + ((g, "TIMEOUT"),),
              ),
              edges,
          )
        else:
          assert s.timeout_gen != g, (
              f"Timed-out gen {g} completed as OK in mode={mode}: {s}"
          )
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=0,
                  armed_gen=0 if mode == "clear_armed_in_finish" else s.armed_gen,
                  timeout_gen=0,
                  transfer_active=False,
                  transfer_started=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=s.ev_pending,
                  irq_nesting=0,
                  ev_irq_retire_gen=s.ev_irq_retire_gen,
                  dma_cplt_gen=s.dma_cplt_gen,
                  er_abort_cb_gen=s.er_abort_cb_gen,
                  dma_abort_cb_valid=s.dma_abort_cb_valid,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes + ((g, "OK"),),
              ),
              edges,
          )
        if mode == "duplicate_retire":
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=0,
                  armed_gen=0,
                  timeout_gen=0,
                  transfer_active=False,
                  transfer_started=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=False,
                  irq_nesting=0,
                  ev_irq_retire_gen=0,
                  dma_cplt_gen=0,
                  er_abort_cb_gen=0,
                  dma_abort_cb_valid=False,
                  cond_state=s.cond_state,
                  done_pending=s.done_pending,
                  cond_ticks=s.cond_ticks,
                  armed_ticks=s.armed_ticks,
                  outcomes=s.outcomes + ((g, "OK"), (g, "TIMEOUT")),
              ),
              edges,
          )

    # 6a-preempt. Misconfigured DMA > ER preempts ER_ABORT before HAL_DMA_Abort_IT()
    if mode == "allow_dma_preempt_er" and s.er_abort_cb_gen != 0 and s.dma_cplt_gen == 0 and s.active_gen == s.er_abort_cb_gen:
      g = s.active_gen
      push(
          Stm32I2cWatchdogState(
              next_gen=s.next_gen,
              active_gen=0,
              armed_gen=s.armed_gen,
              timeout_gen=0,
              transfer_active=False,
              transfer_started=False,
              recovering=False,
              seq_phase="NONE",
              hw_phase="ER_ABORT",
              ev_pending=s.ev_pending,
              irq_nesting=0,
              ev_irq_retire_gen=s.ev_irq_retire_gen,
              dma_cplt_gen=0,
              er_abort_cb_gen=s.er_abort_cb_gen,
              dma_abort_cb_valid=False,
              cond_state=s.cond_state,
              done_pending=s.done_pending,
              cond_ticks=s.cond_ticks,
              armed_ticks=s.armed_ticks,
              outcomes=s.outcomes + ((g, "ERR"),),
          ),
          edges,
      )

    # 6c. ER_ABORT finishes HAL_DMA_Abort_IT() and invokes XferAbortCallback -> ErrorCallback
    if s.er_abort_cb_gen != 0:
      assert s.dma_abort_cb_valid, (
          f"Null XferAbortCallback dereferenced in ER after DMA preemption in mode={mode}: {s}"
      )
      g = s.active_gen
      if g != 0 and g == s.er_abort_cb_gen:
        outcome = "TIMEOUT" if (s.timeout_gen == g and mode != "omit_timeout_override_in_finish") else "ERR"
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=0 if mode == "clear_armed_in_finish" else s.armed_gen,
                timeout_gen=0,
                transfer_active=False,
                transfer_started=False,
                recovering=False,
                seq_phase="NONE",
                hw_phase="IDLE",
                ev_pending=s.ev_pending,
                irq_nesting=0,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=0,
                er_abort_cb_gen=0,
                dma_abort_cb_valid=False,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes + ((g, outcome),),
            ),
            edges,
        )
      else:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                transfer_started=s.transfer_started,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase="IDLE",
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=0,
                er_abort_cb_gen=0,
                dma_abort_cb_valid=False,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 6b. In-progress DMA completion callback resumes and calls FinishTransfer(true, OK)
    if s.dma_cplt_gen != 0:
      if s.active_gen == 0:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=s.armed_gen,
                timeout_gen=0,
                transfer_active=False,
                transfer_started=False,
                recovering=False,
                seq_phase="NONE",
                hw_phase="IDLE",
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=0,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=False if s.er_abort_cb_gen != 0 else s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )
      else:
        assert s.active_gen == s.dma_cplt_gen, (
            f"Stale DMA completion callback retired active gen {s.active_gen} "
            f"(from gen {s.dma_cplt_gen}) in mode={mode}: {s}"
        )
        g = s.active_gen
        outcome = (
            "TIMEOUT"
            if (s.timeout_gen == g and mode != "omit_timeout_override_in_finish")
            else "OK"
        )
        if outcome == "OK":
          assert s.timeout_gen != g, (
              f"Timed-out gen {g} completed as OK in mode={mode}: {s}"
          )
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=0 if mode == "clear_armed_in_finish" else s.armed_gen,
                timeout_gen=0,
                transfer_active=False,
                transfer_started=False,
                recovering=False,
                seq_phase="NONE",
                hw_phase="IDLE",
                ev_pending=s.ev_pending,
                irq_nesting=0,
                ev_irq_retire_gen=s.ev_irq_retire_gen,
                dma_cplt_gen=0,
                er_abort_cb_gen=s.er_abort_cb_gen,
                dma_abort_cb_valid=False if s.er_abort_cb_gen != 0 else s.dma_abort_cb_valid,
                cond_state=s.cond_state,
                done_pending=s.done_pending,
                cond_ticks=s.cond_ticks,
                armed_ticks=s.armed_ticks,
                outcomes=s.outcomes + ((g, outcome),),
            ),
            edges,
        )

    assert len(edges) > 0, f"Deadlock/liveness failure in mode={mode}: {s}"

  return len(visited), terminals, max_nesting_seen


def expect_fails(mode: str) -> None:
  try:
    _, terminals, _ = explore(mode, max_gens=3)
  except AssertionError:
    return
  assert terminals == 0, f"Negative control {mode} unexpectedly reached terminals={terminals}"


def estimate_timing_scl_hz(
    i2c_clk: int, timing: int, analog_filter: bool, digital_filter: int
) -> int:
  presc = ((timing >> 28) & 0xF) + 1
  scll = (timing & 0xFF) + 1
  sclh = ((timing >> 8) & 0xFF) + 1
  cycles = presc * (scll + sclh) + 2 * (2 + digital_filter)
  raw_hz = i2c_clk // cycles
  cycles_ns = (cycles * 1_000_000_000 + i2c_clk - 1) // i2c_clk
  af_ns = 520 if analog_filter else 0
  edge_ns = 1300 if raw_hz <= 120_000 else (600 if raw_hz <= 500_000 else 240)
  period_ns = cycles_ns + af_ns + edge_ns
  return max(1, 1_000_000_000 // period_ns)


def estimate_v1_scl_hz(pclk1: int, target_hz: int, duty_16_9: bool) -> int:
  factor = 2 if target_hz <= 100_000 else (25 if duty_16_9 else 3)
  ccr = ((pclk1 - 1) // (target_hz * factor)) + 1
  if target_hz <= 100_000 and ccr < 4:
    ccr = 4
  ccr &= 0xFFF
  return max(1, pclk1 // (factor * ccr))


def compute_async_timeout_ms(wire_bytes: int, scl_hz: int) -> int:
  rate = 100_000 if scl_hz == 0 else scl_hz
  transfer_ms = (10_000 * wire_bytes + rate - 1) // rate
  return transfer_ms + 20


def verify_long_transfer_budgets() -> None:
  # H750 BSP 120 MHz, TIMINGR=0x00B03FDB, analog filter ON, DNF=0, 32 KiB read
  scl_hz = estimate_timing_scl_hz(120_000_000, 0x00B03FDB, True, 0)
  budget_ms = compute_async_timeout_ms(32769, scl_hz)
  worst_wire_ms = (32769 * 9 * 3520 + 999_999) // 1_000_000
  assert budget_ms > worst_wire_ms, (budget_ms, worst_wire_ms)
  # Standard-mode 100 kHz with analog filter + 1300 ns edges, 32 KiB
  sm_hz = estimate_timing_scl_hz(120_000_000, 0x307075B1, True, 0)
  sm_budget = compute_async_timeout_ms(32769, sm_hz)
  assert sm_budget > 3100, (sm_hz, sm_budget)
  # F407 42 MHz APB1, 400 kHz with I2C_DUTYCYCLE_16_9 -> CCR=5 -> actual 336 kHz, 32 KiB
  v1_hz = estimate_v1_scl_hz(42_000_000, 400_000, True)
  assert v1_hz == 336_000, v1_hz
  v1_budget = compute_async_timeout_ms(32769, v1_hz)
  v1_wire_ms = (32769 * 9 * 1000 + v1_hz - 1) // v1_hz
  assert v1_budget > v1_wire_ms, (v1_budget, v1_wire_ms)


def verify_gpdma_abort_settle(mode: str = "ok") -> None:
  class GpdmaHw:
    def __init__(self, state: str, en: bool, tcf: bool, linked_list: bool = False):
      self.state = state
      self.en = en
      self.tcf = tcf
      self.susp = False
      self.suspie = False
      self.suspf = False
      self.locked = True
      self.linked_list = linked_list
      self.queue_ready = not linked_list
      self.cbr1 = 16 if linked_list else 0

    def hal_abort_it(self) -> bool:
      if self.state != "BUSY":
        return False
      self.state = "ABORT"
      self.susp = True
      self.suspie = True
      return True

    def hal_abort(self) -> bool:
      if self.state != "BUSY":
        self.locked = False
        return False
      self.susp = True
      if not self.suspf:
        self.state = "ERROR"
        self.locked = False
        return False
      self.en = False
      self.susp = False
      self.tcf = False
      self.suspf = False
      self.state = "READY"
      self.queue_ready = True
      self.cbr1 = 0
      self.locked = False
      return True

    def hal_irq_tc(self) -> None:
      # Models ST GPDMA HAL_DMA_IRQHandler TC branch when TCF=1 (CDM0066217):
      # sets READY and unlocks without CCR.RESET, leaving CCR.SUSP / SUSPIE armed.
      if self.tcf and not self.suspf:
        self.tcf = False
        self.state = "READY"
        if self.linked_list:
          self.queue_ready = True
        self.locked = False

    def is_stopped(self) -> bool:
      return (not self.en) or self.suspf

    def needs_resettle(self) -> bool:
      if mode == "only_check_abort_state":
        return self.state == "ABORT"
      return self.state == "ABORT" or self.susp or self.suspie or self.suspf

    def settle(self) -> None:
      self.suspie = False
      self.en = False
      self.susp = False  # CCR.RESET clears internal FSM, FIFO, EN, and SUSP
      self.tcf = False
      self.suspf = False
      self.state = "READY"
      if self.linked_list:
        self.queue_ready = True
        self.cbr1 = 0
      self.locked = False

    def abort_dma_transfer(self, in_isr: bool) -> None:
      if in_isr:
        self.hal_abort_it()
        if self.needs_resettle() and self.is_stopped():
          if mode == "call_irqhandler_before_settle":
            self.hal_irq_tc()
            if self.state != "ABORT":
              return
          self.settle()
      else:
        self.hal_abort()
        if self.needs_resettle() and self.is_stopped():
          self.settle()

    def assert_ready_for_next_dma(self, label: str) -> None:
      assert (
          self.state == "READY"
          and not self.en
          and not self.susp
          and not self.suspie
          and not self.suspf
          and not self.locked
          and self.queue_ready
          and self.cbr1 == 0
      ), f"{label} ({mode}): stuck GPDMA state {self.__dict__}"

  # 1. Normal in-flight timeout: BUSY, EN=1 -> Abort_IT -> SUSPF=1 -> settle
  d1 = GpdmaHw("BUSY", en=True, tcf=False, linked_list=True)
  d1.hal_abort_it()
  d1.en = False
  d1.suspf = True
  if d1.needs_resettle() and d1.is_stopped():
    d1.settle()
  d1.assert_ready_for_next_dma("in_flight_suspend")

  # 2. LibXR CDM0066217: BUSY, EN=0, TCF=1 -> Abort_IT -> EN=0 -> direct settle
  d2 = GpdmaHw("BUSY", en=False, tcf=True)
  d2.abort_dma_transfer(in_isr=True)
  d2.assert_ready_for_next_dma("cdm0066217_en0_tcf1")

  # 3. HAL-initiated abort + TC race: I2C_ITError Abort_IT then DMA TC sets READY leaving SUSP/SUSPIE=1
  d3 = GpdmaHw("BUSY", en=False, tcf=True, linked_list=True)
  assert d3.hal_abort_it()
  d3.hal_irq_tc()
  d3.abort_dma_transfer(in_isr=True)
  d3.assert_ready_for_next_dma("hal_abort_tc_race_isr")

  # 4. Non-ISR AbortDmaTransfer after HAL abort + TC race and after CDM0066217 timeout
  d4a = GpdmaHw("BUSY", en=False, tcf=True)
  assert d4a.hal_abort_it()
  d4a.hal_irq_tc()
  d4a.abort_dma_transfer(in_isr=False)
  d4a.assert_ready_for_next_dma("hal_abort_tc_race_task")

  d4b = GpdmaHw("BUSY", en=False, tcf=True)
  d4b.abort_dma_transfer(in_isr=False)
  d4b.assert_ready_for_next_dma("cdm0066217_hal_abort_timeout_task")


def expect_gpdma_fails(mode: str) -> None:
  try:
    verify_gpdma_abort_settle(mode)
  except AssertionError:
    return
  raise AssertionError(f"GPDMA negative control {mode} unexpectedly passed")


if __name__ == "__main__":
  states, terminals, max_nesting = explore("ok", max_gens=3)
  assert max_nesting == 1, max_nesting
  assert (states, terminals) == (4082, 64), (states, terminals)
  expect_fails("omit_timeout_check_in_irq")
  expect_fails("omit_timeout_check_before_phase2")
  expect_fails("omit_rearm_on_busy")
  expect_fails("omit_timeout_override_in_finish")
  expect_fails("duplicate_retire")
  expect_fails("clear_armed_in_finish")
  expect_fails("arm_before_hal_start")
  expect_fails("omit_expected_gen_in_irq_retire")
  expect_fails("allow_ev_preempt_dma")
  expect_fails("allow_dma_preempt_er")
  verify_long_transfer_budgets()
  verify_gpdma_abort_settle("ok")
  expect_gpdma_fails("only_check_abort_state")
  expect_gpdma_fails("call_irqhandler_before_settle")
  print(
      f"stm32_i2c_watchdog_model PASS: {states} states, {terminals} terminal paths, "
      f"max_nesting={max_nesting}, 10 negative controls + 4 GPDMA scenarios (2 negative controls) passed"
  )
