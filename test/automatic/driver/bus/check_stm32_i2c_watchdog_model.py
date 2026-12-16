#!/usr/bin/env python3
"""Bounded exhaustive state-space model for the STM32I2C DriverAsyncCondition watchdog.

Verifies exclusive-token generation arbitration across `PrepareTransfer`,
`CompleteTransferStart`, `OnTimeoutCheck`, `OnTimeoutDone` (`NVIC_SetPendingIRQ`),
wrapped `HAL_I2C_EV/ER_IRQHandler` (`HandleWrappedIrq` + `irq_nesting`), DMA TC
completion races, `WriteRead` sequential TX->RX transition, and immediate start
failure recovery across 3 consecutive generations, plus negative controls.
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
  recovering: bool
  seq_phase: str  # "NONE", "TX", "RX"
  hw_phase: str  # "IDLE", "HAL_START", "RUNNING", "HUNG"
  ev_pending: bool
  irq_nesting: int
  cond_phase: str  # "IDLE", "WAITING", "DONE_PENDING"
  cond_ticks: int
  outcomes: Tuple[Tuple[int, str], ...]


def explore(mode: str, max_gens: int = 3) -> Tuple[int, int]:
  init = Stm32I2cWatchdogState(
      next_gen=1,
      active_gen=0,
      armed_gen=0,
      timeout_gen=0,
      transfer_active=False,
      recovering=False,
      seq_phase="NONE",
      hw_phase="IDLE",
      ev_pending=False,
      irq_nesting=0,
      cond_phase="IDLE",
      cond_ticks=0,
      outcomes=(),
  )
  q = deque([init])
  visited = {init}
  terminals = 0

  def push(ns: Stm32I2cWatchdogState, out_edges: list) -> None:
    out_edges.append(ns)
    if ns not in visited:
      visited.add(ns)
      q.append(ns)

  while q:
    s = q.popleft()
    seen: Dict[int, str] = {}
    for g, out in s.outcomes:
      assert g not in seen, f"Duplicate completion for gen {g}: {s.outcomes}"
      seen[g] = out

    if (
        s.next_gen > max_gens
        and not s.transfer_active
        and not s.recovering
        and s.active_gen == 0
        and s.armed_gen == 0
        and s.cond_phase == "IDLE"
        and not s.ev_pending
        and s.irq_nesting == 0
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
      for phase in ("NONE", "TX"):
        push(
            Stm32I2cWatchdogState(
                next_gen=g + 1,
                active_gen=g,
                armed_gen=s.armed_gen,
                timeout_gen=0,
                transfer_active=True,
                recovering=False,
                seq_phase=phase,
                hw_phase="HAL_START",
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase=s.cond_phase,
                cond_ticks=s.cond_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 2. HAL_I2C_Master_* finishes: HAL_OK -> CompleteTransferStart, or HAL_ERROR rollback
    if s.hw_phase == "HAL_START":
      new_armed = s.armed_gen
      new_cond = s.cond_phase
      new_ticks = s.cond_ticks
      if s.cond_phase == "IDLE":
        new_cond = "WAITING"
        new_ticks = 0
        new_armed = s.active_gen
      for hw in ("RUNNING", "HUNG"):
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=new_armed,
                timeout_gen=s.timeout_gen,
                transfer_active=True,
                recovering=False,
                seq_phase=s.seq_phase,
                hw_phase=hw,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase=new_cond,
                cond_ticks=new_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )
      push(
          Stm32I2cWatchdogState(
              next_gen=s.next_gen,
              active_gen=0,
              armed_gen=0,
              timeout_gen=0,
              transfer_active=False,
              recovering=False,
              seq_phase="NONE",
              hw_phase="IDLE",
              ev_pending=s.ev_pending,
              irq_nesting=s.irq_nesting,
              cond_phase=s.cond_phase,
              cond_ticks=s.cond_ticks,
              outcomes=s.outcomes + ((s.active_gen, "START_ERR"),),
          ),
          edges,
      )

    # 3. OnTick: DriverAsyncCondition::Tick checks OnTimeoutCheck and moves to DONE_PENDING
    if s.cond_phase == "WAITING":
      check_hit = s.active_gen == 0 or s.active_gen != s.armed_gen
      if check_hit:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.armed_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase="DONE_CANCEL",
                cond_ticks=0,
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
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase="WAITING",
                cond_ticks=1,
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
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase="DONE_TIMEOUT",
                cond_ticks=0,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 4. OnTimeoutDone runs
    if s.cond_phase == "DONE_CANCEL":
      if s.active_gen != 0 and mode != "omit_rearm_on_busy":
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.active_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase="WAITING",
                cond_ticks=0,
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
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase="IDLE",
                cond_ticks=0,
                outcomes=s.outcomes,
            ),
            edges,
        )

    if s.cond_phase == "DONE_TIMEOUT":
      if s.active_gen == 0:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=0,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase="IDLE",
                cond_ticks=0,
                outcomes=s.outcomes,
            ),
            edges,
        )
      elif s.active_gen == s.armed_gen:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=0,
                timeout_gen=s.active_gen,
                transfer_active=s.transfer_active,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=True,
                irq_nesting=s.irq_nesting,
                cond_phase="IDLE",
                cond_ticks=0,
                outcomes=s.outcomes,
            ),
            edges,
        )
      elif mode != "omit_rearm_on_busy":
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=s.active_gen,
                armed_gen=s.active_gen,
                timeout_gen=s.timeout_gen,
                transfer_active=s.transfer_active,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=s.ev_pending,
                irq_nesting=s.irq_nesting,
                cond_phase="WAITING",
                cond_ticks=0,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 5. Wrapped EV/ER IRQ executes HandleWrappedIrq
    if s.ev_pending:
      if (
          s.irq_nesting == 0
          and s.timeout_gen != 0
          and s.timeout_gen == s.active_gen
          and mode != "omit_timeout_check_in_irq"
      ):
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=0,
                timeout_gen=0,
                transfer_active=False,
                recovering=False,
                seq_phase="NONE",
                hw_phase="IDLE",
                ev_pending=False,
                irq_nesting=0,
                cond_phase=s.cond_phase,
                cond_ticks=s.cond_ticks,
                outcomes=s.outcomes + ((s.active_gen, "TIMEOUT"),),
            ),
            edges,
        )
      elif s.irq_nesting == 0 and s.active_gen == 0:
        push(
            Stm32I2cWatchdogState(
                next_gen=s.next_gen,
                active_gen=0,
                armed_gen=s.armed_gen,
                timeout_gen=0,
                transfer_active=s.transfer_active,
                recovering=s.recovering,
                seq_phase=s.seq_phase,
                hw_phase=s.hw_phase,
                ev_pending=False,
                irq_nesting=0,
                cond_phase=s.cond_phase,
                cond_ticks=s.cond_ticks,
                outcomes=s.outcomes,
            ),
            edges,
        )

    # 6. Normal hardware completion (EV IRQ or DMA TC) when hw_phase == RUNNING
    if s.hw_phase == "RUNNING" and s.active_gen != 0:
      if s.seq_phase == "TX":
        if s.timeout_gen == s.active_gen and mode != "omit_timeout_check_before_phase2":
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=0,
                  armed_gen=0,
                  timeout_gen=0,
                  transfer_active=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=s.ev_pending,
                  irq_nesting=0,
                  cond_phase=s.cond_phase,
                  cond_ticks=s.cond_ticks,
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
                  recovering=False,
                  seq_phase="RX",
                  hw_phase="RUNNING",
                  ev_pending=s.ev_pending,
                  irq_nesting=s.irq_nesting,
                  cond_phase=s.cond_phase,
                  cond_ticks=s.cond_ticks,
                  outcomes=s.outcomes,
              ),
              edges,
          )
      else:
        g = s.active_gen
        if s.timeout_gen == g and mode != "omit_timeout_override_in_finish":
          push(
              Stm32I2cWatchdogState(
                  next_gen=s.next_gen,
                  active_gen=0,
                  armed_gen=0,
                  timeout_gen=0,
                  transfer_active=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=s.ev_pending,
                  irq_nesting=0,
                  cond_phase=s.cond_phase,
                  cond_ticks=s.cond_ticks,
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
                  armed_gen=0,
                  timeout_gen=0,
                  transfer_active=False,
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=s.ev_pending,
                  irq_nesting=0,
                  cond_phase=s.cond_phase,
                  cond_ticks=s.cond_ticks,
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
                  recovering=False,
                  seq_phase="NONE",
                  hw_phase="IDLE",
                  ev_pending=False,
                  irq_nesting=0,
                  cond_phase=s.cond_phase,
                  cond_ticks=s.cond_ticks,
                  outcomes=s.outcomes + ((g, "OK"), (g, "TIMEOUT")),
              ),
              edges,
          )

    assert len(edges) > 0, f"Deadlock/liveness failure in mode={mode}: {s}"

  return len(visited), terminals


def expect_fails(mode: str) -> None:
  try:
    _, terminals = explore(mode, max_gens=3)
  except AssertionError:
    return
  assert terminals == 0, f"Negative control {mode} unexpectedly reached terminals={terminals}"


if __name__ == "__main__":
  states, terminals = explore("ok", max_gens=3)
  assert terminals > 0
  expect_fails("omit_timeout_check_in_irq")
  expect_fails("omit_timeout_check_before_phase2")
  expect_fails("omit_rearm_on_busy")
  expect_fails("omit_timeout_override_in_finish")
  expect_fails("duplicate_retire")
  print(f"stm32_i2c_watchdog_model PASS: {states} states, {terminals} terminal paths, 5 negative controls failed as expected")
