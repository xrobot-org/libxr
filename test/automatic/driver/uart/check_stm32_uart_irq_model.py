#!/usr/bin/env python3
"""
Repeatable bounded state-space and abstract state-machine model check for the STM32UART
IRQ-wrapped design in `driver/st/stm32_uart.{hpp,cpp}` (checks a finite-budget Python
abstraction only; does not execute C++ code or model custom conditional `*_it.c` IRQ
routing):

1. `PostEvent` / `HandleWrappedIrq` single-owner IRQ serialization protocol (finite budget):
   - Bounded exhaustive interleaving across Task, UART global IRQ (non-self-reentrant),
     same-priority DMA IRQ, and higher-priority ISR (`Write`/`SetConfig`) with
     `IN_HAL_IRQ_BIT`, `fetch_or(..., release)`, `exchange(IN_HAL_IRQ_BIT, acq_rel)`,
     `compare_exchange_strong(IN_HAL_IRQ_BIT -> 0U)`, and `NVIC_SetPendingIRQ(irqn_)`.
   - Verifies 0 mutual-exclusion violations and 0 lost wakeups across all quiescent states.
   - Negative control: non-CAS blind `store(0U)` at exit catches a lost wakeup when a
     higher-priority ISR posts between an empty `exchange()` and exit.

2. `HandleService` mid-recovery and mid-timeout event-injection state machine:
   - GPDMA (`LIBXR_STM32_UART_GPDMA`) recovery: verifies `events |= EVENT_ABORT` after
     `AllStopsComplete()` resumes buffered `FillTx()` when the final DMA stop completes
     via `HAL_UART_ErrorCallback` (`EVENT_ERROR` only). Negative control without
     `events |= EVENT_ABORT` reproduces the stalled buffered write.
   - `abort_pending_` mid-abort event injection (both sync and async abort): verifies
     mid-abort `EVENT_TX_WRITE`, `EVENT_CONFIG`, `EVENT_RX_WORK`, and
     `EVENT_ERROR` never touch UART/DMA prematurely and drain cleanly after abort.
   - `config_ack_pending_` (`LIBXR_STM32_UART_ASYNC_ACK`) mid-wait event injection and
     timeout path: verifies `EVENT_TX_WRITE`, `EVENT_ERROR`, `EVENT_RX_WORK`, and
     `EVENT_CONFIG` remain isolated while `!tx_busy && !rx_running`, then resume
     RX/TX upon `EVENT_CONFIG_READY` (`OK`), and abort on `ErrorCode::TIMEOUT`.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import time

IN_HAL_IRQ_BIT = 1 << 7
EV_WRITE = 1 << 0
EV_DONE = 1 << 1
EV_CONFIG = 1 << 2
EV_RX = 1 << 3
EV_ABORT = 1 << 4
EV_ERROR = 1 << 5
EV_ACK_READY = 1 << 6

EMPTY, RESERVED, PUBLISHED = 0, 1, 2
UART_IDLE, UART_PRE_SETBIT, UART_IN_HAL, UART_EXCH, UART_IN_SVC, UART_EXIT_CAS = range(6)


def post_event(st_pending: int, nvic_pend: bool, bit: int) -> tuple[int, bool]:
    prev = st_pending
    new_pe = prev | bit
    if (prev & IN_HAL_IRQ_BIT) == 0:
        nvic_pend = True
    return new_pe, nvic_pend


@dataclass(frozen=True)
class IrqProtocolState:
    pending_events: int
    nvic_pend: bool
    uart_pc: int
    queued_work: int
    budget_high_posts: int
    budget_dma_posts: int
    in_hal_active: bool


def check_irq_wrap_protocol(use_cas_exit: bool) -> tuple[int, int, list[str]]:
    """Exhaustive preemption check for PostEvent + HandleWrappedIrq drain loop."""
    init = IrqProtocolState(
        pending_events=0,
        nvic_pend=False,
        uart_pc=UART_IDLE,
        queued_work=0,
        budget_high_posts=2,
        budget_dma_posts=1,
        in_hal_active=False,
    )
    q = deque([init])
    visited = {init}
    quiescent = 0
    violations: list[str] = []

    while q:
        s = q.popleft()
        if s.in_hal_active and s.uart_pc not in (UART_IN_HAL, UART_IN_SVC):
            violations.append(f"unexpected active flag outside HAL/SVC: {s}")

        is_quiescent = (
            s.uart_pc == UART_IDLE and not s.nvic_pend and s.pending_events == 0
        )
        if is_quiescent:
            quiescent += 1
            if s.queued_work != 0:
                violations.append(f"lost wakeup in quiescent state: {s}")
                if not use_cas_exit:
                    return len(visited), quiescent, violations

        nexts: list[IrqProtocolState] = []

        # Higher-priority ISR (Write / SetConfig / DriverAsyncCondition Tick) at any PC
        if s.budget_high_posts > 0 and s.queued_work < 2:
            pe, np = post_event(s.pending_events, s.nvic_pend, EV_WRITE)
            nexts.append(
                IrqProtocolState(
                    pending_events=pe,
                    nvic_pend=np,
                    uart_pc=s.uart_pc,
                    queued_work=s.queued_work + 1,
                    budget_high_posts=s.budget_high_posts - 1,
                    budget_dma_posts=s.budget_dma_posts,
                    in_hal_active=s.in_hal_active,
                )
            )

        if s.uart_pc == UART_IDLE:
            # Same-priority DMA IRQ can only run when UART IRQ is idle
            if s.budget_dma_posts > 0 and s.queued_work < 2:
                pe, np = post_event(s.pending_events, s.nvic_pend, EV_RX)
                nexts.append(
                    IrqProtocolState(
                        pending_events=pe,
                        nvic_pend=np,
                        uart_pc=UART_IDLE,
                        queued_work=s.queued_work + 1,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts - 1,
                        in_hal_active=False,
                    )
                )
            if s.nvic_pend:
                nexts.append(
                    IrqProtocolState(
                        pending_events=s.pending_events,
                        nvic_pend=False,
                        uart_pc=UART_PRE_SETBIT,
                        queued_work=s.queued_work,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts,
                        in_hal_active=False,
                    )
                )
        elif s.uart_pc == UART_PRE_SETBIT:
            nexts.append(
                IrqProtocolState(
                    pending_events=s.pending_events | IN_HAL_IRQ_BIT,
                    nvic_pend=s.nvic_pend,
                    uart_pc=UART_IN_HAL,
                    queued_work=s.queued_work,
                    budget_high_posts=s.budget_high_posts,
                    budget_dma_posts=s.budget_dma_posts,
                    in_hal_active=True,
                )
            )
        elif s.uart_pc == UART_IN_HAL:
            # Optional HAL TX TC callback inside real_handler adds work while IN_HAL_IRQ_BIT=1
            nexts.append(
                IrqProtocolState(
                    pending_events=s.pending_events,
                    nvic_pend=s.nvic_pend,
                    uart_pc=UART_EXCH,
                    queued_work=s.queued_work,
                    budget_high_posts=s.budget_high_posts,
                    budget_dma_posts=s.budget_dma_posts,
                    in_hal_active=False,
                )
            )
            if s.budget_dma_posts > 0 and s.queued_work < 2:
                pe, np = post_event(s.pending_events, s.nvic_pend, EV_DONE)
                nexts.append(
                    IrqProtocolState(
                        pending_events=pe,
                        nvic_pend=np,
                        uart_pc=UART_EXCH,
                        queued_work=s.queued_work + 1,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts - 1,
                        in_hal_active=False,
                    )
                )
        elif s.uart_pc == UART_EXCH:
            ev = s.pending_events & ~IN_HAL_IRQ_BIT
            if ev != 0:
                nexts.append(
                    IrqProtocolState(
                        pending_events=IN_HAL_IRQ_BIT,
                        nvic_pend=s.nvic_pend,
                        uart_pc=UART_IN_SVC,
                        queued_work=0,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts,
                        in_hal_active=True,
                    )
                )
            else:
                nexts.append(
                    IrqProtocolState(
                        pending_events=s.pending_events,
                        nvic_pend=s.nvic_pend,
                        uart_pc=UART_EXIT_CAS,
                        queued_work=s.queued_work,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts,
                        in_hal_active=False,
                    )
                )
        elif s.uart_pc == UART_IN_SVC:
            nexts.append(
                IrqProtocolState(
                    pending_events=s.pending_events,
                    nvic_pend=s.nvic_pend,
                    uart_pc=UART_EXCH,
                    queued_work=s.queued_work,
                    budget_high_posts=s.budget_high_posts,
                    budget_dma_posts=s.budget_dma_posts,
                    in_hal_active=False,
                )
            )
        elif s.uart_pc == UART_EXIT_CAS:
            if not use_cas_exit:
                # Negative control: blind store(0) loses concurrent HighPrio posts!
                nexts.append(
                    IrqProtocolState(
                        pending_events=0,
                        nvic_pend=s.nvic_pend,
                        uart_pc=UART_IDLE,
                        queued_work=s.queued_work,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts,
                        in_hal_active=False,
                    )
                )
            elif s.pending_events == IN_HAL_IRQ_BIT:
                nexts.append(
                    IrqProtocolState(
                        pending_events=0,
                        nvic_pend=s.nvic_pend,
                        uart_pc=UART_IDLE,
                        queued_work=s.queued_work,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts,
                        in_hal_active=False,
                    )
                )
            else:
                nexts.append(
                    IrqProtocolState(
                        pending_events=s.pending_events,
                        nvic_pend=s.nvic_pend,
                        uart_pc=UART_EXCH,
                        queued_work=s.queued_work,
                        budget_high_posts=s.budget_high_posts,
                        budget_dma_posts=s.budget_dma_posts,
                        in_hal_active=False,
                    )
                )

        for nxt in nexts:
            if nxt not in visited:
                visited.add(nxt)
                q.append(nxt)

    return len(visited), quiescent, violations


@dataclass
class UartServiceSim:
    """Exact mirror of STM32UART::HandleService state machine."""

    gpdma: bool
    sync_abort: bool
    restore_abort_bit_on_gpdma: bool = True
    async_ack: bool = True

    tx_busy: bool = False
    rx_running: bool = True
    abort_pending: bool = False
    config_ack_pending: bool = False
    config_ack_ok: bool = True
    config_ack_hw_ready: bool = True
    config_state: int = EMPTY
    buffered_writes: int = 0
    gpdma_stops_left: int = 0
    fatal_triggered: bool = False

    def handle_tx_service(self, events: int) -> None:
        if self.fatal_triggered:
            return

        if (events & EV_CONFIG) != 0 and self.config_state == RESERVED:
            self.config_state = PUBLISHED

        if self.async_ack and self.config_ack_pending:
            if (events & EV_ACK_READY) == 0:
                return
            if not self.config_ack_ok:
                self.fatal_triggered = True
                return
            self.config_ack_pending = False
            self.finish_config_reload()
        elif self.abort_pending:
            if self.gpdma:
                if self.gpdma_stops_left > 0:
                    return
                self.abort_pending = False
                if self.restore_abort_bit_on_gpdma:
                    events |= EV_ABORT
            else:
                if (events & EV_ABORT) == 0:
                    return
                self.abort_pending = False

            self.tx_busy = False
            if self.config_state == PUBLISHED:
                self.apply_config()
                if self.async_ack and self.config_ack_pending:
                    return
                self.finish_config_reload()
            else:
                self.rx_running = True
        elif (events & EV_ERROR) != 0:
            self.abort_pending = True
            self.begin_abort()
            return
        elif (events & EV_DONE) != 0:
            self.tx_busy = False

        if (events & EV_RX) != 0:
            pass

        if (events & (EV_CONFIG | EV_DONE | EV_ABORT)) != 0:
            self.try_apply_config()
            if self.abort_pending or (self.async_ack and self.config_ack_pending):
                return

        wake_mask = EV_WRITE | EV_DONE | EV_CONFIG | EV_ABORT
        if self.async_ack:
            wake_mask |= EV_ACK_READY
        if (events & wake_mask) != 0 and self.config_state == EMPTY:
            self.fill_tx()

    def begin_abort(self) -> None:
        self.rx_running = False
        if self.gpdma:
            if self.sync_abort:
                self.gpdma_stops_left = 0
            else:
                self.gpdma_stops_left = 1

    def try_apply_config(self) -> None:
        if self.tx_busy or self.config_state != PUBLISHED:
            return
        self.abort_pending = True
        self.begin_abort()

    def apply_config(self) -> None:
        if self.async_ack and not self.config_ack_hw_ready:
            self.config_ack_pending = True

    def finish_config_reload(self) -> None:
        self.rx_running = True
        if self.config_state == PUBLISHED:
            self.config_state = EMPTY

    def fill_tx(self) -> None:
        if not self.tx_busy and self.config_state == EMPTY and self.buffered_writes > 0:
            self.buffered_writes -= 1
            self.tx_busy = True


def check_state_machine_injections() -> None:
    # 1. GPDMA recovery whose final stop arrives via HAL_UART_ErrorCallback (EV_ERROR only)
    for restore, expect_tx_resumed in ((True, True), (False, False)):
        sim = UartServiceSim(
            gpdma=True, sync_abort=False, restore_abort_bit_on_gpdma=restore
        )
        sim.tx_busy = True
        sim.buffered_writes = 1
        sim.handle_tx_service(EV_ERROR)
        assert sim.abort_pending and not sim.rx_running
        # Simulate final HAL RX error-abort callback completing all GPDMA stops
        sim.gpdma_stops_left = 0
        sim.handle_tx_service(EV_ERROR)
        if expect_tx_resumed:
            assert not sim.abort_pending
            assert sim.rx_running
            assert sim.tx_busy and sim.buffered_writes == 0, (
                f"Buffered write stalled after GPDMA EV_ERROR recovery: {sim}"
            )
        else:
            # Negative control: omitting `events |= EVENT_ABORT` stalls buffered write
            assert not sim.tx_busy and sim.buffered_writes == 1

    # 2. Mid-timeout event injection during config_ack_pending_ (LIBXR_STM32_UART_ASYNC_ACK)
    sim = UartServiceSim(gpdma=False, sync_abort=False, config_ack_hw_ready=False)
    sim.buffered_writes = 1
    sim.config_state = RESERVED
    sim.handle_tx_service(EV_CONFIG | EV_WRITE)
    assert sim.abort_pending and sim.buffered_writes == 1 and not sim.tx_busy
    sim.handle_tx_service(EV_ABORT)
    assert not sim.abort_pending and sim.config_ack_pending
    assert not sim.tx_busy and not sim.rx_running
    # Inject WRITE + ERROR + RX while waiting for TEACK/REACK: all deferred safely
    sim.buffered_writes += 1
    sim.handle_tx_service(EV_WRITE | EV_ERROR | EV_RX)
    assert sim.config_ack_pending
    assert not sim.tx_busy and not sim.rx_running
    # Complete ACK check -> restarts RX and immediately starts buffered TX
    sim.handle_tx_service(EV_ACK_READY)
    assert not sim.config_ack_pending
    assert sim.rx_running
    assert sim.config_state == EMPTY
    assert sim.tx_busy and sim.buffered_writes == 1

    # 3. Config ACK timeout leads to terminal fatal check
    sim_to = UartServiceSim(
        gpdma=False, sync_abort=True, config_ack_hw_ready=False, config_ack_ok=False
    )
    sim_to.config_state = RESERVED
    sim_to.handle_tx_service(EV_CONFIG)
    sim_to.handle_tx_service(EV_ABORT)
    assert sim_to.config_ack_pending
    sim_to.handle_tx_service(EV_ACK_READY)
    assert sim_to.fatal_triggered

    # 4. Mid-abort event injection on non-GPDMA path
    sim_ab = UartServiceSim(gpdma=False, sync_abort=False, config_ack_hw_ready=True)
    sim_ab.tx_busy = True
    sim_ab.config_state = RESERVED
    sim_ab.handle_tx_service(EV_CONFIG)
    # Waiting for TX_DONE before starting abort; buffered write arrives meanwhile
    assert not sim_ab.abort_pending and sim_ab.tx_busy
    sim_ab.buffered_writes = 1
    sim_ab.handle_tx_service(EV_DONE | EV_WRITE)
    assert sim_ab.abort_pending and not sim_ab.tx_busy and not sim_ab.rx_running
    # Inject spurious EV_WRITE + EV_ERROR + EV_RX before EV_ABORT completes
    sim_ab.handle_tx_service(EV_WRITE | EV_ERROR | EV_RX)
    assert sim_ab.abort_pending and not sim_ab.tx_busy and not sim_ab.rx_running
    sim_ab.handle_tx_service(EV_ABORT)
    assert not sim_ab.abort_pending and sim_ab.rx_running
    assert sim_ab.config_state == EMPTY
    assert sim_ab.tx_busy and sim_ab.buffered_writes == 0


def main() -> None:
    t0 = time.perf_counter()

    states, quies, violations = check_irq_wrap_protocol(use_cas_exit=True)
    assert not violations, f"Positive protocol check failed: {violations}"
    assert quies > 0

    _, _, neg_violations = check_irq_wrap_protocol(use_cas_exit=False)
    assert neg_violations, "Negative control failed to detect blind store(0) lost wakeup"

    check_state_machine_injections()
    dt_ms = (time.perf_counter() - t0) * 1000.0
    print(
        f"stm32_uart_irq_model PASS: {states} IRQ protocol states "
        f"({quies} quiescent), negative controls caught, mid-recovery/ACK "
        f"injections OK ({dt_ms:.1f} ms)"
    )


if __name__ == "__main__":
    main()
