#!/usr/bin/env python3
"""
Bounded exhaustive state-space verifier (with genuine single-defect negative
controls) for LibXR::USB::Detail::DapLinkV2Wake (daplink_v2_wake.hpp) and the
DapLinkV2Class WaitForWork / SubmitAsyncResponse / SendStagedResponses wakeup
protocol:

  1) Dekker waiter vs producer wakeup protocol (Wait(consume_wake=False/True)
     vs Notify / WakeExternal / Unbind epoch change), including relaxed store
     buffering visibility before seq_cst fences:
     - Neg 1: omit seq_cst fence before post-ArmWait recheck -> lost-wakeup deadlock
     - Neg 2: DisarmWait forgets to drain cmd_sem_ when exchange(0) == 0 -> leaked
              semaphore count
  2) Async forwarder backpressure protocol (SubmitAsyncResponse + Wait(consume_wake=True)
     vs SendStagedResponses NotifyRespSlotFreed):
     - Neg 3: Wait(consume_wake=True) returns READY_OK on queued commands while
              async_resp_waiting_ == 1 -> busy-spin under backpressure
     - Neg 4: Wait(consume_wake=True) omits resp_seq != async_resp_seq recheck ->
              lost-wakeup deadlock if staging slot frees before step_wait is armed
"""

from collections import deque
from typing import Callable, Set, Tuple


class InvariantViolation(Exception):
    pass


# ============================================================================
# Model 1: WaitForWork / Step Dekker contract vs USB Owner / External Wake
# ============================================================================
def explore_dekker_wakeup(
    consume_wake: bool,
    bad_no_fence: bool = False,
    bad_no_drain: bool = False,
) -> int:
    # State tuple:
    # (work_flag, wake_flag, step_wait, sem, prod_pc, prod_kind, prod_visible_to_cons,
    #  cons_visible_step_wait, cons_pc, done_work, exit_reason)
    # prod_kind in ("CMD", "EPOCH", "EXT")
    starts = [
        (0, 0, 0, 0, "IDLE", kind, False, False, "CHECK1", False, "NONE")
        for kind in ("CMD", "EPOCH", "EXT")
    ]
    visited: Set[Tuple] = set(starts)
    q = deque(starts)

    def push(nxt: Tuple) -> None:
        if nxt not in visited:
            visited.add(nxt)
            q.append(nxt)

    def check_ready_obs(w: int, k: int, allow_ext: bool) -> Tuple[str, int]:
        if consume_wake:
            if (allow_ext and k != 0) or w != 0:
                return ("READY_OK", 0 if allow_ext else k)
            return ("SLEEP", k)
        if w != 0:
            return ("READY_OK", k)
        if allow_ext and k != 0:
            return ("TIMEOUT_DONE", 0)
        return ("SLEEP", k)

    while q:
        st = q.popleft()
        (
            work,
            wake,
            step_wait,
            sem,
            prod_pc,
            prod_kind,
            prod_vis,
            cons_vis,
            cons_pc,
            done_work,
            exit_reason,
        ) = st

        if sem < 0 or sem > 2:
            raise InvariantViolation(
                f"[dekker consume={consume_wake}] sem out of range: {sem}"
            )

        # Lost wakeup invariant: producer finished, consumer is blocked in WaitSem,
        # no semaphore token was posted, and either work exists or consume_wake+wake exists.
        if (
            prod_pc == "PROD_DONE"
            and cons_pc == "WAIT_SEM"
            and sem == 0
            and (work != 0 or (consume_wake and wake != 0))
        ):
            raise InvariantViolation(
                f"[dekker consume={consume_wake}] lost-wakeup deadlock: "
                f"prod_kind={prod_kind}, work={work}, wake={wake}"
            )

        # Leaked semaphore invariant: consumer exited and handled any queued work,
        # producer finished, yet a stale semaphore token remains.
        if prod_pc == "PROD_DONE" and cons_pc == "CONS_DONE" and sem != 0:
            raise InvariantViolation(
                f"[dekker consume={consume_wake}] leaked semaphore count sem={sem} "
                f"after exit ({exit_reason})"
            )

        # Producer steps
        if prod_pc == "IDLE":
            if prod_kind in ("CMD", "EPOCH"):
                # Producer stores work=1 into its store buffer first; becomes globally
                # visible only upon seq_cst fence (or eagerly).
                push(
                    (
                        1,
                        wake,
                        step_wait,
                        sem,
                        "FENCE",
                        prod_kind,
                        False,
                        cons_vis,
                        cons_pc,
                        done_work,
                        exit_reason,
                    )
                )
            else:
                push(
                    (
                        work,
                        1,
                        step_wait,
                        sem,
                        "FENCE",
                        prod_kind,
                        False,
                        cons_vis,
                        cons_pc,
                        done_work,
                        exit_reason,
                    )
                )
        elif prod_pc == "FENCE":
            next_vis = prod_vis if bad_no_fence else True
            push(
                (
                    work,
                    wake,
                    step_wait,
                    sem,
                    "NOTIFY",
                    prod_kind,
                    next_vis,
                    cons_vis,
                    cons_pc,
                    done_work,
                    exit_reason,
                )
            )
        elif prod_pc == "NOTIFY":
            # Notify(): step_wait.exchange(0, acq_rel) != 0 -> cmd_sem_.Post()
            # If no fence was executed, producer might observe stale cons_vis==False
            # instead of true step_wait even if consumer set it.
            seen_wait = step_wait if not bad_no_fence else (step_wait and cons_vis)
            if seen_wait:
                push(
                    (
                        work,
                        wake,
                        0,
                        sem + 1,
                        "PROD_DONE",
                        prod_kind,
                        prod_vis,
                        True,
                        cons_pc,
                        done_work,
                        exit_reason,
                    )
                )
            else:
                push(
                    (
                        work,
                        wake,
                        step_wait,
                        sem,
                        "PROD_DONE",
                        prod_kind,
                        prod_vis,
                        cons_vis,
                        cons_pc,
                        done_work,
                        exit_reason,
                    )
                )

        # Consumer steps
        if cons_pc == "CHECK1":
            obs_w = work if prod_vis else 0
            obs_k = wake if prod_vis else 0
            res, new_k = check_ready_obs(obs_w, obs_k, True)
            if res == "READY_OK":
                push(
                    (
                        work,
                        new_k,
                        step_wait,
                        sem,
                        prod_pc,
                        prod_kind,
                        prod_vis,
                        cons_vis,
                        "CONS_DONE",
                        True,
                        "READY_OK",
                    )
                )
            elif res == "TIMEOUT_DONE":
                push(
                    (
                        work,
                        new_k,
                        step_wait,
                        sem,
                        prod_pc,
                        prod_kind,
                        prod_vis,
                        cons_vis,
                        "CONS_DONE",
                        False,
                        "TIMEOUT",
                    )
                )
            else:
                push(
                    (
                        work,
                        wake,
                        step_wait,
                        sem,
                        prod_pc,
                        prod_kind,
                        prod_vis,
                        cons_vis,
                        "ARM",
                        done_work,
                        exit_reason,
                    )
                )
        elif cons_pc == "ARM":
            # ArmWait(): step_wait = 1 (stored locally until seq_cst fence)
            push(
                (
                    work,
                    wake,
                    1,
                    sem,
                    prod_pc,
                    prod_kind,
                    prod_vis,
                    False,
                    "FENCE",
                    done_work,
                    exit_reason,
                )
            )
        elif cons_pc == "FENCE":
            next_cons_vis = cons_vis if bad_no_fence else True
            next_prod_vis = prod_vis if bad_no_fence else True
            push(
                (
                    work,
                    wake,
                    step_wait,
                    sem,
                    prod_pc,
                    prod_kind,
                    next_prod_vis,
                    next_cons_vis,
                    "CHECK2",
                    done_work,
                    exit_reason,
                )
            )
        elif cons_pc == "CHECK2":
            obs_w = work if (prod_vis or not bad_no_fence) else 0
            obs_k = wake if (prod_vis or not bad_no_fence) else 0
            res, new_k = check_ready_obs(obs_w, obs_k, True)
            if res == "READY_OK":
                push(
                    (
                        work,
                        new_k,
                        step_wait,
                        sem,
                        prod_pc,
                        prod_kind,
                        prod_vis,
                        cons_vis,
                        "DISARM_EXIT",
                        True,
                        "READY_OK",
                    )
                )
            elif res == "TIMEOUT_DONE":
                push(
                    (
                        work,
                        new_k,
                        step_wait,
                        sem,
                        prod_pc,
                        prod_kind,
                        prod_vis,
                        cons_vis,
                        "DISARM_EXIT",
                        False,
                        "TIMEOUT",
                    )
                )
            else:
                push(
                    (
                        work,
                        wake,
                        step_wait,
                        sem,
                        prod_pc,
                        prod_kind,
                        prod_vis,
                        cons_vis,
                        "WAIT_SEM",
                        done_work,
                        exit_reason,
                    )
                )
        elif cons_pc == "WAIT_SEM":
            if sem > 0:
                push(
                    (
                        work,
                        wake,
                        step_wait,
                        sem - 1,
                        prod_pc,
                        prod_kind,
                        True,
                        cons_vis,
                        "DISARM_LOOP",
                        done_work,
                        exit_reason,
                    )
                )
            elif prod_kind == "EXT" and not consume_wake and prod_pc == "PROD_DONE":
                # Timeout expires when only EXT wake occurred? Note WaitSem only returns
                # after Notify posts sem (because step_wait was 1), so WaitSem wakes via
                # Notify -> goes to DISARM_LOOP -> CHECK1 observes wake_flag=1 -> TIMEOUT_DONE.
                pass
        elif cons_pc in ("DISARM_LOOP", "DISARM_EXIT"):
            # DisarmWait(): if step_wait.exchange(0) == 0: sem.Wait(0)
            old_wait = step_wait
            new_sem = sem
            if old_wait == 0 and sem > 0 and not bad_no_drain:
                new_sem -= 1
            nxt_pc = "CHECK1" if cons_pc == "DISARM_LOOP" else "CONS_DONE"
            push(
                (
                    work,
                    wake,
                    0,
                    new_sem,
                    prod_pc,
                    prod_kind,
                    True,
                    cons_vis,
                    nxt_pc,
                    done_work,
                    exit_reason,
                )
            )

    return len(visited)


# ============================================================================
# Model 2: Async Forwarder Backpressure + NotifyRespSlotFreed
# ============================================================================
def explore_async_backpressure(
    bad_spin_on_cmd: bool = False,
    bad_no_seq_recheck: bool = False,
) -> int:
    # State tuple:
    # (resp_free, cmd_queued, resp_slot_wait, resp_seq, async_waiting, async_seq,
    #  step_wait, sem, epoch_changed, isr_pc, fwd_pc, wait_spins)
    start = (0, 1, 0, 0, 0, 0, 0, 0, 0, "FULL", "TRY_SUBMIT", 0)
    visited: Set[Tuple] = {start}
    q = deque([start])

    def push(nxt: Tuple) -> None:
        if nxt not in visited:
            visited.add(nxt)
            q.append(nxt)

    while q:
        st = q.popleft()
        (
            resp_free,
            cmd_queued,
            resp_slot_wait,
            resp_seq,
            async_waiting,
            async_seq,
            step_wait,
            sem,
            epoch_changed,
            isr_pc,
            fwd_pc,
            wait_spins,
        ) = st

        # Busy-spin invariant (Greptile Issue 1):
        # Under full staging pool (resp_free==0) and unchanged epoch, Wait(consume_wake=True)
        # must NEVER return READY_OK more than 0 times without a staging slot release!
        if wait_spins > 0:
            raise InvariantViolation(
                f"[async] busy-spin detected in Wait(consume_wake=True) while "
                f"resp_free={resp_free}, cmd_queued={cmd_queued}"
            )

        # Lost wakeup invariant:
        # Once ISR has freed a staging slot and finished NotifyRespSlotFreed,
        # the forwarder must never remain stuck in WAIT_SEM with sem == 0!
        if (
            isr_pc == "ISR_DONE"
            and resp_free > 0
            and fwd_pc == "WAIT_SEM"
            and sem == 0
        ):
            raise InvariantViolation(
                f"[async] lost-wakeup deadlock in SubmitAsyncResponse/WaitForWork: "
                f"resp_seq={resp_seq}, async_seq={async_seq}"
            )

        # ISR: SendStagedResponses frees one staging slot & calls NotifyRespSlotFreed()
        if isr_pc == "FULL":
            # Free slot + resp_seq++ (atomic sequence before fence)
            push(
                (
                    1,
                    cmd_queued,
                    resp_slot_wait,
                    resp_seq + 1,
                    async_waiting,
                    async_seq,
                    step_wait,
                    sem,
                    epoch_changed,
                    "FENCED_FREE",
                    fwd_pc,
                    wait_spins,
                )
            )
        elif isr_pc == "FENCED_FREE":
            # NotifyRespSlotFreed(): if resp_slot_wait.exchange(0): Notify()
            if resp_slot_wait:
                new_sem = sem + (1 if step_wait else 0)
                push(
                    (
                        resp_free,
                        cmd_queued,
                        0,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        0 if step_wait else step_wait,
                        new_sem,
                        epoch_changed,
                        "ISR_DONE",
                        fwd_pc,
                        wait_spins,
                    )
                )
            else:
                push(
                    (
                        resp_free,
                        cmd_queued,
                        0,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        "ISR_DONE",
                        fwd_pc,
                        wait_spins,
                    )
                )

        # Forwarder (Step thread): SubmitAsyncResponse -> Wait(consume_wake=True) loop
        if fwd_pc == "TRY_SUBMIT":
            if resp_free > 0:
                push(
                    (
                        0,
                        cmd_queued,
                        0,
                        resp_seq,
                        0,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "SUBMITTED",
                        wait_spins,
                    )
                )
            else:
                # ArmRespSlotWaitAndReadSeq()
                push(
                    (
                        resp_free,
                        cmd_queued,
                        1,
                        resp_seq,
                        async_waiting,
                        resp_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "RECHECK_ACQ",
                        wait_spins,
                    )
                )
        elif fwd_pc == "RECHECK_ACQ":
            if resp_free > 0:
                push(
                    (
                        0,
                        cmd_queued,
                        0,
                        resp_seq,
                        0,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "SUBMITTED",
                        wait_spins,
                    )
                )
            else:
                # ArmAsyncRespWait(seq) -> Wait(consume_wake=True)
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        1,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "WAIT_CHECK1",
                        wait_spins,
                    )
                )
        elif fwd_pc == "WAIT_CHECK1":
            seq_changed = (resp_seq != async_seq) and (not bad_no_seq_recheck)
            if bad_spin_on_cmd and cmd_queued != 0:
                # Defective check returns READY_OK despite async_waiting == 1 and resp_free == 0
                spin_inc = 1 if (resp_free == 0 and not epoch_changed) else 0
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "TRY_SUBMIT",
                        wait_spins + spin_inc,
                    )
                )
            elif async_waiting != 0 and (epoch_changed or seq_changed):
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        0,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "TRY_SUBMIT",
                        wait_spins,
                    )
                )
            elif async_waiting == 0 and (cmd_queued != 0 or epoch_changed):
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        0,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "TRY_SUBMIT",
                        wait_spins,
                    )
                )
            else:
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        1,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "WAIT_CHECK2",
                        wait_spins,
                    )
                )
        elif fwd_pc == "WAIT_CHECK2":
            seq_changed = (resp_seq != async_seq) and (not bad_no_seq_recheck)
            if bad_spin_on_cmd and cmd_queued != 0:
                spin_inc = 1 if (resp_free == 0 and not epoch_changed) else 0
                new_sem = sem - (1 if (step_wait == 0 and sem > 0) else 0)
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        0,
                        new_sem,
                        epoch_changed,
                        isr_pc,
                        "TRY_SUBMIT",
                        wait_spins + spin_inc,
                    )
                )
            elif async_waiting != 0 and (epoch_changed or seq_changed):
                new_sem = sem - (1 if (step_wait == 0 and sem > 0) else 0)
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        0,
                        async_seq,
                        0,
                        new_sem,
                        epoch_changed,
                        isr_pc,
                        "TRY_SUBMIT",
                        wait_spins,
                    )
                )
            else:
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        epoch_changed,
                        isr_pc,
                        "WAIT_SEM",
                        wait_spins,
                    )
                )
        elif fwd_pc == "WAIT_SEM":
            if sem > 0:
                new_sem = sem - 1
                if step_wait == 0 and new_sem > 0:
                    new_sem -= 1
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_slot_wait,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        0,
                        new_sem,
                        epoch_changed,
                        isr_pc,
                        "WAIT_CHECK1",
                        wait_spins,
                    )
                )

    return len(visited)


def expect_counterexample(name: str, fn: Callable[[], int]) -> None:
    try:
        fn()
    except InvariantViolation as exc:
        print(f"PASS {name} caught expected defect: {exc}")
        return
    raise AssertionError(f"FAIL {name}: negative control unexpectedly passed!")


def main() -> int:
    s1 = explore_dekker_wakeup(consume_wake=False)
    print(f"PASS dekker_wakeup(consume_wake=False): {s1} reachable states")
    s2 = explore_dekker_wakeup(consume_wake=True)
    print(f"PASS dekker_wakeup(consume_wake=True): {s2} reachable states")
    s3 = explore_async_backpressure()
    print(f"PASS async_backpressure: {s3} reachable states")

    expect_counterexample(
        "neg_missing_seq_cst_fence",
        lambda: explore_dekker_wakeup(consume_wake=False, bad_no_fence=True),
    )
    expect_counterexample(
        "neg_missing_disarm_drain",
        lambda: explore_dekker_wakeup(consume_wake=False, bad_no_drain=True),
    )
    expect_counterexample(
        "neg_spin_on_queued_cmd_while_async_resp_waiting",
        lambda: explore_async_backpressure(bad_spin_on_cmd=True),
    )
    expect_counterexample(
        "neg_omit_resp_seq_recheck",
        lambda: explore_async_backpressure(bad_no_seq_recheck=True),
    )
    print("ALL dap_wake_model CHECKS PASSED (3 models, 4 negative controls)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
