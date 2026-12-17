#!/usr/bin/env python3
"""
Bounded exhaustive state-space verifier (with genuine single-defect negative
controls) for LibXR::USB::Detail::DapLinkV2Wake (daplink_v2_wake.hpp) and the
DapLinkV2Class WaitForWork / SubmitAsyncResponse / SendStagedResponses wakeup
protocol:

  1) Dekker waiter vs producer wakeup protocol (Wait(consume_wake=False/True)
     vs split Notify(step_wait.exchange(0) -> cmd_sem_.Post) / WakeExternal / Unbind
     epoch change), including relaxed store buffering visibility before seq_cst fences
     and multi-round pre-arm cmd_sem_ drain:
     - Neg 1: omit seq_cst fence before post-ArmWait recheck -> lost-wakeup deadlock
     - Neg 2: DisarmWait forgets to drain cmd_sem_ when exchange(0) == 0 -> leaked
              semaphore count
     - Neg 3: WaitUntil omits pre-arm cmd_sem_ drain under split Notify() ->
              unbounded semaphore accumulation across wait cycles
  2) Async forwarder backpressure protocol (SubmitAsyncResponse + Wait(consume_wake=False/True)
     vs split SendStagedResponses staged decrement / resp_seq update / split Notify):
     - Neg 4/5: Wait(consume_wake=True/False) returns READY_OK on queued commands
                while async_resp_waiting_ == 1 and staged > 0 -> busy-spin under backpressure
     - Neg 6/7: Wait(consume_wake=True/False) omits resp_seq != async_resp_seq
                recheck -> lost-wakeup deadlock if staging slot frees before sleep
     - Neg 8: Wait(consume_wake=True) clears async_waiting while staged > 0 -> busy-spin
     - Neg 9: Wait(consume_wake=True) skips resp_seq advance -> busy-spin on double poll
     - Neg 10: Wait(consume_wake=False) advances async_seq on non-consuming peek ->
               lost consumer wakeup when Executor::Run() follows up with Wait(0, True)
     - Neg 11: PollUsbWork clears async_waiting on drained BEFORE checking resp_seq ->
               lost-wakeup deadlock when cmd_queued == 0 and all staged drain (R8 P1-2)
  3) Phase 2 PollAcquireRespSlot (split claim vs post-acquire epoch check, timeout
     path) vs Owner ResetChannels & Unbind (split epoch / drain / notify) and split ISR:
     - Neg 10: PollAcquireRespSlot skips post-acquire epoch check -> stale execution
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
    bad_no_prearm_drain: bool = False,
) -> int:
    # State tuple:
    # (work_flag, wake_flag, step_wait, sem, pending_posts, deferred_at_done, cycle,
    #  prod_pc, prod_kind, prod_visible_to_cons, cons_visible_step_wait, cons_pc,
    #  done_work, exit_reason)
    # prod_kind in ("CMD", "EPOCH", "EXT")
    # Explores 2 sequential wait/notify rounds (cycle 0 -> cycle 1) so a deferred post
    # from split Notify() in round 0 can land after round 0 DisarmWait() and test the
    # pre-arm cmd_sem_ drain on entry to round 1 ARM.
    max_cycles = 2
    starts = [
        (0, 0, 0, 0, 0, False, 0, "IDLE", kind, False, False, "CHECK1", False, "NONE")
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
            pending_posts,
            deferred_at_done,
            cycle,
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
                f"[dekker consume={consume_wake}] sem out of range: {sem} "
                f"(cycle={cycle})"
            )

        # Lost wakeup invariant: producer finished (including any posted token),
        # consumer is blocked in WAIT_SEM, no semaphore token was posted, and work exists.
        if (
            prod_pc == "PROD_DONE"
            and pending_posts == 0
            and cons_pc == "WAIT_SEM"
            and sem == 0
            and (work != 0 or (consume_wake and wake != 0))
        ):
            raise InvariantViolation(
                f"[dekker consume={consume_wake}] lost-wakeup deadlock: "
                f"prod_kind={prod_kind}, work={work}, wake={wake}"
            )

        # Quiescent semaphore invariant:
        # - A post that landed BEFORE DisarmWait exited must be drained (sem == 0).
        # - Even when a split Notify() post landed AFTER CONS_DONE (deferred_at_done),
        #   WaitUntil pre-arm drain prevents accumulation across cycles (sem <= 1).
        if (
            prod_pc == "PROD_DONE"
            and pending_posts == 0
            and cons_pc == "CONS_DONE"
            and (sem > 1 or (sem != 0 and not deferred_at_done))
        ):
            raise InvariantViolation(
                f"[dekker consume={consume_wake}] leaked semaphore count sem={sem} "
                f"(deferred={deferred_at_done}, {exit_reason}, cycle={cycle})"
            )

        # Stale-token spurious-wake invariant: WaitUntil pre-arm drain guarantees no
        # leftover semaphore token from a previous round survives into WAIT_SEM
        # before the current round's producer has even started.
        if cons_pc == "WAIT_SEM" and prod_pc == "IDLE" and pending_posts == 0 and sem > 0:
            raise InvariantViolation(
                f"[dekker consume={consume_wake}] stale sem={sem} survived into "
                f"WAIT_SEM while prod_pc=IDLE (cycle={cycle})"
            )

        # Deferred Notify post completion step: cmd_sem_.PostFromCallback()
        if pending_posts > 0:
            push(
                (
                    work,
                    wake,
                    step_wait,
                    sem + 1,
                    pending_posts - 1,
                    deferred_at_done or (cons_pc == "CONS_DONE"),
                    cycle,
                    prod_pc,
                    prod_kind,
                    prod_vis,
                    True,
                    cons_pc,
                    done_work,
                    exit_reason,
                )
            )

        # Advance to next WaitUntil cycle after finishing current round
        if (
            prod_pc == "PROD_DONE"
            and pending_posts == 0
            and cons_pc == "CONS_DONE"
            and cycle + 1 < max_cycles
        ):
            for nxt_kind in ("CMD", "EPOCH", "EXT"):
                push(
                    (
                        0,
                        0,
                        0,
                        sem,
                        pending_posts,
                        sem > 0,
                        cycle + 1,
                        "IDLE",
                        nxt_kind,
                        False,
                        False,
                        "CHECK1",
                        False,
                        "NONE",
                    )
                )

        # Producer steps
        if prod_pc == "IDLE":
            if prod_kind in ("CMD", "EPOCH"):
                push(
                    (
                        1,
                        wake,
                        step_wait,
                        sem,
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                    pending_posts,
                    deferred_at_done,
                    cycle,
                    "NOTIFY_EXCH",
                    prod_kind,
                    next_vis,
                    cons_vis,
                    cons_pc,
                    done_work,
                    exit_reason,
                )
            )
        elif prod_pc == "NOTIFY_EXCH":
            # Split Notify step 1: step_wait.exchange(0, acq_rel)
            seen_wait = step_wait if not bad_no_fence else (step_wait and cons_vis)
            if seen_wait:
                push(
                    (
                        work,
                        wake,
                        0,
                        sem,
                        pending_posts + 1,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
            # WaitUntil pre-arm drain while step_wait_ == 0, then step_wait_ = 1
            drained_sem = sem if bad_no_prearm_drain else 0
            push(
                (
                    work,
                    wake,
                    1,
                    drained_sem,
                    pending_posts,
                    False if not bad_no_prearm_drain else deferred_at_done,
                    cycle,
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
                    pending_posts,
                    deferred_at_done,
                    cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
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
                        pending_posts,
                        deferred_at_done,
                        cycle,
                        prod_pc,
                        prod_kind,
                        True,
                        cons_vis,
                        "DISARM_LOOP",
                        done_work,
                        exit_reason,
                    )
                )
            elif pending_posts == 0 and step_wait != 0:
                # Simulated finite timeout while step_wait_ is still 1
                push(
                    (
                        work,
                        wake,
                        step_wait,
                        sem,
                        pending_posts,
                        deferred_at_done,
                        cycle,
                        prod_pc,
                        prod_kind,
                        True,
                        cons_vis,
                        "DISARM_EXIT",
                        False,
                        "TIMEOUT",
                    )
                )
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
                    pending_posts,
                    deferred_at_done,
                    cycle,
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
# Model 2: Async Forwarder Backpressure + NotifyRespSlotFreed + Double-Poll
# ============================================================================
def explore_async_backpressure(
    consume_wake: bool = True,
    bad_spin_on_cmd: bool = False,
    bad_no_seq_recheck: bool = False,
    bad_clear_waiting_on_wait: bool = False,
    bad_no_seq_advance: bool = False,
    bad_consume_false_advances_seq: bool = False,
    bad_clear_before_seq_check: bool = False,
    bad_consume_false_clears_on_drain: bool = False,
) -> int:
    # State tuple:
    # (resp_free, cmd_queued, resp_seq, async_waiting, async_seq, step_wait, sem,
    #  pending_posts, epoch_changed, seq_visible, isr_pc, fwd_pc, wait_spins)
    starts = [
        (0, cq, 0, 0, 0, 0, 0, 0, ec, True, "FULL", "TRY_SUBMIT", 0)
        for cq in (0, 1)
        for ec in (0, 1)
    ]
    visited: Set[Tuple] = set(starts)
    q = deque(starts)

    def push(nxt: Tuple) -> None:
        if nxt not in visited:
            visited.add(nxt)
            q.append(nxt)

    while q:
        st = q.popleft()
        (
            resp_free,
            cmd_queued,
            resp_seq,
            async_waiting,
            async_seq,
            step_wait,
            sem,
            pending_posts,
            epoch_changed,
            seq_vis,
            isr_pc,
            fwd_pc,
            wait_spins,
        ) = st

        if sem < 0 or sem > 2:
            raise InvariantViolation(
                f"[async consume={consume_wake}] sem out of range: {sem}"
            )

        # Busy-spin & level-triggered peek invariants:
        # 1) Under full pool (resp_free==0) and unchanged epoch, Wait(consume_wake=False/True)
        #    must NEVER spin on queued commands.
        # 2) Under consume_wake=True, even after Wait(True) observes a slot-free wake and
        #    advances async_seq, an immediate 2nd Wait(0, True) before retrying
        #    SubmitAsyncResponse must return TIMEOUT rather than spinning.
        # 3) Under consume_wake=False, peeking must NOT advance async_seq, so a follow-up
        #    consumer Wait(0, True) (e.g. Executor::Run() top of loop) still wakes!
        if wait_spins > 0:
            raise InvariantViolation(
                f"[async consume={consume_wake}] busy-spin / spurious ready: "
                f"fwd_pc={fwd_pc}, resp_free={resp_free}, cmd_queued={cmd_queued}"
            )

        # Lost wakeup invariant:
        # Once ISR has freed a staging slot and finished NotifyRespSlotFreed,
        # the forwarder must never remain stuck in WAIT_SEM with sem == 0!
        if (
            isr_pc == "ISR_DONE"
            and pending_posts == 0
            and resp_free > 0
            and fwd_pc == "WAIT_SEM"
            and sem == 0
        ):
            raise InvariantViolation(
                f"[async consume={consume_wake}] lost-wakeup deadlock: "
                f"resp_seq={resp_seq}, async_seq={async_seq}"
            )

        if pending_posts > 0:
            push(
                (
                    resp_free,
                    cmd_queued,
                    resp_seq,
                    async_waiting,
                    async_seq,
                    step_wait,
                    sem + 1,
                    pending_posts - 1,
                    epoch_changed,
                    seq_vis,
                    isr_pc,
                    fwd_pc,
                    wait_spins,
                )
            )

        # ISR: SendStagedResponses splits slot release / full drain, resp_seq++, fence, split Notify:
        if isr_pc == "FULL":
            for free_val in (1, 2):  # 1: 1 slot free (staged>0); 2: all drained (staged==0)
                push(
                    (
                        free_val,
                        cmd_queued,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        "ISR_SEQ_INC",
                        fwd_pc,
                        wait_spins,
                    )
                )
        elif isr_pc == "ISR_SEQ_INC":
            push(
                (
                    resp_free,
                    cmd_queued,
                    resp_seq + 1,
                    async_waiting,
                    async_seq,
                    step_wait,
                    sem,
                    pending_posts,
                    epoch_changed,
                    False,
                    "ISR_FENCE",
                    fwd_pc,
                    wait_spins,
                )
            )
        elif isr_pc == "ISR_FENCE":
            push(
                (
                    resp_free,
                    cmd_queued,
                    resp_seq,
                    async_waiting,
                    async_seq,
                    step_wait,
                    sem,
                    pending_posts,
                    epoch_changed,
                    True,
                    "ISR_NOTIFY_EXCH",
                    fwd_pc,
                    wait_spins,
                )
            )
        elif isr_pc == "ISR_NOTIFY_EXCH":
            if step_wait:
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        0,
                        sem,
                        pending_posts + 1,
                        epoch_changed,
                        True,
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
                        resp_seq,
                        async_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        True,
                        "ISR_DONE",
                        fwd_pc,
                        wait_spins,
                    )
                )

        # Forwarder (Step thread):
        # SubmitAsyncResponse -> (pre_seq = ReadRespSeq() -> fence -> Acquire) ->
        # Wait(consume_wake) -> immediate 2nd Wait(0, consume_wake) BEFORE retry!
        if fwd_pc == "TRY_SUBMIT":
            if resp_free > 0:
                push(
                    (
                        resp_free - 1,
                        cmd_queued,
                        resp_seq,
                        0,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        isr_pc,
                        "SUBMITTED",
                        wait_spins,
                    )
                )
            else:
                # Failed 1st Acquire: ReadRespSeq() + seq_cst fence
                seen_seq = resp_seq if seq_vis else 0
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        async_waiting,
                        seen_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        True,
                        isr_pc,
                        "RECHECK_ACQ",
                        wait_spins,
                    )
                )
        elif fwd_pc == "RECHECK_ACQ":
            if resp_free > 0:
                push(
                    (
                        resp_free - 1,
                        cmd_queued,
                        resp_seq,
                        0,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        isr_pc,
                        "SUBMITTED",
                        wait_spins,
                    )
                )
            else:
                # Store async_resp_waiting_ = true -> enter WaitForWork
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        1,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        isr_pc,
                        "WAIT_CHECK1",
                        wait_spins,
                    )
                )
        elif fwd_pc in ("WAIT_CHECK1", "WAIT_CHECK2", "POLL2"):
            # In consume_wake=False mode, POLL2 models the follow-up consumer Wait(0, True)
            # at the top of Executor::Run().
            poll_consume = consume_wake or (fwd_pc == "POLL2")
            staged_empty = resp_free == 2
            cur_seq = resp_seq if (seq_vis or fwd_pc != "WAIT_CHECK1") else async_seq
            seq_changed = (cur_seq != async_seq) and (not bad_no_seq_recheck)
            if bad_clear_before_seq_check and async_waiting != 0 and staged_empty:
                eff_waiting = 0
                wake_on_drain = False
            else:
                eff_waiting = async_waiting
                wake_on_drain = staged_empty
            if bad_spin_on_cmd and cmd_queued != 0:
                spin_inc = 1 if (resp_free == 0 and not epoch_changed) else 0
                new_sem = sem
                if fwd_pc == "WAIT_CHECK2" and step_wait == 0 and sem > 0:
                    new_sem -= 1
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        eff_waiting,
                        async_seq,
                        0,
                        new_sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        isr_pc,
                        "TRY_SUBMIT",
                        wait_spins + spin_inc,
                    )
                )
            elif eff_waiting != 0 and (wake_on_drain or epoch_changed or seq_changed):
                new_sem = sem
                if fwd_pc == "WAIT_CHECK2" and step_wait == 0 and sem > 0:
                    new_sem -= 1
                if bad_clear_waiting_on_wait or (
                    (poll_consume or bad_consume_false_clears_on_drain) and wake_on_drain
                ):
                    next_waiting = 0
                else:
                    next_waiting = eff_waiting
                if poll_consume:
                    next_seq = async_seq if bad_no_seq_advance else cur_seq
                else:
                    next_seq = cur_seq if bad_consume_false_advances_seq else async_seq
                next_pc = "DONE_WAKE" if fwd_pc == "POLL2" else "POLL2"
                extra_spin = (
                    1
                    if (
                        consume_wake
                        and fwd_pc == "POLL2"
                        and not epoch_changed
                        and not (staged_empty and eff_waiting == 0)
                    )
                    else 0
                )
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        next_waiting,
                        next_seq,
                        0,
                        new_sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        isr_pc,
                        next_pc,
                        wait_spins + extra_spin,
                    )
                )
            elif eff_waiting == 0 and (cmd_queued != 0 or epoch_changed):
                spin_inc = (
                    1
                    if (
                        fwd_pc == "POLL2"
                        and not staged_empty
                        and not epoch_changed
                        and cmd_queued != 0
                    )
                    else 0
                )
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        eff_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        isr_pc,
                        "DONE_WAKE" if fwd_pc == "POLL2" else "TRY_SUBMIT",
                        wait_spins + spin_inc,
                    )
                )
            elif (
                fwd_pc == "POLL2"
                and (not consume_wake)
                and resp_free > 0
                and not epoch_changed
            ):
                raise InvariantViolation(
                    f"[async consume={consume_wake}] lost consumer wakeup after "
                    f"non-consuming peek: resp_seq={resp_seq}, async_seq={async_seq}"
                )
            elif fwd_pc == "WAIT_CHECK1":
                # Pre-arm drain (sem -> 0 when step_wait == 0), then step_wait = 1
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        eff_waiting,
                        async_seq,
                        1,
                        0,
                        pending_posts,
                        epoch_changed,
                        True,
                        isr_pc,
                        "WAIT_CHECK2",
                        wait_spins,
                    )
                )
            elif fwd_pc == "WAIT_CHECK2":
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        eff_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        True,
                        isr_pc,
                        "WAIT_SEM",
                        wait_spins,
                    )
                )
            else:
                # POLL2 timed out cleanly as expected before SubmitAsyncResponse retry!
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        epoch_changed,
                        seq_vis,
                        isr_pc,
                        "TRY_SUBMIT",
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
                        resp_seq,
                        async_waiting,
                        async_seq,
                        0,
                        new_sem,
                        pending_posts,
                        epoch_changed,
                        True,
                        isr_pc,
                        "WAIT_CHECK1",
                        wait_spins,
                    )
                )
            elif pending_posts == 0 and step_wait != 0:
                # Finite timeout path returns TIMEOUT cleanly to caller (retry Submit)
                push(
                    (
                        resp_free,
                        cmd_queued,
                        resp_seq,
                        async_waiting,
                        async_seq,
                        0,
                        sem,
                        pending_posts,
                        epoch_changed,
                        True,
                        isr_pc,
                        "TRY_SUBMIT",
                        wait_spins,
                    )
                )

    return len(visited)


# ============================================================================
# Model 3: Phase 2 PollAcquireRespSlot vs Owner ResetChannels & Unbind
# ============================================================================
def explore_step_phase2_unbind(
    bad_skip_post_acq_epoch_check: bool = False,
) -> int:
    # State tuple:
    # (epoch, cur_epoch, resp_free, resp_seq, step_resp_seq, step_wait, sem,
    #  pending_posts, owner_pc, isr_pc, step_pc, executed_stale)
    start = (1, 1, 0, 0, 0, 0, 0, 0, "OWN_IDLE", "ISR_FULL", "POLL_CHECK", False)
    visited: Set[Tuple] = {start}
    q = deque([start])

    def push(nxt: Tuple) -> None:
        if nxt not in visited:
            visited.add(nxt)
            q.append(nxt)

    while q:
        st = q.popleft()
        (
            epoch,
            cur_epoch,
            resp_free,
            resp_seq,
            step_resp_seq,
            step_wait,
            sem,
            pending_posts,
            owner_pc,
            isr_pc,
            step_pc,
            executed_stale,
        ) = st

        if sem < 0 or sem > 2:
            raise InvariantViolation(f"[phase2] sem out of range: {sem}")

        if executed_stale:
            raise InvariantViolation(
                "[phase2] executed stale command after ResetChannels/Unbind!"
            )

        if (
            owner_pc == "OWN_DONE"
            and isr_pc in ("ISR_FULL", "ISR_DONE")
            and pending_posts == 0
            and step_pc == "WAIT_SEM"
            and sem == 0
        ):
            raise InvariantViolation(
                f"[phase2] lost-wakeup deadlock in PollAcquireRespSlot: "
                f"epoch={epoch}, cur_epoch={cur_epoch}, resp_free={resp_free}"
            )

        if pending_posts > 0:
            push(
                (
                    epoch,
                    cur_epoch,
                    resp_free,
                    resp_seq,
                    step_resp_seq,
                    step_wait,
                    sem + 1,
                    pending_posts - 1,
                    owner_pc,
                    isr_pc,
                    step_pc,
                    executed_stale,
                )
            )

        # Owner thread: Bind/Unbind -> ResetChannels() -> epoch++ -> drain -> fence -> split Notify()
        if owner_pc == "OWN_IDLE":
            push(
                (
                    epoch + 1,
                    cur_epoch,
                    resp_free,
                    resp_seq,
                    step_resp_seq,
                    step_wait,
                    sem,
                    pending_posts,
                    "OWN_DRAIN",
                    isr_pc,
                    step_pc,
                    executed_stale,
                )
            )
        elif owner_pc == "OWN_DRAIN":
            push(
                (
                    epoch,
                    cur_epoch,
                    1,
                    resp_seq,
                    step_resp_seq,
                    step_wait,
                    sem,
                    pending_posts,
                    "OWN_NOTIFY_EXCH",
                    isr_pc,
                    step_pc,
                    executed_stale,
                )
            )
        elif owner_pc == "OWN_NOTIFY_EXCH":
            if step_wait:
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        0,
                        sem,
                        pending_posts + 1,
                        "OWN_DONE",
                        isr_pc,
                        step_pc,
                        executed_stale,
                    )
                )
            else:
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        "OWN_DONE",
                        isr_pc,
                        step_pc,
                        executed_stale,
                    )
                )

        # Concurrent USB IN ISR (only while owner hasn't torn down channels yet)
        if isr_pc == "ISR_FULL" and owner_pc in ("OWN_IDLE", "OWN_DRAIN"):
            push(
                (
                    epoch,
                    cur_epoch,
                    1,
                    resp_seq,
                    step_resp_seq,
                    step_wait,
                    sem,
                    pending_posts,
                    owner_pc,
                    "ISR_SEQ_INC",
                    step_pc,
                    executed_stale,
                )
            )
        elif isr_pc == "ISR_SEQ_INC":
            push(
                (
                    epoch,
                    cur_epoch,
                    resp_free,
                    resp_seq + 1,
                    step_resp_seq,
                    step_wait,
                    sem,
                    pending_posts,
                    owner_pc,
                    "ISR_NOTIFY_EXCH",
                    step_pc,
                    executed_stale,
                )
            )
        elif isr_pc == "ISR_NOTIFY_EXCH":
            if step_wait:
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        0,
                        sem,
                        pending_posts + 1,
                        owner_pc,
                        "ISR_DONE",
                        step_pc,
                        executed_stale,
                    )
                )
            else:
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        owner_pc,
                        "ISR_DONE",
                        step_pc,
                        executed_stale,
                    )
                )

        # Step thread Phase 2: PollAcquireRespSlot inside WaitUntil
        if step_pc in ("POLL_CHECK", "POLL_CHECK2"):
            if cur_epoch != epoch:
                # !StepStillBound() -> AbandonCurrent() + SyncSession -> ABANDONED
                new_sem = sem
                if step_pc == "POLL_CHECK2" and step_wait == 0 and sem > 0:
                    new_sem -= 1
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        0,
                        new_sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "STEP_ABANDONED",
                        executed_stale,
                    )
                )
            else:
                # Snapshot resp_seq -> fence -> Try Acquire
                seq_snap = resp_seq
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        seq_snap,
                        step_wait,
                        sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "ACQ_TRY1" if step_pc == "POLL_CHECK" else "ACQ_TRY2",
                        executed_stale,
                    )
                )
        elif step_pc in ("ACQ_TRY1", "ACQ_TRY2"):
            is_second = step_pc == "ACQ_TRY2"
            if resp_free > 0:
                # Split claim vs post-acquire StepStillBound check
                push(
                    (
                        epoch,
                        cur_epoch,
                        0,
                        resp_seq,
                        step_resp_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "ACQ_CLAIMED2" if is_second else "ACQ_CLAIMED1",
                        executed_stale,
                    )
                )
            elif cur_epoch != epoch:
                new_sem = sem - (1 if (is_second and step_wait == 0 and sem > 0) else 0)
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        0,
                        new_sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "STEP_ABANDONED",
                        executed_stale,
                    )
                )
            elif resp_seq != step_resp_seq:
                # Immediate fast-path retry; liveness is already guaranteed by POLL_CHECK2.
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "POLL_CHECK2" if is_second else "POLL_CHECK",
                        executed_stale,
                    )
                )
            elif not is_second:
                # Pre-arm sem drain then arm step_wait_ = 1
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        1,
                        0,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "POLL_CHECK2",
                        executed_stale,
                    )
                )
            else:
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "WAIT_SEM",
                        executed_stale,
                    )
                )
        elif step_pc in ("ACQ_CLAIMED1", "ACQ_CLAIMED2"):
            is_second = step_pc == "ACQ_CLAIMED2"
            if not bad_skip_post_acq_epoch_check and cur_epoch != epoch:
                new_sem = sem - (1 if (is_second and step_wait == 0 and sem > 0) else 0)
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        0,
                        new_sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "STEP_ABANDONED",
                        executed_stale,
                    )
                )
            else:
                stale_exec = cur_epoch != epoch
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        step_wait,
                        sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "STEP_EXECUTE",
                        stale_exec,
                    )
                )
        elif step_pc == "WAIT_SEM":
            if sem > 0:
                new_sem = sem - 1
                if step_wait == 0 and new_sem > 0:
                    new_sem -= 1
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        0,
                        new_sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "POLL_CHECK",
                        executed_stale,
                    )
                )
            elif pending_posts == 0 and step_wait != 0:
                # Simulated finite timeout: DisarmWait and re-enter PollAcquireRespSlot
                push(
                    (
                        epoch,
                        cur_epoch,
                        resp_free,
                        resp_seq,
                        step_resp_seq,
                        0,
                        sem,
                        pending_posts,
                        owner_pc,
                        isr_pc,
                        "POLL_CHECK",
                        executed_stale,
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
    s3_true = explore_async_backpressure(consume_wake=True)
    print(f"PASS async_backpressure(consume_wake=True): {s3_true} reachable states")
    s3_false = explore_async_backpressure(consume_wake=False)
    print(f"PASS async_backpressure(consume_wake=False): {s3_false} reachable states")
    s4 = explore_step_phase2_unbind()
    print(f"PASS step_phase2_unbind: {s4} reachable states")

    expect_counterexample(
        "neg_missing_seq_cst_fence",
        lambda: explore_dekker_wakeup(consume_wake=False, bad_no_fence=True),
    )
    expect_counterexample(
        "neg_missing_disarm_drain",
        lambda: explore_dekker_wakeup(consume_wake=False, bad_no_drain=True),
    )
    expect_counterexample(
        "neg_missing_prearm_drain_split_notify",
        lambda: explore_dekker_wakeup(consume_wake=False, bad_no_prearm_drain=True),
    )
    expect_counterexample(
        "neg_spin_on_queued_cmd_consume_true",
        lambda: explore_async_backpressure(consume_wake=True, bad_spin_on_cmd=True),
    )
    expect_counterexample(
        "neg_spin_on_queued_cmd_consume_false",
        lambda: explore_async_backpressure(consume_wake=False, bad_spin_on_cmd=True),
    )
    expect_counterexample(
        "neg_omit_resp_seq_recheck_consume_true",
        lambda: explore_async_backpressure(consume_wake=True, bad_no_seq_recheck=True),
    )
    expect_counterexample(
        "neg_omit_resp_seq_recheck_consume_false",
        lambda: explore_async_backpressure(consume_wake=False, bad_no_seq_recheck=True),
    )
    expect_counterexample(
        "neg_clear_async_waiting_while_staged",
        lambda: explore_async_backpressure(
            consume_wake=True, bad_clear_waiting_on_wait=True
        ),
    )
    expect_counterexample(
        "neg_consume_true_no_seq_advance_double_poll",
        lambda: explore_async_backpressure(consume_wake=True, bad_no_seq_advance=True),
    )
    expect_counterexample(
        "neg_consume_false_consumes_seq",
        lambda: explore_async_backpressure(
            consume_wake=False, bad_consume_false_advances_seq=True
        ),
    )
    expect_counterexample(
        "neg_clear_before_seq_check_empty_queue_consume_true",
        lambda: explore_async_backpressure(
            consume_wake=True, bad_clear_before_seq_check=True
        ),
    )
    expect_counterexample(
        "neg_clear_before_seq_check_empty_queue_consume_false",
        lambda: explore_async_backpressure(
            consume_wake=False, bad_clear_before_seq_check=True
        ),
    )
    expect_counterexample(
        "neg_consume_false_clears_on_drain",
        lambda: explore_async_backpressure(
            consume_wake=False, bad_consume_false_clears_on_drain=True
        ),
    )
    expect_counterexample(
        "neg_skip_post_acq_epoch_check",
        lambda: explore_step_phase2_unbind(bad_skip_post_acq_epoch_check=True),
    )
    print("ALL dap_wake_model CHECKS PASSED (5 models, 14 negative controls)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
