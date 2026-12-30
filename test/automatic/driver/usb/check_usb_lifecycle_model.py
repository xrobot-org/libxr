#!/usr/bin/env python3
"""Bounded exhaustive model checks for the 4-state single-owner USB lifecycle."""

from collections import deque

# ---------------------------------------------------------------------------
# Model 1: 4-state DeviceCore x 3-value running_requested_ x DetachTimer x HaltResult
# ---------------------------------------------------------------------------

STOPPED = 0
RUNNING = 1
STOPPING = 2
FAULT = 3

INTENT_STOPPED = 0
INTENT_RUNNING = 1
INTENT_STOP_PENDING = 2

TIMER_IDLE = 0
TIMER_ARMED = 1
TIMER_RETRY = 2


def check_device_core_single_mode(
    has_defer: bool,
    check_time_gate: bool = True,
    latch_fault: bool = True,
    defer_sets_elapsed_early: bool = False,
    consume_stop_once: bool = True,
    fault_serves_software: bool = True,
    drop_delayed_stop_publish: bool = False,
    drop_stops_ended_publish: bool = False,
    drop_timer_expiry_publish: bool = False,
    drop_deferred_complete: bool = False,
    omit_deferred_complete_transition: bool = False,
    omit_queue_full_retry_branch: bool = False,
    drop_queue_full_retry_restart: bool = False,
    retry_never_enqueues_defer: bool = False,
):
    # State tuple:
    # (state, enable_req, running_req, inited, stop_pending,
    #  evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service,
    #  stop_unpub_count, stop_budget,
    #  timer_mode, timer_elapsed, defer_queued,
    #  attached, fault_ever, violation)
    #
    # timer_mode: TIMER_IDLE (0), TIMER_ARMED (1, initial detach_ms wait), or
    # TIMER_RETRY (2, condition_.Start(DEFER_RETRY_MS, DEFER_RETRY_MS) after defer() == false).
    # stop_budget: independent observer counting unconsumed Stop() calls (capped at 1
    # because coalesced STOPs can trigger at most 1 Halt until a new Stop() runs).
    # stop_unpub_count: pending delayed Publish(LIFECYCLE_EVENT) steps from Stop()
    # preempted between writing INTENT_STOP_PENDING and calling Request().
    init = (
        STOPPED,
        0,
        INTENT_STOPPED,
        False,
        False,
        False,
        False,
        False,
        False,
        False,
        0,
        0,
        TIMER_IDLE,
        True,
        False,
        False,
        False,
        None,
    )
    seen = {init}
    q = deque([init])
    internal_rev = {init: []}
    reached_states = {STOPPED}
    reached_queue_full_retry = False
    reached_defer_After_retry = False
    reached_init_before_start_expiry = False

    def push(nxt, src=None, internal: bool = False):
        if nxt not in seen:
            seen.add(nxt)
            internal_rev[nxt] = []
            q.append(nxt)
        if internal and src is not None:
            internal_rev[nxt].append(src)

    while q:
        st = q.popleft()
        (
            state,
            enable_req,
            running_req,
            inited,
            stop_pending,
            evt_enable,
            evt_lifecycle,
            evt_stops_ended,
            evt_stop_failed,
            evt_service,
            stop_unpub,
            stop_budget,
            timer_mode,
            timer_elapsed,
            defer_queued,
            attached,
            fault_ever,
            violation,
        ) = st
        reached_states.add(state)
        timer_counting = timer_mode != TIMER_IDLE
        if timer_mode == TIMER_RETRY:
            reached_queue_full_retry = True

        if violation is not None:
            raise AssertionError(f"{violation} in {st}")
        if fault_ever and (attached or state != FAULT or inited):
            raise AssertionError(f"FAULT resurrection violated in {st}")
        any_evt = (
            evt_enable
            or evt_lifecycle
            or evt_stops_ended
            or evt_stop_failed
            or evt_service
        )
        if (
            state == STOPPED
            and not any_evt
            and stop_unpub == 0
            and not defer_queued
            and attached
        ):
            raise AssertionError(f"attached while STOPPED in {st}")
        if (
            state == STOPPED
            and not fault_ever
            and running_req == INTENT_RUNNING
            and not any_evt
            and stop_unpub == 0
            and not timer_counting
            and not defer_queued
        ):
            raise AssertionError(f"lost attach wakeup in quiescent STOPPED state {st}")
        if (
            state == STOPPING
            and not stop_pending
            and not any_evt
            and stop_unpub == 0
        ):
            raise AssertionError(f"lost STOPS_ENDED wakeup in quiescent STOPPING state {st}")
        if (
            state == RUNNING
            and running_req == INTENT_STOP_PENDING
            and stop_unpub == 0
            and not evt_lifecycle
            and not evt_stops_ended
            and not evt_stop_failed
        ):
            raise AssertionError(f"lost Stop publish in quiescent RUNNING state {st}")

        def arm_timer(tm, te, dq):
            tc = tm != TIMER_IDLE
            can_arm = (
                te and not tc
                if defer_sets_elapsed_early
                else te and not tc and not dq
            )
            if can_arm:
                return TIMER_ARMED, False, dq if defer_sets_elapsed_early else False
            return tm, te, dq

        # T1: External Init() / Deinit()
        push((state, 1, running_req, inited, stop_pending, True, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))
        push((state, 0, running_req, inited, stop_pending, True, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2: External Start() (overwrites INTENT_STOP_PENDING, cancelling unconsumed Stop)
        push((state, enable_req, INTENT_RUNNING, inited, stop_pending, evt_enable, True, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, 0, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2a: External Stop() atomic intent write -> publish (full step)
        push((state, enable_req, INTENT_STOP_PENDING, inited, stop_pending, evt_enable, True, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, 1, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2b: External Stop() preempted between writing INTENT_STOP_PENDING and publishing LIFECYCLE_EVENT
        if stop_unpub < 2:
            push((state, enable_req, INTENT_STOP_PENDING, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub + 1, 1, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2c: Delayed Stop() resumes and publishes LIFECYCLE_EVENT (does NOT touch running_req)
        if stop_unpub > 0:
            pub_lc = evt_lifecycle if drop_delayed_stop_publish else True
            push((state, enable_req, running_req, inited, stop_pending, evt_enable, pub_lc, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub - 1, stop_budget, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None), src=st, internal=True)

        # T2d: Software class RequestService()
        push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, True, stop_unpub, stop_budget, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T3: Endpoint stop becomes pending while RUNNING, or ends while STOPPING
        if state == RUNNING and inited and not stop_pending:
            push((state, enable_req, running_req, inited, True, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))
        if stop_pending:
            pub_se = evt_stops_ended if drop_stops_ended_publish else True
            push((state, enable_req, running_req, inited, False, evt_enable, evt_lifecycle, pub_se, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None), src=st, internal=True)

        # T4: STOP_FAILED_EVENT (including stale delivery in STOPPED/FAULT)
        push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, True, evt_service, stop_unpub, stop_budget, timer_mode, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T5: DetachTimer tick expiry — separated strictly by construction-time `has_defer`
        # (`defer_ == nullptr` vs `defer_ != nullptr`, e.g. ESP32) so retry states cannot
        # escape liveness via a non-existent non-defer branch.
        if timer_counting:
            if not has_defer:
                pub_te = evt_lifecycle if drop_timer_expiry_publish else True
                push((state, enable_req, running_req, inited, stop_pending, evt_enable, pub_te, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, TIMER_IDLE, True, False, attached, fault_ever, None), src=st, internal=True)
            elif not defer_sets_elapsed_early:
                # Failed defer enqueue: condition_ already stopped on Done() entry and must
                # restart condition_.Start(DEFER_RETRY_MS, DEFER_RETRY_MS) while keeping elapsed == False
                if not omit_queue_full_retry_branch:
                    retry_mode = TIMER_IDLE if drop_queue_full_retry_restart else TIMER_RETRY
                    push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, retry_mode, False, False, attached, fault_ever, None), src=st, internal=True)
                if not (retry_never_enqueues_defer and timer_mode == TIMER_RETRY):
                    if timer_mode == TIMER_RETRY:
                        reached_defer_After_retry = True
                    push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, TIMER_IDLE, False, True, attached, fault_ever, None), src=st, internal=True)
            else:
                push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, TIMER_IDLE, True, True, attached, fault_ever, None), src=st, internal=True)

        # T6: Deferred task executes CompleteDeferred()
        if defer_queued:
            if defer_sets_elapsed_early and timer_counting:
                raise AssertionError(f"ESP defer retry ABA overlapped new Arm() in {st}")
            if not omit_deferred_complete_transition:
                if drop_deferred_complete:
                    push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_mode, timer_elapsed, False, attached, fault_ever, None), src=st, internal=True)
                else:
                    push((state, enable_req, running_req, inited, stop_pending, evt_enable, True, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_mode, True, False, attached, fault_ever, None), src=st, internal=True)

        # T7: Single owner pass HandleDeviceEvents() (invoked only when at least one event bit is pending)
        if any_evt:
            if state == STOPPED and inited and running_req == INTENT_STOPPED and evt_lifecycle and not evt_stop_failed:
                reached_init_before_start_expiry = True

            if state == FAULT and latch_fault:
                svc_delivered = evt_service and fault_serves_software
                next_sv = False if svc_delivered else evt_service
                bad = "FAULT swallowed software SERVICE_EVENT" if (evt_service and not svc_delivered) else None
                push((FAULT, enable_req, running_req, False, False, False, False, False, False, next_sv, stop_unpub, stop_budget, timer_mode, timer_elapsed, defer_queued, False, fault_ever, bad), src=st, internal=True)
                continue

            cur_state = state
            cur_inited = inited
            cur_attached = attached
            cur_t_cnt = timer_mode
            cur_t_el = timer_elapsed
            cur_d_q = defer_queued
            cur_fault = fault_ever
            cur_stop_pend = stop_pending
            cur_run = running_req
            cur_budget = stop_budget
            run_lc = evt_lifecycle or evt_stops_ended or (cur_state == STOPPING)

            halt_outcomes = [True, False] if (evt_stop_failed and (cur_state != STOPPED or cur_inited)) else [None]
            for fail_halt_ok in halt_outcomes:
                s2, i2, a2, tc2, te2, dq2, f2, sp2, rlc2, r2, b2 = (
                    cur_state, cur_inited, cur_attached, cur_t_cnt, cur_t_el, cur_d_q, cur_fault, cur_stop_pend, run_lc, cur_run, cur_budget
                )
                if fail_halt_ok is not None:
                    if fail_halt_ok:
                        tc2, te2, dq2 = arm_timer(tc2, te2, dq2)
                    i2, sp2, a2 = False, False, False
                    if not fail_halt_ok:
                        f2 = True
                        if latch_fault:
                            svc_delivered = evt_service and fault_serves_software
                            next_sv = False if svc_delivered else evt_service
                            bad = "FAULT swallowed software SERVICE_EVENT" if (evt_service and not svc_delivered) else None
                            push((FAULT, enable_req, r2, False, False, False, False, False, False, next_sv, stop_unpub, b2, tc2, te2, dq2, False, f2, bad), src=st, internal=True)
                            continue
                    s2 = STOPPED
                    rlc2 = True

                # AdvanceLifecycle: CAS(INTENT_STOP_PENDING -> INTENT_STOPPED)
                stop_halt_outcomes = [None]
                bad_stop = None
                if rlc2:
                    trigger_stop = False
                    if consume_stop_once:
                        if r2 == INTENT_STOP_PENDING:
                            r2 = INTENT_STOPPED
                            trigger_stop = True
                    else:
                        # Buggy non-consuming check: treats INTENT_STOPPED or INTENT_STOP_PENDING as stop
                        if r2 != INTENT_RUNNING:
                            trigger_stop = True

                    if trigger_stop and (s2 == RUNNING or (s2 == STOPPED and i2)):
                        if b2 == 0 and fail_halt_ok is None:
                            bad_stop = "Stop tore down device without unconsumed Stop() budget"
                        b2 = 0
                        i2 = False
                        s2 = STOPPING
                    if s2 == STOPPING and not sp2:
                        stop_halt_outcomes = [True, False]

                for sh_ok in stop_halt_outcomes:
                    s3, i3, a3, tc3, te3, dq3, f3, sp3, r3, b3 = s2, i2, a2, tc2, te2, dq2, f2, sp2, r2, b2
                    if sh_ok is not None:
                        if sh_ok:
                            tc3, te3, dq3 = arm_timer(tc3, te3, dq3)
                        i3, a3, sp3 = False, False, False
                        if sh_ok:
                            s3 = STOPPED
                        else:
                            f3 = True
                            s3 = FAULT if latch_fault else STOPPED
                            if latch_fault:
                                svc_delivered = evt_service and fault_serves_software
                                next_sv = False if svc_delivered else evt_service
                                bad = "FAULT swallowed software SERVICE_EVENT" if (evt_service and not svc_delivered) else None
                                push((FAULT, enable_req, r3, False, False, False, False, False, False, next_sv, stop_unpub, b3, tc3, te3, dq3, False, f3, bad), src=st, internal=True)
                                continue

                    bad = bad_stop
                    if rlc2 and s3 == STOPPED and r3 == INTENT_RUNNING:
                        can_attach = te3 if check_time_gate else True
                        if can_attach:
                            if not te3:
                                bad = "premature attach before DetachTimer::Elapsed()"
                            s3 = RUNNING
                            a3 = True
                    if evt_enable and s3 != FAULT:
                        if enable_req == 1 and not i3 and s3 != STOPPING:
                            i3 = True
                        elif enable_req == 0 and i3:
                            i3 = False
                    if f3 and a3:
                        bad = "FAULT resurrection: attached after HaltResult::FAULT"
                    if (
                        state == STOPPED
                        and inited
                        and running_req == INTENT_STOPPED
                        and evt_lifecycle
                        and not evt_stop_failed
                        and not evt_enable
                        and not i3
                    ):
                        bad = "LIFECYCLE_EVENT tore down Init-before-Start"
                    push((s3, enable_req, r3, i3, sp3, False, False, False, False, False, stop_unpub, b3, tc3, te3, dq3, a3, f3, bad), src=st, internal=True)

    def check_internal_liveness(label: str, source_pred, target_pred):
        can_reach = {s for s in seen if target_pred(s)}
        rq = deque(can_reach)
        while rq:
            cur = rq.popleft()
            for prev in internal_rev.get(cur, ()):
                if prev not in can_reach:
                    can_reach.add(prev)
                    rq.append(prev)
        for s in seen:
            if source_pred(s) and s not in can_reach:
                raise AssertionError(f"internal liveness [{label}] stranded state {s}")

    # L1: Every queued deferred detach-expiry task must be able to drain via CompleteDeferred().
    check_internal_liveness(
        "defer_queued -> CompleteDeferred()",
        lambda s: s[14] is True,
        lambda s: s[14] is False,
    )
    # L2: Every non-faulted state with INTENT_RUNNING must be able to reach RUNNING+attached (or FAULT)
    # purely via internal progress (timer expiry / retry / CompleteDeferred / HandleDeviceEvents).
    check_internal_liveness(
        "INTENT_RUNNING -> RUNNING+attached|FAULT",
        lambda s: (not s[16]) and s[2] == INTENT_RUNNING,
        lambda s: (s[0] == RUNNING and s[15] is True) or (s[16] is True),
    )
    # L3: Every STOPPING state must be able to converge to STOPPED or FAULT via internal progress.
    check_internal_liveness(
        "STOPPING -> STOPPED|FAULT",
        lambda s: s[0] == STOPPING,
        lambda s: s[0] in (STOPPED, FAULT),
    )

    if has_defer and not defer_sets_elapsed_early:
        if not reached_queue_full_retry or not reached_defer_After_retry:
            raise AssertionError(
                f"model missed ESP defer queue-full retry path "
                f"(retry={reached_queue_full_retry}, defer_after_retry={reached_defer_After_retry})"
            )

    if (
        check_time_gate
        and latch_fault
        and not defer_sets_elapsed_early
        and consume_stop_once
        and fault_serves_software
        and not drop_delayed_stop_publish
        and not drop_stops_ended_publish
        and not drop_timer_expiry_publish
        and not drop_deferred_complete
        and not omit_deferred_complete_transition
        and not omit_queue_full_retry_branch
        and not drop_queue_full_retry_restart
        and not retry_never_enqueues_defer
    ):
        if not {STOPPED, RUNNING, STOPPING, FAULT}.issubset(reached_states):
            raise AssertionError(f"missing lifecycle states: {reached_states}")
        if not reached_init_before_start_expiry:
            raise AssertionError("positive model never reached Init-before-Start timer expiry")
    return len(seen)


def check_device_core_model(**kwargs):
    modes = (True,) if kwargs.get("defer_sets_elapsed_early", False) else (False, True)
    return {
        ("defer" if hd else "direct"): check_device_core_single_mode(hd, **kwargs)
        for hd in modes
    }


# ---------------------------------------------------------------------------
# Model 2: FSDev hw_held_ (HOLD_ENTERING + HOLD_ACTIVE + dedicated/shared IRQ + ReleaseEp0Status)
# ---------------------------------------------------------------------------

HOLD_NONE = 0
HOLD_ACTIVE = 1
HOLD_ENTERING = 2


def check_fsdev_held_model(
    mask_before_check: bool = True,
    recheck_held_before_release: bool = True,
    enter_hold_before_clock_off: bool = True,
    mask_dedicated_on_entering: bool = True,
    recheck_sw_after_hold_active: bool = True,
    restore_unmask_on_hold_false: bool = True,
):
    results = {}
    for shared in (False, True):
        # State tuple:
        # (held_state, sh, masked, pended, sw_pend, want_run, can_attach, pc,
        #  mmio_bad, lost_bad, sh_mask_bad, storm_bad)
        # pc:
        #   0 = idle / between ISRs (or quiescent)
        #   1 = dedicated Dispatch() saw held != 0, about to MaskInterrupt()
        #   2 = dedicated Dispatch() masked line, about to check HasPendingSoftwareWork()
        #   3 = post-OnControllerInterrupt() about to ReleaseEp0Status()
        #   4 = task-owner inside HoldDetached() AFTER clock-off, BEFORE storing HOLD_ACTIVE / 0
        init = (HOLD_ACTIVE, shared, not shared, False, False, False, False, 0, False, False, False, False)
        seen = {init}
        q = deque([init])
        reached_held_wake = False
        reached_post_owner_skip = False
        reached_entering_window = False

        def push(nxt):
            if nxt not in seen:
                seen.add(nxt)
                q.append(nxt)

        while q:
            st = q.popleft()
            (
                held_state,
                sh,
                masked,
                pended,
                sw_pend,
                want_run,
                can_attach,
                pc,
                mmio_bad,
                lost_bad,
                sh_mask_bad,
                storm_bad,
            ) = st
            hw_held = held_state != HOLD_NONE

            if mmio_bad:
                raise AssertionError(f"unclocked MMIO in {st}")
            if sh_mask_bad:
                raise AssertionError(f"shared IRQ masked NVIC in {st}")
            if lost_bad:
                raise AssertionError(f"lost wakeup in {st}")
            if storm_bad:
                raise AssertionError(f"dedicated clock-off IRQ livelock storm during HoldDetached() in {st}")
            if sh and masked:
                raise AssertionError(f"shared IRQ masked NVIC in {st}")
            if held_state == HOLD_NONE and not sh and masked and pc == 0:
                raise AssertionError(f"dedicated IRQ left masked while active/unheld in {st}")

            if held_state == HOLD_ACTIVE and pc == 0 and (masked or not pended):
                if sw_pend or (want_run and can_attach and not pended):
                    raise AssertionError(f"lost wakeup in quiescent state {st}")

            # External software event + PendInterrupt() -> WakeHeldOnPend()
            if not (want_run and can_attach):
                new_sw = True
                new_pend = True
                # WakeHeldOnPend() only unmasks dedicated IRQ when hw_held_ == HOLD_ACTIVE
                new_masked = masked if sh else (False if held_state == HOLD_ACTIVE else masked)
                if pc != 4:
                    push((held_state, sh, new_masked, new_pend, new_sw, True, True, pc, False, False, False, False))
                push((held_state, sh, new_masked, new_pend, new_sw, True, False, pc, False, False, False, False))
                if hw_held and not can_attach and pc != 4:
                    push((held_state, sh, new_masked, new_pend, new_sw, want_run, True, pc, False, False, False, False))

            # pc == 4: Task owner inside HoldDetached() right after gating USB clock (can_attach == False)
            if pc == 4:
                reached_entering_window = True
                if not sh and not masked:
                    # Dedicated line unmasked while clock is off: hardware asserts level-high IRQ!
                    # If Dispatch() also fails to mask on HOLD_ENTERING, ISR re-enters infinitely
                    # and starves task before it can ever store HOLD_ACTIVE!
                    if not mask_dedicated_on_entering:
                        push((held_state, sh, False, pended, sw_pend, want_run, can_attach, 4, False, False, False, True))
                    else:
                        push((held_state, sh, True, False, sw_pend, want_run, can_attach, 4, False, False, False, False))
                if sh:
                    # Shared peer IRQ fires during HoldDetached() clock-off window:
                    # Dispatch() must skip USB MMIO (requires held_state != HOLD_NONE) and
                    # OnSoftwareInterrupt() / owner Drain services pending software work.
                    if held_state == HOLD_NONE:
                        push((held_state, True, False, False, sw_pend, want_run, can_attach, 4, True, False, False, False))
                    else:
                        push((held_state, True, False, False, False, want_run, can_attach, 4, False, False, False, False))
                # HoldDetached() returns true -> exchange(HOLD_ACTIVE, seq_cst) unmasks iff
                # WakeHeldOnPend() CAS-marked HOLD_WAKE_PENDED during HOLD_ENTERING.
                post_mask_true = (
                    False
                    if (not sh and recheck_sw_after_hold_active and sw_pend)
                    else (masked if not sh else False)
                )
                if not sh and not mask_dedicated_on_entering and not post_mask_true:
                    pass
                elif not sh and mask_dedicated_on_entering and not (recheck_sw_after_hold_active and sw_pend):
                    post_mask_true = True
                push((HOLD_ACTIVE, sh, post_mask_true, pended, sw_pend, want_run, can_attach, 0, False, False, False, False))
                # HoldDetached() returns false (clock was not kept off) -> revert hw_held_ to 0 and unmask dedicated line
                post_mask_false = False if (sh or restore_unmask_on_hold_false) else masked
                push((HOLD_NONE, sh, post_mask_false, pended, sw_pend, want_run, can_attach, 0, False, False, False, False))
                continue

            if pc == 0 and (not masked or not hw_held):
                if hw_held:
                    if sh:
                        if sw_pend:
                            if want_run and can_attach:
                                reached_held_wake = True
                                push((HOLD_NONE, True, False, False, False, True, True, 0, False, False, False, False))
                            else:
                                push((held_state, True, False, False, False, want_run, can_attach, 0, False, False, False, False))
                        else:
                            push((held_state, True, False, False, False, want_run, can_attach, 0, False, False, False, False))
                    else:
                        push((held_state, False, masked, False, sw_pend, want_run, can_attach, 1, False, False, False, False))
                else:
                    # 1) Task-owner runtime HaltAndHold() enters HoldDetached() (pc = 4)
                    ent_state = HOLD_ENTERING if enter_hold_before_clock_off else HOLD_NONE
                    ent_mask = (True if mask_dedicated_on_entering else False) if not sh else False
                    push((ent_state, sh, ent_mask, pended, False, False, False, 4, False, False, False, False))
                    # 2) ISR-owner OnControllerInterrupt() -> HaltAndHold() or normal traffic -> ReleaseEp0Status (pc = 3)
                    push((HOLD_ACTIVE, sh, not sh, False, False, False, False, 3, False, False, False, False))
                    push((HOLD_NONE, sh, False, False, False, want_run, can_attach, 3, False, False, False, False))

            if pc == 1:
                if mask_before_check:
                    new_m = True if (held_state == HOLD_ACTIVE or mask_dedicated_on_entering) else masked
                    push((held_state, False, new_m, pended, sw_pend, want_run, can_attach, 2, False, False, False, False))
                else:
                    if sw_pend:
                        if want_run and can_attach:
                            push((HOLD_NONE, False, False, False, False, True, True, 0, False, False, False, False))
                        else:
                            push((held_state, False, masked, pended, False, want_run, can_attach, 0, False, False, False, False))
                    else:
                        push((held_state, False, masked, pended, sw_pend, want_run, can_attach, 2, False, False, False, False))

            if pc == 2:
                if mask_before_check:
                    if sw_pend:
                        if want_run and can_attach:
                            reached_held_wake = True
                            push((HOLD_NONE, False, False, False, False, True, True, 0, False, False, False, False))
                        else:
                            push((held_state, False, masked, pended, False, want_run, can_attach, 0, False, False, False, False))
                    else:
                        push((held_state, False, masked, pended, sw_pend, want_run, can_attach, 0, False, False, False, False))
                else:
                    push((held_state, False, True, pended, sw_pend, want_run, can_attach, 0, False, False, False, False))

            if pc == 3:
                if hw_held:
                    if recheck_held_before_release:
                        reached_post_owner_skip = True
                        push((held_state, sh, masked, pended, sw_pend, want_run, can_attach, 0, False, False, False, False))
                    else:
                        push((held_state, sh, masked, pended, sw_pend, want_run, can_attach, 0, True, False, False, False))
                else:
                    push((held_state, sh, masked, pended, sw_pend, want_run, can_attach, 0, False, False, False, False))

        if (
            mask_before_check
            and recheck_held_before_release
            and enter_hold_before_clock_off
            and mask_dedicated_on_entering
            and recheck_sw_after_hold_active
            and restore_unmask_on_hold_false
        ):
            if not (reached_held_wake and reached_post_owner_skip and reached_entering_window):
                raise AssertionError(
                    f"FSDev positive model (shared={shared}) missed coverage: "
                    f"wake={reached_held_wake}, skip={reached_post_owner_skip}, entering={reached_entering_window}"
                )
        results["shared" if shared else "dedicated"] = len(seen)
    return results


def expect_fail(name, fn):
    try:
        fn()
    except AssertionError as exc:
        print(f"Negative control PASS [{name}]: {exc}")
        return
    raise SystemExit(f"Negative control FAILED to catch bug [{name}]")


def main():
    core_states = check_device_core_model()
    print(f"Positive DeviceCore 4-state model: PASS ({core_states} states)")
    fs_counts = check_fsdev_held_model()
    print(f"Positive FSDev hw_held_ model: PASS {fs_counts}")

    expect_fail(
        "Neg-1 check-then-mask",
        lambda: check_fsdev_held_model(mask_before_check=False),
    )
    expect_fail(
        "Neg-2 missing CanAttach time gate",
        lambda: check_device_core_model(check_time_gate=False),
    )
    expect_fail(
        "Neg-3 missing FAULT latch",
        lambda: check_device_core_model(latch_fault=False),
    )
    expect_fail(
        "Neg-4 missing post-owner hw_held recheck",
        lambda: check_fsdev_held_model(recheck_held_before_release=False),
    )
    expect_fail(
        "Neg-5 ESP defer early elapsed ABA",
        lambda: check_device_core_model(defer_sets_elapsed_early=True),
    )
    expect_fail(
        "Neg-6 non-consuming Stop tears down Init / double-halts",
        lambda: check_device_core_model(consume_stop_once=False),
    )
    expect_fail(
        "Neg-7 FAULT swallows software SERVICE_EVENT",
        lambda: check_device_core_model(fault_serves_software=False),
    )
    expect_fail(
        "Neg-8 delayed Stop loses LIFECYCLE_EVENT publish",
        lambda: check_device_core_model(drop_delayed_stop_publish=True),
    )
    expect_fail(
        "Neg-9 missing STOPS_ENDED_EVENT publish strands STOPPING",
        lambda: check_device_core_model(drop_stops_ended_publish=True),
    )
    expect_fail(
        "Neg-10 missing DetachTimer expiry wakeup strands Start",
        lambda: check_device_core_model(drop_timer_expiry_publish=True),
    )
    expect_fail(
        "Neg-11 missing CompleteDeferred wakeup strands deferred Start",
        lambda: check_device_core_model(drop_deferred_complete=True),
    )
    expect_fail(
        "Neg-12 omitting CompleteDeferred transition strands defer_queued",
        lambda: check_device_core_model(omit_deferred_complete_transition=True),
    )
    expect_fail(
        "Neg-13 omitting ESP defer queue-full retry branch",
        lambda: check_device_core_model(omit_queue_full_retry_branch=True),
    )
    expect_fail(
        "Neg-14 ESP defer queue-full failure without retry restart",
        lambda: check_device_core_model(drop_queue_full_retry_restart=True),
    )
    expect_fail(
        "Neg-15 FSDev runtime HoldDetached clock-off before HOLD_ENTERING",
        lambda: check_fsdev_held_model(enter_hold_before_clock_off=False),
    )
    expect_fail(
        "Neg-16 ESP defer queue-full retry never succeeds in enqueueing defer",
        lambda: check_device_core_model(retry_never_enqueues_defer=True),
    )
    expect_fail(
        "Neg-17 FSDev dedicated IRQ unmasked during HOLD_ENTERING clock-off storm",
        lambda: check_fsdev_held_model(mask_dedicated_on_entering=False),
    )
    expect_fail(
        "Neg-18 FSDev missing HasPendingSoftwareWork recheck after HOLD_ACTIVE",
        lambda: check_fsdev_held_model(recheck_sw_after_hold_active=False),
    )
    expect_fail(
        "Neg-19 FSDev HoldDetached()==false leaves dedicated IRQ masked",
        lambda: check_fsdev_held_model(restore_unmask_on_hold_false=False),
    )


if __name__ == "__main__":
    main()
