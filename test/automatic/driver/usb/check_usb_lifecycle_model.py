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


def check_device_core_model(
    check_time_gate: bool = True,
    latch_fault: bool = True,
    defer_sets_elapsed_early: bool = False,
    consume_stop_once: bool = True,
    fault_serves_software: bool = True,
    drop_delayed_stop_publish: bool = False,
):
    # State tuple:
    # (state, enable_req, running_req, inited, stop_pending,
    #  evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service,
    #  stop_unpub_count, stop_budget,
    #  timer_counting, timer_elapsed, defer_queued,
    #  attached, fault_ever, violation)
    #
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
        False,
        True,
        False,
        False,
        False,
        None,
    )
    seen = {init}
    q = deque([init])
    reached_states = {STOPPED}
    reached_defer_retry = False
    reached_init_before_start_expiry = False

    def push(nxt):
        if nxt not in seen:
            seen.add(nxt)
            q.append(nxt)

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
            timer_counting,
            timer_elapsed,
            defer_queued,
            attached,
            fault_ever,
            violation,
        ) = st
        reached_states.add(state)

        if violation is not None:
            raise AssertionError(f"{violation} in {st}")
        if fault_ever and (attached or state != FAULT or inited):
            raise AssertionError(f"FAULT resurrection violated in {st}")
        if (
            state == STOPPED
            and not evt_enable
            and not evt_lifecycle
            and not evt_stops_ended
            and not evt_stop_failed
            and not evt_service
            and stop_unpub == 0
            and not defer_queued
            and attached
        ):
            raise AssertionError(f"attached while STOPPED in {st}")
        if (
            state == RUNNING
            and running_req == INTENT_STOP_PENDING
            and stop_unpub == 0
            and not evt_lifecycle
            and not evt_stops_ended
            and not evt_stop_failed
        ):
            raise AssertionError(f"lost Stop publish in quiescent RUNNING state {st}")

        def arm_timer(tc, te, dq):
            can_arm = (
                te and not tc
                if defer_sets_elapsed_early
                else te and not tc and not dq
            )
            if can_arm:
                return True, False, dq if defer_sets_elapsed_early else False
            return tc, te, dq

        # T1: External Init() / Deinit()
        push((state, 1, running_req, inited, stop_pending, True, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))
        push((state, 0, running_req, inited, stop_pending, True, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2: External Start() (overwrites INTENT_STOP_PENDING, cancelling unconsumed Stop)
        push((state, enable_req, INTENT_RUNNING, inited, stop_pending, evt_enable, True, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, 0, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2a: External Stop() atomic intent write -> publish (full step)
        push((state, enable_req, INTENT_STOP_PENDING, inited, stop_pending, evt_enable, True, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, 1, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2b: External Stop() preempted between writing INTENT_STOP_PENDING and publishing LIFECYCLE_EVENT
        if stop_unpub < 2:
            push((state, enable_req, INTENT_STOP_PENDING, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub + 1, 1, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2c: Delayed Stop() resumes and publishes LIFECYCLE_EVENT (does NOT touch running_req)
        if stop_unpub > 0:
            pub_lc = evt_lifecycle if drop_delayed_stop_publish else True
            push((state, enable_req, running_req, inited, stop_pending, evt_enable, pub_lc, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub - 1, stop_budget, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T2d: Software class RequestService()
        push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, True, stop_unpub, stop_budget, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T3: Endpoint stop becomes pending while RUNNING, or ends while STOPPING
        if state == RUNNING and inited and not stop_pending:
            push((state, enable_req, running_req, inited, True, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))
        if stop_pending:
            push((state, enable_req, running_req, inited, False, evt_enable, evt_lifecycle, True, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T4: STOP_FAILED_EVENT (including stale delivery in STOPPED/FAULT)
        push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, True, evt_service, stop_unpub, stop_budget, timer_counting, timer_elapsed, defer_queued, attached, fault_ever, None))

        # T5: DetachTimer tick expiry (non-defer AND ESP defer queue-full retry)
        if timer_counting:
            if not defer_sets_elapsed_early:
                push((state, enable_req, running_req, inited, stop_pending, evt_enable, True, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, False, True, False, attached, fault_ever, None))
                push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, False, False, True, attached, fault_ever, None))
            else:
                push((state, enable_req, running_req, inited, stop_pending, evt_enable, evt_lifecycle, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, False, True, True, attached, fault_ever, None))
                reached_defer_retry = True

        # T6: Deferred task executes CompleteDeferred()
        if defer_queued:
            reached_defer_retry = True
            if defer_sets_elapsed_early and timer_counting:
                raise AssertionError(f"ESP defer retry ABA overlapped new Arm() in {st}")
            push((state, enable_req, running_req, inited, stop_pending, evt_enable, True, evt_stops_ended, evt_stop_failed, evt_service, stop_unpub, stop_budget, timer_counting, True, False, attached, fault_ever, None))

        # T7: Single owner pass HandleDeviceEvents()
        if evt_enable or evt_lifecycle or evt_stops_ended or evt_stop_failed or evt_service or state == STOPPING:
            if state == STOPPED and inited and running_req == INTENT_STOPPED and evt_lifecycle and not evt_stop_failed:
                reached_init_before_start_expiry = True

            if state == FAULT and latch_fault:
                svc_delivered = evt_service and fault_serves_software
                next_sv = False if svc_delivered else evt_service
                bad = "FAULT swallowed software SERVICE_EVENT" if (evt_service and not svc_delivered) else None
                push((FAULT, enable_req, running_req, False, False, False, False, False, False, next_sv, stop_unpub, stop_budget, timer_counting, timer_elapsed, defer_queued, False, fault_ever, bad))
                continue

            cur_state = state
            cur_inited = inited
            cur_attached = attached
            cur_t_cnt = timer_counting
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
                            push((FAULT, enable_req, r2, False, False, False, False, False, False, next_sv, stop_unpub, b2, tc2, te2, dq2, False, f2, bad))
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
                                push((FAULT, enable_req, r3, False, False, False, False, False, False, next_sv, stop_unpub, b3, tc3, te3, dq3, False, f3, bad))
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
                    push((s3, enable_req, r3, i3, sp3, False, False, False, False, False, stop_unpub, b3, tc3, te3, dq3, a3, f3, bad))

    if check_time_gate and latch_fault and not defer_sets_elapsed_early and consume_stop_once and fault_serves_software:
        if not {STOPPED, RUNNING, STOPPING, FAULT}.issubset(reached_states):
            raise AssertionError(f"missing lifecycle states: {reached_states}")
        if not reached_defer_retry:
            raise AssertionError("positive model never reached ESP defer retry")
        if not reached_init_before_start_expiry:
            raise AssertionError("positive model never reached Init-before-Start timer expiry")
    return len(seen)


# ---------------------------------------------------------------------------
# Model 2: FSDev hw_held_ (dedicated mask-then-check + shared IRQ + ReleaseEp0Status)
# ---------------------------------------------------------------------------

def check_fsdev_held_model(
    mask_before_check: bool = True,
    recheck_held_before_release: bool = True,
):
    results = {}
    for shared in (False, True):
        init = (True, shared, not shared, False, False, False, False, 0, False, False, False)
        seen = {init}
        q = deque([init])
        reached_held_wake = False
        reached_post_owner_skip = False

        def push(nxt):
            if nxt not in seen:
                seen.add(nxt)
                q.append(nxt)

        while q:
            st = q.popleft()
            hw_held, sh, masked, pended, sw_pend, want_run, can_attach, pc, mmio_bad, lost_bad, sh_mask_bad = st

            if mmio_bad:
                raise AssertionError(f"unclocked MMIO in {st}")
            if sh_mask_bad:
                raise AssertionError(f"shared IRQ masked NVIC in {st}")
            if lost_bad:
                raise AssertionError(f"lost wakeup in {st}")

            if want_run and can_attach and hw_held and pc == 0 and (masked or not pended):
                if sw_pend or not pended:
                    raise AssertionError(f"lost wakeup in quiescent state {st}")

            if not (want_run and can_attach):
                new_sw = True
                new_pend = True
                new_masked = masked if sh else (False if hw_held else masked)
                push((hw_held, sh, new_masked, new_pend, new_sw, True, True, pc, False, False, False))
                push((hw_held, sh, new_masked, new_pend, new_sw, True, False, pc, False, False, False))
                if hw_held and not can_attach:
                    push((hw_held, sh, new_masked, new_pend, new_sw, want_run, True, pc, False, False, False))

            if pc == 0 and (not masked or not hw_held):
                if hw_held:
                    if sh:
                        if sw_pend:
                            if want_run and can_attach:
                                reached_held_wake = True
                                push((False, True, False, False, False, True, True, 0, False, False, False))
                            else:
                                push((True, True, False, False, False, want_run, can_attach, 0, False, False, False))
                        else:
                            push((True, True, False, False, False, want_run, can_attach, 0, False, False, False))
                    else:
                        push((True, False, masked, False, sw_pend, want_run, can_attach, 1, False, False, False))
                else:
                    push((True, sh, not sh, False, False, False, False, 3, False, False, False))
                    push((False, sh, False, False, False, want_run, can_attach, 3, False, False, False))

            if pc == 1:
                if mask_before_check:
                    push((hw_held, False, True, pended, sw_pend, want_run, can_attach, 2, False, False, False))
                else:
                    if sw_pend:
                        if want_run and can_attach:
                            push((False, False, False, False, False, True, True, 0, False, False, False))
                        else:
                            push((True, False, masked, pended, False, want_run, can_attach, 0, False, False, False))
                    else:
                        push((hw_held, False, masked, pended, sw_pend, want_run, can_attach, 2, False, False, False))

            if pc == 2:
                if mask_before_check:
                    if sw_pend:
                        if want_run and can_attach:
                            reached_held_wake = True
                            push((False, False, False, False, False, True, True, 0, False, False, False))
                        else:
                            push((True, False, True, pended, False, want_run, can_attach, 0, False, False, False))
                    else:
                        push((True, False, True, pended, False, want_run, can_attach, 0, False, False, False))
                else:
                    push((hw_held, False, True, pended, sw_pend, want_run, can_attach, 0, False, False, False))

            if pc == 3:
                if hw_held:
                    if recheck_held_before_release:
                        reached_post_owner_skip = True
                        push((hw_held, sh, masked, pended, sw_pend, want_run, can_attach, 0, False, False, False))
                    else:
                        push((hw_held, sh, masked, pended, sw_pend, want_run, can_attach, 0, True, False, False))
                else:
                    push((hw_held, sh, masked, pended, sw_pend, want_run, can_attach, 0, False, False, False))

        if mask_before_check and recheck_held_before_release:
            if not reached_held_wake or not reached_post_owner_skip:
                raise AssertionError(
                    f"FSDev positive model (shared={shared}) missed wake={reached_held_wake} skip={reached_post_owner_skip}"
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


if __name__ == "__main__":
    main()
