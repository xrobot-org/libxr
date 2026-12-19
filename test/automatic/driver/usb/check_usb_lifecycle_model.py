#!/usr/bin/env python3
"""Bounded exhaustive model checks for DeviceCore::stop_busy_ and FSDevDevice::disp_state_."""

from collections import deque

# ---------------------------------------------------------------------------
# Model 1: DeviceCore::stop_busy_ x owner / Start / Stop / ResetRecovery
# ---------------------------------------------------------------------------

STOP_IDLE = 0
START_ACTIVE = 1
START_STOP_PENDING = 2
START_FAIL_PENDING = 3
START_STOP_FAIL_PENDING = 4
STOP_QUEUED = 5
STOP_ACTIVE = 6
STOP_ACTIVE_STOP = 7
STOP_RESTART = 8


def check_stop_busy_model(
    settle_to_stop_active: bool = False,
    unmask_in_owner: bool = False,
):
    # State tuple:
    # (stop_state, intent_stopped, last_intent_stopped, detach_pending,
    #  stop_evt, reset_evt, in_start_ctrl, start_owner_ctx, in_stop_ctrl,
    #  stop_ctrl_attached, ctrl_attached, start_count_since_finish_detach,
    #  owner_unmasked_violation)
    init = (STOP_IDLE, 0, 0, False, False, False, False, False, False, False, True, 0, False)
    seen = {init}
    q = deque([init])
    reached_states = {STOP_IDLE}
    reached_reset_evt = False
    reached_in_stop = False

    while q:
        st = q.popleft()
        (
            busy,
            intent,
            last_intent,
            detach_pend,
            stop_evt,
            reset_evt,
            in_start,
            start_in_owner,
            in_stop,
            stop_res_attached,
            attached,
            start_cnt,
            unmask_bad,
        ) = st
        reached_states.add(busy)
        if reset_evt:
            reached_reset_evt = True
        if in_stop:
            reached_in_stop = True

        # Safety invariants at every reachable state
        if in_start and in_stop:
            raise AssertionError(f"stop_busy overlap: StartController and Stop/Reset active in {st}")
        if start_cnt > 1:
            raise AssertionError(f"double StartController in STOP_RESTART settlement: {st}")
        if unmask_bad:
            raise AssertionError(f"owner unmasked interrupt prematurely in StartController: {st}")

        # Quiescent invariant
        if (
            busy == STOP_IDLE
            and not detach_pend
            and not stop_evt
            and not reset_evt
            and not in_start
            and not in_stop
        ):
            expected_attached = last_intent == 0
            if attached != expected_attached:
                raise AssertionError(
                    f"quiescent state mismatch: attached={attached}, last_intent={last_intent}, st={st}"
                )

        def push(nxt):
            if nxt not in seen:
                seen.add(nxt)
                q.append(nxt)

        # T1: Start() call
        if busy in (STOP_IDLE, STOP_QUEUED) and not in_start and not in_stop:
            push((START_ACTIVE, 0, 0, detach_pend, stop_evt, reset_evt, True, False, False, False, attached, start_cnt, False))
        elif busy in (START_STOP_PENDING, START_STOP_FAIL_PENDING):
            nxt_b = START_ACTIVE if busy == START_STOP_PENDING else START_FAIL_PENDING
            push((nxt_b, 0, 0, detach_pend, stop_evt, reset_evt, in_start, start_in_owner, in_stop, stop_res_attached, attached, start_cnt, unmask_bad))
        elif busy in (STOP_ACTIVE, STOP_ACTIVE_STOP):
            push((STOP_RESTART, 0, 0, detach_pend, stop_evt, reset_evt, in_start, start_in_owner, in_stop, stop_res_attached, attached, start_cnt, unmask_bad))

        # T2: StartController body finishes -> FinishStartBusy (or buggy SettleStopBusy loop)
        if in_start:
            bad_unmask = unmask_in_owner and start_in_owner
            if start_in_owner and settle_to_stop_active:
                if busy == STOP_ACTIVE:
                    push((STOP_IDLE, intent, last_intent, detach_pend, stop_evt, reset_evt, False, False, False, False, True, start_cnt, bad_unmask))
                elif busy == STOP_RESTART:
                    push((STOP_ACTIVE, intent, last_intent, detach_pend, stop_evt, reset_evt, True, True, False, False, True, start_cnt + 1, bad_unmask))
            elif busy == START_ACTIVE:
                push((STOP_IDLE, intent, last_intent, detach_pend, stop_evt, reset_evt, False, False, False, False, True, start_cnt, bad_unmask))
            elif busy == START_STOP_PENDING:
                push((STOP_QUEUED, 1, last_intent, detach_pend, True, reset_evt, False, False, False, False, True, start_cnt, bad_unmask))
            elif busy == START_FAIL_PENDING:
                push((STOP_IDLE, intent, last_intent, detach_pend, stop_evt, True, False, False, False, False, True, start_cnt, bad_unmask))
            elif busy == START_STOP_FAIL_PENDING:
                push((STOP_QUEUED, 1, last_intent, detach_pend, True, True, False, False, False, False, True, start_cnt, bad_unmask))

        # T3: Stop() call
        if busy == STOP_IDLE and not in_stop:
            push((STOP_QUEUED, 1, 1, detach_pend, True, reset_evt, in_start, start_in_owner, False, False, attached, start_cnt, unmask_bad))
        elif busy in (START_ACTIVE, START_FAIL_PENDING):
            nxt_b = START_STOP_PENDING if busy == START_ACTIVE else START_STOP_FAIL_PENDING
            push((nxt_b, 1, 1, detach_pend, stop_evt, reset_evt, in_start, start_in_owner, in_stop, stop_res_attached, attached, start_cnt, unmask_bad))
        elif busy in (STOP_ACTIVE, STOP_RESTART):
            push((STOP_ACTIVE_STOP, 1, 1, detach_pend, stop_evt, reset_evt, in_start, start_in_owner, in_stop, stop_res_attached, attached, start_cnt, unmask_bad))

        # T4: STOP_FAILED_EVENT (allowed during in_start before FinishStartBusy)
        if not in_stop:
            if busy == START_ACTIVE:
                push((START_FAIL_PENDING, intent, last_intent, detach_pend, stop_evt, reset_evt, in_start, start_in_owner, False, False, attached, start_cnt, unmask_bad))
            elif busy == START_STOP_PENDING:
                push((START_STOP_FAIL_PENDING, intent, last_intent, detach_pend, stop_evt, reset_evt, in_start, start_in_owner, False, False, attached, start_cnt, unmask_bad))
            elif not in_start and reset_evt and busy in (STOP_IDLE, STOP_QUEUED):
                want_detach = (busy == STOP_QUEUED) or (intent != 0)
                if detach_pend or want_detach:
                    push((STOP_ACTIVE, intent, last_intent, True, stop_evt, False, False, False, True, False, False, 0, unmask_bad))
                else:
                    push((STOP_ACTIVE, intent, last_intent, False, stop_evt, False, False, False, True, True, True, 0, unmask_bad))

        # T5: Owner handles STOP_EVENT -> FinishDetach begins StopController (in_stop=True)
        if stop_evt and busy in (STOP_QUEUED, STOP_ACTIVE_STOP) and not detach_pend and not in_start and not in_stop:
            push((STOP_ACTIVE, intent, last_intent, True, False, reset_evt, False, False, True, False, False, 0, unmask_bad))

        # T6: StopController / ResetController body finishes -> SettleStopBusy
        if in_stop:
            if busy == STOP_ACTIVE:
                push((STOP_IDLE, intent, last_intent, False, stop_evt, reset_evt, False, False, False, False, stop_res_attached, 0, unmask_bad))
            elif busy == STOP_ACTIVE_STOP:
                push((STOP_QUEUED, 1, last_intent, False, True, reset_evt, False, False, False, False, stop_res_attached, 0, unmask_bad))
            elif busy == STOP_RESTART:
                if settle_to_stop_active:
                    push((STOP_ACTIVE, intent, last_intent, False, stop_evt, reset_evt, True, True, False, False, stop_res_attached, start_cnt + 1, unmask_bad))
                else:
                    push((START_ACTIVE, intent, last_intent, False, stop_evt, reset_evt, True, True, False, False, stop_res_attached, start_cnt + 1, unmask_bad))

    # Reachability assertions on positive model (every key state/flag must be exercised)
    if not settle_to_stop_active and not unmask_in_owner:
        for req in (
            START_FAIL_PENDING,
            START_STOP_FAIL_PENDING,
            STOP_RESTART,
        ):
            if req not in reached_states:
                raise AssertionError(f"stop_busy_ positive model failed to reach state {req}")
        if not reached_reset_evt or not reached_in_stop:
            raise AssertionError("stop_busy_ positive model failed to reach reset_evt / in_stop")

    return len(seen)


# ---------------------------------------------------------------------------
# Model 2: FSDevDevice::disp_state_ x DetachTimer x pre-owner/post-owner LP
# ---------------------------------------------------------------------------

TIMER_ATTACHED = 0
TIMER_DETACHING = 1
TIMER_DETACHING_WANTED = 2
TIMER_DETACHED = 3
TIMER_ATTACH_DUE = 4
TIMER_ATTACHING = 5


def check_fsdev_disp_model(
    shared_irq: bool,
    hold_detached: bool,
    drop_service_missed: bool = False,
    init_before_lp_drain: bool = False,
    unmasked_attach_when_not_held: bool = False,
    drop_attached_guard: bool = False,
    on_halted_before_hold: bool = False,
    skip_post_want_attached_check: bool = False,
    unguarded_release_ep0: bool = False,
    allow_nested_pre_owner: bool = False,
    skip_mask_on_pre_owner: bool = False,
    thread_attach_shared_irq: bool = False,
    owner_start_bypass_mask: bool = False,
):
    # State tuple:
    # (timer, active_lp, release_ep0, hold_pending, holding, hold_done, detach_held,
    #  attach_wanted, service_missed, masked, defer_masked, pended, pending_service,
    #  lp_dirty, attached, reg_dirty, start_stage)
    init = (TIMER_ATTACHED, 0, 0, False, False, True, False, False, False, False, False, False, False, False, True, False, 0)
    seen = {init}
    q = deque([init])
    reached_holding = False
    reached_rel_ep0 = False
    reached_pre_owner_skip = False
    reached_timers = {TIMER_ATTACHED}

    while q:
        st = q.popleft()
        (
            timer,
            lp,
            rel_ep0,
            hp,
            holding,
            hold_done,
            held,
            att_w,
            srv_missed,
            masked,
            def_masked,
            pended,
            pending_srv,
            lp_dirty,
            attached,
            reg_dirty,
            start_stage,
        ) = st
        if holding:
            reached_holding = True
        if rel_ep0 > 0:
            reached_rel_ep0 = True
        if lp == 1 and srv_missed and def_masked and not hp and not held and not holding:
            reached_pre_owner_skip = True
        reached_timers.add(timer)

        # Effective active counter visible in disp_state_
        disp_active = lp + (0 if unguarded_release_ep0 else rel_ep0)

        if lp > 1:
            raise AssertionError(f"concurrent pre-owner Dispatch reentrancy (R13 P1-2): {st}")
        if shared_irq and masked and lp == 0 and not hp and not holding:
            raise AssertionError(f"shared IRQ line masked: {st}")
        if attached and reg_dirty:
            raise AssertionError(f"stale LP pre-owner state survived into attached state: {st}")
        if hold_detached and not hold_done and (hp or holding) and timer != TIMER_ATTACHED:
            raise AssertionError(f"DETACH_MS started before HoldDetached() finished (P1-2): {st}")
        if rel_ep0 > 0 and held:
            raise AssertionError(f"ReleaseEp0Status() accessed unclocked hardware while held (R12 P1-1): {st}")

        # Deadlock / lost wakeup invariant: if nothing active/counting/attaching and pending_srv=True
        if (
            pending_srv
            and not pended
            and not masked
            and lp == 0
            and rel_ep0 == 0
            and not hp
            and not holding
            and not held
            and start_stage == 0
            and timer in (TIMER_ATTACHED, TIMER_DETACHED)
        ):
            raise AssertionError(f"lost pending_service wakeup in quiescent state: {st}")

        def push(nxt):
            if nxt not in seen:
                seen.add(nxt)
                q.append(nxt)

        # T1: LP pre-owner entry (Dispatch)
        if lp == 0:
            if held:
                if timer == TIMER_ATTACH_DUE:
                    # Enter owner: BeginAttach -> TIMER_ATTACHING
                    push((TIMER_ATTACHING, 0, rel_ep0, False, False, True, True, False, False, False, False, False, pending_srv, False, False, False, start_stage))
                elif not shared_irq:
                    new_missed = False if drop_service_missed else True
                    push((timer, 0, rel_ep0, hp, holding, hold_done, True, att_w, new_missed, True, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
                else:
                    new_missed = False if drop_service_missed else True
                    push((timer, 0, rel_ep0, hp, holding, hold_done, True, att_w, new_missed, False, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
            elif holding or hp:
                new_missed = False if drop_service_missed else True
                new_att_w = att_w or (timer == TIMER_ATTACH_DUE)
                push((timer, 0, rel_ep0, hp, holding, hold_done, held, new_att_w, new_missed, True, True, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
            elif timer == TIMER_ATTACH_DUE:
                push((TIMER_ATTACHING, 0, rel_ep0, False, False, True, False, False, False, False, False, False, pending_srv, False, False, False, start_stage))
            elif timer != TIMER_ATTACHING:
                # Normal pre-owner entry
                push((timer, 1, rel_ep0, False, False, hold_done, False, False, srv_missed, masked, def_masked, pended, pending_srv, True, attached, reg_dirty, start_stage))
        elif lp == 1 and not held and not hp and not holding and timer != TIMER_ATTACHING:
            if allow_nested_pre_owner:
                push((timer, 2, rel_ep0, False, False, hold_done, False, False, srv_missed, masked, def_masked, pended, pending_srv, True, attached, reg_dirty, start_stage))
            elif skip_mask_on_pre_owner and not masked:
                raise AssertionError(f"HP IRQ livelock / LP starvation while DISP_PRE_OWNER is active (R14 P1-1): {st}")
            else:
                # Nested / higher-priority Dispatch sees DISP_PRE_OWNER: masks NVIC first, records
                # DISP_SERVICE_MISSED | DISP_DEFER_MASKED, and yields to let LP advance.
                new_missed = False if drop_service_missed else True
                push((timer, 1, rel_ep0, False, False, hold_done, False, False, new_missed, True, True, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))

        # T2: LP completes pre-owner & enters TryCompleteHold or OnControllerInterrupt
        if lp == 1:
            if hp:
                if rel_ep0 > 0 and not unguarded_release_ep0:
                    # rel_ep0 still holds disp_active=1 -> HP remains pending until rel_ep0 exits
                    push((timer, 0, rel_ep0, True, False, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, False, False, init_before_lp_drain, start_stage))
                else:
                    surviving_dirty = init_before_lp_drain
                    push((timer, 0, rel_ep0, False, True, False, False, att_w, srv_missed, masked, def_masked, pended, pending_srv, False, False, surviving_dirty, start_stage))
            else:
                push((timer, 0, rel_ep0, False, False, hold_done, False, False, False, False, False, False, False, False, attached, False, start_stage))
                if rel_ep0 == 0 and attached:
                    push((timer, 0, 1, False, False, hold_done, False, False, False, False, False, False, False, False, attached, False, start_stage))

        # T2_rel: Post-owner ReleaseEp0Status() exits
        if rel_ep0 == 1:
            if hp and not unguarded_release_ep0 and lp == 0:
                push((timer, 0, 0, False, True, False, False, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, False, reg_dirty, start_stage))
            else:
                push((timer, lp, 0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))

        # T2b: Finish TryCompleteHold (holding=True) -> HoldDetached -> OnHalted -> exit CAS
        if holding:
            if not hold_done:
                if on_halted_before_hold:
                    push((timer, lp, rel_ep0, False, True, True, False, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
                else:
                    next_t = TIMER_DETACHING_WANTED if att_w else TIMER_DETACHING
                    push((next_t, lp, rel_ep0, False, True, True, False, False, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
            else:
                unmask_exit = def_masked and ((not hold_detached) or shared_irq)
                if att_w:
                    next_t = TIMER_DETACHING_WANTED if timer == TIMER_DETACHING else (TIMER_ATTACH_DUE if timer in (TIMER_DETACHED, TIMER_ATTACH_DUE) else timer)
                    pend_w = pended or (next_t == TIMER_ATTACH_DUE)
                    exit_masked = False if unmask_exit else masked
                    if pend_w and hold_detached and not shared_irq:
                        exit_masked = False
                    push((next_t, lp, rel_ep0, False, False, True, hold_detached, False, srv_missed if hold_detached else False, exit_masked, False, pend_w, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
                else:
                    pend_w = pended or (timer == TIMER_ATTACH_DUE) or ((not hold_detached) and srv_missed)
                    exit_masked = False if unmask_exit else masked
                    if (timer == TIMER_ATTACH_DUE) and hold_detached and not shared_irq:
                        exit_masked = False
                    push((timer, lp, rel_ep0, False, False, True, hold_detached, False, srv_missed if hold_detached else False, exit_masked, False, pend_w, pending_srv, lp_dirty, attached, reg_dirty, start_stage))

        # T2c: Owner finishes AttachAgain(true) + EndAttach from TIMER_ATTACHING
        if timer == TIMER_ATTACHING:
            push((TIMER_ATTACHED, 0, rel_ep0, False, False, True, False, False, False, False, False, False, False, False, True, False, start_stage))
            if rel_ep0 == 0:
                push((TIMER_ATTACHED, 0, 1, False, False, True, False, False, False, False, False, False, False, False, True, False, start_stage))

        # T3: Owner executes HaltController (Reset or Stop) while attached & idle
        if not held and not hp and not holding and timer == TIMER_ATTACHED and start_stage == 0:
            for attach_w in (False, True):
                if on_halted_before_hold:
                    next_t = TIMER_DETACHING_WANTED if attach_w else TIMER_DETACHING
                    if disp_active == 0:
                        push((next_t, lp, rel_ep0, False, True, False, False, False, srv_missed, masked, def_masked, pended, pending_srv, False, False, False, 0))
                    else:
                        push((next_t, lp, rel_ep0, True, False, False, False, attach_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, False, init_before_lp_drain, 0))
                else:
                    if disp_active == 0:
                        push((TIMER_ATTACHED, lp, rel_ep0, False, True, False, False, attach_w, srv_missed, masked, def_masked, pended, pending_srv, False, False, False, 0))
                    else:
                        push((TIMER_ATTACHED, lp, rel_ep0, True, False, False, False, attach_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, False, init_before_lp_drain, 0))

        # T4: DetachTimer tick completes DETACHING / DETACHING_WANTED
        if timer == TIMER_DETACHING:
            push((TIMER_DETACHED, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
        elif timer == TIMER_DETACHING_WANTED:
            if held and holding:
                push((TIMER_ATTACH_DUE, lp, rel_ep0, hp, True, hold_done, True, True, srv_missed, masked, def_masked, True, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
            else:
                new_masked = False if held else masked
                push((TIMER_ATTACH_DUE, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, new_masked, def_masked, True, pending_srv, lp_dirty, attached, reg_dirty, start_stage))

        # T5: DeviceService::Request() publishes pending_srv and calls PendInterrupt()
        if not pending_srv:
            if not masked and not held and not hp and not holding and disp_active == 0 and timer in (TIMER_ATTACHED, TIMER_DETACHED):
                pass
            else:
                push((timer, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, True, True, lp_dirty, attached, reg_dirty, start_stage))

        # T6: Pended IRQ fires Dispatch (NVIC clears pended=False on entry!)
        if pended and not masked:
            if timer == TIMER_ATTACH_DUE and not holding and not hp and disp_active == 0:
                push((TIMER_ATTACHING, 0, 0, False, False, True, held, False, False, False, False, False, pending_srv, False, False, False, start_stage))
            elif held and lp == 0:
                new_missed = False if drop_service_missed else True
                new_masked = not shared_irq
                push((timer, 0, rel_ep0, hp, holding, hold_done, True, att_w, new_missed, new_masked, def_masked, False, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
            elif (hp or holding) and disp_active == 0:
                new_missed = False if drop_service_missed else True
                new_att_w = att_w or (timer == TIMER_ATTACH_DUE)
                push((timer, 0, rel_ep0, hp, holding, hold_done, held, new_att_w, new_missed, True, True, False, pending_srv, lp_dirty, attached, reg_dirty, start_stage))
            elif not hp and not holding and disp_active == 0 and timer != TIMER_ATTACHING:
                push((timer, 0, 0, False, False, hold_done, False, False, False, False, False, False, False, False, attached, False, start_stage))
                if rel_ep0 == 0 and attached:
                    push((timer, 0, 1, False, False, hold_done, False, False, False, False, False, False, False, False, attached, False, start_stage))

        # T7: StartController Stage 0 (init check) -> Stage 1 (WantAttach) -> Stage 2 (AttachAgain)
        if start_stage == 0:
            if timer == TIMER_ATTACHED and attached and not held and not hp and not holding:
                if drop_attached_guard and disp_active > 0:
                    raise AssertionError("unprotected CNTR write during attached StartController while LP active")
            elif hp or holding:
                push((timer, lp, rel_ep0, hp, holding, hold_done, held, True, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, 0))
            else:
                push((timer, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, 1))
        elif start_stage == 1:
            if timer == TIMER_DETACHING:
                push((TIMER_DETACHING_WANTED, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, 0))
            elif timer in (TIMER_DETACHING_WANTED, TIMER_ATTACH_DUE, TIMER_ATTACHING):
                push((timer, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, 0))
            else:
                push((TIMER_ATTACHED, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, 2))
        else:
            if attached and not held and not hp and not holding:
                if skip_post_want_attached_check:
                    raise AssertionError("duplicate AttachAgain after preempting attach (P2-1)")
                push((timer, lp, rel_ep0, hp, holding, hold_done, held, att_w, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, 0))
            elif hp or holding:
                push((timer, lp, rel_ep0, hp, holding, hold_done, held, True, srv_missed, masked, def_masked, pended, pending_srv, lp_dirty, attached, reg_dirty, 0))
            elif unmasked_attach_when_not_held and not held and disp_active > 0 and shared_irq:
                raise AssertionError("unmasked shared attach while LP active")
            elif shared_irq and thread_attach_shared_irq:
                if held:
                    raise AssertionError(
                        "shared IRQ thread attach livelock with DISP_DETACH_HELD unmasked"
                    )
                # Models AttachAgain(false) holding DISP_HOLDING while preempted by
                # Dispatch(), leaking DISP_DEFER_MASKED with shared NVIC line masked.
                push((TIMER_ATTACHED, lp, rel_ep0, False, False, hold_done, False, False, False, True, False, pended, pending_srv, False, True, reg_dirty, 0))
            elif shared_irq or disp_active > 0:
                push((TIMER_ATTACH_DUE, lp, rel_ep0, False, False, hold_done, held, False, srv_missed, masked, def_masked, True, pending_srv, lp_dirty, attached, reg_dirty, 0))
            else:
                new_pended = pended or srv_missed
                new_pend_srv = False if (pending_srv and srv_missed) else pending_srv
                new_dirty = False if held else reg_dirty
                push((TIMER_ATTACHED, lp, rel_ep0, False, False, hold_done, False, False, False, False, False, new_pended, new_pend_srv, False, True, new_dirty, 0))

        # T8: SettleStopBusy() calling StartController(in_isr, true) inside
        # device_handler_.Run() (after Serve() already unmasked HARDWARE_EVENT).
        if timer == TIMER_DETACHED and not hp and not holding and start_stage == 0:
            if owner_start_bypass_mask:
                if shared_irq and held and not masked:
                    raise AssertionError(
                        "owner STOP_RESTART attach livelock with DISP_DETACH_HELD unmasked"
                    )
            else:
                push((TIMER_ATTACH_DUE, lp, rel_ep0, False, False, hold_done, held, False, srv_missed, masked, def_masked, True, pending_srv, lp_dirty, attached, reg_dirty, 0))

    clean_run = not (
        drop_service_missed
        or init_before_lp_drain
        or unmasked_attach_when_not_held
        or drop_attached_guard
        or on_halted_before_hold
        or skip_post_want_attached_check
        or unguarded_release_ep0
        or allow_nested_pre_owner
        or skip_mask_on_pre_owner
        or thread_attach_shared_irq
        or owner_start_bypass_mask
    )
    if clean_run:
        if not reached_holding or not reached_rel_ep0 or not reached_pre_owner_skip:
            raise AssertionError("FSDEV positive model never reached holding / ReleaseEp0Status / DISP_PRE_OWNER skip")
        for req_t in (TIMER_DETACHING_WANTED, TIMER_ATTACH_DUE, TIMER_ATTACHING):
            if req_t not in reached_timers:
                raise AssertionError(f"FSDEV positive model never reached timer state {req_t}")

    return len(seen)


if __name__ == "__main__":
    sb_states = check_stop_busy_model()
    print(f"Positive stop_busy_ model: PASS ({sb_states} states)")

    fs_counts = {}
    for s in (False, True):
        for h in (False, True):
            fs_counts[(s, h)] = check_fsdev_disp_model(s, h)
    print(f"Positive fsdev disp_state_ model: PASS {fs_counts}")

    negatives = [
        ("Neg stop_busy_ settle_to_stop_active", lambda: check_stop_busy_model(settle_to_stop_active=True)),
        ("Neg stop_busy_ unmask_in_owner", lambda: check_stop_busy_model(unmask_in_owner=True)),
        ("Neg fsdev drop_service_missed (shared unheld)", lambda: check_fsdev_disp_model(True, False, drop_service_missed=True)),
        ("Neg fsdev drop_service_missed (dedicated)", lambda: check_fsdev_disp_model(False, True, drop_service_missed=True)),
        ("Neg fsdev init_before_lp_drain", lambda: check_fsdev_disp_model(False, False, init_before_lp_drain=True)),
        ("Neg fsdev unmasked_attach_when_not_held", lambda: check_fsdev_disp_model(True, False, unmasked_attach_when_not_held=True)),
        ("Neg fsdev drop_attached_guard", lambda: check_fsdev_disp_model(True, False, drop_attached_guard=True)),
        ("Neg fsdev on_halted_before_hold", lambda: check_fsdev_disp_model(False, True, on_halted_before_hold=True)),
        ("Neg fsdev skip_post_want_attached_check", lambda: check_fsdev_disp_model(False, True, skip_post_want_attached_check=True)),
        ("Neg fsdev unguarded_release_ep0", lambda: check_fsdev_disp_model(True, True, unguarded_release_ep0=True)),
        ("Neg fsdev allow_nested_pre_owner", lambda: check_fsdev_disp_model(True, True, allow_nested_pre_owner=True)),
        ("Neg fsdev skip_mask_on_pre_owner", lambda: check_fsdev_disp_model(False, True, skip_mask_on_pre_owner=True)),
        ("Neg fsdev thread_attach_shared_irq (held)", lambda: check_fsdev_disp_model(True, True, thread_attach_shared_irq=True)),
        ("Neg fsdev thread_attach_shared_irq (unheld)", lambda: check_fsdev_disp_model(True, False, thread_attach_shared_irq=True)),
        ("Neg fsdev owner_start_bypass_mask", lambda: check_fsdev_disp_model(True, True, owner_start_bypass_mask=True)),
    ]
    for name, fn in negatives:
        try:
            fn()
            raise RuntimeError(f"{name} unexpectedly passed!")
        except AssertionError as exc:
            print(f"{name} CAUGHT: {exc}")
