#!/usr/bin/env python3
"""
Faithful bounded exhaustive state-space verifier (with genuine single-defect
counterexample negative controls and zero synthetic inline checks) for
LibXR::Bus (src/driver/bus.cpp):

  1) Bus::Wait cancel CAS vs Bus::Service claim CAS + Post (TRANSFER & LOCK)
     - Neg 1: cancel without CAS -> UAF on caller stack BusWait
     - Neg 2: Service forgets Post after claiming TRANSFER -> deadlock in WAIT_FOREVER
     - Neg 3: Service forgets Post after claiming LOCK -> deadlock in WAIT_FOREVER
  2) Dual-caller Bus::Acquire race on the SAME permanent node sharing lock_wait_sem_
     - Proves Bus::Acquire line 44 post-Claim Owns() rollback guard.
     - Neg 4: omit line 44 post-Claim Owns() check -> Caller B consumes Caller A's
       permanent lock_wait_sem_ Post, deadlocking Caller A while holding lock!
  3) Unified 3-device (D0 -> D1 -> D2 -> D0) BusLock lifecycle:
     - Simultaneous active D0 + Callback resubmit + Migrate(D0 -> D1) + Unlock()
       handoff (active_ != nullptr vs pending PERMISSION vs idle) + cursor_ round-robin.
     - Neg 5: Complete() invokes callback BEFORE freeing node.state_ -> callback resubmit hits BUSY.
     - Neg 6: BusLock::Migrate() ignores busy/pending target.state_ != 0 -> overwrites or
       strands D1 pending request / allows premature migration while target queued.
     - Neg 7: BusLock::Unlock() forgets cursor_ = anchor_ on RELEASING->FREE -> post-migration
       round-robin skips D2 and picks D0 instead.
     - Neg 8: BusLock::Unlock() writes anchor/FREE non-atomically without RELEASING deferral
       while active transfer finishes/Service dispatches next unowned request -> unowned node
       runs on bus while locked transfer still running or lock_state clobbered!
"""

from collections import deque
from typing import Callable, Set, Tuple


class InvariantViolation(Exception):
    pass


# ============================================================================
# Model 1: Bus::Wait cancel CAS vs Service claim CAS + Post (TRANSFER & LOCK)
# ============================================================================
def explore_wait_cancel_vs_service(
    kind: str,
    bad_no_post_after_claim: bool = False,
    bad_cancel_without_cas: bool = False,
) -> int:
    start = ("PENDING", True, "UNSET", False, 0, "TIMEOUT_AT_SEM", "IDLE", False)
    visited: Set[Tuple] = {start}
    q = deque([start])

    while q:
        st = q.popleft()
        node_state, waiter_alive, waiter_result, active_hw, sem, caller_pc, svc_pc, post_uses_waiter = st

        if post_uses_waiter and not waiter_alive:
            raise InvariantViolation(f"[{kind}] UAF: scheduler touched destroyed stack BusWait")
        if sem < 0 or sem > 1:
            raise InvariantViolation(f"[{kind}] sem count corrupted: {sem}")
        if caller_pc == "WAIT_FOREVER" and svc_pc == "SVC_DONE" and sem == 0:
            raise InvariantViolation(f"[{kind}] Lost-wakeup deadlock in WAIT_FOREVER")
        if caller_pc in ("EXITED_TIMEOUT", "EXITED_NORMAL") and svc_pc == "SVC_DONE" and sem != 0:
            raise InvariantViolation(f"[{kind}] Leaked sem token after exit: sem={sem}")

        nexts = []
        if caller_pc == "TIMEOUT_AT_SEM":
            if sem > 0:
                nexts.append((node_state, False, waiter_result, active_hw, sem - 1, "EXITED_NORMAL", svc_pc, post_uses_waiter))
            else:
                if bad_cancel_without_cas:
                    nexts.append(("FREE", False, waiter_result, active_hw, sem, "EXITED_TIMEOUT", svc_pc, post_uses_waiter))
                elif node_state == "PENDING":
                    nexts.append(("FREE", False, waiter_result, active_hw, sem, "EXITED_TIMEOUT", svc_pc, post_uses_waiter))
                else:
                    nexts.append((node_state, True, waiter_result, active_hw, sem, "WAIT_FOREVER", svc_pc, post_uses_waiter))
        elif caller_pc == "WAIT_FOREVER":
            if sem > 0:
                nexts.append((node_state, False, waiter_result, active_hw, sem - 1, "EXITED_NORMAL", svc_pc, post_uses_waiter))

        if svc_pc == "IDLE":
            if node_state == "PENDING":
                nexts.append(("ACTIVE", waiter_alive, waiter_result, active_hw, sem, caller_pc, "CLAIMED", True))
            elif node_state == "FREE":
                nexts.append(("FREE", waiter_alive, waiter_result, active_hw, sem, caller_pc, "SVC_DONE", False))
        elif svc_pc == "CLAIMED":
            if kind == "LOCK":
                nexts.append(("FREE", waiter_alive, "OK", active_hw, sem, caller_pc, "PRE_POST", True))
            else:
                nexts.append((node_state, waiter_alive, waiter_result, True, sem, caller_pc, "HW_ACTIVE", True))
                nexts.append(("FREE", waiter_alive, "ERR", False, sem, caller_pc, "PRE_POST", True))
        elif svc_pc == "HW_ACTIVE":
            nexts.append(("FREE", waiter_alive, "OK", False, sem, caller_pc, "PRE_POST", True))
        elif svc_pc == "PRE_POST":
            new_sem = sem if bad_no_post_after_claim else sem + 1
            nexts.append((node_state, waiter_alive, waiter_result, active_hw, new_sem, caller_pc, "SVC_DONE", False))

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)
    return len(visited)


# ============================================================================
# Model 2: Two concurrent Lock() callers A and B racing on the SAME node
# ============================================================================
def explore_two_caller_same_node_acquire(bad_omit_post_claim_owns_check: bool = False) -> int:
    start = ("WAIT_LOCK_A", "FREE", 0, "BLOCKED_WAIT", "START_CHECK1", "QUEUED")
    visited: Set[Tuple] = {start}
    q = deque([start])

    while q:
        st = q.popleft()
        node_state, lock_state, sem, a_pc, b_pc, svc_pc = st

        if sem < 0 or sem > 1:
            raise InvariantViolation(f"lock_wait_sem_ corrupted: sem={sem}")
        if a_pc == "BLOCKED_WAIT" and b_pc == "BLOCKED_WAIT" and sem == 0 and lock_state == "HELD_BY_A" and svc_pc == "POST_A_DONE":
            raise InvariantViolation("Caller B stole Caller A's permanent lock_wait_sem_ token; Caller A deadlocked holding lock!")

        nexts = []
        if svc_pc == "QUEUED" and node_state == "WAIT_LOCK_A":
            nexts.append(("FREE", "HELD_BY_A", sem, a_pc, b_pc, "POST_A_PENDING"))
        elif svc_pc == "POST_A_PENDING":
            nexts.append((node_state, lock_state, sem + 1, a_pc, b_pc, "POST_A_DONE"))

        if a_pc == "BLOCKED_WAIT" and sem > 0:
            nexts.append((node_state, lock_state, sem - 1, "GOT_LOCK", b_pc, svc_pc))
        elif a_pc == "GOT_LOCK":
            nexts.append((node_state, "FREE", sem, "UNLOCKED_EXIT", b_pc, svc_pc))

        if b_pc == "START_CHECK1":
            if lock_state == "HELD_BY_A":
                nexts.append((node_state, lock_state, sem, a_pc, "EXITED_BUSY", svc_pc))
            else:
                nexts.append((node_state, lock_state, sem, a_pc, "DO_CLAIM", svc_pc))
        elif b_pc == "DO_CLAIM":
            if node_state == "FREE":
                nexts.append(("PREPARING_B", lock_state, sem, a_pc, "CHECK2_OWNS", svc_pc))
            else:
                nexts.append((node_state, lock_state, sem, a_pc, "EXITED_BUSY", svc_pc))
        elif b_pc == "CHECK2_OWNS":
            if bad_omit_post_claim_owns_check:
                nexts.append((node_state, lock_state, sem, a_pc, "PUBLISH_B", svc_pc))
            else:
                if lock_state == "HELD_BY_A":
                    nexts.append(("FREE", lock_state, sem, a_pc, "EXITED_BUSY", svc_pc))
                else:
                    nexts.append((node_state, lock_state, sem, a_pc, "PUBLISH_B", svc_pc))
        elif b_pc == "PUBLISH_B":
            nexts.append(("WAIT_LOCK_B", lock_state, sem, a_pc, "BLOCKED_WAIT", svc_pc))
        elif b_pc == "BLOCKED_WAIT" and sem > 0:
            nexts.append((node_state, lock_state, sem - 1, a_pc, "BLOCKED_WAIT", svc_pc))

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)
    return len(visited)


# ============================================================================
# Model 3: Unified 3-device (D0->D1->D2->D0) Lock, Migrate, Unlock & Cursor Handoff
# ============================================================================
def explore_3device_lock_migrate_unlock(
    bad_callback_before_slot_free: bool = False,
    bad_migrate_ignores_busy_target: bool = False,
    bad_skip_cursor_on_unlock: bool = False,
) -> int:
    # Seed initial states:
    #   S_ACTIVE: D0 holds HELD lock with ACTIVE transfer; D1/D2 pending -> covers active Unlock(), callback resubmit, and pending D0 transfer
    #   S_IDLE_BUSY_MIG: D0 holds HELD lock IDLE; D0=FREE, D1=PENDING_UNOWNED, D2=PENDING_UNOWNED -> Migrate(D0->D1) must reject BUSY (not migrate!)
    #   S_IDLE_FREE_MIG: D0 holds HELD lock IDLE; D0=PENDING_PERM, D1=FREE, D2=PENDING_UNOWNED -> D0 runs or Migrate(D0->D1) succeeds when D0=FREE
    # Note: In bus.cpp, Migrate(target) checks:
    #   active_ == nullptr && anchor->state_ idle && target.state_ == 0U
    seeds = [
        ("ACTIVE", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "D0", False, "NONE", False),
        ("PENDING_PERM", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "NONE", False, "NONE", False),
        ("FREE", "PENDING_UNOWNED", "FREE", "HELD", "D0", "D0", "NONE", False, "NONE", False),
        ("FREE", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "NONE", False, "NONE", False),
    ]
    # Tuple fields:
    #   s0, s1, s2: "FREE", "PENDING_UNOWNED", "PENDING_PERM", "ACTIVE"
    #   lock_state: "HELD", "RELEASING", "FREE"
    #   anchor: "D0", "D1", "D2", "NONE"
    #   cursor: "D0", "D1", "D2"
    #   active: "D0", "D1", "D2", "NONE"
    #   hw_ready: bool
    #   cb_phase: "NONE", "RESUBMIT_CHECK", "RESUBMIT_GOT_BUSY"
    #   migrated_d2: bool (True only when D0 migrated anchor to D2; expects Unlock->cursor=D2->next=D0)
    visited: Set[Tuple] = set(seeds)
    q = deque(seeds)

    while q:
        st = q.popleft()
        s0, s1, s2, lock_state, anchor, cursor, active, hw_ready, cb_phase, migrated_d2 = st
        slots = {"D0": s0, "D1": s1, "D2": s2}

        # --- Independent global safety & fairness invariants ---
        active_count = sum(1 for v in slots.values() if v == "ACTIVE")
        if active_count > 1:
            raise InvariantViolation(f"Mutual exclusion violated: simultaneous ACTIVE transfers {slots}")
        if lock_state == "HELD" and active in ("D1", "D2") and anchor == "D0":
            raise InvariantViolation(f"Lock isolation violated: unowned {active} ran while lock HELD on {anchor}")
        if cb_phase == "RESUBMIT_GOT_BUSY":
            raise InvariantViolation("Callback immediate resubmit failed with BUSY (slot not cleared before callback)")
        if migrated_d2 and s2 == "PENDING_UNOWNED":
            raise InvariantViolation("Migrate moved anchor onto target D2 that still held PENDING_UNOWNED request!")

        nexts = []

        def mk(ns0=s0, ns1=s1, ns2=s2, ls=lock_state, anc=anchor, cur=cursor, act=active, hr=hw_ready, cbp=cb_phase, mig=migrated_d2):
            return (ns0, ns1, ns2, ls, anc, cur, act, hr, cbp, mig)

        # 1) Holder invokes BusLock::Unlock()
        if lock_state == "HELD" and cb_phase == "NONE":
            nexts.append(mk(ls="RELEASING"))

        # 2) Holder invokes BusLock::Migrate(D2)
        if lock_state == "HELD" and anchor == "D0" and not migrated_d2 and cb_phase == "NONE":
            source_busy = (s0 == "PENDING_PERM" or s0 == "ACTIVE")
            if active == "NONE" and not source_busy:
                if bad_migrate_ignores_busy_target or s2 == "FREE":
                    nexts.append(mk(anc="D2", mig=True))

        # 3) Callback phase checks immediate resubmit of D0
        if cb_phase == "RESUBMIT_CHECK":
            if s0 != "FREE":
                nexts.append(mk(cbp="RESUBMIT_GOT_BUSY"))
            else:
                nexts.append(mk(ns0="PENDING_PERM", cbp="NONE"))
                nexts.append(mk(cbp="NONE"))

        # 4) Hardware completes active transfer
        if active != "NONE" and not hw_ready:
            nexts.append(mk(hr=True))

        # 5) Service loop step (bus.cpp:130-217)
        if active != "NONE" and hw_ready:
            if active == "D0":
                if bad_callback_before_slot_free:
                    nexts.append(mk(act="NONE", hr=False, cbp="RESUBMIT_CHECK"))
                else:
                    nexts.append(mk(ns0="FREE", act="NONE", hr=False, cbp="RESUBMIT_CHECK" if lock_state == "HELD" else "NONE"))
            elif active == "D1":
                nexts.append(mk(ns1="FREE", act="NONE", hr=False))
            else:
                nexts.append(mk(ns2="FREE", act="NONE", hr=False))
        elif active == "NONE":
            eff_ls = lock_state
            eff_anc = anchor
            eff_cur = cursor
            if lock_state == "RELEASING" and active == "NONE":
                eff_ls = "FREE"
                eff_anc = "NONE"
                if not bad_skip_cursor_on_unlock:
                    eff_cur = anchor

            if eff_ls == "HELD":
                if eff_anc == "D0" and s0 == "PENDING_PERM":
                    nexts.append(mk(ns0="ACTIVE", ls=eff_ls, anc=eff_anc, cur="D0", act="D0", hr=False))
                elif (eff_ls, eff_anc, eff_cur) != (lock_state, anchor, cursor):
                    nexts.append(mk(ls=eff_ls, anc=eff_anc, cur=eff_cur))
            else:
                ring = ["D0", "D1", "D2"]
                idx = ring.index(eff_cur)
                order = [ring[(idx + 1) % 3], ring[(idx + 2) % 3], ring[idx]]
                picked = None
                for cand in order:
                    if cand == "D0" and s0 in ("PENDING_PERM", "PENDING_UNOWNED"):
                        picked = "D0"
                        break
                    if cand == "D1" and s1 in ("PENDING_PERM", "PENDING_UNOWNED"):
                        picked = "D1"
                        break
                    if cand == "D2" and s2 in ("PENDING_PERM", "PENDING_UNOWNED"):
                        picked = "D2"
                        break

                if picked is not None:
                    # Independent check for migrated cursor handoff:
                    # After Migrate(D0->D2) + Unlock(), if D0 and D1 are both pending,
                    # cursor_(=D2)->next_ MUST advance to D0 before D1!
                    if migrated_d2 and lock_state == "RELEASING" and s0 == "PENDING_UNOWNED" and picked != "D0":
                        raise InvariantViolation(f"Unlock after Migrate(D0->D2) picked {picked} instead of D0 (cursor={eff_cur})!")
                    if picked == "D0":
                        nexts.append(mk(ns0="ACTIVE", ls="FREE", anc="NONE", cur="D0", act="D0", hr=False, mig=False))
                    elif picked == "D1":
                        nexts.append(mk(ns1="ACTIVE", ls="FREE", anc="NONE", cur="D1", act="D1", hr=False, mig=False))
                    else:
                        nexts.append(mk(ns2="ACTIVE", ls="FREE", anc="NONE", cur="D2", act="D2", hr=False, mig=False))
                elif (eff_ls, eff_anc, eff_cur) != (lock_state, anchor, cursor):
                    nexts.append(mk(ls=eff_ls, anc=eff_anc, cur=eff_cur, mig=False))

        # 6) Allow D0 to submit unowned work after Migrate(D0->D2) before Unlock()
        if migrated_d2 and lock_state == "HELD" and s0 == "FREE" and s1 == "PENDING_UNOWNED":
            nexts.append(mk(ns0="PENDING_UNOWNED"))

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)

    return len(visited)


def explore_service_unlock_anchor_race(bad_direct_clear_in_unlock: bool = False) -> int:
    # Models bus.cpp:144-165 (`Service` reading lock_state_ -> reading anchor_ -> dereferencing node->state_)
    # concurrently with `BusLock::Unlock()` (`bus.cpp:219-228`).
    # Tuple: (lock_state, anchor, cursor, active_hw, svc_pc, sampled_locked, sampled_node)
    start = ("HELD", "D0", "D0", True, "AT_L144_LOAD_LOCK", False, "UNSET")
    visited: Set[Tuple] = {start}
    q = deque([start])

    while q:
        st = q.popleft()
        lock_state, anchor, cursor, active_hw, svc_pc, sampled_locked, sampled_node = st

        if svc_pc == "DONE" and sampled_locked and sampled_node == "NONE":
            raise InvariantViolation("Service loaded HELD at L144 then read anchor_ == nullptr at L158 (NULL deref at L164)!")

        nexts = []
        if active_hw:
            nexts.append((lock_state, anchor, cursor, False, svc_pc, sampled_locked, sampled_node))

        if lock_state == "HELD":
            if bad_direct_clear_in_unlock:
                nexts.append(("FREE", "NONE", "D0", active_hw, svc_pc, sampled_locked, sampled_node))
            else:
                nexts.append(("RELEASING", anchor, cursor, active_hw, svc_pc, sampled_locked, sampled_node))

        if not active_hw:
            if svc_pc == "AT_L144_LOAD_LOCK":
                if lock_state == "RELEASING":
                    nexts.append(("FREE", "NONE", anchor, active_hw, "AT_L158_LOAD_ANCHOR", False, sampled_node))
                else:
                    nexts.append((lock_state, anchor, cursor, active_hw, "AT_L158_LOAD_ANCHOR", lock_state == "HELD", sampled_node))
            elif svc_pc == "AT_L158_LOAD_ANCHOR":
                node_ptr = anchor if sampled_locked else "D1"
                nexts.append((lock_state, anchor, cursor, active_hw, "DONE", sampled_locked, node_ptr))

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)
    return len(visited)


def expect_fails(name: str, fn: Callable[[], int]) -> None:
    try:
        fn()
    except InvariantViolation as exc:
        print(f"NEG_CONTROL PASS [{name}]: caught {exc}")
        return
    raise AssertionError(f"Negative control [{name}] unexpectedly passed!")


def main() -> None:
    s1 = explore_wait_cancel_vs_service("TRANSFER")
    print(f"POS_MODEL PASS [transfer_wait_cancel_vs_claim_and_post]: states={s1}")
    s2 = explore_wait_cancel_vs_service("LOCK")
    print(f"POS_MODEL PASS [sync_lock_wait_cancel_vs_grant_and_post]: states={s2}")
    s3 = explore_two_caller_same_node_acquire()
    print(f"POS_MODEL PASS [dual_caller_same_node_acquire_owns_guard]: states={s3}")
    s4 = explore_3device_lock_migrate_unlock()
    print(f"POS_MODEL PASS [3device_lock_migrate_unlock_cursor_handoff]: states={s4}")
    s5 = explore_service_unlock_anchor_race()
    print(f"POS_MODEL PASS [service_l144_l158_vs_releasing_unlock]: states={s5}")

    expect_fails("transfer_cancel_without_cas", lambda: explore_wait_cancel_vs_service("TRANSFER", bad_cancel_without_cas=True))
    expect_fails("transfer_no_post_after_claim", lambda: explore_wait_cancel_vs_service("TRANSFER", bad_no_post_after_claim=True))
    expect_fails("lock_no_post_after_grant", lambda: explore_wait_cancel_vs_service("LOCK", bad_no_post_after_claim=True))
    expect_fails("omit_post_claim_owns_check", lambda: explore_two_caller_same_node_acquire(bad_omit_post_claim_owns_check=True))
    expect_fails("callback_before_slot_free", lambda: explore_3device_lock_migrate_unlock(bad_callback_before_slot_free=True))
    expect_fails("migrate_ignores_busy_target", lambda: explore_3device_lock_migrate_unlock(bad_migrate_ignores_busy_target=True))
    expect_fails("unlock_skips_migrated_cursor", lambda: explore_3device_lock_migrate_unlock(bad_skip_cursor_on_unlock=True))
    expect_fails("direct_unlock_clears_anchor_race", lambda: explore_service_unlock_anchor_race(bad_direct_clear_in_unlock=True))

    print("ALL_BUS_MODEL_CHECKS_PASS=1")


if __name__ == "__main__":
    main()
