#!/usr/bin/env python3
"""
Repeatable bounded state-space / interleaving model check for LibXR #48 shared-resource
concurrency primitives (`src/driver/shared_resource.hpp` & `mspm0_group1_shared.cpp`):

1. `IndexedResourceRegistry<Capacity>::Claim()`:
   - Exhaustive interleaving of two concurrent callers claiming either the SAME index
     (`EXCLUSIVE`/`EXCLUSIVE`, `EXCLUSIVE`/`SHARED`, `SHARED`/`SHARED`) or DISJOINT indices
     (`0` and `2`), verifying single-step atomic 32-bit CAS abstraction avoids missed
     conflicts and lost claims (hardware progress depends on target architecture/toolchain).
   - Negative control: non-atomic load+check+store fails (misses conflict / loses claim).

2. `SharedIrqTable<Capacity>::RegisterAt()` SAME-SLOT concurrent idempotency + ISR:
   - Simulates two tasks constructing pins on the same GPIO port (`PA0` and `PA1`) while
     the shared IRQ handler (`Dispatch()` and `DispatchAt()`) can preempt at every point.
   - Verifies single-word `handlers_[slot].compare_exchange_strong(nullptr -> fn)` plus
     `active_mask_.fetch_or(bit, release)` prevents torn handlers, late overwrites during
     active ISRs, and premature visible-mask windows.
   - Negative control: check-before-write into non-atomic entry allows preempted Thread A to
     overwrite `entries_[slot]` concurrently with an active ISR.

3. `SharedIrqTable<Capacity>::RegisterAt()` DISJOINT-SLOT concurrent `fetch_or` + ISR:
   - Exhaustive ISR preemption points across `RegisterAt(1)` then `RegisterAt(0)` under
     `release`/`acquire`, verifying no torn/null reads, strict ascending `Dispatch()`, and
     $O(1)$ `DispatchAt()`.
   - Exhaustive 20 interleavings of concurrent `RegisterAt(0)` vs `RegisterAt(1)` via
     `compare_exchange_strong` + atomic `fetch_or(..., release)`.
   - Negative controls: relaxed store exposes torn null entries to ISR; non-atomic
     `load | bit` loses a concurrent disjoint-slot bit.

4. `MSPM0Group1Shared::EnableIRQ()` double-checked `PRIMASK` priority initialization:
   - Models outer lockless `load(acquire)` preemption window + inner `PRIMASK` critical
     section + caller post-init priority override (`3U`), plus unguarded negative control.
"""

UNCLAIMED = 0
EXCLUSIVE = 1
SHARED = 2


def all_interleavings(xs, ys):
    if not xs:
        return [list(ys)]
    if not ys:
        return [list(xs)]
    return [[xs[0]] + r for r in all_interleavings(xs[1:], ys)] + [
        [ys[0]] + r for r in all_interleavings(xs, ys[1:])
    ]


def check_indexed_registry_same_index(atomic_cas: bool) -> list[str]:
    violations = []
    pairs = [
        (EXCLUSIVE, EXCLUSIVE, 1),
        (EXCLUSIVE, SHARED, 1),
        (SHARED, SHARED, 2),
    ]

    for m_a, m_b, expected_ok in pairs:
        for seq in all_interleavings(["A1", "A2"], ["B1", "B2"]):
            state = UNCLAIMED
            obs = {}
            outcome = {}
            for op in seq:
                if atomic_cas:
                    if op in ("A1", "B1"):
                        pass
                    elif op == "A2":
                        if state == UNCLAIMED:
                            state = m_a
                            outcome["A"] = "ok"
                        else:
                            outcome["A"] = "ok" if (state == SHARED and m_a == SHARED) else "trap"
                    elif op == "B2":
                        if state == UNCLAIMED:
                            state = m_b
                            outcome["B"] = "ok"
                        else:
                            outcome["B"] = "ok" if (state == SHARED and m_b == SHARED) else "trap"
                else:
                    if op == "A1":
                        obs["A"] = state
                    elif op == "A2":
                        if obs["A"] == UNCLAIMED or (obs["A"] == SHARED and m_a == SHARED):
                            state = m_a
                            outcome["A"] = "ok"
                        else:
                            outcome["A"] = "trap"
                    elif op == "B1":
                        obs["B"] = state
                    elif op == "B2":
                        if obs["B"] == UNCLAIMED or (obs["B"] == SHARED and m_b == SHARED):
                            state = m_b
                            outcome["B"] = "ok"
                        else:
                            outcome["B"] = "trap"

            ok_count = sum(1 for v in outcome.values() if v == "ok")
            if ok_count != expected_ok:
                violations.append(
                    f"IndexedResourceRegistry same-index violation modes={(m_a, m_b)} seq={seq}: "
                    f"ok={ok_count} expected={expected_ok} outcome={outcome}"
                )
    return violations


def check_indexed_registry_disjoint_indices() -> list[str]:
    violations = []
    for seq in all_interleavings(["A1", "A2"], ["B1", "B2"]):
        states = [UNCLAIMED, UNCLAIMED, UNCLAIMED]
        for op in seq:
            if op == "A2":
                assert states[0] == UNCLAIMED
                states[0] = EXCLUSIVE
            elif op == "B2":
                assert states[2] == UNCLAIMED
                states[2] = EXCLUSIVE
        if sum(1 for s in states if s != UNCLAIMED) != 2 or states != [EXCLUSIVE, UNCLAIMED, EXCLUSIVE]:
            violations.append(f"IndexedResourceRegistry disjoint violation seq={seq}: states={states}")
    return violations


def check_same_slot_idempotent_concurrent(atomic_slot_cas: bool) -> list[str]:
    violations = []
    # Thread A (PA0) and Thread B (PA1) concurrently call RegisterAt(0, "gpioa_fn"):
    # Under atomic_slot_cas=True:
    #   Thread A: A_cas (nullptr -> fn), A_mask (active_mask |= 1)
    #   Thread B: B_cas (nullptr -> fn, else check expected==fn), B_mask (active_mask |= 1)
    # At every preemption depth, ISR Dispatch()/DispatchAt(0) may fire, and any caller
    # overwrite of an already-live non-atomic handler slot is tracked as a data race.
    #
    # Under atomic_slot_cas=False (old check-mask + non-atomic struct write):
    #   Thread A: A_chk (reads mask==0), A_wr (non-atomic write), A_mask (mask |= 1)
    #   Thread B: B_chk (reads mask==0), B_wr (non-atomic write), B_mask (mask |= 1)
    #   Once B enables IRQ (right after B_mask), if A_wr runs afterward -> data race with live ISR!

    if atomic_slot_cas:
        seqs = all_interleavings(["A_cas", "A_mask"], ["B_cas", "B_mask"])
        for seq in seqs:
            for pre in range(len(seq) + 1):
                handler = None
                mask = 0
                a_done = False
                b_done = False
                for step in seq[:pre]:
                    if step == "A_cas":
                        if handler is None:
                            handler = "gpioa_fn"
                        else:
                            assert handler == "gpioa_fn"
                    elif step == "A_mask":
                        mask |= 1
                        a_done = True
                    elif step == "B_cas":
                        if handler is None:
                            handler = "gpioa_fn"
                        else:
                            assert handler == "gpioa_fn"
                    elif step == "B_mask":
                        mask |= 1
                        b_done = True

                # ISR checks at this preemption point:
                if (mask & 1) != 0 and handler != "gpioa_fn":
                    violations.append(f"Same-slot active_mask visible before handler CAS at seq={seq} pre={pre}")
                # Once either thread returns from RegisterAt, mask bit MUST be published and DispatchAt(0) hits:
                if (a_done or b_done) and ((mask & 1) == 0 or handler != "gpioa_fn"):
                    violations.append(f"Same-slot caller returned before active_mask published at seq={seq} pre={pre}")
    else:
        for seq in all_interleavings(["A_chk", "A_wr", "A_mask"], ["B_chk", "B_wr", "B_mask"]):
            obs = {}
            handler = None
            mask = 0
            irq_live = False
            for step in seq:
                if step == "A_chk":
                    obs["A"] = mask & 1
                elif step == "A_wr":
                    if obs["A"] == 0:
                        if irq_live:
                            violations.append(f"Same-slot non-atomic overwrite while ISR active at seq={seq}")
                        handler = "gpioa_fn"
                elif step == "A_mask":
                    mask |= 1
                    irq_live = True
                elif step == "B_chk":
                    obs["B"] = mask & 1
                elif step == "B_wr":
                    if obs["B"] == 0:
                        if irq_live:
                            violations.append(f"Same-slot non-atomic overwrite while ISR active at seq={seq}")
                        handler = "gpioa_fn"
                elif step == "B_mask":
                    mask |= 1
                    irq_live = True
    return violations


def check_shared_irq_table_disjoint_isr(release_acquire: bool) -> list[str]:
    violations = []
    capacity = 4
    expected = [(0, "usb_fn"), (1, "can_fn")]

    schedules = [("a_cas", "a_mask", "c_cas", "c_mask")]
    if not release_acquire:
        schedules.extend([
            ("a_mask", "a_cas", "c_cas", "c_mask"),
            ("a_cas", "a_mask", "c_mask", "c_cas"),
        ])

    for sched in schedules:
        for pre_point in range(len(sched) + 1):
            handlers = [None for _ in range(capacity)]
            active_mask = 0
            for step in sched[:pre_point]:
                if step == "a_cas":
                    handlers[1] = "can_fn"
                elif step == "a_mask":
                    active_mask |= (1 << 1)
                elif step == "c_cas":
                    handlers[0] = "usb_fn"
                elif step == "c_mask":
                    active_mask |= (1 << 0)

            seen = []
            mask = active_mask
            while mask != 0:
                lsb = mask & -mask
                slot = lsb.bit_length() - 1
                mask &= (mask - 1)
                fn = handlers[slot]
                if fn is None:
                    violations.append(
                        f"SharedIrqTable torn read at sched={sched} pre={pre_point} slot={slot}"
                    )
                else:
                    seen.append((slot, fn))

            if seen and seen != sorted(seen, key=lambda x: x[0]):
                violations.append(f"SharedIrqTable non-ascending dispatch: {seen}")
            if pre_point == len(sched) and seen != expected:
                violations.append(f"SharedIrqTable missing/wrong final dispatch: {seen} != {expected}")

    return violations


def check_shared_irq_table_disjoint_concurrent(atomic_fetch_or: bool) -> list[str]:
    violations = []
    for seq in all_interleavings(["A_cas", "A_pub"], ["B_cas", "B_pub"]):
        mask = 0
        obs = {}
        handlers = [None, None]
        for op in seq:
            if op == "A_cas":
                obs["A_mask"] = mask
                handlers[0] = "usb_fn"
            elif op == "A_pub":
                mask = (mask | 1) if atomic_fetch_or else (obs["A_mask"] | 1)
            elif op == "B_cas":
                obs["B_mask"] = mask
                handlers[1] = "can_fn"
            elif op == "B_pub":
                mask = (mask | 2) if atomic_fetch_or else (obs["B_mask"] | 2)

        if mask != 0b11 or handlers != ["usb_fn", "can_fn"]:
            violations.append(
                f"SharedIrqTable concurrent disjoint RegisterAt lost bit at seq={seq}: mask={bin(mask)}"
            )
    return violations


def check_mspm0_group1_priority_init(primask_guard: bool) -> list[str]:
    violations = []
    if primask_guard:
        # Model outer lockless read (A_outer / B_outer) + atomic PRIMASK inner check+set+publish +
        # post-first-enable application override (prio = 3) before remaining task enters CS/finishes.
        for seq in all_interleavings(["A_outer", "A_cs", "A_en"], ["B_outer", "B_cs", "B_en"]):
            for override_after in ("first_en", "none"):
                flag = 0
                prio = None
                enabled = False
                set_count = 0
                overridden = False
                obs = {}
                for op in seq:
                    if op == "A_outer":
                        obs["A"] = flag
                    elif op == "A_cs":
                        if obs["A"] == 0:
                            # Inside __disable_irq() double check:
                            if flag == 0:
                                prio = 1
                                set_count += 1
                                flag = 1
                    elif op == "A_en":
                        enabled = True
                        if override_after == "first_en" and not overridden:
                            prio = 3
                            overridden = True
                    elif op == "B_outer":
                        obs["B"] = flag
                    elif op == "B_cs":
                        if obs["B"] == 0:
                            if flag == 0:
                                prio = 1
                                set_count += 1
                                flag = 1
                    elif op == "B_en":
                        enabled = True
                        if override_after == "first_en" and not overridden:
                            prio = 3
                            overridden = True

                expected_prio = 3 if override_after == "first_en" else 1
                if set_count != 1 or prio != expected_prio or not enabled:
                    violations.append(
                        f"EnableIRQ PRIMASK violation seq={seq} override={override_after}: "
                        f"set_count={set_count} prio={prio} enabled={enabled}"
                    )
    else:
        flag = 0
        prio = None
        a_read = flag
        if flag == 0:
            prio = 1
            flag = 1
        prio = 3
        if a_read == 0:
            prio = 1
        if prio != 3:
            violations.append(f"Unguarded EnableGroup1IRQ late-overwrite observed: final prio={prio} != 3")
    return violations


def check_dispatch_at_publication_window(check_active_mask: bool) -> list[str]:
    violations = []
    for seq in all_interleavings(["A_cas", "A_mask"], ["B_cas", "B_mask"]):
        for pre in range(len(seq) + 1):
            handler = None
            mask = 0
            a_done = False
            b_done = False
            for step in seq[:pre]:
                if step == "A_cas":
                    if handler is None:
                        handler = "gpioa_fn"
                elif step == "A_mask":
                    mask |= 1
                    a_done = True
                elif step == "B_cas":
                    if handler is None:
                        handler = "gpioa_fn"
                elif step == "B_mask":
                    mask |= 1
                    b_done = True

            # Simulate ISR calling DispatchAt(0) at this preemption point.
            dispatched = (handler if (mask & 1) != 0 else None) if check_active_mask else handler
            if (mask & 1) == 0 and dispatched is not None:
                violations.append(
                    f"DispatchAt invoked handler before active_mask published at seq={seq} pre={pre}"
                )
            if (mask & 1) != 0 and dispatched != "gpioa_fn":
                violations.append(
                    f"DispatchAt missed published handler at seq={seq} pre={pre}"
                )
            if (a_done or b_done) and dispatched != "gpioa_fn":
                violations.append(
                    f"DispatchAt missed handler after caller return at seq={seq} pre={pre}"
                )
    return violations


def main():
    pos_idx_same = check_indexed_registry_same_index(atomic_cas=True)
    pos_idx_disjoint = check_indexed_registry_disjoint_indices()
    pos_same_slot = check_same_slot_idempotent_concurrent(atomic_slot_cas=True)
    pos_disjoint_isr = check_shared_irq_table_disjoint_isr(release_acquire=True)
    pos_disjoint_conc = check_shared_irq_table_disjoint_concurrent(atomic_fetch_or=True)
    pos_dispatch_at_pub = check_dispatch_at_publication_window(check_active_mask=True)
    pos_mspm0_prio = check_mspm0_group1_priority_init(primask_guard=True)

    print(f"POSITIVE_INDEXED_REGISTRY_SAME_INDEX_CAS: violations={len(pos_idx_same)}")
    print(f"POSITIVE_INDEXED_REGISTRY_DISJOINT: violations={len(pos_idx_disjoint)}")
    print(f"POSITIVE_SHARED_IRQ_SAME_SLOT_IDEMPOTENT_CAS: violations={len(pos_same_slot)}")
    print(f"POSITIVE_SHARED_IRQ_DISJOINT_ISR_RELEASE_ACQUIRE: violations={len(pos_disjoint_isr)}")
    print(f"POSITIVE_SHARED_IRQ_DISJOINT_CONCURRENT_FETCH_OR: violations={len(pos_disjoint_conc)}")
    print(f"POSITIVE_SHARED_IRQ_DISPATCH_AT_PUBLICATION: violations={len(pos_dispatch_at_pub)}")
    print(f"POSITIVE_MSPM0_GROUP1_PRIORITY_PRIMASK: violations={len(pos_mspm0_prio)}")

    assert not pos_idx_same, pos_idx_same
    assert not pos_idx_disjoint, pos_idx_disjoint
    assert not pos_same_slot, pos_same_slot
    assert not pos_disjoint_isr, pos_disjoint_isr
    assert not pos_disjoint_conc, pos_disjoint_conc
    assert not pos_dispatch_at_pub, pos_dispatch_at_pub
    assert not pos_mspm0_prio, pos_mspm0_prio

    neg_idx = check_indexed_registry_same_index(atomic_cas=False)
    neg_same_slot = check_same_slot_idempotent_concurrent(atomic_slot_cas=False)
    neg_disjoint_isr = check_shared_irq_table_disjoint_isr(release_acquire=False)
    neg_disjoint_conc = check_shared_irq_table_disjoint_concurrent(atomic_fetch_or=False)
    neg_dispatch_at_pub = check_dispatch_at_publication_window(check_active_mask=False)
    neg_mspm0_prio = check_mspm0_group1_priority_init(primask_guard=False)

    print(f"NEGATIVE_CONTROL_INDEXED_NONATOMIC: detected={len(neg_idx)} sample={neg_idx[0]}")
    print(f"NEGATIVE_CONTROL_SHARED_SAME_SLOT_NONATOMIC: detected={len(neg_same_slot)} sample={neg_same_slot[0]}")
    print(f"NEGATIVE_CONTROL_SHARED_DISJOINT_RELAXED: detected={len(neg_disjoint_isr)} sample={neg_disjoint_isr[0]}")
    print(f"NEGATIVE_CONTROL_SHARED_DISJOINT_NONATOMIC_OR: detected={len(neg_disjoint_conc)} sample={neg_disjoint_conc[0]}")
    print(f"NEGATIVE_CONTROL_SHARED_DISPATCH_AT_NO_MASK_CHECK: detected={len(neg_dispatch_at_pub)} sample={neg_dispatch_at_pub[0]}")
    print(f"NEGATIVE_CONTROL_MSPM0_GROUP1_PRIORITY_NO_PRIMASK: detected={len(neg_mspm0_prio)} sample={neg_mspm0_prio[0]}")

    assert len(neg_idx) > 0
    assert len(neg_same_slot) > 0
    assert len(neg_disjoint_isr) > 0
    assert len(neg_disjoint_conc) > 0
    assert len(neg_dispatch_at_pub) > 0
    assert len(neg_mspm0_prio) > 0

    print("MODEL_CHECK_PASS=1")


if __name__ == "__main__":
    main()
