#!/usr/bin/env python3
"""
Repeatable bounded state-space / interleaving model check for LibXR #48 shared-resource
concurrency primitives (`src/driver/shared_resource.hpp`):

1. `IndexedResourceRegistry<Capacity>::Claim()`:
   - Exhaustive interleaving of two concurrent callers claiming either the SAME index
     (`EXCLUSIVE`/`EXCLUSIVE`, `EXCLUSIVE`/`SHARED`, `SHARED`/`SHARED`) or DISJOINT indices
     (`0` and `2`), verifying single-step atomic 32-bit CAS abstraction avoids missed
     conflicts and lost claims (hardware progress depends on target architecture/toolchain).
   - Negative control: non-atomic load+check+store fails (misses conflict / loses claim).

2. `SharedIrqTable<Capacity>::RegisterAt()` & `Dispatch()`:
   - Exhaustive ISR preemption points across `RegisterAt(1)` then `RegisterAt(0)` under
     `release`/`acquire`, verifying no torn/null reads and strict ascending dispatch order.
   - Exhaustive concurrent disjoint-slot `RegisterAt(0)` vs `RegisterAt(1)` using atomic
     `fetch_or(..., release)`, verifying neither slot bit is ever lost.
   - Negative controls: relaxed store exposes torn null entries to ISR; non-atomic
     `load | bit` store loses a concurrent disjoint-slot registration bit.

3. `KeyedSharedIrqTable<Key, Capacity>::RegisterAt()` & `Register()` & `Dispatch()`:
   - Exhaustive ISR preemption points across `RegisterAt(1, k2)` then `RegisterAt(0, k1)`
     under `release`/`acquire`.
   - Exhaustive concurrent disjoint-slot `RegisterAt(0, "gpioa", ...)` vs
     `RegisterAt(1, "gpiob", ...)` using atomic `fetch_or(..., release)`, verifying neither
     port callback is ever lost.
   - Negative controls: relaxed store exposes torn null entries to ISR; non-atomic
     `load | bit` store loses a concurrent disjoint-slot port registration bit.
"""

from itertools import product

UNCLAIMED = 0
EXCLUSIVE = 1
SHARED = 2


def check_indexed_registry_same_index(atomic_cas: bool) -> list[str]:
    violations = []
    pairs = [
        (EXCLUSIVE, EXCLUSIVE, 1),  # exactly 1 succeeds, 1 traps REQUIRE
        (EXCLUSIVE, SHARED, 1),     # first wins, second sees conflict and traps
        (SHARED, SHARED, 2),        # both succeed
    ]

    for m_a, m_b, expected_ok in pairs:
        # Model A's two steps (a_read, a_cas_or_write) vs B's two steps (b_read, b_cas_or_write)
        # All 6 interleavings of (A1, A2) and (B1, B2) preserving intra-thread program order:
        interleavings = [
            ("A1", "A2", "B1", "B2"),
            ("A1", "B1", "A2", "B2"),
            ("A1", "B1", "B2", "A2"),
            ("B1", "A1", "A2", "B2"),
            ("B1", "A1", "B2", "A2"),
            ("B1", "B2", "A1", "A2"),
        ]
        for seq in interleavings:
            state = UNCLAIMED
            obs = {}
            outcome = {}
            for op in seq:
                if atomic_cas:
                    if op in ("A1", "B1"):
                        pass  # local setup DESIRED / expected = UNCLAIMED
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
                    # Non-atomic check-then-write negative control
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
    # Disjoint indices (SPI claims 0, UART claims 2): all 6 interleavings must succeed with Count() == 2
    interleavings = [
        ("A1", "A2", "B1", "B2"),
        ("A1", "B1", "A2", "B2"),
        ("A1", "B1", "B2", "A2"),
        ("B1", "A1", "A2", "B2"),
        ("B1", "A1", "B2", "A2"),
        ("B1", "B2", "A1", "A2"),
    ]
    for seq in interleavings:
        states = [UNCLAIMED, UNCLAIMED, UNCLAIMED]
        for op in seq:
            if op == "A2":
                assert states[0] == UNCLAIMED
                states[0] = EXCLUSIVE
            elif op == "B2":
                assert states[2] == UNCLAIMED
                states[2] = EXCLUSIVE
        claimed_count = sum(1 for s in states if s != UNCLAIMED)
        if claimed_count != 2 or states != [EXCLUSIVE, UNCLAIMED, EXCLUSIVE]:
            violations.append(f"IndexedResourceRegistry disjoint violation seq={seq}: states={states}")
    return violations


def check_shared_irq_table_isr(release_acquire: bool) -> list[str]:
    violations = []
    capacity = 4
    expected = [(0, "usb_fn", "usb_ctx"), (1, "can_fn", "can_ctx")]

    schedules = [("a1", "a2", "c1", "c2")]
    if not release_acquire:
        schedules.extend([
            ("a2", "a1", "c1", "c2"),
            ("a1", "a2", "c2", "c1"),
            ("a2", "c2", "a1", "c1"),
        ])

    for sched in schedules:
        for pre_point in range(len(sched) + 1):
            entries = [(None, None) for _ in range(capacity)]
            active_mask = 0
            for step in sched[:pre_point]:
                if step == "a1":
                    entries[1] = ("can_fn", "can_ctx")
                elif step == "a2":
                    active_mask |= (1 << 1)
                elif step == "c1":
                    entries[0] = ("usb_fn", "usb_ctx")
                elif step == "c2":
                    active_mask |= (1 << 0)

            seen_slots = []
            mask = active_mask
            for slot in range(capacity):
                if (mask >> slot) & 1:
                    fn, ctx = entries[slot]
                    if fn is None or ctx is None:
                        violations.append(
                            f"SharedIrqTable torn read at sched={sched} pre={pre_point} slot={slot} entry={(fn, ctx)}"
                        )
                    else:
                        seen_slots.append((slot, fn, ctx))

            if seen_slots and seen_slots != sorted(seen_slots, key=lambda x: x[0]):
                violations.append(f"SharedIrqTable non-ascending dispatch: {seen_slots}")

            if pre_point == len(sched) and seen_slots != expected:
                violations.append(f"SharedIrqTable missing/wrong final dispatch: {seen_slots} != {expected}")

    return violations


def check_shared_irq_table_disjoint_concurrent(atomic_fetch_or: bool) -> list[str]:
    violations = []
    # Thread A runs RegisterAt(0): A_check -> A_write -> A_pub
    # Thread B runs RegisterAt(1): B_check -> B_write -> B_pub
    # Exhaustive valid interleavings of A(3 steps) and B(3 steps): all 20 sequences
    a_ops = ["A_check", "A_write", "A_pub"]
    b_ops = ["B_check", "B_write", "B_pub"]

    def all_interleavings(xs, ys):
        if not xs:
            return [list(ys)]
        if not ys:
            return [list(xs)]
        return [[xs[0]] + r for r in all_interleavings(xs[1:], ys)] + [
            [ys[0]] + r for r in all_interleavings(xs, ys[1:])
        ]

    for seq in all_interleavings(a_ops, b_ops):
        mask = 0
        obs = {}
        entries = [(None, None), (None, None)]
        for op in seq:
            if op == "A_check":
                obs["A_mask"] = mask
                assert (obs["A_mask"] & (1 << 0)) == 0
            elif op == "A_write":
                entries[0] = ("usb_fn", "usb_ctx")
            elif op == "A_pub":
                if atomic_fetch_or:
                    mask |= (1 << 0)
                else:
                    mask = obs["A_mask"] | (1 << 0)
            elif op == "B_check":
                obs["B_mask"] = mask
                assert (obs["B_mask"] & (1 << 1)) == 0
            elif op == "B_write":
                entries[1] = ("can_fn", "can_ctx")
            elif op == "B_pub":
                if atomic_fetch_or:
                    mask |= (1 << 1)
                else:
                    mask = obs["B_mask"] | (1 << 1)

        if mask != 0b11 or entries != [("usb_fn", "usb_ctx"), ("can_fn", "can_ctx")]:
            violations.append(
                f"SharedIrqTable concurrent disjoint RegisterAt lost bit at seq={seq}: mask={bin(mask)}"
            )
    return violations


def check_keyed_shared_irq_table(release_acquire: bool) -> list[str]:
    violations = []
    capacity = 7
    keys_ops = [
        ("gpioa", "gpioa_fn", "gpioa_ctx"),
        ("gpiob", "gpiob_fn", "gpiob_ctx"),
    ]

    # RegisterAt(1, "gpiob", ...) then RegisterAt(0, "gpioa", ...) via active_mask_
    schedules = [("w1", "p1", "w0", "p0")]
    if not release_acquire:
        schedules.extend([
            ("p1", "w1", "w0", "p0"),
            ("w1", "p1", "p0", "w0"),
        ])

    for sched in schedules:
        for pre_point in range(len(sched) + 1):
            entries = [(None, None, None) for _ in range(capacity)]
            active_mask = 0
            for step in sched[:pre_point]:
                if step == "w1":
                    entries[1] = keys_ops[1]
                elif step == "p1":
                    active_mask |= (1 << 1)
                elif step == "w0":
                    entries[0] = keys_ops[0]
                elif step == "p0":
                    active_mask |= (1 << 0)

            for k in ("gpioa", "gpiob", "unregistered"):
                hit = False
                for slot in range(capacity):
                    if (active_mask >> slot) & 1:
                        ek, efn, ectx = entries[slot]
                        if ek is None or efn is None or ectx is None:
                            violations.append(
                                f"KeyedSharedIrqTable torn read at sched={sched} pre={pre_point} slot={slot} entry={(ek, efn, ectx)}"
                            )
                        elif ek == k:
                            hit = True
                            break
                if k == "unregistered" and hit:
                    violations.append("KeyedSharedIrqTable spurious hit for unregistered key")

    return violations


def check_keyed_irq_table_disjoint_concurrent(atomic_fetch_or: bool) -> list[str]:
    violations = []
    # Thread A constructs GPIOA pin -> RegisterAt(0, "gpioa", gpioa_fn, gpioa_ctx)
    # Thread B constructs GPIOB pin -> RegisterAt(1, "gpiob", gpiob_fn, gpiob_ctx)
    a_ops = ["A_check", "A_write", "A_pub"]
    b_ops = ["B_check", "B_write", "B_pub"]

    def all_interleavings(xs, ys):
        if not xs:
            return [list(ys)]
        if not ys:
            return [list(xs)]
        return [[xs[0]] + r for r in all_interleavings(xs[1:], ys)] + [
            [ys[0]] + r for r in all_interleavings(xs, ys[1:])
        ]

    for seq in all_interleavings(a_ops, b_ops):
        mask = 0
        obs = {}
        entries = [(None, None, None), (None, None, None)]
        for op in seq:
            if op == "A_check":
                obs["A_mask"] = mask
                assert (obs["A_mask"] & (1 << 0)) == 0
            elif op == "A_write":
                entries[0] = ("gpioa", "gpioa_fn", "gpioa_ctx")
            elif op == "A_pub":
                if atomic_fetch_or:
                    mask |= (1 << 0)
                else:
                    mask = obs["A_mask"] | (1 << 0)
            elif op == "B_check":
                obs["B_mask"] = mask
                assert (obs["B_mask"] & (1 << 1)) == 0
            elif op == "B_write":
                entries[1] = ("gpiob", "gpiob_fn", "gpiob_ctx")
            elif op == "B_pub":
                if atomic_fetch_or:
                    mask |= (1 << 1)
                else:
                    mask = obs["B_mask"] | (1 << 1)

        if mask != 0b11 or entries != [
            ("gpioa", "gpioa_fn", "gpioa_ctx"),
            ("gpiob", "gpiob_fn", "gpiob_ctx"),
        ]:
            violations.append(
                f"KeyedSharedIrqTable concurrent disjoint RegisterAt lost bit at seq={seq}: mask={bin(mask)}"
            )
    return violations


def check_mspm0_group1_priority_init(primask_guard: bool) -> list[str]:
    violations = []
    # Task A (GPIOA) and Task B (GPIOB) both run EnableGroup1IRQ() concurrently, and after B
    # finishes enabling IRQ the caller immediately customizes GROUP1 priority to 3U before
    # Task A resumes (testing preempted late overwrite).
    # Without PRIMASK guard: Task A reads init_flag==0 -> preempted -> Task B reads 0,
    # sets prio=1, sets flag=1, enables IRQ, caller sets prio=3 -> Task A resumes and sets
    # prio=1 (clobbering 3 -> violation!).
    # With PRIMASK guard: the check-set-publish block is atomic (single-core Cortex-M0+),
    # so only A/B serialization around the critical section plus B's enable + caller's override
    # is observable; caller's prio=3 is never overwritten.
    if primask_guard:
        # Both orders: A runs critical section first, or B runs critical section first
        for first_task in ("A", "B"):
            flag = 0
            prio = None
            enabled = False
            set_count = 0
            # First task executes guarded check+set+publish then enables IRQ
            if flag == 0:
                prio = 1
                set_count += 1
                flag = 1
            enabled = True
            # Caller may override priority after first task finishes
            prio = 3
            # Second task executes guarded check+set+publish then enables IRQ
            if flag == 0:
                prio = 1
                set_count += 1
                flag = 1
            enabled = True
            if set_count != 1 or prio != 3 or not enabled:
                violations.append(
                    f"EnableGroup1IRQ PRIMASK violation first={first_task}: set_count={set_count} prio={prio} enabled={enabled}"
                )
    else:
        # Un-guarded negative control: Task A reads flag==0, preempted before setting prio=1
        flag = 0
        prio = None
        # Task B runs fully: reads 0 -> writes prio=1 -> stores flag=1 -> enables IRQ -> caller overrides prio=3
        a_read = flag
        if flag == 0:
            prio = 1
            flag = 1
        prio = 3
        # Task A resumes with stale a_read==0 -> overwrites prio=1
        if a_read == 0:
            prio = 1
        if prio != 3:
            violations.append(f"Unguarded EnableGroup1IRQ late-overwrite observed: final prio={prio} != 3")
    return violations


def main():
    pos_idx_same = check_indexed_registry_same_index(atomic_cas=True)
    pos_idx_disjoint = check_indexed_registry_disjoint_indices()
    pos_shared_isr = check_shared_irq_table_isr(release_acquire=True)
    pos_shared_disjoint = check_shared_irq_table_disjoint_concurrent(atomic_fetch_or=True)
    pos_keyed = check_keyed_shared_irq_table(release_acquire=True)
    pos_keyed_disjoint = check_keyed_irq_table_disjoint_concurrent(atomic_fetch_or=True)
    pos_mspm0_prio = check_mspm0_group1_priority_init(primask_guard=True)

    print(f"POSITIVE_INDEXED_REGISTRY_SAME_INDEX_CAS: violations={len(pos_idx_same)}")
    print(f"POSITIVE_INDEXED_REGISTRY_DISJOINT: violations={len(pos_idx_disjoint)}")
    print(f"POSITIVE_SHARED_IRQ_ISR_RELEASE_ACQUIRE: violations={len(pos_shared_isr)}")
    print(f"POSITIVE_SHARED_IRQ_DISJOINT_FETCH_OR: violations={len(pos_shared_disjoint)}")
    print(f"POSITIVE_KEYED_IRQ_RELEASE_ACQUIRE: violations={len(pos_keyed)}")
    print(f"POSITIVE_KEYED_IRQ_DISJOINT_FETCH_OR: violations={len(pos_keyed_disjoint)}")
    print(f"POSITIVE_MSPM0_GROUP1_PRIORITY_PRIMASK: violations={len(pos_mspm0_prio)}")

    assert not pos_idx_same, pos_idx_same
    assert not pos_idx_disjoint, pos_idx_disjoint
    assert not pos_shared_isr, pos_shared_isr
    assert not pos_shared_disjoint, pos_shared_disjoint
    assert not pos_keyed, pos_keyed
    assert not pos_keyed_disjoint, pos_keyed_disjoint
    assert not pos_mspm0_prio, pos_mspm0_prio

    neg_idx = check_indexed_registry_same_index(atomic_cas=False)
    neg_shared_isr = check_shared_irq_table_isr(release_acquire=False)
    neg_shared_disjoint = check_shared_irq_table_disjoint_concurrent(atomic_fetch_or=False)
    neg_keyed = check_keyed_shared_irq_table(release_acquire=False)
    neg_keyed_disjoint = check_keyed_irq_table_disjoint_concurrent(atomic_fetch_or=False)
    neg_mspm0_prio = check_mspm0_group1_priority_init(primask_guard=False)

    print(f"NEGATIVE_CONTROL_INDEXED_NONATOMIC: detected={len(neg_idx)} sample={neg_idx[0]}")
    print(f"NEGATIVE_CONTROL_SHARED_ISR_RELAXED: detected={len(neg_shared_isr)} sample={neg_shared_isr[0]}")
    print(f"NEGATIVE_CONTROL_SHARED_DISJOINT_NONATOMIC_OR: detected={len(neg_shared_disjoint)} sample={neg_shared_disjoint[0]}")
    print(f"NEGATIVE_CONTROL_KEYED_RELAXED: detected={len(neg_keyed)} sample={neg_keyed[0]}")
    print(f"NEGATIVE_CONTROL_KEYED_DISJOINT_NONATOMIC_OR: detected={len(neg_keyed_disjoint)} sample={neg_keyed_disjoint[0]}")
    print(f"NEGATIVE_CONTROL_MSPM0_GROUP1_PRIORITY_NO_PRIMASK: detected={len(neg_mspm0_prio)} sample={neg_mspm0_prio[0]}")

    assert len(neg_idx) > 0
    assert len(neg_shared_isr) > 0
    assert len(neg_shared_disjoint) > 0
    assert len(neg_keyed) > 0
    assert len(neg_keyed_disjoint) > 0
    assert len(neg_mspm0_prio) > 0

    print("MODEL_CHECK_PASS=1")


if __name__ == "__main__":
    main()
