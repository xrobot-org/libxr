#!/usr/bin/env python3
"""Bounded state-space verifier (with 5 single-defect negative controls) for the three
cross-context protocols in LinuxSharedTopic:
1. SubscriberControl::lifecycle 5-state machine + inflight pin + generation CAS
2. HEAD_CLAIMED_BIT producer DropDescriptor vs consumer TryPopDescriptor ring
3. SubMaskWords -> DetachedBorrow + active_detached_count two-phase handoff
"""

from collections import deque
from typing import NamedTuple, Optional, Set, Tuple


class ModelViolation(Exception):
    pass


class LifecycleState(NamedTuple):
    sub_state: str = "FREE"
    owner_gen: int = 0
    owner_id: int = 0
    inflight: int = 0
    att_pc: str = "IDLE"
    att_gen: int = 0
    att_id: int = 0
    att_dead: bool = False
    pub_pc: str = "IDLE"
    rec_pc: str = "IDLE"
    rec_snap_gen: int = 0


def explore_lifecycle(
    omit_inflight_wait: bool = False,
    unconditional_attach_store: bool = False,
) -> int:
    start = LifecycleState()
    visited: Set[LifecycleState] = {start}
    q = deque([start])

    def check_invariants(st: LifecycleState) -> None:
        if st.pub_pc == "USING" and st.sub_state not in ("ACTIVE", "DETACHING"):
            raise ModelViolation("Publisher writing to non-pinned/freed subscriber")
        if st.rec_pc == "CLEARING" and st.pub_pc == "USING":
            raise ModelViolation("Reclaimer clearing slot concurrently with pinned publisher")
        if st.att_pc == "STALE_OVERWRITE":
            raise ModelViolation("Stale attacher overwrote newer owner ACTIVE slot")

    while q:
        st = q.popleft()
        check_invariants(st)
        nexts = []

        if st.att_pc == "IDLE" and st.sub_state == "FREE":
            ng = (st.owner_gen % 3) + 1
            nexts.append(st._replace(
                sub_state="ATTACHING", owner_gen=ng, owner_id=1,
                att_pc="PREPARING", att_gen=ng, att_id=1, att_dead=False,
            ))
        elif st.att_pc == "PREPARING":
            if unconditional_attach_store:
                stale = not (
                    st.sub_state == "ATTACHING"
                    and st.owner_gen == st.att_gen
                    and st.owner_id == st.att_id
                )
                nexts.append(st._replace(
                    sub_state="ACTIVE", owner_gen=st.att_gen, owner_id=st.att_id,
                    att_pc=("STALE_OVERWRITE" if stale else "DONE_ACTIVE"),
                ))
            elif st.sub_state == "ATTACHING" and st.owner_gen == st.att_gen and st.owner_id == st.att_id:
                nexts.append(st._replace(sub_state="ACTIVE", att_pc="DONE_ACTIVE"))
            else:
                nexts.append(st._replace(att_pc="DONE_ABORT"))
            if not st.att_dead:
                nexts.append(st._replace(att_dead=True))
        elif st.att_pc == "DONE_ACTIVE":
            if (
                not st.att_dead
                and st.sub_state == "ACTIVE"
                and st.owner_id == st.att_id
                and st.owner_gen == st.att_gen
            ):
                nexts.append(st._replace(sub_state="DETACHING", att_pc="WAIT_INFLIGHT"))
        elif st.att_pc == "WAIT_INFLIGHT":
            if omit_inflight_wait or st.inflight == 0:
                nexts.append(st._replace(att_pc="CLEARING_MASK"))
        elif st.att_pc == "CLEARING_MASK":
            if st.pub_pc == "USING" and st.owner_id == st.att_id:
                raise ModelViolation("Detacher cleared subscriber state while inflight > 0")
            nexts.append(st._replace(sub_state="FREE", owner_id=0, att_pc="DONE_RESET"))

        if st.pub_pc == "IDLE" and st.sub_state == "ACTIVE":
            nexts.append(st._replace(inflight=st.inflight + 1, pub_pc="USING"))
        elif st.pub_pc == "USING":
            nexts.append(st._replace(inflight=st.inflight - 1, pub_pc="IDLE"))

        if st.rec_pc == "IDLE" and st.att_dead and st.inflight == 0 and st.sub_state in ("ATTACHING", "ACTIVE", "DETACHING"):
            nexts.append(st._replace(
                sub_state="RECLAIMING", owner_gen=(st.owner_gen % 3) + 1, owner_id=9,
                rec_pc="CLEARING", rec_snap_gen=(st.owner_gen % 3) + 1,
            ))
        elif st.rec_pc == "CLEARING":
            nexts.append(st._replace(sub_state="FREE", owner_id=0, rec_pc="DONE"))
        elif st.rec_pc == "DONE" and st.sub_state == "FREE":
            ng = (st.owner_gen % 3) + 1
            nexts.append(st._replace(sub_state="ACTIVE", owner_gen=ng, owner_id=2, rec_pc="CLAIMED_BY_NEW"))

        for nxt in nexts:
            if nxt not in visited:
                visited.add(nxt)
                q.append(nxt)
    return len(visited)


class RingState(NamedTuple):
    ring: Tuple[Optional[int], Optional[int]] = (None, None)
    head: int = 0
    head_claimed: bool = False
    tail: int = 0
    next_seq: int = 0
    prod_pc: str = "IDLE"
    prod_read_slot: Optional[int] = None
    cons_pc: str = "IDLE"
    cons_read_slot: Optional[int] = None
    seen: Tuple[int, ...] = ()
    dropped: Tuple[int, ...] = ()


def explore_head_claim_ring(omit_head_claim_bit: bool = False) -> int:
    start = RingState()
    visited: Set[RingState] = {start}
    q = deque([start])

    while q:
        st = q.popleft()
        if st.cons_pc == "COMMIT" and st.cons_read_slot is None:
            raise ModelViolation("Consumer popped uninitialized/None descriptor")
        if st.prod_pc == "COMMIT_DROP" and st.prod_read_slot is None:
            raise ModelViolation("DropDescriptor dropped None descriptor")
        combined = set(st.seen) | set(st.dropped)
        if len(st.seen) + len(st.dropped) != len(combined):
            raise ModelViolation("Sequence both dropped and delivered, or duplicated")

        nexts = []
        if st.prod_pc == "IDLE" and st.next_seq < 3:
            if st.tail - st.head < 1:
                new_ring = list(st.ring)
                new_ring[st.tail % 2] = st.next_seq
                nexts.append(st._replace(
                    ring=tuple(new_ring), tail=st.tail + 1, next_seq=st.next_seq + 1,
                ))
            elif not st.head_claimed or omit_head_claim_bit:
                nexts.append(st._replace(
                    head_claimed=(False if omit_head_claim_bit else True),
                    prod_pc="READ_DROP", prod_read_slot=st.ring[st.head % 2],
                ))
        elif st.prod_pc == "READ_DROP":
            nexts.append(st._replace(prod_pc="COMMIT_DROP"))
        elif st.prod_pc == "COMMIT_DROP":
            nexts.append(st._replace(
                head=st.head + 1, head_claimed=False, prod_pc="IDLE",
                prod_read_slot=None, dropped=st.dropped + (st.prod_read_slot,),
            ))

        if st.cons_pc == "IDLE" and st.head < st.tail:
            if not st.head_claimed or omit_head_claim_bit:
                nexts.append(st._replace(
                    head_claimed=(False if omit_head_claim_bit else True),
                    cons_pc="READ_POP", cons_read_slot=st.ring[st.head % 2],
                ))
        elif st.cons_pc == "READ_POP":
            nexts.append(st._replace(cons_pc="COMMIT"))
        elif st.cons_pc == "COMMIT":
            nexts.append(st._replace(
                head=st.head + 1, head_claimed=False, cons_pc="IDLE",
                cons_read_slot=None, seen=st.seen + (st.cons_read_slot,),
            ))

        for nxt in nexts:
            if nxt not in visited:
                visited.add(nxt)
                q.append(nxt)
    return len(visited)


class BorrowState(NamedTuple):
    mask_bit: int = 1
    handle_alive: bool = True
    owner_dead: bool = False
    detach_pc: str = "IDLE"
    active_detached_count: int = 0
    det_state: str = "FREE"
    slot_owner: str = "SUBSCRIBER"
    acq_pc: str = "IDLE"
    acq_saw_mask: int = 0
    acq_saw_count: int = 0


def explore_detached_borrow(
    clear_mask_before_detached_active: bool = False,
    increment_count_after_detached_active: bool = False,
) -> int:
    start = BorrowState()
    visited: Set[BorrowState] = {start}
    q = deque([start])

    while q:
        st = q.popleft()
        if st.active_detached_count < 0:
            raise ModelViolation("active_detached_count underflowed")
        if st.slot_owner == "PUBLISHER" and st.handle_alive and not st.owner_dead:
            raise ModelViolation("Publisher acquired slot while live SharedData still holds it")

        nexts = []
        if st.detach_pc == "IDLE" and st.handle_alive and st.det_state == "FREE":
            if increment_count_after_detached_active:
                nexts.append(st._replace(detach_pc="CLAIMING", det_state="CLAIMING"))
            else:
                nexts.append(st._replace(
                    detach_pc="CLAIMING", active_detached_count=st.active_detached_count + 1,
                    det_state="CLAIMING",
                ))
        elif st.detach_pc == "CLAIMING":
            if clear_mask_before_detached_active:
                nexts.append(st._replace(detach_pc="SET_ACTIVE_BAD", mask_bit=0))
            else:
                nexts.append(st._replace(detach_pc="ACTIVE_READY", det_state="ACTIVE"))
        elif st.detach_pc == "SET_ACTIVE_BAD":
            nexts.append(st._replace(detach_pc="DONE", det_state="ACTIVE"))
        elif st.detach_pc == "ACTIVE_READY":
            if increment_count_after_detached_active:
                nexts.append(st._replace(detach_pc="INC_AFTER", mask_bit=0))
            else:
                nexts.append(st._replace(detach_pc="DONE", mask_bit=0))
        elif st.detach_pc == "INC_AFTER":
            nexts.append(st._replace(detach_pc="DONE", active_detached_count=st.active_detached_count + 1))

        if st.handle_alive and not st.owner_dead:
            if st.det_state == "ACTIVE" and st.detach_pc in ("DONE", "INC_AFTER", "ACTIVE_READY"):
                if st.active_detached_count > 0:
                    nexts.append(st._replace(
                        handle_alive=False, det_state="FREE",
                        active_detached_count=st.active_detached_count - 1,
                    ))
            elif st.detach_pc == "IDLE":
                nexts.append(st._replace(handle_alive=False, mask_bit=0))

        if not st.owner_dead and st.handle_alive:
            nexts.append(st._replace(owner_dead=True))
        if st.owner_dead and st.det_state in ("CLAIMING", "ACTIVE") and st.active_detached_count > 0:
            nexts.append(st._replace(
                det_state="FREE", active_detached_count=st.active_detached_count - 1, mask_bit=0,
            ))
        if st.owner_dead and st.det_state == "FREE" and st.mask_bit == 1:
            nexts.append(st._replace(mask_bit=0))

        if st.acq_pc == "IDLE" and st.slot_owner == "SUBSCRIBER":
            nexts.append(st._replace(acq_pc="READ_COUNT", acq_saw_mask=st.mask_bit))
        elif st.acq_pc == "READ_COUNT":
            nexts.append(st._replace(acq_pc="SCAN_DETACHED", acq_saw_count=st.active_detached_count))
        elif st.acq_pc == "SCAN_DETACHED":
            det_busy = (st.acq_saw_count != 0) and (st.det_state == "ACTIVE")
            if st.acq_saw_mask == 0 and not det_busy:
                nexts.append(st._replace(acq_pc="DONE", slot_owner="PUBLISHER"))
            else:
                nexts.append(st._replace(acq_pc="IDLE"))

        for nxt in nexts:
            if nxt not in visited:
                visited.add(nxt)
                q.append(nxt)
    return len(visited)


def expect_violation(fn, **kwargs) -> None:
    try:
        fn(**kwargs)
    except ModelViolation:
        return
    raise AssertionError(f"Negative control {kwargs} unexpectedly passed {fn.__name__}")


def main() -> None:
    s1 = explore_lifecycle()
    expect_violation(explore_lifecycle, omit_inflight_wait=True)
    expect_violation(explore_lifecycle, unconditional_attach_store=True)

    s2 = explore_head_claim_ring()
    expect_violation(explore_head_claim_ring, omit_head_claim_bit=True)

    s3 = explore_detached_borrow()
    expect_violation(explore_detached_borrow, clear_mask_before_detached_active=True)
    expect_violation(explore_detached_borrow, increment_count_after_detached_active=True)

    print(
        f"linux_shm_topic_model OK: lifecycle={s1} states, ring={s2} states, "
        f"detached_borrow={s3} states; 5/5 negative controls caught"
    )


if __name__ == "__main__":
    main()
