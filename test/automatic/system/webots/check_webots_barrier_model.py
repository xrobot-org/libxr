#!/usr/bin/env python3
"""Bounded state-space verifier (with 6 single-defect negative controls) for Webots
step-barrier fixes in LinuxSharedTopic::WaitReady() and Thread::Join()."""

from collections import deque
from typing import NamedTuple, Optional, Set


class ModelViolation(Exception):
    pass


class WaitState(NamedTuple):
    sub_pc: str = "CHECK_QUEUE"
    sub_parked: bool = False
    sub_parked_step: bool = False
    pub_pc: str = "DONE"
    pub_parked: bool = True
    pub_parked_step: bool = False
    pub_epoch: int = 0
    step_epoch: int = 0
    time_ms: int = 0
    queued: bool = False
    ready_sig: int = 0
    deadline_ms: int = -1
    slice_wakes: int = 0
    result: Optional[str] = None


class JoinState(NamedTuple):
    joiner_pc: str = "PRE_JOIN"
    joiner_parked: bool = False
    worker_pc: str = "SLEEP_PARKED"
    worker_parked: bool = True
    worker_parked_step: bool = True
    worker_epoch: int = 0
    step_epoch: int = 0


def explore_wait_ready_vs_step(
    finite_timeout: bool, with_publisher: bool,
    omit_park_in_wait_ready: bool = False, omit_unpark_after_futex: bool = False,
) -> int:
    start = WaitState(pub_pc="SLEEP_PARKED" if with_publisher else "DONE",
                      pub_parked_step=with_publisher, deadline_ms=2 if finite_timeout else -1)
    visited: Set[WaitState] = {start}
    q = deque([start])
    terminal_results: Set[Optional[str]] = set()

    def all_rt_parked(st: WaitState) -> bool:
        sub_ok = st.sub_pc == "DONE" or (st.sub_parked and not st.sub_parked_step)
        pub_ok = st.pub_pc == "DONE" or (st.pub_parked and not (st.pub_parked_step and st.pub_epoch != st.step_epoch))
        return sub_ok and pub_ok

    while q:
        st = q.popleft()
        if st.sub_pc == "DONE" and st.pub_pc == "DONE":
            if st.sub_parked:
                raise ModelViolation("Subscriber finished WaitReady still marked parked")
            terminal_results.add(st.result)
            continue

        nexts = []
        if st.sub_pc == "CHECK_QUEUE":
            if st.queued:
                nexts.append(st._replace(sub_pc="DONE", result="OK"))
            elif finite_timeout and st.time_ms >= st.deadline_ms:
                nexts.append(st._replace(sub_pc="DONE", result="TIMEOUT"))
            else:
                nexts.append(st._replace(sub_pc="RECHECK_BEFORE_FUTEX", ready_sig=0))
        elif st.sub_pc == "RECHECK_BEFORE_FUTEX":
            if st.queued:
                nexts.append(st._replace(sub_pc="DONE", result="OK"))
            else:
                nexts.append(st._replace(sub_pc="FUTEX_WAIT", sub_parked=not omit_park_in_wait_ready, sub_parked_step=False))
        elif st.sub_pc == "FUTEX_WAIT":
            next_parked = st.sub_parked if omit_unpark_after_futex else False
            if st.ready_sig == 1:
                nexts.append(st._replace(sub_pc="CHECK_QUEUE", sub_parked=next_parked, sub_parked_step=False))
            elif finite_timeout or st.slice_wakes < 2:
                wakes = st.slice_wakes if finite_timeout else st.slice_wakes + 1
                nexts.append(st._replace(sub_pc="CHECK_QUEUE", sub_parked=next_parked, sub_parked_step=False, slice_wakes=wakes))

        if st.pub_pc == "SLEEP_PARKED" and st.step_epoch >= 1:
            nexts.append(st._replace(pub_pc="PUBLISH", pub_parked=False, pub_parked_step=False))
        elif st.pub_pc == "PUBLISH":
            nexts.append(st._replace(pub_pc="DONE", pub_parked=False, pub_parked_step=False, pub_epoch=st.step_epoch, queued=True, ready_sig=1))

        if st.step_epoch < 4 and all_rt_parked(st):
            nexts.append(st._replace(step_epoch=st.step_epoch + 1, time_ms=st.time_ms + 1))

        if not nexts:
            raise ModelViolation(f"Deadlock at {st}")
        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)

    expected = {"OK"} if with_publisher else {"TIMEOUT"}
    if terminal_results != expected:
        raise ModelViolation(f"Unexpected terminal results {terminal_results}, expected {expected}")
    return len(visited)


def explore_join_vs_step(omit_park_in_join: bool = False, omit_unpark_after_join: bool = False) -> int:
    start = JoinState()
    visited: Set[JoinState] = {start}
    q = deque([start])
    saw_complete = False

    def all_rt_parked(st: JoinState) -> bool:
        joiner_ok = st.joiner_pc == "DONE" or st.joiner_parked
        worker_ok = st.worker_pc == "DONE" or (st.worker_parked and not (st.worker_parked_step and st.worker_epoch != st.step_epoch))
        return joiner_ok and worker_ok

    while q:
        st = q.popleft()
        if st.joiner_pc == "DONE" and st.worker_pc == "DONE":
            if st.joiner_parked:
                raise ModelViolation("Joiner finished Join() still marked parked")
            saw_complete = True
            continue

        nexts = []
        if st.joiner_pc == "PRE_JOIN":
            nexts.append(st._replace(joiner_pc="JOIN_WAIT", joiner_parked=not omit_park_in_join))
        elif st.joiner_pc == "JOIN_WAIT" and st.worker_pc == "DONE":
            nexts.append(st._replace(joiner_pc="DONE", joiner_parked=st.joiner_parked if omit_unpark_after_join else False))

        if st.worker_pc == "SLEEP_PARKED" and st.step_epoch >= 1:
            nexts.append(st._replace(worker_pc="EXITING", worker_parked=False, worker_parked_step=False))
        elif st.worker_pc == "EXITING":
            nexts.append(st._replace(worker_pc="DONE", worker_parked=False, worker_parked_step=False, worker_epoch=st.step_epoch))

        if st.step_epoch < 3 and all_rt_parked(st):
            nexts.append(st._replace(step_epoch=st.step_epoch + 1))

        if not nexts:
            raise ModelViolation(f"Deadlock in Thread::Join() at {st}")
        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)

    if not saw_complete:
        raise ModelViolation("Thread::Join() never completed")
    return len(visited)


def main() -> None:
    s1 = explore_wait_ready_vs_step(finite_timeout=False, with_publisher=True)
    s2 = explore_wait_ready_vs_step(finite_timeout=True, with_publisher=True)
    s3 = explore_wait_ready_vs_step(finite_timeout=True, with_publisher=False)
    s4 = explore_join_vs_step(omit_park_in_join=False, omit_unpark_after_join=False)

    neg_cases = [
        ("omit_park_in_wait_ready_inf", lambda: explore_wait_ready_vs_step(False, True, True, False)),
        ("omit_park_in_wait_ready_fin", lambda: explore_wait_ready_vs_step(True, False, True, False)),
        ("omit_unpark_after_futex_pub", lambda: explore_wait_ready_vs_step(False, True, False, True)),
        ("omit_unpark_after_futex_tmo", lambda: explore_wait_ready_vs_step(True, False, False, True)),
        ("omit_park_in_join", lambda: explore_join_vs_step(True, False)),
        ("omit_unpark_after_join", lambda: explore_join_vs_step(False, True)),
    ]
    for name, fn in neg_cases:
        try:
            fn()
        except ModelViolation:
            continue
        raise AssertionError(f"Negative control {name} failed to catch defect!")

    print(f"Webots barrier model check PASSED (states={s1 + s2 + s3 + s4}, negative_controls={len(neg_cases)}).")


if __name__ == "__main__":
    main()
