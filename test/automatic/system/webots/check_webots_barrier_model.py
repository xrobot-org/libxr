#!/usr/bin/env python3
"""
Faithful bounded state-space verifier (with genuine single-defect negative controls)
for Webots step-barrier & startup ordering fixes:

  1) LinuxSharedTopic::WaitReady() vs Webots step barrier + step-driven publisher:
     - Positive (with WebotsRealtimeParkGuard around FutexWait):
       * Publisher on another Webots step advances sim clock, publishes, and wakes
         WaitReady(); WaitReady unparks back to running and returns OK.
       * Finite timeout without publication advances sim time across steps until
         deadline_ms and returns TIMEOUT without deadlocking step advancement.
     - Negative controls:
       * `omit_park_in_wait_ready=True`: Blocking in FutexWait without parking
         deadlocks webots_timebase in WebotsWaitUntilRealtimeThreadsParked().
       * `omit_unpark_after_futex=True`: Returning from FutexWait without unparking
         leaves the thread marked parked upon WaitReady() exit (and stalls future
         WaitReady/step interactions).

  2) Thread::Join() vs Webots step barrier:
     - Positive (with WebotsRealtimeParkGuard around pthread_join):
       * REALTIME joiner parks while joining a REALTIME worker that sleeps across a
         Webots step before exiting and releasing its registration; joiner unparks on
         return; zero deadlocks.
     - Negative controls:
       * `omit_park_in_join=True`: Blocking in pthread_join without parking deadlocks
         webots_timebase and the sleeping worker.
       * `omit_unpark_after_join=True`: Returning from Join() without unparking leaves
         the joiner thread marked parked on exit.
"""

from collections import deque
from typing import Set, Tuple


class ModelViolation(Exception):
    pass


def explore_wait_ready_vs_step(
    finite_timeout: bool,
    with_publisher: bool,
    omit_park_in_wait_ready: bool = False,
    omit_unpark_after_futex: bool = False,
) -> int:
    # State tuple:
    # (sub_pc, sub_parked, sub_parked_step, pub_pc, pub_parked, pub_parked_step,
    #  pub_epoch, step_epoch, time_ms, queued, ready_sig, deadline_ms, slice_wakes, result)
    deadline_ms = 2 if finite_timeout else -1
    start = (
        "CHECK_QUEUE",  # sub_pc
        False,          # sub_parked
        False,          # sub_parked_step
        "SLEEP_PARKED" if with_publisher else "DONE",  # pub_pc
        True,           # pub_parked
        True if with_publisher else False,             # pub_parked_step
        0,              # pub_epoch
        0,              # step_epoch
        0,              # time_ms
        False,          # queued
        0,              # ready_sig
        deadline_ms,    # deadline_ms
        0,              # slice_wakes
        None,           # result
    )

    visited: Set[Tuple] = {start}
    q = deque([start])
    terminal_results = set()

    def all_rt_parked(st) -> bool:
        sub_pc, sub_p, sub_ps, pub_pc, pub_p, pub_ps, pub_ep, step_ep, *_ = st
        if sub_pc != "DONE":
            if not sub_p:
                return False
            if sub_ps:
                return False
        if pub_pc != "DONE":
            if not pub_p:
                return False
            if pub_ps and pub_ep != step_ep:
                return False
        return True

    while q:
        st = q.popleft()
        (
            sub_pc,
            sub_p,
            sub_ps,
            pub_pc,
            pub_p,
            pub_ps,
            pub_ep,
            step_ep,
            time_ms,
            queued,
            ready_sig,
            dl_ms,
            slice_wakes,
            result,
        ) = st

        if sub_pc == "DONE" and pub_pc == "DONE":
            if sub_p:
                raise ModelViolation("Subscriber finished WaitReady still marked parked")
            terminal_results.add(result)
            continue

        nexts = []

        # Subscriber transitions (preserve actual sub_p across DONE transitions!)
        if sub_pc == "CHECK_QUEUE":
            if queued:
                nexts.append(
                    (
                        "DONE",
                        sub_p,
                        sub_ps,
                        pub_pc,
                        pub_p,
                        pub_ps,
                        pub_ep,
                        step_ep,
                        time_ms,
                        queued,
                        ready_sig,
                        dl_ms,
                        slice_wakes,
                        "OK",
                    )
                )
            elif finite_timeout and time_ms >= dl_ms:
                nexts.append(
                    (
                        "DONE",
                        sub_p,
                        sub_ps,
                        pub_pc,
                        pub_p,
                        pub_ps,
                        pub_ep,
                        step_ep,
                        time_ms,
                        queued,
                        ready_sig,
                        dl_ms,
                        slice_wakes,
                        "TIMEOUT",
                    )
                )
            else:
                # Enter WaitReady slice: clear ready_signal then check queue
                nexts.append(
                    (
                        "RECHECK_BEFORE_FUTEX",
                        sub_p,
                        sub_ps,
                        pub_pc,
                        pub_p,
                        pub_ps,
                        pub_ep,
                        step_ep,
                        time_ms,
                        queued,
                        0,
                        dl_ms,
                        slice_wakes,
                        result,
                    )
                )
        elif sub_pc == "RECHECK_BEFORE_FUTEX":
            if queued:
                nexts.append(
                    (
                        "DONE",
                        sub_p,
                        sub_ps,
                        pub_pc,
                        pub_p,
                        pub_ps,
                        pub_ep,
                        step_ep,
                        time_ms,
                        queued,
                        ready_sig,
                        dl_ms,
                        slice_wakes,
                        "OK",
                    )
                )
            else:
                park_val = False if omit_park_in_wait_ready else True
                nexts.append(
                    (
                        "FUTEX_WAIT",
                        park_val,
                        False,
                        pub_pc,
                        pub_p,
                        pub_ps,
                        pub_ep,
                        step_ep,
                        time_ms,
                        queued,
                        ready_sig,
                        dl_ms,
                        slice_wakes,
                        result,
                    )
                )
        elif sub_pc == "FUTEX_WAIT":
            # Wake if ready_sig != 0 (EAGAIN or FutexWake) OR bounded polling-slice expiry
            # (WaitReady(UINT32_MAX) also sleeps in finite slices and re-checks queue).
            next_sub_parked = sub_p if omit_unpark_after_futex else False
            if ready_sig == 1:
                nexts.append(
                    (
                        "CHECK_QUEUE",
                        next_sub_parked,
                        False,
                        pub_pc,
                        pub_p,
                        pub_ps,
                        pub_ep,
                        step_ep,
                        time_ms,
                        queued,
                        ready_sig,
                        dl_ms,
                        slice_wakes,
                        result,
                    )
                )
            elif finite_timeout or slice_wakes < 2:
                nexts.append(
                    (
                        "CHECK_QUEUE",
                        next_sub_parked,
                        False,
                        pub_pc,
                        pub_p,
                        pub_ps,
                        pub_ep,
                        step_ep,
                        time_ms,
                        queued,
                        ready_sig,
                        dl_ms,
                        slice_wakes if finite_timeout else slice_wakes + 1,
                        result,
                    )
                )

        # Publisher transitions (wakes on step >= 1)
        if pub_pc == "SLEEP_PARKED" and step_ep >= 1:
            nexts.append(
                (
                    sub_pc,
                    sub_p,
                    sub_ps,
                    "PUBLISH",
                    False,
                    False,
                    pub_ep,
                    step_ep,
                    time_ms,
                    queued,
                    ready_sig,
                    dl_ms,
                    slice_wakes,
                    result,
                )
            )
        elif pub_pc == "PUBLISH":
            # Enqueue data, set ready_signal = 1, wake futex, finish
            nexts.append(
                (
                    sub_pc,
                    sub_p,
                    sub_ps,
                    "DONE",
                    False,
                    False,
                    step_ep,
                    step_ep,
                    time_ms,
                    True,
                    1,
                    dl_ms,
                    slice_wakes,
                    result,
                )
            )

        # Webots timebase step transition (bounded to step_epoch < 4)
        if step_ep < 4 and all_rt_parked(st):
            nexts.append(
                (
                    sub_pc,
                    sub_p,
                    sub_ps,
                    pub_pc,
                    pub_p,
                    pub_ps,
                    pub_ep,
                    step_ep + 1,
                    time_ms + 1,
                    queued,
                    ready_sig,
                    dl_ms,
                    slice_wakes,
                    result,
                )
            )

        if not nexts:
            raise ModelViolation(
                f"Deadlock reached (omit_park={omit_park_in_wait_ready}, "
                f"omit_unpark={omit_unpark_after_futex}, finite={finite_timeout}, "
                f"pub={with_publisher}) at state={st}"
            )

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)

    expected = {"OK"} if with_publisher else {"TIMEOUT"}
    if terminal_results != expected:
        raise ModelViolation(
            f"Unexpected terminal results {terminal_results}, expected {expected}"
        )
    return len(visited)


def explore_join_vs_step(
    omit_park_in_join: bool = False,
    omit_unpark_after_join: bool = False,
) -> int:
    # State: (joiner_pc, joiner_parked, worker_pc, worker_parked,
    #         worker_parked_step, worker_epoch, step_epoch)
    start = ("PRE_JOIN", False, "SLEEP_PARKED", True, True, 0, 0)
    visited: Set[Tuple] = {start}
    q = deque([start])
    saw_complete = False

    def all_rt_parked(st) -> bool:
        j_pc, j_p, w_pc, w_p, w_ps, w_ep, step_ep = st
        if j_pc != "DONE" and not j_p:
            return False
        if w_pc != "DONE":
            if not w_p:
                return False
            if w_ps and w_ep != step_ep:
                return False
        return True

    while q:
        st = q.popleft()
        j_pc, j_p, w_pc, w_p, w_ps, w_ep, step_ep = st

        if j_pc == "DONE" and w_pc == "DONE":
            if j_p:
                raise ModelViolation("Joiner finished Join() still marked parked")
            saw_complete = True
            continue

        nexts = []

        if j_pc == "PRE_JOIN":
            nexts.append(
                (
                    "JOIN_WAIT",
                    False if omit_park_in_join else True,
                    w_pc,
                    w_p,
                    w_ps,
                    w_ep,
                    step_ep,
                )
            )
        elif j_pc == "JOIN_WAIT" and w_pc == "DONE":
            next_j_parked = j_p if omit_unpark_after_join else False
            nexts.append(("DONE", next_j_parked, w_pc, w_p, w_ps, w_ep, step_ep))

        if w_pc == "SLEEP_PARKED" and step_ep >= 1:
            nexts.append((j_pc, j_p, "EXITING", False, False, w_ep, step_ep))
        elif w_pc == "EXITING":
            # Worker releases WebotsRealtimeThreadRegistration on exit
            nexts.append((j_pc, j_p, "DONE", False, False, step_ep, step_ep))

        if step_ep < 3 and all_rt_parked(st):
            nexts.append((j_pc, j_p, w_pc, w_p, w_ps, w_ep, step_ep + 1))

        if not nexts:
            raise ModelViolation(
                f"Deadlock in Thread::Join() (omit_park={omit_park_in_join}) at {st}"
            )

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

    # Negative controls: each single defect MUST fail with ModelViolation.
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

    print(
        f"Webots barrier model check PASSED "
        f"(states={s1 + s2 + s3 + s4}, negative_controls={len(neg_cases)})."
    )


if __name__ == "__main__":
    main()
