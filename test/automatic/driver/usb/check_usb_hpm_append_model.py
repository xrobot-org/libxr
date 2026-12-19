#!/usr/bin/env python3
"""Bounded exhaustive model check for HPMUSBEndpoint append_pending_ and prime_gen_."""

from collections import deque
import sys


def prime_overlay(queue, hw_prime, hw_stat, hw_cur, prime_gen, idx):
    double_prime = hw_prime or hw_stat
    out_of_order = any(
        queue[i] == "ACT" for i in range(min(idx, len(queue)))
    )
    return (
        True,
        hw_stat,
        idx,
        (prime_gen + 1) & 0xFF,
        double_prime,
        out_of_order,
    )


def pop_retired(queue, hw_cur):
    popped = 0
    while popped < len(queue) and queue[popped] == "RET":
        popped += 1
    new_queue = queue[popped:]
    if hw_cur == -1:
        new_cur = -1
    else:
        new_cur = hw_cur - popped
        if new_cur < 0:
            new_cur = -1
    return new_queue, new_cur, popped


def do_start(
    queue,
    hw_prime,
    hw_stat,
    hw_cur,
    append_pending,
    can_race_stop,
    prime_gen,
    issued,
    max_requests,
    skip_pending_guard,
):
    """Yield resulting post-Start state tuples under ChipIdea EHCI ATDTW semantics."""
    if len(queue) >= 3 or issued >= max_requests:
        return

    new_issued = issued + 1
    if len(queue) == 0:
        new_queue = ("ACT",)
        hp, hs, hc, pg, dp, ooo = prime_overlay(
            new_queue, hw_prime, hw_stat, hw_cur, prime_gen, 0
        )
        yield (
            new_queue,
            hp,
            hs,
            hc,
            append_pending,
            False,
            pg,
            new_issued,
            dp,
            ooo,
            0,
        )
        return

    new_queue = queue + ("ACT",)
    if not skip_pending_guard and append_pending:
        yield (
            new_queue,
            hw_prime,
            hw_stat,
            hw_cur,
            append_pending,
            True,
            prime_gen,
            new_issued,
            False,
            False,
            0,
        )
        return

    if hw_stat:
        # Branch (a): hardware has not cached NEXT_TERMINATE yet -> ATDTW sees
        # ENDPTSTAT=1 and hardware is guaranteed to follow previous.next.
        yield (
            new_queue,
            hw_prime,
            True,
            hw_cur,
            False,
            False,
            prime_gen,
            new_issued,
            False,
            False,
            0,
        )
        # Branch (b): hardware retired hw_cur and stopped concurrently with Append
        # before SampleEndpointTripwire ran; tripwire either hits ATDTW contention or
        # observes !ready && !primed and immediately re-primes earliest 'ACT'.
        ql = list(new_queue)
        if hw_cur != -1 and hw_cur < len(ql) and ql[hw_cur] == "ACT":
            ql[hw_cur] = "RET"
        raced_q = tuple(ql)
        yield (
            raced_q,
            hw_prime,
            False,
            -1,
            True,
            True,
            prime_gen,
            new_issued,
            False,
            False,
            0,
        )
        first_active = next(
            (i for i, st in enumerate(raced_q) if st == "ACT"), None
        )
        if first_active is not None:
            hp, hs, hc, pg, dp, ooo = prime_overlay(
                raced_q, False, False, -1, prime_gen, first_active
            )
            yield (
                raced_q,
                hp,
                hs,
                hc,
                False,
                False,
                pg,
                new_issued,
                dp,
                ooo,
                0,
            )
        return

    if hw_prime:
        # ENDPTPRIME is still pending: ATDTW sees !ready && primed -> defer.
        yield (
            new_queue,
            True,
            False,
            hw_cur,
            True,
            True,
            prime_gen,
            new_issued,
            False,
            False,
            0,
        )
        return

    # Stopped (`not hw_stat and not hw_prime`): tripwire hits contention or primes immediately.
    yield (
        new_queue,
        False,
        False,
        -1,
        True,
        can_race_stop,
        prime_gen,
        new_issued,
        False,
        False,
        0,
    )
    first_active = (
        len(new_queue) - 1
        if skip_pending_guard
        else next((i for i, st in enumerate(new_queue) if st == "ACT"), None)
    )
    if first_active is not None:
        hp, hs, hc, pg, dp, ooo = prime_overlay(
            new_queue, False, False, -1, prime_gen, first_active
        )
        yield (
            new_queue,
            hp,
            hs,
            hc,
            False,
            False,
            pg,
            new_issued,
            dp,
            ooo,
            0,
        )


def expand_complete_with_callbacks(
    queue,
    hw_prime,
    hw_stat,
    hw_cur,
    append_pending,
    can_race_stop,
    prime_gen,
    issued,
    completed,
    max_requests,
    skip_pending_guard,
):
    new_queue, new_cur, popped = pop_retired(queue, hw_cur)
    new_completed = completed + popped
    if popped == 0:
        yield (
            new_queue,
            hw_prime,
            hw_stat,
            new_cur,
            append_pending,
            can_race_stop,
            prime_gen,
            issued,
            False,
            False,
            new_completed,
        )
        return

    base = (
        new_queue,
        hw_prime,
        hw_stat,
        new_cur,
        append_pending,
        can_race_stop,
        prime_gen,
        issued,
    )
    yield (
        new_queue,
        hw_prime,
        hw_stat,
        new_cur,
        append_pending,
        can_race_stop,
        prime_gen,
        issued,
        False,
        False,
        new_completed,
    )
    for st1 in do_start(*base, max_requests, skip_pending_guard):
        yield (
            st1[0],
            st1[1],
            st1[2],
            st1[3],
            st1[4],
            st1[5],
            st1[6],
            st1[7],
            st1[8],
            st1[9],
            new_completed,
        )
        for st2 in do_start(*st1[:8], max_requests, skip_pending_guard):
            yield (
                st2[0],
                st2[1],
                st2[2],
                st2[3],
                st2[4],
                st2[5],
                st2[6],
                st2[7],
                st1[8] or st2[8],
                st1[9] or st2[9],
                new_completed,
            )


def check_hpm_append_model(
    ignore_prime_gen: bool = False,
    keep_append_before_complete: bool = False,
    skip_pending_guard: bool = False,
    max_requests: int = 4,
):
    # State tuple:
    # (queue, hw_prime, hw_stat, hw_cur, append_pending, can_race_stop,
    #  prime_gen, issued, completed)
    init = ((), False, False, -1, False, False, 0, 0, 0)
    seen = {init}
    q = deque([init])
    graph = {}

    while q:
        st = q.popleft()
        (
            queue,
            hw_prime,
            hw_stat,
            hw_cur,
            append_pending,
            can_race_stop,
            prime_gen,
            issued,
            completed,
        ) = st
        next_states = []

        def push(nxt, dp=False, ooo=False, reason=""):
            if dp:
                raise AssertionError(
                    f"double PrimeOverlay ({reason}) from {st} -> {nxt}"
                )
            if ooo:
                raise AssertionError(
                    f"out-of-order PrimeOverlay ({reason}) from {st} -> {nxt}"
                )
            next_states.append(nxt)
            if nxt not in seen:
                seen.add(nxt)
                q.append(nxt)

        # 1. Hardware accepts ENDPTPRIME -> ENDPTSTAT.
        if hw_prime:
            if hw_cur != -1 and hw_cur < len(queue) and queue[hw_cur] == "ACT":
                push(
                    (
                        queue,
                        False,
                        True,
                        hw_cur,
                        append_pending,
                        can_race_stop,
                        prime_gen,
                        issued,
                        completed,
                    ),
                    reason="hw prime latch",
                )
            else:
                push(
                    (
                        queue,
                        False,
                        False,
                        -1,
                        append_pending,
                        can_race_stop,
                        prime_gen,
                        issued,
                        completed,
                    ),
                    reason="hw empty prime",
                )

        # 2. Hardware completes currently active dTD.
        if hw_stat and hw_cur != -1 and hw_cur < len(queue) and queue[hw_cur] == "ACT":
            ql = list(queue)
            ql[hw_cur] = "RET"
            nq = tuple(ql)
            if hw_cur + 1 < len(nq):
                push(
                    (
                        nq,
                        hw_prime,
                        True,
                        hw_cur + 1,
                        append_pending,
                        False,
                        prime_gen,
                        issued,
                        completed,
                    ),
                    reason="hw advance chain",
                )
                if append_pending or can_race_stop:
                    push(
                        (
                            nq,
                            hw_prime,
                            False,
                            -1,
                            append_pending,
                            can_race_stop,
                            prime_gen,
                            issued,
                            completed,
                        ),
                        reason="hw append race stop",
                    )
            else:
                push(
                    (
                        nq,
                        hw_prime,
                        False,
                        -1,
                        append_pending,
                        False,
                        prime_gen,
                        issued,
                        completed,
                    ),
                    reason="hw tail stop",
                )

        # 3. Application / callback calls StartHardware -> Prime/Append.
        for nxt in do_start(
            queue,
            hw_prime,
            hw_stat,
            hw_cur,
            append_pending,
            can_race_stop,
            prime_gen,
            issued,
            max_requests,
            skip_pending_guard,
        ):
            push(
                (
                    nxt[0],
                    nxt[1],
                    nxt[2],
                    nxt[3],
                    nxt[4],
                    nxt[5],
                    nxt[6],
                    nxt[7],
                    completed,
                ),
                dp=nxt[8],
                ooo=nxt[9],
                reason="Start/Append",
            )

        # 4. Owner handles ENDPTCOMPLETE when leading retired dTD exists.
        if len(queue) > 0 and queue[0] == "RET" and not append_pending:
            for c_st in expand_complete_with_callbacks(
                queue,
                hw_prime,
                hw_stat,
                hw_cur,
                append_pending,
                can_race_stop,
                prime_gen,
                issued,
                completed,
                max_requests,
                skip_pending_guard,
            ):
                push(
                    (
                        c_st[0],
                        c_st[1],
                        c_st[2],
                        c_st[3],
                        c_st[4],
                        c_st[5],
                        c_st[6],
                        c_st[7],
                        c_st[10],
                    ),
                    dp=c_st[8],
                    ooo=c_st[9],
                    reason="Complete IRQ",
                )

        # 5. Owner executes AdvanceAppend() while append_pending_ is True.
        if append_pending:
            if hw_stat:
                push(
                    (
                        queue,
                        hw_prime,
                        hw_stat,
                        hw_cur,
                        False,
                        False,
                        prime_gen,
                        issued,
                        completed,
                    ),
                    reason="AdvanceAppend ready",
                )
            elif not hw_prime:
                gen = prime_gen
                pre_ap = True if keep_append_before_complete else False
                for c_st in expand_complete_with_callbacks(
                    queue,
                    hw_prime,
                    hw_stat,
                    hw_cur,
                    pre_ap,
                    False,
                    prime_gen,
                    issued,
                    completed,
                    max_requests,
                    skip_pending_guard,
                ):
                    (
                        cq,
                        chp,
                        chs,
                        chc,
                        cap,
                        ccrs,
                        cpg,
                        ciss,
                        cdp,
                        cooo,
                        ccomp,
                    ) = c_st
                    if (
                        len(cq) == 0
                        or (not ignore_prime_gen and cpg != gen)
                        or (not keep_append_before_complete and cap)
                    ):
                        final_ap = False if keep_append_before_complete else cap
                        push(
                            (cq, chp, chs, chc, final_ap, ccrs, cpg, ciss, ccomp),
                            dp=cdp,
                            ooo=cooo,
                            reason="AdvanceAppend post-Complete skip",
                        )
                    else:
                        if (
                            keep_append_before_complete
                            and not ignore_prime_gen
                            and cpg != gen
                        ):
                            push(
                                (cq, chp, chs, chc, False, ccrs, cpg, ciss, ccomp),
                                dp=cdp,
                                ooo=cooo,
                                reason="AdvanceAppend keep-before-complete skip",
                            )
                        else:
                            hp, hs, hc, pg, dp2, ooo2 = prime_overlay(
                                cq, chp, chs, chc, cpg, 0
                            )
                            push(
                                (cq, hp, hs, hc, False, False, pg, ciss, ccomp),
                                dp=cdp or dp2,
                                ooo=cooo or ooo2,
                                reason="AdvanceAppend re-prime",
                            )

        # No-strand invariant: cannot be idle with unretired ACT requests and !append_pending.
        if (
            not hw_prime
            and not hw_stat
            and not append_pending
            and any(t == "ACT" for t in queue)
        ):
            raise AssertionError(f"Stranded active dTD in state {st}")

        graph[st] = next_states

    # Reverse reachability to verify every reachable state can fully drain cleanly.
    quiescent = {
        st
        for st in seen
        if st[0] == ()
        and not st[1]
        and not st[2]
        and not st[4]
        and st[7] == st[8]
    }
    rev = {st: [] for st in seen}
    for u, vs in graph.items():
        for v in vs:
            rev[v].append(u)
    can_drain = set(quiescent)
    rq = deque(quiescent)
    while rq:
        v = rq.popleft()
        for u in rev[v]:
            if u not in can_drain:
                can_drain.add(u)
                rq.append(u)
    deadlocked = seen - can_drain
    if deadlocked:
        sample = next(iter(deadlocked))
        raise AssertionError(
            f"States cannot drain cleanly (count={len(deadlocked)}), sample={sample}"
        )

    return len(seen)


def main() -> int:
    count = check_hpm_append_model()
    print(f"Positive HPMUSBEndpoint append/prime_gen model: PASS ({count} states)")

    negatives = [
        ("ignore_prime_gen", dict(ignore_prime_gen=True)),
        ("keep_append_before_complete", dict(keep_append_before_complete=True)),
        ("skip_pending_guard", dict(skip_pending_guard=True)),
    ]
    for label, kwargs in negatives:
        try:
            check_hpm_append_model(**kwargs)
        except AssertionError as exc:
            print(f"Neg {label} CAUGHT: {exc}")
        else:
            print(f"ERROR: Neg {label} unexpectedly PASSED", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
