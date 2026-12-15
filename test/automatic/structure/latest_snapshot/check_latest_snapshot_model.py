#!/usr/bin/env python3
"""Bounded state-space verifier for LibXR::LatestSnapshot (3-slot + HAS_NEW_BIT)."""

from collections import deque


class ModelViolation(Exception):
    pass


def explore(max_seq: int = 3, drop_has_new: bool = False) -> int:
    init = (0, 2, 1, False, (0, 0, 0), 0, 0, 0, 0, False)
    visited = {init}
    q = deque([init])
    saw_final_latest = False

    while q:
        st = q.popleft()
        front, back, mid, has_new, slots, p_pc, next_seq, c_pc, c_last, c_upd = st
        if len({front, back, mid}) != 3:
            raise ModelViolation(f"Slot collision: front={front}, back={back}, mid={mid}")
        if p_pc == 1 and c_pc == 2 and back == front:
            raise ModelViolation("Producer and consumer access same slot concurrently")
        if next_seq == max_seq and p_pc == 0 and not has_new and c_pc == 0 and c_last == max_seq:
            saw_final_latest = True

        nexts = []
        if p_pc == 0 and next_seq < max_seq:
            s = list(slots)
            s[back] = next_seq + 1
            nexts.append((front, back, mid, has_new, tuple(s), 1, next_seq + 1, c_pc, c_last, c_upd))
        elif p_pc == 1:
            nexts.append((front, mid, back, not drop_has_new, slots, 0, next_seq, c_pc, c_last, c_upd))

        if c_pc == 0:
            nexts.append((front, back, mid, has_new, slots, p_pc, next_seq, 1 if has_new else 2, c_last, has_new))
        elif c_pc == 1:
            nexts.append((mid, back, front, False, slots, p_pc, next_seq, 2, c_last, True))
        elif c_pc == 2:
            val = slots[front]
            if val < c_last or (c_upd and val <= c_last):
                raise ModelViolation(f"Monotonicity violation: val={val}, last={c_last}, upd={c_upd}")
            nexts.append((front, back, mid, has_new, slots, p_pc, next_seq, 0, val, False))

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)

    if not saw_final_latest:
        raise ModelViolation("Consumer never observed final published snapshot")
    return len(visited)


if __name__ == "__main__":
    n_states = explore(max_seq=3, drop_has_new=False)
    try:
        explore(max_seq=3, drop_has_new=True)
    except ModelViolation:
        print(f"latest_snapshot_model PASS ({n_states} states, 1/1 negative control caught)")
    else:
        raise SystemExit("Negative control unexpectedly passed")
