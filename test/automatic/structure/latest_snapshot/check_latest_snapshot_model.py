#!/usr/bin/env python3
"""Bounded state-space verifier for LibXR::LatestSnapshot (3-slot + HAS_NEW_BIT)."""
from collections import deque


class ModelViolation(Exception):
    pass


def explore(
    max_seq: int = 3,
    drop_has_new: bool = False,
    split_consumer_exchange: bool = False,
) -> int:
    init = (0, 2, 1, False, (0, 0, 0), 0, 0, 0, 0, False, -1)
    visited, q, saw_final = {init}, deque([init]), False
    while q:
        front, back, mid, has_new, slots, p_pc, seq, c_pc, c_last, c_upd, obs_mid = q.popleft()
        if len({front, back, mid}) != 3:
            raise ModelViolation(f"Slot collision: {front}, {back}, {mid}")
        if seq == max_seq and p_pc == 0 and not has_new and c_pc == 0:
            if c_last != max_seq:
                raise ModelViolation(f"Lost final snapshot: c_last={c_last}, expected={max_seq}")
            saw_final = True
        nexts = []
        if p_pc == 0 and seq < max_seq:
            s = (*slots[:back], seq + 1, *slots[back + 1 :])
            nexts.append((front, back, mid, has_new, s, 1, seq + 1, c_pc, c_last, c_upd, obs_mid))
        elif p_pc == 1:
            nexts.append((front, mid, back, not drop_has_new, slots, 0, seq, c_pc, c_last, c_upd, obs_mid))
        if c_pc == 0:
            if has_new:
                nexts.append((front, back, mid, has_new, slots, p_pc, seq, 1, c_last, True, mid if split_consumer_exchange else -1))
                nexts.append((front, back, mid, has_new, slots, p_pc, seq, 2, c_last, False, -1))
            else:
                nexts.append((front, back, mid, has_new, slots, p_pc, seq, 2, c_last, False, -1))
        elif c_pc == 1:
            next_front = obs_mid if split_consumer_exchange else mid
            nexts.append((next_front, back, front, False, slots, p_pc, seq, 2, c_last, True, -1))
        elif c_pc == 2:
            val = slots[front]
            if val < c_last or (c_upd and val <= c_last):
                raise ModelViolation(f"Monotonicity violation: val={val}, last={c_last}, upd={c_upd}")
            nexts.append((front, back, mid, has_new, slots, p_pc, seq, 0, val, False, -1))
        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)
    if not saw_final:
        raise ModelViolation("Consumer never observed final published snapshot")
    return len(visited)


if __name__ == "__main__":
    n_states = explore(max_seq=3)
    for bad_cfg in ({"drop_has_new": True}, {"split_consumer_exchange": True}):
        try:
            explore(max_seq=3, **bad_cfg)
        except ModelViolation:
            continue
        raise SystemExit(f"Negative control {bad_cfg} unexpectedly passed")
    print(f"latest_snapshot_model PASS ({n_states} states, 2/2 negative controls caught)")
