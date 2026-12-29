#!/usr/bin/env python3
"""
有界穷举状态空间验证（BFS + 真实单缺陷反例负控）/
Bounded exhaustive state-space verifier (BFS with single-defect negative controls)
for LibXR Stage 5 core async/sync primitives:

  1) ReadPort (1-bit EVENT_BIT | 28-bit gen | 3-bit phase) + post-PENDING AsyncRequest
     - no_input_1byte: 仅到达 1B（DR16 离线），A(2B) 必须 TIMEOUT 且保留 1B，回调提交 B(1B) 取走并 OK。
     - race_3bytes: 双并发 Cancel(A, TIMEOUT/ABORTED) + ASYNC-42 回调立即重提 B
       + 快路径返回惰性 AsyncRequest(OK) + 慢路径 PENDING 发布后返回前被 ISR 抢占。
     - fast_paths_zero_tickets: 快路径内联完成、SIZE_ERR、ClearQueuedData 均保持 gen==0 并保留
       prev_gen（消耗 0 个票据），延迟的陈旧 CancelByGen(prev_gen) 无法命中。
     - wrap_4reqs: 从 GEN_MASK - 2 (0x0FFFFFFD) 起步，A->B->C->D 四连请求真正穿越
       0x0FFFFFFE -> 0x0FFFFFFF -> 1 -> 2（跳过 0），延迟 Cancel(A) 对比 28-bit 与 2-bit 回绕。

  2) SyncCore / SyncCoreBase::FinishSubmit(AsyncRequest req, uint32_t timeout_ms)
     - rejected: !req.Ok() 直接返回 SubmitResult，零信号量操作。
     - inline_ok: 惰性 AsyncRequest(OK)，已 COMPLETED，零信号量操作。
     - slow: SUBMITTING -> WAITING CAS、CAS 前完成、超时取消胜出、超时数据胜出（RP-02）、
       回调覆写外部句柄槽位（by-value 局部 req 不受影响）、终态 sem == 0。

  3) SyncOrderedCore (atomic uint32_t state = (pending << 1) | waiting)
     - 2-detached 链（A 超时 -> B 超时/接受/FULL 回滚 -> C 必得精确结果 3）。
     - 在途分离写入期间 0 字节写入快路径旁路。
     - CompleteThunk 两步拆解（观察+条件写 result_，再 CAS 重试）。
     - 超时 CAS (waiting 1->0) 失手后排空信号量并返回真实结果。
"""

from collections import deque
import sys
from typing import Callable, Tuple


def next_gen(gen: int, gen_bits: int = 28) -> int:
    """生成 1..(2^N - 1) 内的非零代次票据，回绕时跳过 0。
    Advance a 28-bit (or N-bit) generation counter in 1..(2^N - 1), skipping 0."""
    max_gen = (1 << gen_bits) - 1
    return (gen % max_gen) + 1


# =============================================================================
# Model 1: ReadPort (1-bit EVENT_BIT | 28-bit gen | 3-bit phase) + AsyncRequest
# =============================================================================
RP_IDLE = 0
RP_CLAIMED = 1
RP_PENDING = 2
RP_CLAIMED_CANCEL_ABORT = 3
RP_CLAIMED_CANCEL_TIMEOUT = 4


def check_readport(scenario: str = "race_3bytes", bug: str = None, gen_bits: int = 28) -> Tuple[bool, str]:
    """验证 Stage 5 ReadPort 状态机与 post-PENDING AsyncRequest 契约。
    Verify the Stage 5 ReadPort state machine and post-PENDING AsyncRequest contract.

    契约要点 / Contract:
      - TryClaimIdle 将 gen 置 0，非 PENDING 路径（快路径内联完成、SIZE_ERR、ClearQueuedData）
        通过 ReleaseClaimedWithGen(prev_gen) 恢复原代次，消耗 0 个票据且屏蔽陈旧 CancelByGen。
      - 慢路径在 CLAIMED->PENDING 时才分配 28-bit live_gen，随后返回 live AsyncRequest。
      - CancelByGen(target_gen, reason) 仅在 target_gen != 0 && gen == target_gen 时生效；
        PENDING 立即撤回，CLAIMED 锁存取消原因，HasEnough 胜出返回 OK（RP-02）。
    """
    if scenario == "no_input_1byte":
        max_pushes = 1
        req_lens = {1: 2, 2: 1}
        last_rid = 2
    elif scenario == "race_3bytes":
        max_pushes = 3
        req_lens = {1: 2, 2: 2}
        last_rid = 2
    elif scenario == "wrap_4reqs":
        max_pushes = 3
        req_lens = {1: 1, 2: 1, 3: 1, 4: 2}
        last_rid = 4
    else:
        raise ValueError(f"Unknown scenario: {scenario}")

    init_gen = (1 << gen_bits) - 3 if scenario == "wrap_4reqs" else 0
    res_init = tuple((0, 0, 0) for _ in range(last_rid))
    init = (init_gen, RP_IDLE, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, res_init)
    saw_gens = set()
    wrap_edges = set()
    saw_stale_cancel_after_wrap = False

    def release_claimed(gen: int, phase: int, event: int) -> Tuple[int, int, int]:
        assert phase in (RP_CLAIMED, RP_CLAIMED_CANCEL_ABORT, RP_CLAIMED_CANCEL_TIMEOUT), (
            f"ReleaseClaimed invalid phase {phase}"
        )
        return (gen, RP_IDLE, event)

    def update_res(res_t, rid: int, res: int, copied: int):
        lst = list(res_t)
        _, _, n0 = lst[rid - 1]
        lst[rid - 1] = (res, copied, n0 + 1)
        return tuple(lst)

    def deliver_and_resubmit(st, rid: int, res: int, copied: int):
        (gen, phase, event, qbytes, pushed, active_req, sub_a_pc, chk_pc,
         can1_pc, can2_pc, req_a_h, req_b_s, a_ret_val, a_fast_live, res_t) = st
        res_t = update_res(res_t, rid, res, copied)
        assert phase == RP_IDLE, f"Slot not IDLE before callback! phase={phase}"
        if rid < last_rid:
            # ASYNC-42：回调内立即向同一 ReadPort 重提下一个请求。
            nreq = rid + 1
            need = req_lens[nreq]
            if qbytes >= need:
                # 快路径内联完成：消耗 0 票据，保留 gen，返回惰性 AsyncRequest(0)。
                qbytes -= need
                if nreq == 2:
                    req_b_s = 0
                tmp = (gen, RP_IDLE, event, qbytes, pushed, 0, sub_a_pc, chk_pc,
                       can1_pc, can2_pc, req_a_h, req_b_s, a_ret_val, a_fast_live, res_t)
                return deliver_and_resubmit(tmp, nreq, 1, need)
            prev_g = gen
            gen = next_gen(gen, gen_bits)
            saw_gens.add(gen)
            if prev_g != 0:
                wrap_edges.add((prev_g, gen))
            phase = RP_PENDING
            event = 0
            active_req = nreq
            if nreq == 2:
                req_b_s = gen
        return (gen, phase, event, qbytes, pushed, active_req, sub_a_pc, chk_pc,
                can1_pc, can2_pc, req_a_h, req_b_s, a_ret_val, a_fast_live, res_t)

    visited = {init}
    q = deque([init])
    terminals = 0

    while q:
        st = q.popleft()
        (gen, phase, event, qbytes, pushed, active_req, sub_a_pc, chk_pc,
         can1_pc, can2_pc, req_a_h, req_b_s, a_ret_val, a_fast_live, res_t) = st

        total_copied = 0
        for idx, (r_res, r_copied, r_cnt) in enumerate(res_t):
            rid = idx + 1
            total_copied += r_copied
            if r_cnt > 1:
                return False, f"Double completion on req {rid}: {st}"
            if rid >= 2 and r_res in (2, 3):
                return False, f"Req {rid} wrongly cancelled (res={r_res})! state={st}"
            if rid == 1 and r_res in (2, 3) and r_copied != 0:
                return False, f"A cancelled after copying bytes! state={st}"
        if qbytes + total_copied != pushed:
            return False, f"Byte conservation violated! state={st}"
        if phase == RP_PENDING and gen == 0:
            return False, f"Zero generation assigned to PENDING req {active_req}! state={st}"
        if a_fast_live:
            return False, f"Fast-path inline completion returned live AsyncRequest! state={st}"
        if sub_a_pc == 4 and active_req == 2 and phase == RP_PENDING and req_b_s != gen:
            return False, (
                f"B's AsyncRequest handle clobbered (req_b_slot={req_b_s}, "
                f"expected gen={gen})! state={st}"
            )

        nexts = []

        # 1. Producer pushes 1 byte (PublishProduced: PushBatch + fetch_or(EVENT_BIT))
        if pushed < max_pushes:
            new_ev = event if (bug == "no_event_bit_on_claimed" and phase == RP_CLAIMED) else 1
            nexts.append((gen, phase, new_ev, qbytes + 1, pushed + 1, active_req,
                          sub_a_pc, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                          a_ret_val, a_fast_live, res_t))

        # 2. Submitter A steps
        if sub_a_pc == 0:
            if phase == RP_IDLE:
                # TryClaimIdle: 暂存 prev_gen 到 a_ret_val，状态置 (0, CLAIMED, 0)。
                ng = next_gen(gen, gen_bits) if bug == "live_req_on_fast_complete" else 0
                prev_gen = ng if bug == "live_req_on_fast_complete" else gen
                nexts.append((ng, RP_CLAIMED, 0, qbytes, pushed, 1,
                              1, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                              prev_gen, a_fast_live, res_t))
        elif sub_a_pc == 1:
            if qbytes >= req_lens[1]:
                keep_gen = a_ret_val
                ng, np, ne = release_claimed(keep_gen, phase, event)
                ret_handle = gen if bug == "live_req_on_fast_complete" else 0
                fast_live_flag = 1 if bug == "live_req_on_fast_complete" else 0
                mid = (ng, np, ne, qbytes - req_lens[1], pushed, 0,
                       5, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                       ret_handle, fast_live_flag, res_t)
                nexts.append(deliver_and_resubmit(mid, 1, 1, req_lens[1]))
            else:
                nexts.append((gen, phase, event, qbytes, pushed, 1,
                              2, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                              a_ret_val, a_fast_live, res_t))
        elif sub_a_pc == 5:
            new_b_s = a_ret_val if bug == "callback_overwrites_req_slot" else req_b_s
            nexts.append((gen, phase, event, qbytes, pushed, active_req,
                          4, chk_pc,
                          1 if can1_pc == 0 else can1_pc,
                          1 if (scenario == "race_3bytes" and can2_pc == 0) else can2_pc,
                          a_ret_val, new_b_s, 0, a_fast_live, res_t))
        elif sub_a_pc == 2:
            if phase in (RP_CLAIMED_CANCEL_ABORT, RP_CLAIMED_CANCEL_TIMEOUT):
                res = 3 if phase == RP_CLAIMED_CANCEL_ABORT else 2
                ng, np, ne = release_claimed(a_ret_val, phase, event)
                mid = (ng, np, ne, qbytes, pushed, 0,
                       5, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                       0, a_fast_live, res_t)
                nexts.append(deliver_and_resubmit(mid, 1, res, 0))
            elif event == 1:
                if qbytes >= req_lens[1]:
                    keep_gen = a_ret_val
                    ng, np, ne = release_claimed(keep_gen, phase, 0)
                    ret_handle = gen if bug == "live_req_on_fast_complete" else 0
                    fast_live_flag = 1 if bug == "live_req_on_fast_complete" else 0
                    mid = (ng, np, ne, qbytes - req_lens[1], pushed, 0,
                           5, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                           ret_handle, fast_live_flag, res_t)
                    nexts.append(deliver_and_resubmit(mid, 1, 1, req_lens[1]))
                else:
                    nexts.append((gen, phase, 0, qbytes, pushed, 1,
                                  2, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                                  a_ret_val, a_fast_live, res_t))
            else:
                # 仅在真正进入 PENDING 时分配 28-bit 票据。
                live_gen = gen if gen != 0 else next_gen(a_ret_val, gen_bits)
                saw_gens.add(live_gen)
                if a_ret_val != 0:
                    wrap_edges.add((a_ret_val, live_gen))
                nexts.append((live_gen, RP_PENDING, 0, qbytes, pushed, 1,
                              3, chk_pc, can1_pc, can2_pc, req_a_h, req_b_s,
                              live_gen, a_fast_live, res_t))
        elif sub_a_pc == 3:
            new_b_s = a_ret_val if bug == "callback_overwrites_req_slot" else req_b_s
            nexts.append((gen, phase, event, qbytes, pushed, active_req,
                          4, chk_pc,
                          1 if can1_pc == 0 else can1_pc,
                          1 if (scenario == "race_3bytes" and can2_pc == 0) else can2_pc,
                          a_ret_val, new_b_s, 0, a_fast_live, res_t))

        # 3. ProcessPendingReads (producer/ISR worker)
        if chk_pc == 0:
            if phase == RP_PENDING and event == 1:
                nexts.append((gen, RP_CLAIMED, 0, qbytes, pushed, active_req,
                              sub_a_pc, 1, can1_pc, can2_pc, req_a_h, req_b_s,
                              a_ret_val, a_fast_live, res_t))
        elif chk_pc == 1:
            need = req_lens[active_req]
            if qbytes >= need:
                nexts.append((gen, phase, event, qbytes, pushed, active_req,
                              sub_a_pc, 2, can1_pc, can2_pc, req_a_h, req_b_s,
                              a_ret_val, a_fast_live, res_t))
            else:
                nexts.append((gen, phase, event, qbytes, pushed, active_req,
                              sub_a_pc, 3, can1_pc, can2_pc, req_a_h, req_b_s,
                              a_ret_val, a_fast_live, res_t))
        elif chk_pc == 2:
            need = req_lens[active_req]
            res_code = 2 if (bug == "cancel_while_copying_aborts" and
                             phase in (RP_CLAIMED_CANCEL_ABORT, RP_CLAIMED_CANCEL_TIMEOUT)) else 1
            ng, np, ne = release_claimed(gen, phase, event)
            mid = (ng, np, ne, qbytes - need, pushed, 0,
                   sub_a_pc, 0, can1_pc, can2_pc, req_a_h, req_b_s,
                   a_ret_val, a_fast_live, res_t)
            nexts.append(deliver_and_resubmit(mid, active_req, res_code, need))
        elif chk_pc == 3:
            if phase in (RP_CLAIMED_CANCEL_ABORT, RP_CLAIMED_CANCEL_TIMEOUT):
                res = 3 if phase == RP_CLAIMED_CANCEL_ABORT else 2
                ng, np, ne = release_claimed(gen, phase, event)
                mid = (ng, np, ne, qbytes, pushed, 0,
                       sub_a_pc, 0, can1_pc, can2_pc, req_a_h, req_b_s,
                       a_ret_val, a_fast_live, res_t)
                nexts.append(deliver_and_resubmit(mid, active_req, res, 0))
            elif event == 1:
                nexts.append((gen, RP_CLAIMED, 0, qbytes, pushed, active_req,
                              sub_a_pc, 1, can1_pc, can2_pc, req_a_h, req_b_s,
                              a_ret_val, a_fast_live, res_t))
            else:
                nexts.append((gen, RP_PENDING, 0, qbytes, pushed, active_req,
                              sub_a_pc, 0, can1_pc, can2_pc, req_a_h, req_b_s,
                              a_ret_val, a_fast_live, res_t))

        # 4. Cancel 1 (req_A, TIMEOUT) & Cancel 2 (req_A, ABORTED)
        def step_cancel(cpc: int, reason_phase: int, reason_code: int, is_can1: bool):
            nonlocal saw_stale_cancel_after_wrap
            if cpc == 1:
                if req_a_h == 0:
                    nc1 = 3 if is_can1 else can1_pc
                    nc2 = can2_pc if is_can1 else 3
                    nexts.append((gen, phase, event, qbytes, pushed, active_req,
                                  sub_a_pc, chk_pc, nc1, nc2, req_a_h, req_b_s,
                                  a_ret_val, a_fast_live, res_t))
                    return
                gen_match = True if bug == "no_gen_check" else (gen == req_a_h)
                if not gen_match or phase in (RP_IDLE, RP_CLAIMED_CANCEL_ABORT, RP_CLAIMED_CANCEL_TIMEOUT):
                    if (
                        not gen_match
                        and scenario == "wrap_4reqs"
                        and active_req == 4
                        and phase == RP_PENDING
                        and gen == 2
                    ):
                        saw_stale_cancel_after_wrap = True
                    nc1 = 3 if is_can1 else can1_pc
                    nc2 = can2_pc if is_can1 else 3
                    nexts.append((gen, phase, event, qbytes, pushed, active_req,
                                  sub_a_pc, chk_pc, nc1, nc2, req_a_h, req_b_s,
                                  a_ret_val, a_fast_live, res_t))
                elif phase == RP_PENDING:
                    nc1 = 2 if is_can1 else can1_pc
                    nc2 = can2_pc if is_can1 else 2
                    nexts.append((gen, RP_CLAIMED, event, qbytes, pushed, active_req,
                                  sub_a_pc, chk_pc, nc1, nc2, req_a_h, req_b_s,
                                  a_ret_val, a_fast_live, res_t))
                elif phase == RP_CLAIMED:
                    if bug == "no_claimed_cancel":
                        nc1 = 3 if is_can1 else can1_pc
                        nc2 = can2_pc if is_can1 else 3
                        nexts.append((gen, phase, event, qbytes, pushed, active_req,
                                      sub_a_pc, chk_pc, nc1, nc2, req_a_h, req_b_s,
                                      a_ret_val, a_fast_live, res_t))
                    else:
                        nc1 = 3 if is_can1 else can1_pc
                        nc2 = can2_pc if is_can1 else 3
                        nexts.append((gen, reason_phase, event, qbytes, pushed, active_req,
                                      sub_a_pc, chk_pc, nc1, nc2, req_a_h, req_b_s,
                                      a_ret_val, a_fast_live, res_t))
            elif cpc == 2:
                ng, np, ne = release_claimed(gen, phase, event)
                nc1 = 3 if is_can1 else can1_pc
                nc2 = can2_pc if is_can1 else 3
                mid = (ng, np, ne, qbytes, pushed, 0,
                       sub_a_pc, chk_pc, nc1, nc2, req_a_h, req_b_s,
                       a_ret_val, a_fast_live, res_t)
                nexts.append(deliver_and_resubmit(mid, active_req, reason_code, 0))

        step_cancel(can1_pc, RP_CLAIMED_CANCEL_TIMEOUT, 2, True)
        if scenario == "race_3bytes":
            step_cancel(can2_pc, RP_CLAIMED_CANCEL_ABORT, 3, False)

        if not nexts:
            terminals += 1
            if phase not in (RP_IDLE, RP_PENDING):
                return False, f"Terminal stuck in phase {phase}: {st}"
            if res_t[0][2] != 1:
                return False, f"Terminal A did not complete once: {st}"
            if phase == RP_PENDING and qbytes >= req_lens[active_req]:
                return False, (
                    f"LOST WAKEUP (PENDING with qbytes={qbytes}>={req_lens[active_req]}): {st}"
                )
            if scenario == "no_input_1byte":
                if res_t[0][0] != 2 or res_t[1][0] != 1 or qbytes != 0:
                    return False, f"DR16 no-input invariant failed: {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    q.append(nst)

    if bug is None and scenario == "wrap_4reqs" and gen_bits == 28:
        expected_gens = {0x0FFFFFFE, 0x0FFFFFFF, 1, 2}
        expected_edges = {
            (0x0FFFFFFD, 0x0FFFFFFE),
            (0x0FFFFFFE, 0x0FFFFFFF),
            (0x0FFFFFFF, 1),
            (1, 2),
        }
        if 0 in saw_gens:
            return False, f"Zero ticket issued during 28-bit wrap! gens={sorted(saw_gens)}"
        if not expected_gens.issubset(saw_gens):
            return False, f"28-bit wrap missed expected tickets! saw={sorted(saw_gens)}"
        if not expected_edges.issubset(wrap_edges):
            return False, f"28-bit wrap missed expected transitions! edges={sorted(wrap_edges)}"
        if not saw_stale_cancel_after_wrap:
            return False, "Missing coverage: stale pre-wrap Cancel(A) never raced post-wrap req 4!"
        return True, (
            f"PASS ({len(visited)} states, {terminals} terminals, "
            "wrap=0x0FFFFFFD->0x0FFFFFFE->0x0FFFFFFF->1->2)"
        )

    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


def check_readport_fast_paths_zero_tickets(bug: str = None) -> Tuple[bool, str]:
    """验证 ReadPort 非 PENDING 路径（快路径内联完成、SIZE_ERR、ClearQueuedData）消耗 0 票据，
    且 TryClaimIdle 期间 gen==0 可防止陈旧 CancelByGen(prev_gen) 误命中。
    Verify that non-PENDING ReadPort paths (inline complete, SIZE_ERR, ClearQueuedData)
    consume 0 tickets and keep gen==0 during setup so stale CancelByGen(prev_gen) is inert."""
    # Start after a previous PENDING request issued prev_gen=1 and exited IDLE with gen=1.
    # op_kind: 0=NONE, 1=INLINE_OK, 2=SIZE_ERR, 3=CLEAR_QUEUED
    # op_pc: 0=START, 1=CLAIMED_SETUP, 2=DONE
    # stale_can_pc: 0=READY(target=1), 1=DONE
    init = (1, RP_IDLE, 0, 0, 0, 0, 0)
    visited = {init}
    q = deque([init])
    terminals = 0

    while q:
        st = q.popleft()
        gen, phase, op_kind, prev_gen, op_pc, stale_can_pc, stale_hit = st

        if stale_hit:
            return False, f"Stale CancelByGen(prev_gen={prev_gen}) hit non-PENDING op {op_kind}! {st}"
        if op_pc == 2 and gen != prev_gen:
            return False, (
                f"Non-PENDING op {op_kind} consumed a ticket (gen={gen} != prev_gen={prev_gen})! {st}"
            )

        nexts = []
        if op_pc == 0 and phase == RP_IDLE:
            for kind in (1, 2, 3):
                setup_gen = gen if bug == "setup_keeps_prev_gen" else 0
                nexts.append((setup_gen, RP_CLAIMED, kind, gen, 1, stale_can_pc, stale_hit))
        elif op_pc == 1:
            if phase in (RP_CLAIMED_CANCEL_ABORT, RP_CLAIMED_CANCEL_TIMEOUT):
                nexts.append((prev_gen, RP_IDLE, op_kind, prev_gen, 2, stale_can_pc, 1))
            else:
                out_gen = next_gen(prev_gen) if bug == "fast_path_consumes_ticket" else prev_gen
                nexts.append((out_gen, RP_IDLE, op_kind, prev_gen, 2, stale_can_pc, stale_hit))

        if stale_can_pc == 0:
            # Stale CancelByGen(target=1, TIMEOUT)
            if gen == 1 and phase == RP_CLAIMED:
                nexts.append((gen, RP_CLAIMED_CANCEL_TIMEOUT, op_kind, prev_gen, op_pc, 1, 1))
            else:
                nexts.append((gen, phase, op_kind, prev_gen, op_pc, 1, stale_hit))

        if not nexts:
            terminals += 1
            if op_pc != 2 or phase != RP_IDLE or gen != prev_gen or stale_can_pc != 1:
                return False, f"Unclean terminal state for fast-path ticket check: {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    q.append(nst)

    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


# =============================================================================
# Model 2: SyncCoreBase::FinishSubmit(AsyncRequest, timeout_ms)
# =============================================================================
SC_SUBMITTING = 0
SC_WAITING = 1
SC_COMPLETED = 2


def check_sync_core_base(mode: str = "slow", bug: str = None) -> Tuple[bool, str]:
    """验证 SyncCoreBase::FinishSubmit(AsyncRequest req, uint32_t timeout_ms) 握手契约。
    Verify SyncCoreBase::FinishSubmit handshake across rejected, inline_ok, and slow modes."""
    if mode == "rejected":
        init = (SC_SUBMITTING, 0, 0, 0, 0, 2, 0, 0, 0, 1)
    elif mode == "inline_ok":
        init = (SC_COMPLETED, 1, 0, 0, 0, 2, 0, 1, 0, 1)
    elif mode == "slow":
        # local_req_state: 1=LIVE_A; outer_slot_state: 1=LIVE_A (may be overwritten by callback to 9=LIVE_B)
        init = (SC_SUBMITTING, 0, 0, 0, 1, 0, 0, 0, 0, 1)
    else:
        raise ValueError(f"Unknown mode: {mode}")

    visited = {init}
    q = deque([init])
    terminals = 0
    saw_timeout_cancel_win = False
    saw_timeout_data_win = False
    saw_pre_cas_complete = False

    while q:
        st = q.popleft()
        (core_state, res_slot, sem, sem_ops, req_state, cb_pc,
         t_pc, cb_cnt, ret, outer_slot) = st

        if sem < 0:
            return False, f"Negative semaphore! {st}"
        if cb_cnt > 1:
            return False, f"Double callback completion! {st}"
        if outer_slot == 99:
            return False, f"Timeout Cancel hit overwritten outer handle (wrongly cancelled B)! {st}"
        if mode in ("rejected", "inline_ok") and sem_ops != 0:
            return False, f"Expected zero sem ops for {mode}, got {sem_ops}! {st}"

        nexts = []

        # 1. Backend / Cancel completion (write result_, then exchange COMPLETED + post if WAITING)
        if mode == "slow":
            if cb_pc == 0:
                if req_state == 1:
                    # Data arrives before cancel; callback may also overwrite caller's outer handle with B (9).
                    nexts.append((core_state, 1, sem, sem_ops, 3, 1, t_pc, cb_cnt + 1, ret, 9))
                    nexts.append((core_state, 1, sem, sem_ops, 3, 1, t_pc, cb_cnt + 1, ret, outer_slot))
                elif req_state == 2:
                    nexts.append((core_state, 2, sem, sem_ops, 3, 1, t_pc, cb_cnt + 1, ret, 9))
                    nexts.append((core_state, 1, sem, sem_ops, 3, 1, t_pc, cb_cnt + 1, ret, 9))
            elif cb_pc == 1:
                should_post = (core_state == SC_WAITING) or (bug == "always_post_sem_on_complete")
                nsem = sem + (1 if should_post else 0)
                nops = sem_ops + (1 if should_post else 0)
                nexts.append((SC_COMPLETED, res_slot, nsem, nops, req_state, 2, t_pc, cb_cnt, ret, outer_slot))

        # 2. Caller thread FinishSubmit(req, timeout_ms)
        if t_pc == 0:
            if mode == "rejected":
                nexts.append((core_state, res_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, 3, outer_slot))
            elif mode == "inline_ok":
                nexts.append((core_state, res_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, res_slot, outer_slot))
            else:
                if core_state == SC_SUBMITTING:
                    nexts.append((SC_WAITING, res_slot, sem, sem_ops, req_state, cb_pc, 1, cb_cnt, ret, outer_slot))
                else:
                    saw_pre_cas_complete = True
                    nexts.append((core_state, res_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, res_slot, outer_slot))
        elif t_pc == 1:
            if sem > 0:
                nexts.append((core_state, res_slot, sem - 1, sem_ops + 1, req_state, cb_pc, 4, cb_cnt, res_slot, outer_slot))
            nexts.append((core_state, res_slot, sem, sem_ops, req_state, cb_pc, 2, cb_cnt, ret, outer_slot))
        elif t_pc == 2:
            if bug == "cancel_uses_outer_slot" and outer_slot == 9:
                nexts.append((core_state, res_slot, sem, sem_ops, req_state, cb_pc, 3, cb_cnt, ret, 99))
            else:
                nreq = 2 if req_state == 1 else req_state
                nexts.append((core_state, res_slot, sem, sem_ops, nreq, cb_pc, 3, cb_cnt, ret, outer_slot))
        elif t_pc == 3:
            if bug == "skip_wait_unbounded_on_timeout":
                nexts.append((core_state, res_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, 2, outer_slot))
            else:
                if sem > 0:
                    if res_slot == 2:
                        saw_timeout_cancel_win = True
                    elif res_slot == 1:
                        saw_timeout_data_win = True
                    nexts.append((core_state, res_slot, sem - 1, sem_ops + 1, req_state, cb_pc, 4, cb_cnt, res_slot, outer_slot))

        if not nexts:
            terminals += 1
            if t_pc != 4 or cb_pc != 2:
                return False, f"Unclean terminal pc (t_pc={t_pc}, cb_pc={cb_pc})! {st}"
            if sem != 0:
                return False, f"Leaked semaphore (sem={sem}) at terminal! {st}"
            if mode == "rejected" and (ret != 3 or cb_cnt != 0 or sem_ops != 0):
                return False, f"Rejected submit invariant failed! {st}"
            if mode == "inline_ok" and (ret != 1 or cb_cnt != 1 or sem_ops != 0):
                return False, f"Inline OK invariant failed! {st}"
            if mode == "slow":
                if cb_cnt != 1 or ret not in (1, 2) or ret != res_slot:
                    return False, f"Slow submit result mismatch (ret={ret}, res_slot={res_slot})! {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    q.append(nst)

    if mode == "slow" and bug is None:
        if not (saw_pre_cas_complete and saw_timeout_cancel_win and saw_timeout_data_win):
            return False, (
                f"Missing coverage: pre_cas={saw_pre_cas_complete}, "
                f"tmo_cancel={saw_timeout_cancel_win}, tmo_data={saw_timeout_data_win}"
            )
    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


# =============================================================================
# Model 3: SyncOrderedCore (atomic uint32_t state = (pending << 1) | waiting)
# =============================================================================
def check_sync_ordered_core(bug: str = None) -> Tuple[bool, str]:
    """验证 SyncOrderedCore FIFO 分离超时、0 字节快路径旁路、FULL 回滚及失手 CAS 排空。
    Verify SyncOrderedCore FIFO detach-on-timeout, 0-byte bypass, FULL rollback, and lost-CAS drain."""
    init = (0, 0, 0, (), 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    visited = {init}
    q = deque([init])
    terminals = 0

    while q:
        st = q.popleft()
        (state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
         cpc, z_done, z_pending, b_mode, a_ret, b_ret, c_ret) = st

        pending = state >> 1
        waiting = state & 1

        if sem < 0:
            return False, f"Negative semaphore! state={st}"
        if pending > 4:
            return False, f"Pending overflow! state={st}"
        if a_ret not in (0, 1, 5):
            return False, f"A got wrong result {a_ret}! state={st}"
        if b_mode == 1 and b_ret not in (0, 2, 5):
            return False, f"Accepted B got wrong result {b_ret}! state={st}"
        if b_mode == 2 and b_ret != 4:
            return False, f"FULL B got wrong result {b_ret}! state={st}"
        if c_ret not in (0, 3):
            return False, f"C got wrong result {c_ret} (expected 3)! state={st}"

        nexts = []

        # 1. Backend FIFO completion (CompleteThunk 2-step split)
        if ct_pc == 0:
            if bug == "zero_byte_through_core" and z_pending == 1:
                obs = state
                nr = 9 if (obs >> 1) == 1 else res_slot
                nexts.append((state, sem, nr, fifo, 1, obs, 9,
                              cpc, z_done, 0, b_mode, a_ret, b_ret, c_ret))
            if len(fifo) > 0:
                front = fifo[0]
                rest = fifo[1:]
                obs = state
                nr = front if (obs >> 1) == 1 else res_slot
                nexts.append((state, sem, nr, rest, 1, obs, front,
                              cpc, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif ct_pc == 1:
            if state == ct_obs:
                obs_p = ct_obs >> 1
                obs_w = ct_obs & 1
                if obs_p == 1:
                    nstate = 0
                    nsem = sem + (1 if obs_w == 1 else 0)
                else:
                    nstate = ((obs_p - 1) << 1) | obs_w
                    nsem = sem + (1 if (bug == "wake_on_any_complete" and obs_w == 1) else 0)
                nexts.append((nstate, nsem, res_slot, fifo, 0, 0, 0,
                              cpc, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
            else:
                obs = state
                nr = ct_front if (obs >> 1) == 1 else res_slot
                nexts.append((state, sem, nr, fifo, 1, obs, ct_front,
                              cpc, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))

        # 2. Caller thread steps
        if cpc == 0:
            nexts.append((state + 2, sem, res_slot, fifo + (1,), ct_pc, ct_obs, ct_front,
                          1, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 1:
            if pending == 0:
                nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              5, z_done, z_pending, b_mode, res_slot, b_ret, c_ret))
            else:
                nexts.append((state | 1, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              2, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 2:
            if sem > 0:
                nexts.append((state, sem - 1, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              5, z_done, z_pending, b_mode, res_slot, b_ret, c_ret))
            nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                          3, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 3:
            if waiting == 1:
                nexts.append((state & ~1, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              5, z_done, z_pending, b_mode, 5, b_ret, c_ret))
            else:
                if bug == "timeout_skip_drain_on_lost_cas":
                    nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  5, z_done, z_pending, b_mode, 5, b_ret, c_ret))
                else:
                    nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  4, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 4:
            if sem > 0:
                nexts.append((state, sem - 1, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              5, z_done, z_pending, b_mode, res_slot, b_ret, c_ret))
        elif cpc == 5:
            nexts.append((state + 2, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                          6, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
            if pending > 0 and z_done == 0:
                if bug == "zero_byte_through_core":
                    nexts.append((state + 2, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  5, 1, 1, b_mode, a_ret, b_ret, c_ret))
                else:
                    nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  5, 1, 0, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 6:
            nexts.append((state, sem, res_slot, fifo + (2,), ct_pc, ct_obs, ct_front,
                          7, z_done, z_pending, 1, a_ret, b_ret, c_ret))
            if bug == "forget_rollback_on_full":
                nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              11, z_done, z_pending, 2, a_ret, 4, c_ret))
            else:
                nexts.append((state - 2, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              11, z_done, z_pending, 2, a_ret, 4, c_ret))
        elif cpc == 7:
            if pending == 0:
                nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              11, z_done, z_pending, b_mode, a_ret, res_slot, c_ret))
            else:
                nexts.append((state | 1, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              8, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 8:
            if sem > 0:
                nexts.append((state, sem - 1, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              11, z_done, z_pending, b_mode, a_ret, res_slot, c_ret))
            nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                          9, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 9:
            if waiting == 1:
                nexts.append((state & ~1, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              11, z_done, z_pending, b_mode, a_ret, 5, c_ret))
            else:
                if bug == "timeout_skip_drain_on_lost_cas":
                    nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  11, z_done, z_pending, b_mode, a_ret, 5, c_ret))
                else:
                    nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  10, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 10:
            if sem > 0:
                nexts.append((state, sem - 1, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              11, z_done, z_pending, b_mode, a_ret, res_slot, c_ret))
        elif cpc == 11:
            nexts.append((state + 2, sem, res_slot, fifo + (3,), ct_pc, ct_obs, ct_front,
                          12, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
            if pending > 0 and z_done == 0:
                if bug == "zero_byte_through_core":
                    nexts.append((state + 2, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  11, 1, 1, b_mode, a_ret, b_ret, c_ret))
                else:
                    nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                                  11, 1, 0, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 12:
            if pending == 0:
                nexts.append((state, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              14, z_done, z_pending, b_mode, a_ret, b_ret, res_slot))
            else:
                nexts.append((state | 1, sem, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              13, z_done, z_pending, b_mode, a_ret, b_ret, c_ret))
        elif cpc == 13:
            if sem > 0:
                nexts.append((state, sem - 1, res_slot, fifo, ct_pc, ct_obs, ct_front,
                              14, z_done, z_pending, b_mode, a_ret, b_ret, res_slot))

        if not nexts:
            terminals += 1
            if cpc != 14 or ct_pc != 0 or state != 0 or sem != 0 or len(fifo) != 0 or z_pending != 0:
                return False, (
                    f"Unclean terminal balance (state={state}, sem={sem}, "
                    f"fifo={fifo}, cpc={cpc})! {st}"
                )
            if c_ret != 3:
                return False, f"Terminal C returned wrong code {c_ret} (expected 3): {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    q.append(nst)

    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


def check_guarded_callback_model(bug: str | None = None) -> tuple[bool, str]:
    """Bounded exhaustive BFS for GuardedCallbackBlock::InvokeThunk 3-state handoff.

    Covers both same-stack double synchronous reentry (1 -> sync 2 -> sync 3, coalescing
    to latest arg 3 without advancing state_ past STATE_PENDING=2) and cross-context
    handoff (context A invoking 1 while context B delivers 2 at every interleaving point).
    """
    init_cross = (0, 0, 0, 0, 0, 0, 0, 0, 0)
    visited = {("cross", init_cross)}
    q = deque([("cross", init_cross)])
    terminals = 0

    init_reentry = (0, 0, 0, ())
    visited.add(("reentry", init_reentry))
    q.append(("reentry", init_reentry))

    while q:
        tag, st = q.popleft()
        if tag == "cross":
            sw, parg, apc, acur, bpc, bcur, act, s1, s2 = st
            if act > 1:
                return False, f"Concurrent Invoke() bodies in GuardedCallbackBlock! {st}"
            if sw > 2:
                return False, f"state_ exceeded STATE_PENDING=2! {st}"

            nexts = []
            if apc == 0:
                nexts.append(("cross", (sw, 1, 1, acur, bpc, bcur, act, s1, s2)))
            elif apc == 1:
                if bug != "unbounded_reentry_add" and sw == 2:
                    nexts.append(("cross", (sw, parg, 6, 0, bpc, bcur, act, s1, s2)))
                else:
                    nexts.append(("cross", (sw, parg, 2, 0, bpc, bcur, act, s1, s2)))
            elif apc == 2:
                prev = sw
                nsw = sw + 1
                if prev != 0:
                    nexts.append(("cross", (nsw, parg, 6, 0, bpc, bcur, act, s1, s2)))
                else:
                    nexts.append(("cross", (nsw, parg, 3, 0, bpc, bcur, act, s1, s2)))
            elif apc == 3:
                nexts.append(("cross", (sw, parg, 4, parg, bpc, bcur, act + 1, s1, s2)))
            elif apc == 4:
                ns1 = s1 + (1 if acur == 1 else 0)
                ns2 = s2 + (1 if acur == 2 else 0)
                nexts.append(("cross", (sw, parg, 5, 0, bpc, bcur, act - 1, ns1, ns2)))
            elif apc == 5:
                prev = sw
                nsw = sw - 1
                if bug == "drop_exit_handoff":
                    nexts.append(("cross", (0, parg, 6, 0, bpc, bcur, act, s1, s2)))
                elif prev == 2:
                    nexts.append(("cross", (nsw, parg, 3, 0, bpc, bcur, act, s1, s2)))
                else:
                    nexts.append(("cross", (nsw, parg, 6, 0, bpc, bcur, act, s1, s2)))

            if bpc == 0 and (apc >= 4 or s1 >= 1):
                nexts.append(("cross", (sw, 2, apc, acur, 1, bcur, act, s1, s2)))
            elif bpc == 1:
                if bug != "unbounded_reentry_add" and sw == 2:
                    nexts.append(("cross", (sw, parg, apc, acur, 6, 0, act, s1, s2)))
                else:
                    nexts.append(("cross", (sw, parg, apc, acur, 2, 0, act, s1, s2)))
            elif bpc == 2:
                prev = sw
                nsw = sw + 1
                if prev != 0:
                    nexts.append(("cross", (nsw, parg, apc, acur, 6, 0, act, s1, s2)))
                else:
                    nexts.append(("cross", (nsw, parg, apc, acur, 3, 0, act, s1, s2)))
            elif bpc == 3:
                nexts.append(("cross", (sw, parg, apc, acur, 4, parg, act + 1, s1, s2)))
            elif bpc == 4:
                ns1 = s1 + (1 if bcur == 1 else 0)
                ns2 = s2 + (1 if bcur == 2 else 0)
                nexts.append(("cross", (sw, parg, apc, acur, 5, 0, act - 1, ns1, ns2)))
            elif bpc == 5:
                prev = sw
                nsw = sw - 1
                if bug == "drop_exit_handoff":
                    nexts.append(("cross", (0, parg, apc, acur, 6, 0, act, s1, s2)))
                elif prev == 2:
                    nexts.append(("cross", (nsw, parg, apc, acur, 3, 0, act, s1, s2)))
                else:
                    nexts.append(("cross", (nsw, parg, apc, acur, 6, 0, act, s1, s2)))

            if not nexts:
                terminals += 1
                if sw != 0 or apc != 6 or bpc != 6 or s1 != 1 or s2 != 1:
                    return False, f"Cross-context handoff lost or unbalanced! {st}"
            else:
                for nst in nexts:
                    if nst not in visited:
                        visited.add(nst)
                        q.append(nst)
        else:
            sw, parg, step, seen_vals = st
            if sw > 2:
                return False, f"Same-stack double reentry pushed state_={sw} > 2! {st}"
            nxt = None
            if step == 0:
                nxt = (1, 1, 1, seen_vals + (1,))
            elif step == 1:
                nxt = (2, 2, 2, seen_vals)
            elif step == 2:
                if bug != "unbounded_reentry_add" and sw == 2:
                    nxt = (2, 3, 3, seen_vals)
                else:
                    nxt = (sw + 1, 3, 3, seen_vals)
            elif step == 3:
                prev = sw
                nsw = sw - 1
                if bug != "drop_exit_handoff" and prev == 2:
                    nxt = (nsw, parg, 4, seen_vals + (parg,))
                else:
                    nxt = (0 if bug == "drop_exit_handoff" else nsw, parg, 5, seen_vals)
            elif step == 4:
                prev = sw
                nsw = sw - 1
                if prev == 2:
                    nxt = (nsw, parg, 4, seen_vals + (parg,))
                else:
                    nxt = (nsw, parg, 5, seen_vals)

            if nxt is None:
                terminals += 1
                if sw != 0 or seen_vals != (1, 3):
                    return False, f"Same-stack reentry terminal mismatch: sw={sw}, seen={seen_vals}"
            else:
                item = ("reentry", nxt)
                if item not in visited:
                    visited.add(item)
                    q.append(item)

    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


def check_serialized_service_model(bug: str | None = None) -> tuple[bool, str]:
    """Bounded exhaustive BFS for SerializedService Invoke + Publish + Claim + Drain."""
    OWNER = 4
    MASK = 3
    # (word, apc, aobs_or_snap, a_pub, b_done, cpc, cobs_or_snap, act, h_after_a, h_after_b)
    init = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    visited = {init}
    rev_edges: dict[tuple[int, ...], list[tuple[int, ...]]] = {init: []}
    terminal_states: set[tuple[int, ...]] = set()
    q = deque([init])
    terminals = 0
    saw_b_published = False
    saw_claim_only_e2 = False
    saw_drain_loop = False

    def step_actor(
        word: int,
        pc: int,
        obs_or_snap: int,
        act: int,
        a_pub: int,
        b_done: int,
        h_after_a: int,
        h_after_b: int,
        is_invoke: bool,
    ):
        out = []
        if pc == 0:
            if is_invoke:
                nw = word | 1
                out.append((nw, 1, nw, act, 1, h_after_a, h_after_b, False, False))
            else:
                cw = (word | 2) if bug == "claim_forges_e2" else word
                out.append((cw, 1, cw, act, a_pub, h_after_a, h_after_b, False, False))
        elif pc == 1:
            can_try = (
                ((obs_or_snap & MASK) != 0)
                if bug == "claim_ignores_owner_bit"
                else ((obs_or_snap & OWNER) == 0 and (obs_or_snap & MASK) != 0)
            )
            if not is_invoke and bug == "claim_skips_only_e2" and (obs_or_snap & MASK) == 2:
                can_try = False
            if not can_try:
                out.append((word, 5, 0, act, a_pub, h_after_a, h_after_b, False, False))
            elif word != obs_or_snap:
                # compare_exchange_weak failure reloads observed := state_ and loops
                out.append((word, 1, word, act, a_pub, h_after_a, h_after_b, False, False))
            else:
                claimed_events = (
                    ((obs_or_snap & MASK) & ~1)
                    if bug == "claim_drops_e1"
                    else (obs_or_snap & MASK)
                )
                claim_e2_only = (not is_invoke) and (claimed_events == 2)
                out.append(
                    (OWNER, 2, claimed_events, act + 1, a_pub, h_after_a, h_after_b, claim_e2_only, False)
                )
        elif pc == 2:
            nh_a = h_after_a | (obs_or_snap if a_pub else 0)
            nh_b = h_after_b | (obs_or_snap if b_done else 0)
            out.append((word, 3, 0, act - 1, a_pub, nh_a, nh_b, False, False))
        elif pc == 3:
            if bug == "release_drops_concurrent_publish" or word == OWNER:
                out.append((0, 5, 0, act, a_pub, h_after_a, h_after_b, False, False))
            else:
                next_events = (
                    ((word & MASK) & ~1)
                    if bug == "drain_drops_e1"
                    else (word & MASK)
                )
                next_word = word if bug == "drain_keeps_events_livelock" else OWNER
                out.append(
                    (next_word, 2, next_events, act + 1, a_pub, h_after_a, h_after_b, False, True)
                )
        return out

    while q:
        st = q.popleft()
        word, apc, asnap, a_pub, b_done, cpc, csnap, act, h_after_a, h_after_b = st
        if act > 1:
            return False, f"Mutual exclusion violated in SerializedService (act={act})! {st}"
        if act == 1 and (word & OWNER) == 0:
            return False, f"Active handler running without OWNER_BIT set! {st}"
        if (apc == 2 and (((asnap & 1) != 0 and not a_pub) or ((asnap & 2) != 0 and not b_done))) or (
            cpc == 2 and (((csnap & 1) != 0 and not a_pub) or ((csnap & 2) != 0 and not b_done))
        ):
            return False, f"Handler observed unpublished/forged event bit! {st}"
        if b_done:
            saw_b_published = True

        nexts = []
        if apc < 5:
            for nw, napc, nasnap, nact, napub, nha, nhb, _, dloop in step_actor(
                word, apc, asnap, act, a_pub, b_done, h_after_a, h_after_b, True
            ):
                if dloop:
                    saw_drain_loop = True
                nexts.append((nw, napc, nasnap, napub, b_done, cpc, csnap, nact, nha, nhb))

        # Publish(E2) obeys @pre: an executor is currently active, or a subsequent
        # Invoke(E1) / Claim() is still pending to observe and drain state_.
        a_will_claim = apc == 0 or (apc == 1 and (asnap & OWNER) == 0 and (asnap & MASK) != 0)
        if b_done == 0 and ((word & OWNER) != 0 or a_will_claim or cpc == 0):
            nexts.append((word | 2, apc, asnap, a_pub, 1, cpc, csnap, act, h_after_a, h_after_b))

        if cpc < 5:
            for nw, ncpc, ncsnap, nact, napub, nha, nhb, ce2, dloop in step_actor(
                word, cpc, csnap, act, a_pub, b_done, h_after_a, h_after_b, False
            ):
                if ce2 and apc == 5:
                    saw_claim_only_e2 = True
                if dloop:
                    saw_drain_loop = True
                nexts.append((nw, apc, asnap, napub, b_done, ncpc, ncsnap, nact, nha, nhb))

        if not nexts:
            terminals += 1
            terminal_states.add(st)
            if apc != 5 or cpc != 5:
                return False, f"Actors did not terminate cleanly! {st}"
            if (word & OWNER) != 0:
                return False, f"Owner bit leaked at terminal! {st}"
            if (word & MASK) != 0:
                return False, f"Unserviced pending event bits stranded at terminal! {st}"
            if (h_after_a & 1) == 0:
                return False, f"Invoke(E1) completed without E1 ever being handled! {st}"
            if b_done and (h_after_b & 2) == 0:
                return False, f"Publish(E2) completed without E2 ever being handled! {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    rev_edges[nst] = []
                    q.append(nst)
                rev_edges[nst].append(st)

    # Universal termination (no livelock cycles such as Drain failing to clear events):
    can_terminate = set(terminal_states)
    rq = deque(can_terminate)
    while rq:
        cur = rq.popleft()
        for prev in rev_edges.get(cur, ()):
            if prev not in can_terminate:
                can_terminate.add(prev)
                rq.append(prev)
    if len(can_terminate) != len(visited):
        stranded = next(s for s in visited if s not in can_terminate)
        return False, f"SerializedService livelock / non-terminating cycle from {stranded}"

    if bug is None and not (saw_b_published and saw_claim_only_e2 and saw_drain_loop):
        return False, (
            f"SerializedService model missed coverage: b_pub={saw_b_published}, "
            f"claim_e2_only={saw_claim_only_e2}, drain_loop={saw_drain_loop}"
        )

    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


def main() -> None:
    ok_all = True
    checks = [
        ("ReadPort [no_input_1byte / DR16 offline]",
         lambda: check_readport("no_input_1byte")),
        ("ReadPort [race_3bytes + double cancel + ASYNC-42 + inert fast AsyncRequest]",
         lambda: check_readport("race_3bytes")),
        ("ReadPort [fast_paths_zero_tickets: inline/SIZE_ERR/ClearQueuedData]",
         lambda: check_readport_fast_paths_zero_tickets()),
        ("ReadPort [wrap_4reqs, 28-bit gen from 0x0FFFFFFD]",
         lambda: check_readport("wrap_4reqs", gen_bits=28)),
        ("SyncCoreBase::FinishSubmit [rejected submit]",
         lambda: check_sync_core_base("rejected")),
        ("SyncCoreBase::FinishSubmit [inline_ok / zero sem ops]",
         lambda: check_sync_core_base("inline_ok")),
        ("SyncCoreBase::FinishSubmit [slow / pre-CAS + tmo cancel/data + outer handle overwrite]",
         lambda: check_sync_core_base("slow")),
        ("SyncOrderedCore [2-detached A->B->C + FULL + 0-byte bypass]",
         lambda: check_sync_ordered_core()),
        ("GuardedCallbackBlock [3-state cross-context handoff + 2x same-stack reentry]",
         lambda: check_guarded_callback_model()),
        ("SerializedService [Invoke + Publish + Claim + Drain handoff]",
         lambda: check_serialized_service_model()),
    ]
    print("=== Positive Models (LibXR Stage 5 RW Async/Sync) ===")
    for name, fn in checks:
        passed, msg = fn()
        print(f"  {'OK  ' if passed else 'FAIL'} {name}: {msg}")
        ok_all = ok_all and passed

    negatives = [
        ("NEG-1  ReadPort no_gen_check",
         lambda: check_readport("race_3bytes", bug="no_gen_check")),
        ("NEG-2  ReadPort no_event_bit_on_claimed",
         lambda: check_readport("race_3bytes", bug="no_event_bit_on_claimed")),
        ("NEG-3  ReadPort no_claimed_cancel",
         lambda: check_readport("no_input_1byte", bug="no_claimed_cancel")),
        ("NEG-4  ReadPort cancel_while_copying_aborts",
         lambda: check_readport("race_3bytes", bug="cancel_while_copying_aborts")),
        ("NEG-5  ReadPort live_req_on_fast_complete",
         lambda: check_readport("race_3bytes", bug="live_req_on_fast_complete")),
        ("NEG-6  ReadPort callback_overwrites_req_slot",
         lambda: check_readport("race_3bytes", bug="callback_overwrites_req_slot")),
        ("NEG-7  ReadPort gen_wrap_2bit",
         lambda: check_readport("wrap_4reqs", gen_bits=2)),
        ("NEG-8  ReadPort setup_keeps_prev_gen",
         lambda: check_readport_fast_paths_zero_tickets(bug="setup_keeps_prev_gen")),
        ("NEG-9  ReadPort fast_path_consumes_ticket",
         lambda: check_readport_fast_paths_zero_tickets(bug="fast_path_consumes_ticket")),
        ("NEG-10 SyncCoreBase skip_wait_unbounded_on_timeout",
         lambda: check_sync_core_base("slow", bug="skip_wait_unbounded_on_timeout")),
        ("NEG-11 SyncCoreBase always_post_sem_on_complete",
         lambda: check_sync_core_base("slow", bug="always_post_sem_on_complete")),
        ("NEG-12 SyncCoreBase cancel_uses_outer_slot",
         lambda: check_sync_core_base("slow", bug="cancel_uses_outer_slot")),
        ("NEG-13 SyncOrderedCore wake_on_any_complete",
         lambda: check_sync_ordered_core(bug="wake_on_any_complete")),
        ("NEG-14 SyncOrderedCore forget_rollback_on_full",
         lambda: check_sync_ordered_core(bug="forget_rollback_on_full")),
        ("NEG-15 SyncOrderedCore zero_byte_through_core",
         lambda: check_sync_ordered_core(bug="zero_byte_through_core")),
        ("NEG-16 SyncOrderedCore timeout_skip_drain_on_lost_cas",
         lambda: check_sync_ordered_core(bug="timeout_skip_drain_on_lost_cas")),
        ("NEG-17 GuardedCallback drop_exit_handoff",
         lambda: check_guarded_callback_model(bug="drop_exit_handoff")),
        ("NEG-18 GuardedCallback unbounded_reentry_add",
         lambda: check_guarded_callback_model(bug="unbounded_reentry_add")),
        ("NEG-19 SerializedService release_drops_concurrent_publish",
         lambda: check_serialized_service_model(bug="release_drops_concurrent_publish")),
        ("NEG-20 SerializedService claim_ignores_owner_bit",
         lambda: check_serialized_service_model(bug="claim_ignores_owner_bit")),
        ("NEG-21 SerializedService claim_drops_e1",
         lambda: check_serialized_service_model(bug="claim_drops_e1")),
        ("NEG-22 SerializedService drain_drops_e1",
         lambda: check_serialized_service_model(bug="drain_drops_e1")),
        ("NEG-23 SerializedService claim_skips_only_e2",
         lambda: check_serialized_service_model(bug="claim_skips_only_e2")),
        ("NEG-24 SerializedService claim_forges_e2",
         lambda: check_serialized_service_model(bug="claim_forges_e2")),
        ("NEG-25 SerializedService drain_keeps_events_livelock",
         lambda: check_serialized_service_model(bug="drain_keeps_events_livelock")),
    ]
    print("\n=== Negative Controls (MUST FAIL) ===")
    for name, fn in negatives:
        passed, msg = fn()
        caught = not passed
        print(f"  {'CAUGHT' if caught else 'MISSED'} {name}: {msg}")
        ok_all = ok_all and caught

    print("\nALL_RW_ASYNC_MODEL_CHECKS_PASS=" + ("1" if ok_all else "0"))
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
