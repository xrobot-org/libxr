#!/usr/bin/env python3
"""
有界穷举状态空间验证（BFS + 真实单缺陷反例负控）/
Bounded exhaustive state-space verifier (with genuine single-defect
counterexample negative controls) for LibXR Stage 5 Bus (src/driver/bus.cpp):

  1) BusNode (bit 31 PERMISSION | 28-bit gen | 3-bit NodePhase: IDLE/PREPARING/PENDING/ACTIVE)
     + post-PENDING AsyncRequest + CancelNodeByGen vs Bus::Service claim:
     - TRANSFER 与 LOCK（取消回调传 nullptr 并触发 Kick），覆盖 peer X 完成与常驻 ACTIVE。
     - ASYNC-42 回调立即重提 YB（LOCK 授锁后带 PERMISSION=1）与无权限 peer Z。
     - AsyncRequest 仅在 PENDING 发布后才返回（消除 Stage 4 PREPARING 早期暴露句柄竞态）。
     - 拆分 CancelNodeByGen 的槽位释放（node.state_ = IDLE）与取消回调投递为两个可交错步骤。
     - WRAP4 从 GEN_MASK - 2 (0x0FFFFFFD) 起步，YA->YB->YC->YD 真正穿越
       0x0FFFFFFE -> 0x0FFFFFFF -> 1 -> 2（跳过 0），延迟 Cancel(YA) 对比 28-bit 与 2-bit 回绕。

  2) SyncLockCore handshake (FinishLockSubmit / BusLockGuard):
     - rejected (!req.Ok()) 与 inline_ok 均零信号量操作。
     - slow: lock_ 写入后 NotifyComplete，超时取消返 nullptr vs 数据/授锁胜出，终态 sem == 0。

  3) Dual-caller Bus::Acquire race on the SAME permanent BusNode:
     - 证明 Acquire 在 Claim 后的二次 Owns() 回滚守卫，避免竞争者把 PENDING 挂到已持锁节点上。

  4) Unified 3-device (D0 -> D1 -> D2 -> D0) BusLock lifecycle:
     - ACTIVE D0 + 回调重提 + Migrate(D0 -> D2) + Unlock() RELEASING 延迟释放 + cursor_ 轮询。

  5) Bus::Service 读取 lock_state_ -> anchor_ 与 BusLock::Unlock() 的并发竞态：
     - 验证 RELEASING 延迟释放避免非原子清零 anchor_ 导致空指针解引用。

  6) CancelNodeByGen 槽位释放与回调投递拆分后的并发竞态：
     - 取消方完成 CAS PENDING->PREPARING->IDLE 并释放槽位后暂停在回调之前，
       外部线程提交新请求 B，Bus::Service() 完成 B，陈旧票据取消尝试并发抵达，
       随后取消回调与 B 的正常回调及回调内跟进重提 A2 任意交错。
"""

from collections import deque
import sys
from typing import Callable, Set, Tuple


class InvariantViolation(Exception):
    pass


def next_gen(gen: int, gen_bits: int = 28) -> int:
    """生成 1..(2^N - 1) 内的非零代次票据，回绕时跳过 0。
    Advance a 28-bit (or N-bit) generation counter in 1..(2^N - 1), skipping 0."""
    max_gen = (1 << gen_bits) - 1
    return (gen % max_gen) + 1


# ============================================================================
# Model 1: BusNode (PERMISSION | 28-bit gen | NodePhase) + post-PENDING handle
# ============================================================================
BN_IDLE = 0
BN_PREPARING = 1
BN_PENDING = 2
BN_ACTIVE = 3
BN_CLAIMED = 4  # CancelNodeByGen 独占撤回期（对应 bus.cpp 中 PENDING->PREPARING->IDLE）


def check_busnode(
    kind: str = "TRANSFER",
    x_stays_active: bool = False,
    bug: str = None,
    gen_bits: int = 28,
) -> Tuple[bool, str]:
    """验证 Stage 5 BusNode 生命周期、28-bit 票据与 CancelNodeByGen vs Service 竞争。
    Verify Stage 5 BusNode phases, 28-bit ticket, and CancelNodeByGen vs Service claim."""
    init_gen = (1 << gen_bits) - 3 if kind == "WRAP4" else 0
    last_rid = 4 if kind == "WRAP4" else 2
    res_init = tuple((0, 0, 0) for _ in range(last_rid))  # (res, cnt, got_lock)
    init = (init_gen, BN_IDLE, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, res_init)
    saw_gens = set()
    wrap_edges = set()
    saw_stale_cancel_after_wrap = False
    saw_cancel_cb_after_idle = False

    def update_res(res_t, rid: int, res: int, got_lock: int):
        lst = list(res_t)
        _, n0, _ = lst[rid - 1]
        lst[rid - 1] = (res, n0 + 1, got_lock)
        return tuple(lst)

    def deliver_bus(st, rid: int, res: int, got_lock: int):
        (gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
         sub_pc, svc_pc, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
         can_saved_rid, res_t) = st
        res_t = update_res(res_t, rid, res, got_lock)
        assert phase == BN_IDLE, f"Node not IDLE before cb! phase={phase}"
        if rid < last_rid:
            # ASYNC-42：回调内立即重提 rid+1（LOCK 成功后携带 PERMISSION=1）
            prev_g = gen
            gen = next_gen(gen, gen_bits)
            saw_gens.add(gen)
            if prev_g != 0:
                wrap_edges.add((prev_g, gen))
            phase = BN_PENDING
            perm = got_lock
            active_req = rid + 1
        return (gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
                sub_pc, svc_pc, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
                can_saved_rid, res_t)

    visited = {init}
    q = deque([init])
    terminals = 0

    while q:
        st = q.popleft()
        (gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
         sub_pc, svc_pc, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
         can_saved_rid, res_t) = st

        if active_req != 0 and phase == BN_PENDING and gen == 0:
            return False, f"Zero generation assigned to active req {active_req}! {st}"
        for idx, (r_res, r_cnt, r_lock) in enumerate(res_t):
            rid = idx + 1
            if r_cnt > 1:
                return False, f"Double completion on req {rid}! {st}"
            if rid >= 2 and r_res in (2, 3):
                return False, f"Req {rid} wrongly cancelled by stale Cancel(YA)! {st}"
            if r_lock == 1 and r_res != 1:
                return False, f"Non-OK result returned non-null BusLock! {st}"
        if lock_held == 1 and res_t[0][1] == 1 and res_t[0][2] == 0:
            return False, f"LEAKED BusLock! {st}"
        if can_x == 1 and res_t[0][0] == 1:
            return False, (
                f"Cancel fired while peer X was active, yet YA still "
                f"started/granted OK (got_lock={res_t[0][2]})! {st}"
            )

        nexts = []

        # 1. Peer X completes hardware transfer (unless stuck active)
        if x_active == 1 and not x_stays_active:
            nexts.append((gen, phase, perm, active_req, 0, lock_held, z_pend, kicked,
                          sub_pc, svc_pc, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
                          can_saved_rid, res_t))

        # 2. Submitter YA steps (IDLE -> PREPARING -> PENDING -> return AsyncRequest)
        if sub_pc == 0:
            if phase == BN_IDLE:
                ng = next_gen(gen, gen_bits)
                if bug == "bus_preparing_early_token":
                    # Stage 4 缺陷：PREPARING 期间提前暴露句柄
                    nexts.append((ng, BN_PREPARING, 0, 1, x_active, lock_held, z_pend, kicked,
                                  1, svc_pc,
                                  1 if can1_pc == 0 else can1_pc,
                                  1 if (kind != "WRAP4" and can2_pc == 0) else can2_pc,
                                  ng, ng, can_x, can_saved_rid, res_t))
                else:
                    # Stage 5：PREPARING 期间外部无句柄；票据在进入 PENDING 时对外发布
                    nexts.append((0, BN_PREPARING, 0, 1, x_active, lock_held, z_pend, kicked,
                                  1, svc_pc, can1_pc, can2_pc, ng, 0, can_x,
                                  can_saved_rid, res_t))
        elif sub_pc == 1:
            # 写入节点字段并发布 PENDING + 28-bit 票据，此时仍未向调用者返回句柄
            saw_gens.add(ya_ret_v)
            if init_gen != 0:
                wrap_edges.add((init_gen, ya_ret_v))
            nexts.append((ya_ret_v, BN_PENDING, 0, 1, x_active, lock_held, z_pend, kicked,
                          2, svc_pc, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
                          can_saved_rid, res_t))
        elif sub_pc == 2:
            # 仅在 PENDING 发布之后才返回 AsyncRequest(&node, Kind::EXTERNAL, ya_ret_v)
            nexts.append((gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
                          3, svc_pc,
                          1 if can1_pc == 0 else can1_pc,
                          1 if (kind != "WRAP4" and can2_pc == 0) else can2_pc,
                          ya_ret_v, ya_ret_v if req_ya_h == 0 else req_ya_h, can_x,
                          can_saved_rid, res_t))

        # 3. Bus::Service claims PENDING node
        if x_active == 0 and svc_pc == 0:
            if phase == BN_PENDING:
                if active_req == 1 and kind == "LOCK":
                    nexts.append((gen, BN_ACTIVE, 0, active_req, x_active, 1, z_pend, kicked,
                                  sub_pc, 1, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
                                  can_saved_rid, res_t))
                elif lock_held == 0 or perm == 1:
                    nexts.append((gen, BN_ACTIVE, 0, active_req, x_active, lock_held, z_pend, kicked,
                                  sub_pc, 1, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
                                  can_saved_rid, res_t))
            if z_pend == 1 and lock_held == 0:
                nexts.append((gen, phase, perm, active_req, x_active, lock_held, 0, kicked,
                              sub_pc, svc_pc, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
                              can_saved_rid, res_t))
        elif svc_pc == 1:
            if phase != BN_ACTIVE:
                return False, f"ACTIVE node clobbered out from under Bus::Service (phase={phase})! {st}"
            got_lock = 1 if (active_req == 1 and kind == "LOCK") else 0
            mid = (gen, BN_IDLE, 0, 0, x_active, lock_held, z_pend, kicked,
                   sub_pc, 0, can1_pc, can2_pc, ya_ret_v, req_ya_h, can_x,
                   can_saved_rid, res_t)
            nexts.append(deliver_bus(mid, active_req, 1, got_lock))

        # 4. Double concurrent CancelNodeByGen(req_YA): can1=TIMEOUT, can2=ABORTED
        #    Step 1: CAS PENDING -> BN_CLAIMED
        #    Step 2: snapshot req + release slot (node.state_ = IDLE) + Kick
        #    Step 3: invoke cancel callback (interleavable with Service / peer Z / other cancel)
        def step_can(cpc: int, res_code: int, is_c1: bool):
            nonlocal saw_stale_cancel_after_wrap, saw_cancel_cb_after_idle
            if cpc == 1:
                gen_match = True if bug == "no_gen_check" else (req_ya_h != 0 and gen == req_ya_h)
                new_can_x = 1 if (x_active == 1 and req_ya_h != 0 and active_req == 1) else can_x
                if not gen_match:
                    if (
                        kind == "WRAP4"
                        and active_req == 4
                        and phase == BN_PENDING
                        and gen == 2
                    ):
                        saw_stale_cancel_after_wrap = True
                    nc1 = 4 if is_c1 else can1_pc
                    nc2 = can2_pc if is_c1 else 4
                    nexts.append((gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
                                  sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, can_x,
                                  can_saved_rid, res_t))
                elif phase == BN_PENDING:
                    if bug == "wait_for_service_while_x_active" and x_active == 1:
                        nc1 = 4 if is_c1 else can1_pc
                        nc2 = can2_pc if is_c1 else 4
                        nexts.append((gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
                                      sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, new_can_x,
                                      can_saved_rid, res_t))
                    else:
                        nc1 = 2 if is_c1 else can1_pc
                        nc2 = can2_pc if is_c1 else 2
                        nexts.append((gen, BN_CLAIMED, 0, active_req, x_active, lock_held, z_pend, kicked,
                                      sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, new_can_x,
                                      can_saved_rid, res_t))
                elif phase == BN_PREPARING:
                    nc1 = 4 if is_c1 else can1_pc
                    nc2 = can2_pc if is_c1 else 4
                    nexts.append((gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
                                  sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, new_can_x,
                                  can_saved_rid, res_t))
                elif phase == BN_ACTIVE and bug == "cancel_steals_active_lock":
                    nc1 = 4 if is_c1 else can1_pc
                    nc2 = can2_pc if is_c1 else 4
                    mid = (gen, BN_IDLE, 0, 0, x_active, lock_held, z_pend, 1,
                           sub_pc, 0, nc1, nc2, ya_ret_v, req_ya_h, can_x,
                           can_saved_rid, res_t)
                    nexts.append(deliver_bus(mid, active_req, res_code, 0))
                elif phase == BN_ACTIVE and bug == "cancel_without_cas":
                    # 无 CAS 直接覆写节点为 IDLE 并投递取消回调，未停止在途 Bus::Service
                    nc1 = 4 if is_c1 else can1_pc
                    nc2 = can2_pc if is_c1 else 4
                    mid = (gen, BN_IDLE, 0, 0, x_active, lock_held, z_pend, 1,
                           sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, can_x,
                           can_saved_rid, res_t)
                    nexts.append(deliver_bus(mid, active_req, res_code, 0))
                else:
                    nc1 = 4 if is_c1 else can1_pc
                    nc2 = can2_pc if is_c1 else 4
                    nexts.append((gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
                                  sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, can_x,
                                  can_saved_rid, res_t))
            elif cpc == 2:
                # 仅快照 req + 释放槽位 (node.state_ = IDLE) + Kick，回调延后到 cpc == 3
                assert phase == BN_CLAIMED, f"Unexpected phase at slot release: {phase}"
                nc1 = 3 if is_c1 else can1_pc
                nc2 = can2_pc if is_c1 else 3
                nexts.append((gen, BN_IDLE, 0, 0, x_active, lock_held, z_pend, 1,
                              sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, can_x,
                              active_req, res_t))
            elif cpc == 3:
                # 独立回调投递步骤（槽位已在 cpc == 2 释放，可能已与 Service/peer Z/另一取消交错）
                if phase == BN_IDLE:
                    saw_cancel_cb_after_idle = True
                nc1 = 4 if is_c1 else can1_pc
                nc2 = can2_pc if is_c1 else 4
                mid = (gen, phase, perm, active_req, x_active, lock_held, z_pend, kicked,
                       sub_pc, svc_pc, nc1, nc2, ya_ret_v, req_ya_h, can_x,
                       0, res_t)
                nexts.append(deliver_bus(mid, can_saved_rid, res_code, 0))

        step_can(can1_pc, 2, True)
        if kind != "WRAP4":
            step_can(can2_pc, 3, False)

        if not nexts:
            terminals += 1
            if can1_pc not in (0, 4) or can2_pc not in (0, 4) or can_saved_rid != 0:
                return False, f"Terminal cancel state incomplete (can1={can1_pc}, can2={can2_pc}): {st}"
            if res_t[0][1] != 1:
                return False, f"Terminal YA never completed! {st}"
            if x_stays_active:
                if res_t[0][0] not in (2, 3) or kicked != 1:
                    return False, f"Terminal YA not cancelled with Kick while X active! {st}"
            else:
                if res_t[last_rid - 1][1] != 1:
                    return False, f"Terminal req {last_rid} never completed! {st}"
            if phase not in (BN_IDLE, BN_PENDING):
                return False, f"Terminal node stuck in phase {phase}: {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    q.append(nst)

    if bug is None:
        if not saw_cancel_cb_after_idle:
            return False, "Missing coverage: cancel callback after split IDLE release never reached!"
        if kind == "WRAP4" and gen_bits == 28:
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
                return False, "Missing coverage: stale pre-wrap Cancel(YA) never raced post-wrap YD!"
            return True, (
                f"PASS ({len(visited)} states, {terminals} terminals, "
                "wrap=0x0FFFFFFD->0x0FFFFFFE->0x0FFFFFFF->1->2)"
            )

    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


# ============================================================================
# Model 2: SyncLockCore handshake (FinishCustomSubmit / FinishLockSubmit)
# ============================================================================
SC_SUBMITTING = 0
SC_WAITING = 1
SC_COMPLETED = 2


def check_sync_lock_core(mode: str = "slow", bug: str = None) -> Tuple[bool, str]:
    """验证 SyncLockCore 与 BusLockGuard 握手契约（rejected/inline_ok/slow）。
    Verify SyncLockCore handshake and BusLockGuard ownership across rejected, inline_ok, and slow paths."""
    # lock_slot: 0=nullptr, 1=&lock_
    if mode == "rejected":
        init = (SC_SUBMITTING, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0)
    elif mode == "inline_ok":
        init = (SC_COMPLETED, 1, 1, 0, 0, 0, 2, 0, 1, 0, 0)
    elif mode == "slow":
        init = (SC_SUBMITTING, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0)
    else:
        raise ValueError(f"Unknown mode: {mode}")

    visited = {init}
    q = deque([init])
    terminals = 0
    saw_pre_cas = False
    saw_tmo_cancel = False
    saw_tmo_grant = False

    while q:
        st = q.popleft()
        (core_state, res_slot, lock_slot, sem, sem_ops, req_state,
         cb_pc, t_pc, cb_cnt, ret_ec, ret_lock) = st

        if sem < 0:
            return False, f"Negative semaphore! {st}"
        if cb_cnt > 1:
            return False, f"Double callback completion! {st}"
        if mode in ("rejected", "inline_ok") and sem_ops != 0:
            return False, f"Expected zero sem ops for {mode}, got {sem_ops}! {st}"
        if ret_ec != 0 and ret_ec != 1 and ret_lock != 0:
            return False, f"BusLockGuard returned non-null lock on error {ret_ec}! {st}"

        nexts = []

        # 1. Backend / CancelNodeByGen completion (write lock_, then NotifyComplete)
        if mode == "slow":
            if cb_pc == 0:
                if req_state == 1:
                    nexts.append((core_state, 1, 1, sem, sem_ops, 3, 1, t_pc, cb_cnt + 1, ret_ec, ret_lock))
                elif req_state == 2:
                    # Cancel wins -> TIMEOUT, nullptr
                    nexts.append((core_state, 2, 0, sem, sem_ops, 3, 1, t_pc, cb_cnt + 1, ret_ec, ret_lock))
                    # Grant wins -> OK, &lock_
                    nexts.append((core_state, 1, 1, sem, sem_ops, 3, 1, t_pc, cb_cnt + 1, ret_ec, ret_lock))
            elif cb_pc == 1:
                should_post = (core_state == SC_WAITING) or (bug == "always_post_sem_on_complete")
                nsem = sem + (1 if should_post else 0)
                nops = sem_ops + (1 if should_post else 0)
                nexts.append((SC_COMPLETED, res_slot, lock_slot, nsem, nops, req_state, 2, t_pc, cb_cnt, ret_ec, ret_lock))

        # 2. Caller thread FinishLockSubmit / FinishCustomSubmit
        def make_guard(ec: int, lk: int) -> Tuple[int, int]:
            if bug == "return_lock_on_timeout" and ec == 2:
                return (ec, 1)
            return (ec, lk if ec == 1 else 0)

        if t_pc == 0:
            if mode == "rejected":
                gec, glk = make_guard(3, lock_slot)
                nexts.append((core_state, res_slot, lock_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, gec, glk))
            elif mode == "inline_ok":
                gec, glk = make_guard(res_slot, lock_slot)
                nexts.append((core_state, res_slot, lock_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, gec, glk))
            else:
                if core_state == SC_SUBMITTING:
                    nexts.append((SC_WAITING, res_slot, lock_slot, sem, sem_ops, req_state, cb_pc, 1, cb_cnt, ret_ec, ret_lock))
                else:
                    saw_pre_cas = True
                    gec, glk = make_guard(res_slot, lock_slot)
                    nexts.append((core_state, res_slot, lock_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, gec, glk))
        elif t_pc == 1:
            if sem > 0:
                gec, glk = make_guard(res_slot, lock_slot)
                nexts.append((core_state, res_slot, lock_slot, sem - 1, sem_ops + 1, req_state, cb_pc, 4, cb_cnt, gec, glk))
            nexts.append((core_state, res_slot, lock_slot, sem, sem_ops, req_state, cb_pc, 2, cb_cnt, ret_ec, ret_lock))
        elif t_pc == 2:
            nreq = 2 if req_state == 1 else req_state
            nexts.append((core_state, res_slot, lock_slot, sem, sem_ops, nreq, cb_pc, 3, cb_cnt, ret_ec, ret_lock))
        elif t_pc == 3:
            if bug == "skip_wait_unbounded_on_timeout":
                gec, glk = make_guard(2, lock_slot)
                nexts.append((core_state, res_slot, lock_slot, sem, sem_ops, req_state, cb_pc, 4, cb_cnt, gec, glk))
            elif sem > 0:
                if res_slot == 2:
                    saw_tmo_cancel = True
                elif res_slot == 1:
                    saw_tmo_grant = True
                gec, glk = make_guard(res_slot, lock_slot)
                nexts.append((core_state, res_slot, lock_slot, sem - 1, sem_ops + 1, req_state, cb_pc, 4, cb_cnt, gec, glk))

        if not nexts:
            terminals += 1
            if t_pc != 4 or cb_pc != 2 or sem != 0:
                return False, f"Unclean terminal state (t_pc={t_pc}, cb_pc={cb_pc}, sem={sem})! {st}"
            if mode == "rejected" and (ret_ec != 3 or ret_lock != 0 or cb_cnt != 0):
                return False, f"Rejected SyncLockCore invariant failed! {st}"
            if mode == "inline_ok" and (ret_ec != 1 or ret_lock != 1 or cb_cnt != 1):
                return False, f"Inline OK SyncLockCore invariant failed! {st}"
            if mode == "slow":
                if cb_cnt != 1 or ret_ec != res_slot or ret_lock != (1 if ret_ec == 1 else 0):
                    return False, f"Slow SyncLockCore mismatch! {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    q.append(nst)

    if mode == "slow" and bug is None and not (saw_pre_cas and saw_tmo_cancel and saw_tmo_grant):
        return False, f"Missing coverage: pre_cas={saw_pre_cas}, tmo_cancel={saw_tmo_cancel}, tmo_grant={saw_tmo_grant}"
    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


# ============================================================================
# Model 3: Dual-caller Bus::Acquire race on the SAME permanent BusNode
# ============================================================================
def explore_two_caller_same_node_acquire(bad_omit_post_claim_owns_check: bool = False) -> int:
    """验证两个并发 Acquire(D0) 竞争者在同一永久节点上的二次 Owns() 回滚守卫。
    Verify the post-Claim Owns() rollback guard when two callers race on the same BusNode."""
    # (node_phase, lock_state, a_pc, b_pc, svc_pc)
    start = ("PENDING_LOCK_A", "FREE", "WAIT_LOCK", "CHECK1", "QUEUED")
    visited: Set[Tuple] = {start}
    q = deque([start])

    while q:
        st = q.popleft()
        node_phase, lock_state, a_pc, b_pc, svc_pc = st

        if lock_state == "HELD_BY_A" and node_phase == "PENDING_LOCK_B":
            raise InvariantViolation(
                "Caller B omitted post-Claim Owns() check and published PENDING_LOCK_B "
                "on A's owned BusNode!"
            )

        nexts = []
        if svc_pc == "QUEUED" and node_phase == "PENDING_LOCK_A":
            nexts.append(("IDLE", "HELD_BY_A", "GOT_LOCK", b_pc, "GRANTED_A"))

        if a_pc == "GOT_LOCK":
            # A 持锁后需能立即使用同一 BusNode 提交带权限传输（要求节点保持 IDLE）
            if node_phase == "IDLE":
                nexts.append(("IDLE", "FREE", "UNLOCKED_EXIT", b_pc, svc_pc))

        if b_pc == "CHECK1":
            if lock_state == "HELD_BY_A":
                nexts.append((node_phase, lock_state, a_pc, "EXITED_BUSY", svc_pc))
            else:
                nexts.append((node_phase, lock_state, a_pc, "DO_CLAIM", svc_pc))
        elif b_pc == "DO_CLAIM":
            if node_phase == "IDLE":
                nexts.append(("PREPARING_B", lock_state, a_pc, "CHECK2_OWNS", svc_pc))
            else:
                nexts.append((node_phase, lock_state, a_pc, "EXITED_BUSY", svc_pc))
        elif b_pc == "CHECK2_OWNS":
            if bad_omit_post_claim_owns_check:
                nexts.append((node_phase, lock_state, a_pc, "PUBLISH_B", svc_pc))
            elif lock_state == "HELD_BY_A":
                nexts.append(("IDLE", lock_state, a_pc, "EXITED_BUSY", svc_pc))
            else:
                nexts.append((node_phase, lock_state, a_pc, "PUBLISH_B", svc_pc))
        elif b_pc == "PUBLISH_B":
            nexts.append(("PENDING_LOCK_B", lock_state, a_pc, "WAIT_LOCK_B", svc_pc))

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)
    return len(visited)


# ============================================================================
# Model 4: Unified 3-device (D0->D1->D2->D0) Lock, Migrate, Unlock & Cursor
# ============================================================================
def explore_3device_lock_migrate_unlock(
    bad_callback_before_slot_free: bool = False,
    bad_migrate_ignores_busy_target: bool = False,
    bad_skip_cursor_on_unlock: bool = False,
    bad_release_skips_pending_perm: bool = False,
    bad_drop_cs_before_drain: bool = False,
    bad_free_on_drain_claim: bool = False,
    bad_omit_releasing_drain: bool = False,
    bad_omit_releasing_cancel: bool = False,
) -> int:
    """验证 3 设备环形链表上的 BusLock 持锁隔离、Migrate 校验、RELEASING 排空与 cursor_ 轮询。
    Verify 3-device BusLock mutual exclusion, Migrate target checks, RELEASING drain of
    admitted PENDING_PERM transfers (plus manual CS persistence/release), and cursor_ handoff."""
    # (s0, s1, s2, lock_state, anchor, cursor, active, hw_ready, cb_phase, migrated_d2,
    #  manual_cs, active_is_perm, drain_needs_cs)
    seeds = [
        ("ACTIVE", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "D0", False, "NONE", False, False, True, False),
        ("ACTIVE", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "D0", False, "NONE", False, True, True, True),
        ("PENDING_PERM", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "NONE", False, "NONE", False, False, False, False),
        ("PENDING_PERM", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "NONE", False, "NONE", False, True, False, False),
        ("FREE", "PENDING_UNOWNED", "FREE", "HELD", "D0", "D0", "NONE", False, "NONE", False, False, False, False),
        ("FREE", "PENDING_UNOWNED", "PENDING_UNOWNED", "HELD", "D0", "D0", "NONE", False, "NONE", False, False, False, False),
    ]
    visited: Set[Tuple] = set(seeds)
    q = deque(seeds)

    while q:
        st = q.popleft()
        (s0, s1, s2, lock_state, anchor, cursor, active, hw_ready, cb_phase,
         migrated_d2, manual_cs, active_is_perm, drain_needs_cs) = st
        slots = {"D0": s0, "D1": s1, "D2": s2}

        if sum(1 for v in slots.values() if v == "ACTIVE") > 1:
            raise InvariantViolation(f"Mutual exclusion violated: simultaneous ACTIVE transfers {slots}")
        if lock_state in ("HELD", "RELEASING") and active != "NONE" and active != anchor:
            raise InvariantViolation(
                f"Lock isolation violated: unowned {active} ran while lock {lock_state} on {anchor}"
            )
        if lock_state == "FREE" and "PENDING_PERM" in slots.values():
            raise InvariantViolation(
                f"RELEASING->FREE bypassed an admitted PENDING_PERM transfer: {st}"
            )
        if active_is_perm and lock_state == "FREE":
            raise InvariantViolation(
                f"Draining permitted transfer prematurely transitioned to FREE: {st}"
            )
        if active_is_perm and drain_needs_cs and not manual_cs:
            raise InvariantViolation(
                f"Manual CS deasserted before permitted transfer finished: {st}"
            )
        if manual_cs and lock_state == "FREE":
            raise InvariantViolation(
                f"Manual CS remained asserted after Bus became FREE: {st}"
            )
        if cb_phase == "RESUBMIT_GOT_BUSY":
            raise InvariantViolation("Callback immediate resubmit failed with BUSY (slot not cleared before callback)")
        if migrated_d2 and s2 == "PENDING_UNOWNED":
            raise InvariantViolation("Migrate moved anchor onto target D2 holding PENDING_UNOWNED request!")

        nexts = []

        def mk(ns0=s0, ns1=s1, ns2=s2, ls=lock_state, anc=anchor, cur=cursor,
               act=active, hr=hw_ready, cbp=cb_phase, mig=migrated_d2, mcs=manual_cs,
               aip=active_is_perm, dnc=drain_needs_cs):
            return (ns0, ns1, ns2, ls, anc, cur, act, hr, cbp, mig, mcs, aip, dnc)

        if lock_state == "HELD" and cb_phase == "NONE":
            nexts.append(mk(ls="RELEASING"))
            anc_slot = slots[anchor]
            if active == "NONE" and anc_slot not in ("PENDING_PERM", "ACTIVE"):
                nexts.append(mk(mcs=not manual_cs))
            if anchor == "D2" and migrated_d2 and s2 == "FREE":
                nexts.append(mk(ns2="PENDING_PERM"))

        allow_cancel = (lock_state == "HELD") or (
            lock_state == "RELEASING" and not bad_omit_releasing_cancel
        )
        if allow_cancel and anchor in slots and slots[anchor] == "PENDING_PERM":
            if anchor == "D0":
                nexts.append(mk(ns0="FREE"))
            elif anchor == "D2":
                nexts.append(mk(ns2="FREE"))

        if lock_state == "HELD" and anchor == "D0" and not migrated_d2 and cb_phase == "NONE":
            source_busy = (s0 == "PENDING_PERM" or s0 == "ACTIVE")
            if active == "NONE" and not source_busy and not manual_cs:
                if bad_migrate_ignores_busy_target or s2 == "FREE":
                    nexts.append(mk(anc="D2", mig=True))

        if cb_phase == "RESUBMIT_CHECK":
            if s0 != "FREE":
                nexts.append(mk(cbp="RESUBMIT_GOT_BUSY"))
            else:
                nexts.append(mk(ns0="PENDING_PERM", cbp="NONE"))
                nexts.append(mk(cbp="NONE"))

        if active != "NONE" and not hw_ready:
            nexts.append(mk(hr=True))

        if active != "NONE" and hw_ready:
            if active == "D0":
                if bad_callback_before_slot_free:
                    nexts.append(mk(act="NONE", hr=False, cbp="RESUBMIT_CHECK", aip=False, dnc=False))
                else:
                    nexts.append(mk(ns0="FREE", act="NONE", hr=False, aip=False, dnc=False,
                                    cbp="RESUBMIT_CHECK" if lock_state == "HELD" else "NONE"))
            elif active == "D1":
                nexts.append(mk(ns1="FREE", act="NONE", hr=False, aip=False, dnc=False))
            else:
                nexts.append(mk(ns2="FREE", act="NONE", hr=False, aip=False, dnc=False))
        elif active == "NONE":
            eff_ls = lock_state
            eff_anc = anchor
            eff_cur = cursor
            eff_mcs = manual_cs
            drained_perm = False
            if lock_state == "RELEASING":
                if (not bad_release_skips_pending_perm) and anchor in slots and slots[anchor] == "PENDING_PERM":
                    drained_perm = True
                    if not bad_omit_releasing_drain:
                        next_mcs = False if bad_drop_cs_before_drain else manual_cs
                        next_ls = "FREE" if bad_free_on_drain_claim else "RELEASING"
                        if anchor == "D0":
                            nexts.append(mk(ns0="ACTIVE", ls=next_ls, cur="D0", act="D0", hr=False,
                                            mcs=next_mcs, aip=True, dnc=manual_cs))
                        elif anchor == "D1":
                            nexts.append(mk(ns1="ACTIVE", ls=next_ls, cur="D1", act="D1", hr=False,
                                            mcs=next_mcs, aip=True, dnc=manual_cs))
                        else:
                            nexts.append(mk(ns2="ACTIVE", ls=next_ls, cur="D2", act="D2", hr=False,
                                            mcs=next_mcs, aip=True, dnc=manual_cs))
                else:
                    eff_ls = "FREE"
                    eff_anc = "NONE"
                    eff_mcs = False
                    if not bad_skip_cursor_on_unlock:
                        eff_cur = anchor

            if drained_perm:
                pass
            elif eff_ls == "HELD":
                if eff_anc == "D0" and s0 == "PENDING_PERM":
                    nexts.append(mk(ns0="ACTIVE", ls=eff_ls, anc=eff_anc, cur="D0", act="D0",
                                    hr=False, aip=True, dnc=manual_cs))
                elif eff_anc == "D2" and s2 == "PENDING_PERM":
                    nexts.append(mk(ns2="ACTIVE", ls=eff_ls, anc=eff_anc, cur="D2", act="D2",
                                    hr=False, aip=True, dnc=manual_cs))
                elif (eff_ls, eff_anc, eff_cur, eff_mcs) != (lock_state, anchor, cursor, manual_cs):
                    nexts.append(mk(ls=eff_ls, anc=eff_anc, cur=eff_cur, mcs=eff_mcs))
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
                    if migrated_d2 and lock_state == "RELEASING" and s0 == "PENDING_UNOWNED" and picked != "D0":
                        raise InvariantViolation(
                            f"Unlock after Migrate(D0->D2) picked {picked} instead of D0 (cursor={eff_cur})!"
                        )
                    if picked == "D0":
                        nexts.append(mk(ns0="ACTIVE", ls="FREE", anc="NONE", cur="D0", act="D0",
                                        hr=False, mig=False, mcs=False, aip=False, dnc=False))
                    elif picked == "D1":
                        nexts.append(mk(ns1="ACTIVE", ls="FREE", anc="NONE", cur="D1", act="D1",
                                        hr=False, mig=False, mcs=False, aip=False, dnc=False))
                    else:
                        nexts.append(mk(ns2="ACTIVE", ls="FREE", anc="NONE", cur="D2", act="D2",
                                        hr=False, mig=False, mcs=False, aip=False, dnc=False))
                elif (eff_ls, eff_anc, eff_cur, eff_mcs) != (lock_state, anchor, cursor, manual_cs):
                    nexts.append(mk(ls=eff_ls, anc=eff_anc, cur=eff_cur, mig=False, mcs=eff_mcs))

        if migrated_d2 and lock_state == "HELD" and s0 == "FREE" and s1 == "PENDING_UNOWNED":
            nexts.append(mk(ns0="PENDING_UNOWNED"))

        # Transition-level verification for RELEASING states via exact full-tuple
        # successor sets (catches any field corruption, extra illegal transition,
        # lost transition, or multi-state cycle in the RELEASING path):
        def with_slot(dev: str, val: str, **kw) -> Tuple:
            slot_kw = {"D0": "ns0", "D1": "ns1", "D2": "ns2"}[dev]
            kw[slot_kw] = val
            return mk(**kw)

        # 1) When Unlock fires (HELD -> RELEASING), every field except lock_state must
        #    remain unchanged.
        if lock_state == "HELD" and cb_phase == "NONE":
            rel_succs = [ns for ns in nexts if ns[3] == "RELEASING"]
            if rel_succs != [mk(ls="RELEASING")]:
                raise InvariantViolation(
                    f"Unlock transition altered slots/anchor/CS/active state: {st} -> {rel_succs}"
                )
        # 2) Every reachable RELEASING + PENDING_PERM + idle state must emit EXACTLY
        #    {cancel_succ, drain_succ} with all non-target slots and fields preserved.
        if lock_state == "RELEASING" and active == "NONE" and anchor in slots and slots[anchor] == "PENDING_PERM":
            expected_pair = {
                with_slot(anchor, "FREE"),
                with_slot(anchor, "ACTIVE", cur=anchor, act=anchor, hr=False, aip=True, dnc=manual_cs),
            }
            if len(nexts) != 2 or set(nexts) != expected_pair:
                raise InvariantViolation(
                    f"Missing or illegal RELEASING PENDING_PERM transitions: {st} -> {nexts}"
                )
        # 3) Every reachable RELEASING + active state must emit EXACTLY the single
        #    strict forward-progress successor (hw_ready: False->True, or completion
        #    clearing active slot & active_is_perm while preserving RELEASING/anchor/CS).
        if lock_state == "RELEASING" and active != "NONE":
            expected_active = (
                [mk(hr=True)]
                if not hw_ready
                else [with_slot(active, "FREE", act="NONE", hr=False, aip=False, dnc=False)]
            )
            if nexts != expected_active:
                raise InvariantViolation(
                    f"Illegal or stalled RELEASING active transition: {st} -> {nexts}"
                )

        if not nexts:
            if (
                lock_state != "FREE"
                or active != "NONE"
                or manual_cs
                or any(v != "FREE" for v in slots.values())
            ):
                raise InvariantViolation(f"Unclean/stalled terminal state: {st}")
        else:
            for ns in nexts:
                if ns not in visited:
                    visited.add(ns)
                    q.append(ns)

    return len(visited)


# ============================================================================
# Model 5: Service lock_state_ -> anchor_ load race vs BusLock::Unlock()
# ============================================================================
def explore_service_unlock_anchor_race(bad_direct_clear_in_unlock: bool = False) -> int:
    """验证 Bus::Service 依次读取 lock_state_ 与 anchor_ 时 RELEASING 延迟释放的安全性。
    Verify RELEASING deferral prevents non-atomic Unlock() from nulling anchor_ mid-Service."""
    start = ("HELD", "D0", "D0", True, "LOAD_LOCK", False, "UNSET")
    visited: Set[Tuple] = {start}
    q = deque([start])

    while q:
        st = q.popleft()
        lock_state, anchor, cursor, active_hw, svc_pc, sampled_locked, sampled_node = st

        if svc_pc == "DONE" and sampled_locked and sampled_node == "NONE":
            raise InvariantViolation(
                "Service loaded HELD then read anchor_ == nullptr (NULL deref)!"
            )

        nexts = []
        if active_hw:
            nexts.append((lock_state, anchor, cursor, False, svc_pc, sampled_locked, sampled_node))

        if lock_state == "HELD":
            if bad_direct_clear_in_unlock:
                nexts.append(("FREE", "NONE", "D0", active_hw, svc_pc, sampled_locked, sampled_node))
            else:
                nexts.append(("RELEASING", anchor, cursor, active_hw, svc_pc, sampled_locked, sampled_node))

        if not active_hw:
            if svc_pc == "LOAD_LOCK":
                if lock_state == "RELEASING":
                    nexts.append(("FREE", "NONE", anchor, active_hw, "LOAD_ANCHOR", False, sampled_node))
                else:
                    nexts.append((lock_state, anchor, cursor, active_hw, "LOAD_ANCHOR",
                                  lock_state == "HELD", sampled_node))
            elif svc_pc == "LOAD_ANCHOR":
                node_ptr = anchor if sampled_locked else "D1"
                nexts.append((lock_state, anchor, cursor, active_hw, "DONE", sampled_locked, node_ptr))

        for ns in nexts:
            if ns not in visited:
                visited.add(ns)
                q.append(ns)
    return len(visited)


# ============================================================================
# Model 6: CancelNodeByGen slot-release / callback-delivery split vs Service
# ============================================================================
def check_bus_cancel_cb_service_race(
    kind: str = "TRANSFER",
    bug: str = None,
) -> Tuple[bool, str]:
    """验证 CancelNodeByGen 在 node.state_=IDLE 释放槽位与回调投递拆分后的并发安全性。
    Verify CancelNodeByGen split slot release vs callback delivery against concurrent
    external submit B, Bus::Service() completion, stale cancel, and callback follow-up A2."""
    kind_a = 1 if kind == "TRANSFER" else 2
    kind_b = 2 if kind == "TRANSFER" else 1  # 与 A 相反类型，确保错读 node.request_ 立即暴露

    # res tuple per request: (ec, cnt, got_lock, cb_kind)
    # ec: 0=NONE, 1=OK, 2=TIMEOUT, 3=ABORTED; cb_kind: 0=NONE, 1=TRANSFER, 2=LOCK
    empty_res = (0, 0, 0, 0)
    init = (
        1,          # gen (A issued gen=1)
        BN_PENDING, # phase
        1,          # active_rid (1=A)
        1,          # node_req_rid (1=A)
        kind_a,     # node_req_kind
        0,          # can_a_pc: 0=CAS, 1=RELEASE_SLOT, 2=DELIVER_CB, 3=DONE
        0,          # can_a_snap_rid
        0,          # can_a_snap_kind
        0,          # stale_can_pc: 0=READY(target_gen=1), 1=DONE
        0,          # b_pc: 0=READY, 1=SUBMITTED
        0,          # svc_pc: 0=IDLE, 1=ACTIVE, 2=DELIVER_CB
        0,          # svc_snap_rid
        0,          # svc_snap_kind
        0,          # a2_state: 0=NOT_TRIED, 1=SUBMITTED, 2=BUSY
        empty_res,  # res_a (rid=1)
        empty_res,  # res_b (rid=2)
        empty_res,  # res_a2 (rid=3)
    )

    def bump_res(ra, rb, ra2, rid: int, ec: int, got_lock: int, cb_kind: int):
        cur = ra if rid == 1 else (rb if rid == 2 else ra2)
        _, cnt, _, _ = cur
        upd = (ec, cnt + 1, got_lock, cb_kind)
        if rid == 1:
            return upd, rb, ra2
        if rid == 2:
            return ra, upd, ra2
        return ra, rb, upd

    visited = {init}
    q = deque([init])
    terminals = 0
    saw_b_before_a_cb = False
    saw_a_cb_while_b_pending = False
    saw_a_cb_while_b_active = False
    saw_a_cb_during_svc_cb = False
    saw_b_done_before_a_cb = False
    saw_stale_can_on_b = False
    saw_a2_ok = False

    while q:
        st = q.popleft()
        (gen, phase, active_rid, node_req_rid, node_req_kind,
         can_a_pc, can_a_snap_rid, can_a_snap_kind,
         stale_can_pc, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
         a2_state, res_a, res_b, res_a2) = st

        if phase == BN_PENDING and gen == 0:
            return False, f"Zero generation assigned to PENDING rid={active_rid}! {st}"
        for label, r_tup, exp_ec, exp_kind in (
            ("A", res_a, 2, kind_a),
            ("B", res_b, 1, kind_b),
            ("A2", res_a2, 1, kind_a),
        ):
            r_ec, r_cnt, r_lock, r_cbk = r_tup
            if r_cnt > 1:
                return False, f"Double completion on req {label}! {st}"
            if r_cnt == 1:
                if r_cbk != exp_kind:
                    return False, (
                        f"Wrong callback kind delivered to {label} "
                        f"(got={r_cbk}, expected={exp_kind})! {st}"
                    )
                if r_ec != exp_ec:
                    return False, (
                        f"Req {label} got unexpected result {r_ec} "
                        f"(expected={exp_ec})! {st}"
                    )
                exp_lock = 1 if (exp_ec == 1 and exp_kind == 2) else 0
                if r_lock != exp_lock:
                    return False, (
                        f"Req {label} got unexpected lock={r_lock} "
                        f"(expected={exp_lock})! {st}"
                    )

        nexts = []

        # 1. CancelNodeByGen(A, target_gen=1, TIMEOUT) split into 3 interleavable steps
        if can_a_pc == 0:
            if gen == 1 and phase == BN_PENDING:
                nexts.append((
                    gen, BN_CLAIMED, active_rid, node_req_rid, node_req_kind,
                    1, can_a_snap_rid, can_a_snap_kind,
                    stale_can_pc, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                    a2_state, res_a, res_b, res_a2,
                ))
        elif can_a_pc == 1:
            if bug in ("cb_before_slot_release", "cb_before_slot_release_nondet"):
                # Faulty order: invoke cancel callback + follow-up A2 while slot is STILL
                # BN_CLAIMED, and only release the slot afterwards.
                nra, nrb, nra2 = bump_res(
                    res_a, res_b, res_a2, node_req_rid, 2, 0, node_req_kind
                )
                a2_res = 1 if phase == BN_IDLE else (2 if b_pc == 1 else 3)
                nexts.append((
                    gen, BN_IDLE, 0, node_req_rid, node_req_kind,
                    3, 0, 0,
                    stale_can_pc, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                    a2_res, nra, nrb, nra2,
                ))
            if bug != "cb_before_slot_release":
                # Snapshot req and release slot (node.state_ = IDLE); callback runs in can_a_pc == 2
                nexts.append((
                    gen, BN_IDLE, 0, node_req_rid, node_req_kind,
                    2, node_req_rid, node_req_kind,
                    stale_can_pc, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                    a2_state, res_a, res_b, res_a2,
                ))
        elif can_a_pc == 2:
            if b_pc == 1 and active_rid == 2 and phase == BN_PENDING:
                saw_a_cb_while_b_pending = True
            if b_pc == 1 and active_rid == 2 and phase == BN_ACTIVE:
                saw_a_cb_while_b_active = True
            if svc_pc == 2 and svc_snap_rid == 2:
                saw_a_cb_during_svc_cb = True

            if bug == "cb_rereads_node_request":
                cb_rid, cb_kind = node_req_rid, node_req_kind
            else:
                cb_rid, cb_kind = can_a_snap_rid, can_a_snap_kind

            nra, nrb, nra2 = bump_res(res_a, res_b, res_a2, cb_rid, 2, 0, cb_kind)

            # Callback-triggered follow-up submit A2 (ASYNC-42)
            if phase == BN_IDLE:
                ngen = next_gen(gen)
                nexts.append((
                    ngen, BN_PENDING, 3, 3, kind_a,
                    3, 0, 0,
                    stale_can_pc, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                    1, nra, nrb, nra2,
                ))
            else:
                if bug == "cb_overwrites_busy_slot":
                    ngen = next_gen(gen)
                    nexts.append((
                        ngen, BN_PENDING, 3, 3, kind_a,
                        3, 0, 0,
                        stale_can_pc, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                        1, nra, nrb, nra2,
                    ))
                else:
                    a2_res = 2 if b_pc == 1 else 3
                    nexts.append((
                        gen, phase, active_rid, node_req_rid, node_req_kind,
                        3, 0, 0,
                        stale_can_pc, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                        a2_res, nra, nrb, nra2,
                    ))

        # 2. External caller B submits onto the SAME node after A released slot
        if b_pc == 0 and can_a_pc >= 2 and phase == BN_IDLE:
            if can_a_pc == 2:
                saw_b_before_a_cb = True
            ngen = next_gen(gen)
            nexts.append((
                ngen, BN_PENDING, 2, 2, kind_b,
                can_a_pc, can_a_snap_rid, can_a_snap_kind,
                stale_can_pc, 1, svc_pc, svc_snap_rid, svc_snap_kind,
                a2_state, res_a, res_b, res_a2,
            ))

        # 3. Stale CancelNodeByGen(target_gen=1, ABORTED) after A was released/reused
        if stale_can_pc == 0 and can_a_pc >= 2:
            gen_match = True if bug == "stale_cancel_no_gen_check" else (gen == 1)
            if not gen_match:
                if active_rid == 2 and phase == BN_PENDING:
                    saw_stale_can_on_b = True
                nexts.append((
                    gen, phase, active_rid, node_req_rid, node_req_kind,
                    can_a_pc, can_a_snap_rid, can_a_snap_kind,
                    1, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                    a2_state, res_a, res_b, res_a2,
                ))
            elif phase == BN_PENDING:
                nra, nrb, nra2 = bump_res(
                    res_a, res_b, res_a2, node_req_rid, 3, 0, node_req_kind
                )
                nexts.append((
                    gen, BN_IDLE, 0, node_req_rid, node_req_kind,
                    can_a_pc, can_a_snap_rid, can_a_snap_kind,
                    1, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                    a2_state, nra, nrb, nra2,
                ))
            else:
                nexts.append((
                    gen, phase, active_rid, node_req_rid, node_req_kind,
                    can_a_pc, can_a_snap_rid, can_a_snap_kind,
                    1, b_pc, svc_pc, svc_snap_rid, svc_snap_kind,
                    a2_state, res_a, res_b, res_a2,
                ))

        # 4. Bus::Service() claims and completes B or A2 (also split slot release vs cb)
        if svc_pc == 0 and phase == BN_PENDING and active_rid in (2, 3):
            nexts.append((
                gen, BN_ACTIVE, active_rid, node_req_rid, node_req_kind,
                can_a_pc, can_a_snap_rid, can_a_snap_kind,
                stale_can_pc, b_pc, 1, svc_snap_rid, svc_snap_kind,
                a2_state, res_a, res_b, res_a2,
            ))
        elif svc_pc == 1:
            # Snapshot node.request_ and release node to IDLE before invoking callback
            nexts.append((
                gen, BN_IDLE, 0, node_req_rid, node_req_kind,
                can_a_pc, can_a_snap_rid, can_a_snap_kind,
                stale_can_pc, b_pc, 2, node_req_rid, node_req_kind,
                a2_state, res_a, res_b, res_a2,
            ))
        elif svc_pc == 2:
            if bug == "svc_cb_rereads_node_request":
                cb_rid, cb_kind = node_req_rid, node_req_kind
            else:
                cb_rid, cb_kind = svc_snap_rid, svc_snap_kind
            got_lock = 1 if cb_kind == 2 else 0
            nra, nrb, nra2 = bump_res(res_a, res_b, res_a2, cb_rid, 1, got_lock, cb_kind)
            if cb_rid == 2 and can_a_pc == 2:
                saw_b_done_before_a_cb = True
            if cb_rid == 3:
                saw_a2_ok = True
            nexts.append((
                gen, phase, active_rid, node_req_rid, node_req_kind,
                can_a_pc, can_a_snap_rid, can_a_snap_kind,
                stale_can_pc, b_pc, 0, 0, 0,
                a2_state, nra, nrb, nra2,
            ))

        if not nexts:
            terminals += 1
            if can_a_pc != 3 or stale_can_pc != 1 or svc_pc != 0 or phase != BN_IDLE:
                return False, f"Unclean terminal state! {st}"
            if res_a[1] != 1:
                return False, f"Req A never completed at terminal! {st}"
            if a2_state == 3 or (b_pc == 0 and a2_state != 1):
                return False, (
                    f"ASYNC-42 violated: callback follow-up A2 saw non-IDLE slot without "
                    f"external contention! {st}"
                )
            if b_pc == 1 and res_b[1] != 1:
                return False, f"Req B never completed at terminal! {st}"
            if a2_state == 1 and res_a2[1] != 1:
                return False, f"Req A2 never completed at terminal! {st}"
        else:
            for nst in nexts:
                if nst not in visited:
                    visited.add(nst)
                    q.append(nst)

    if not saw_a2_ok:
        return False, (
            "ASYNC-42 violated: cancel-callback follow-up submit A2 never succeeded on "
            "any interleaving!"
        )

    if bug is None:
        cov = {
            "b_before_a_cb": saw_b_before_a_cb,
            "a_cb_while_b_pending": saw_a_cb_while_b_pending,
            "a_cb_while_b_active": saw_a_cb_while_b_active,
            "a_cb_during_svc_cb": saw_a_cb_during_svc_cb,
            "b_done_before_a_cb": saw_b_done_before_a_cb,
            "stale_can_on_b": saw_stale_can_on_b,
            "a2_ok": saw_a2_ok,
        }
        missing = [k for k, v in cov.items() if not v]
        if missing:
            return False, f"Missing coverage in cancel-cb/service race: {missing}"

    return True, f"PASS ({len(visited)} states, {terminals} terminals)"


def expect_fails(name: str, fn: Callable[[], Tuple[bool, str]]) -> bool:
    passed, msg = fn()
    caught = not passed
    print(f"  {'CAUGHT' if caught else 'MISSED'} {name}: {msg}")
    return caught


def expect_raises(name: str, fn: Callable[[], int]) -> bool:
    try:
        fn()
    except InvariantViolation as exc:
        print(f"  CAUGHT {name}: {exc}")
        return True
    print(f"  MISSED {name}: unexpectedly passed!")
    return False


def main() -> None:
    ok_all = True

    print("=== Positive Models (LibXR Stage 5 Bus) ===")
    busnode_checks = [
        ("BusNode [TRANSFER, X finishes + post-PENDING AsyncRequest]",
         lambda: check_busnode("TRANSFER", False)),
        ("BusNode [TRANSFER, X stuck active -> Y cancels + Kick]",
         lambda: check_busnode("TRANSFER", True)),
        ("BusNode [LOCK + PERMISSION YB + peer Z, X finishes]",
         lambda: check_busnode("LOCK", False)),
        ("BusNode [LOCK, X stuck active -> Y cancels nullptr + Kick]",
         lambda: check_busnode("LOCK", True)),
        ("BusNode [WRAP4, 28-bit gen from 0x0FFFFFFD]",
         lambda: check_busnode("WRAP4", False, gen_bits=28)),
        ("BusCancelCbRace [TRANSFER A vs LOCK B + Service + stale cancel + A2]",
         lambda: check_bus_cancel_cb_service_race("TRANSFER")),
        ("BusCancelCbRace [LOCK A vs TRANSFER B + Service + stale cancel + A2]",
         lambda: check_bus_cancel_cb_service_race("LOCK")),
        ("SyncLockCore [rejected submit]",
         lambda: check_sync_lock_core("rejected")),
        ("SyncLockCore [inline_ok / zero sem ops]",
         lambda: check_sync_lock_core("inline_ok")),
        ("SyncLockCore [slow / pre-CAS + tmo cancel/grant]",
         lambda: check_sync_lock_core("slow")),
    ]
    for name, fn in busnode_checks:
        passed, msg = fn()
        print(f"  {'OK  ' if passed else 'FAIL'} {name}: {msg}")
        ok_all = ok_all and passed

    s_acq = explore_two_caller_same_node_acquire()
    print(f"  OK   Dual-caller Acquire [post-Claim Owns() guard]: PASS ({s_acq} states)")
    s_3dev = explore_3device_lock_migrate_unlock()
    print(f"  OK   3-device BusLock [Migrate + RELEASING + cursor_]: PASS ({s_3dev} states)")
    s_race = explore_service_unlock_anchor_race()
    print(f"  OK   Service lock_state_->anchor_ [RELEASING deferral]: PASS ({s_race} states)")

    print("\n=== Negative Controls (MUST FAIL) ===")
    neg_checks = [
        ("NEG-1  BusNode no_gen_check",
         lambda: check_busnode("TRANSFER", False, bug="no_gen_check")),
        ("NEG-2  BusNode bus_preparing_early_token [TRANSFER, X finishes]",
         lambda: check_busnode("TRANSFER", False, bug="bus_preparing_early_token")),
        ("NEG-3  BusNode bus_preparing_early_token [LOCK, X finishes]",
         lambda: check_busnode("LOCK", False, bug="bus_preparing_early_token")),
        ("NEG-4  BusNode wait_for_service_while_x_active",
         lambda: check_busnode("TRANSFER", True, bug="wait_for_service_while_x_active")),
        ("NEG-5  BusNode cancel_steals_active_lock",
         lambda: check_busnode("LOCK", False, bug="cancel_steals_active_lock")),
        ("NEG-6  BusNode cancel_without_cas",
         lambda: check_busnode("TRANSFER", False, bug="cancel_without_cas")),
        ("NEG-7  BusNode gen_wrap_2bit",
         lambda: check_busnode("WRAP4", False, gen_bits=2)),
        ("NEG-8  SyncLockCore skip_wait_unbounded_on_timeout",
         lambda: check_sync_lock_core("slow", bug="skip_wait_unbounded_on_timeout")),
        ("NEG-9  SyncLockCore always_post_sem_on_complete",
         lambda: check_sync_lock_core("slow", bug="always_post_sem_on_complete")),
        ("NEG-10 SyncLockCore return_lock_on_timeout",
         lambda: check_sync_lock_core("slow", bug="return_lock_on_timeout")),
        ("NEG-16 BusCancelCbRace cb_rereads_node_request [TRANSFER]",
         lambda: check_bus_cancel_cb_service_race("TRANSFER", bug="cb_rereads_node_request")),
        ("NEG-17 BusCancelCbRace cb_rereads_node_request [LOCK]",
         lambda: check_bus_cancel_cb_service_race("LOCK", bug="cb_rereads_node_request")),
        ("NEG-18 BusCancelCbRace cb_before_slot_release",
         lambda: check_bus_cancel_cb_service_race("TRANSFER", bug="cb_before_slot_release")),
        ("NEG-19 BusCancelCbRace stale_cancel_no_gen_check",
         lambda: check_bus_cancel_cb_service_race("TRANSFER", bug="stale_cancel_no_gen_check")),
        ("NEG-20 BusCancelCbRace cb_overwrites_busy_slot",
         lambda: check_bus_cancel_cb_service_race("TRANSFER", bug="cb_overwrites_busy_slot")),
        ("NEG-21 BusCancelCbRace svc_cb_rereads_node_request",
         lambda: check_bus_cancel_cb_service_race("TRANSFER", bug="svc_cb_rereads_node_request")),
        ("NEG-27 BusCancelCbRace cb_before_slot_release_nondet [TRANSFER]",
         lambda: check_bus_cancel_cb_service_race("TRANSFER", bug="cb_before_slot_release_nondet")),
        ("NEG-28 BusCancelCbRace cb_before_slot_release_nondet [LOCK]",
         lambda: check_bus_cancel_cb_service_race("LOCK", bug="cb_before_slot_release_nondet")),
    ]
    for name, fn in neg_checks:
        ok_all = expect_fails(name, fn) and ok_all

    raise_checks = [
        ("NEG-11 Dual-caller omit_post_claim_owns_check",
         lambda: explore_two_caller_same_node_acquire(bad_omit_post_claim_owns_check=True)),
        ("NEG-12 3-device callback_before_slot_free",
         lambda: explore_3device_lock_migrate_unlock(bad_callback_before_slot_free=True)),
        ("NEG-13 3-device migrate_ignores_busy_target",
         lambda: explore_3device_lock_migrate_unlock(bad_migrate_ignores_busy_target=True)),
        ("NEG-14 3-device unlock_skips_migrated_cursor",
         lambda: explore_3device_lock_migrate_unlock(bad_skip_cursor_on_unlock=True)),
        ("NEG-15 Non-atomic direct_unlock_clears_anchor_race",
         lambda: explore_service_unlock_anchor_race(bad_direct_clear_in_unlock=True)),
        ("NEG-22 3-device unlock_preempts_pending_permitted_transfer",
         lambda: explore_3device_lock_migrate_unlock(bad_release_skips_pending_perm=True)),
        ("NEG-23 3-device drop_cs_before_releasing_drain",
         lambda: explore_3device_lock_migrate_unlock(bad_drop_cs_before_drain=True)),
        ("NEG-24 3-device free_lock_on_releasing_drain_claim",
         lambda: explore_3device_lock_migrate_unlock(bad_free_on_drain_claim=True)),
        ("NEG-25 3-device omit_releasing_drain_progress",
         lambda: explore_3device_lock_migrate_unlock(bad_omit_releasing_drain=True)),
        ("NEG-26 3-device omit_releasing_cancel_coverage",
         lambda: explore_3device_lock_migrate_unlock(bad_omit_releasing_cancel=True)),
    ]
    for name, fn in raise_checks:
        ok_all = expect_raises(name, fn) and ok_all

    print("\nALL_BUS_MODEL_CHECKS_PASS=" + ("1" if ok_all else "0"))
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
