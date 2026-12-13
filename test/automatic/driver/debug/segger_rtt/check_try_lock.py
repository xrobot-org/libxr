"""Run python3 check_try_lock.py or CTest rtt_try_lock_model. No inputs or side effects.

Two tasks and one preempting ISR each attempt one one-byte write into an empty
three-byte capacity ring. Enumerate all schedules, including weak CAS failures.
Lock CAS grants ownership, payload precedes wr_off, guard destruction releases.
Assume SC atomic actions and a scheduled owner. No fairness or retry assumption.
Excludes compiler/ISA ordering, cache, DMA, masking and actual IRQ latency.
"""

from dataclasses import dataclass, replace


@dataclass(frozen=True)
class State:
    pc: tuple = ("try",) * 3
    held: bool = False
    data: tuple = ()
    visible: int = 0
    admitted: tuple = ()


def successors(s, actor, fault):
    def step(stage, **updates):
        pc = list(s.pc)
        pc[actor] = stage
        return replace(s, pc=tuple(pc), **updates)

    phase = s.pc[actor]
    if phase == "try":
        if s.held and actor == 2 and fault == "spin":
            yield s
        # Contention or spurious failure. A failed guard owns nothing.
        yield step("done", held=s.held and fault != "bad_unlock")
        if not s.held or fault == "double":
            yield step("copy", held=True, admitted=s.admitted + (actor,))
    elif phase == "copy":
        yield step("publish", data=s.data + (actor,))
    elif phase == "publish":
        yield step("release", visible=s.visible + int(fault != "lost"))
    elif phase == "release":
        yield step("done", held=False)


def explore(fault):
    seen = set()
    todo = [(State(), ())]
    outcomes = set()
    while todo:
        s, trace = todo.pop()
        if s in seen:
            continue
        seen.add(s)
        owners = [i for i, phase in enumerate(s.pc) if phase not in ("try", "done")]
        if len(owners) > 1:
            return "mutual exclusion", trace
        if bool(owners) != s.held:
            return "ownership", trace
        if s.data[:s.visible] != s.admitted[:s.visible] or s.visible > len(s.data):
            return "ordering", trace
        if not owners and (s.visible != len(s.admitted) or s.data != s.admitted):
            return "publication", trace
        if s.pc == ("done",) * 3:
            outcomes.add(s.data)
            continue
        # While ISR 2 owns the CPU it must finish without resuming a task.
        for actor in ([2] if 2 in owners else range(3)):
            for nxt in successors(s, actor, fault):
                path = trace + ((actor, s.pc[actor], nxt.pc[actor]),)
                if s == nxt or len(path) > 12:
                    return "bounded progress", path
                todo.append((nxt, path))
    # All ordered subsets of three distinct successful callers, including none.
    if len(outcomes) != 16:
        raise AssertionError(outcomes)
    return "ok", (len(seen), len(outcomes))


if __name__ == "__main__":
    for mutation, expected in [
        (None, "ok"),
        ("double", "mutual exclusion"),
        ("bad_unlock", "ownership"),
        ("lost", "publication"),
        ("spin", "bounded progress"),
    ]:
        actual, evidence = explore(mutation)
        print(mutation, actual, evidence)
        if actual != expected:
            raise AssertionError((mutation, actual, expected))
