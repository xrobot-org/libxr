from pathlib import Path
import argparse
import tempfile
import json
import struct
import subprocess
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK

ROOT = Path(__file__).resolve().parents[2]
HARNESS = ROOT / 'test/manual/structure/slot_pool/cortex_m_preemption.cpp'
parser = argparse.ArgumentParser(description='Run Cortex-M SlotPool preemption regression using real ARM instructions.')
parser.add_argument('--compiler', required=True, help='Path to an Arm Cortex-M C++20 compiler')
parser.add_argument('--output-dir', type=Path, help='Directory for compiled ARM ELF files and results.json')
arguments = parser.parse_args()
WORK = arguments.output_dir or Path(tempfile.mkdtemp(prefix='libxr-slotpool-cortex-m-'))
WORK.mkdir(parents=True, exist_ok=True)
COMPILER = arguments.compiler
SENTINEL = 0x9000

FUNCTIONS = (
    'SpInit2Empty', 'SpInit2One', 'SpInit2Full', 'SpInit4TwoPublished', 'SpInit2FullWrap',
    'SpInit4HalfCycleRing', 'SpLowAcquire', 'SpLowWrite', 'SpLowPublish', 'SpLowTake',
    'SpLowRead', 'SpLowRelease', 'SpLowPut', 'SpLowGet', 'SpHighPut', 'SpHighGet',
    'SpHighGetThenPut', 'SpHighTakeAThenPublishBC', 'SpHighTriggerHalfCycleRing',
    'SpHighPutThenDrain3', 'SpHighDrain2',
)


def build(mode):
    args = [COMPILER, '-std=c++20', '-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16',
            '-mfloat-abi=hard', '-fno-exceptions', '-fno-rtti', '-fno-builtin',
            '-ffunction-sections', '-fdata-sections', '-nostdlib', '-g',
            '-O0' if mode == 'debug' else '-O2',
            '-DLIBXR_SINGLE_CORE=1', '-DLIBXR_SYSTEM_freertos=True',
            '-DLIBXR_DEBUG_BUILD', '-DLIBXR_DEV_ASSERT_BUILD',
            f'-I{ROOT}/src/core', f'-I{ROOT}/src/structure',
            str(HARNESS), str(ROOT / 'src/structure/slot_pool.cpp'),
            '-Wl,--gc-sections', '-Wl,-e,SpInit2Empty', '-Wl,-Ttext,0x10000',
            '-Wl,-Tdata,0x20000000']
    for function in FUNCTIONS:
        args.append(f'-Wl,--undefined={function}')
    args += ['-o', str(WORK / f'{mode}.elf')]
    subprocess.run(args, check=True)


class Target:
    def __init__(self, elf_path):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.mem_map(0x8000, 0x40000)
        self.cpu.mem_map(0x20000000, 0x10000)
        with elf_path.open('rb') as stream:
            elf = ELFFile(stream)
            self.symbols = {sym.name: sym['st_value'] for sym in elf.get_section_by_name('.symtab').iter_symbols()}
            for segment in elf.iter_segments():
                if segment['p_type'] == 'PT_LOAD' and segment['p_filesz']:
                    self.cpu.mem_write(segment['p_vaddr'], segment.data())
        self.cpu.reg_write(UC_ARM_REG_SP, 0x2000FFF0)
        self.cpu.reg_write(UC_ARM_REG_PRIMASK, 0)
        self.cpu.hook_add(UC_HOOK_CODE, self.hook)
        self.inject = None
        self.triggered = False
        self.interrupt_now = False
        self.mask_at_copy = None
        self.stopped_at_return = False
        self.active_high = False
        self.copy_address = self.symbols['_ZN5LibXR6Memory8FastCopyEPvPKvj'] & ~1

    def hook(self, cpu, address, size, data):
        if address == SENTINEL:
            self.stopped_at_return = True
            cpu.emu_stop()
        elif address == self.copy_address and self.inject and not self.triggered and not self.active_high:
            self.triggered = True
            self.mask_at_copy = cpu.reg_read(UC_ARM_REG_PRIMASK)
            if not self.mask_at_copy:
                self.interrupt_now = True
                cpu.emu_stop()

    def call(self, name):
        self.cpu.reg_write(UC_ARM_REG_LR, SENTINEL | 1)
        self.cpu.reg_write(UC_ARM_REG_PC, self.symbols[name] | 1)
        self.stopped_at_return = False
        while True:
            self.cpu.emu_start(self.cpu.reg_read(UC_ARM_REG_PC) | 1, 0, count=2000000)
            if self.interrupt_now:
                self.interrupt_now = False
                context = self.cpu.context_save()
                self.cpu.reg_write(UC_ARM_REG_SP, self.cpu.reg_read(UC_ARM_REG_SP) - 256)
                self.active_high = True
                self.call(self.inject)
                self.active_high = False
                self.cpu.context_restore(context)
                self.stopped_at_return = False
                continue
            assert self.stopped_at_return, f'{name} failed to return'
            return

    def run_preempted(self, low, high):
        # 每个抢占场景独立判定注入点，清掉上一个场景的锁存。
        # Each preemption scenario arms its own injection; clear the previous
        # scenario's latches.
        self.triggered = False
        self.mask_at_copy = None
        self.inject = high
        self.call(low)
        if self.triggered and self.mask_at_copy:
            assert self.cpu.reg_read(UC_ARM_REG_PRIMASK) == 0, 'low call leaked PRIMASK'
            self.active_high = True
            self.call(high)
            self.active_high = False
        assert self.triggered, 'did not reach copy boundary'
        self.inject = None

    def start_steps(self, name, max_steps):
        self.inject = None
        self.interrupt_now = False
        self.stopped_at_return = False
        self.cpu.reg_write(UC_ARM_REG_LR, SENTINEL | 1)
        self.cpu.reg_write(UC_ARM_REG_PC, self.symbols[name] | 1)
        self.cpu.emu_start(self.cpu.reg_read(UC_ARM_REG_PC) | 1, 0, count=max_steps)
        return self.stopped_at_return

    def resume_steps(self, max_steps):
        self.stopped_at_return = False
        self.cpu.emu_start(self.cpu.reg_read(UC_ARM_REG_PC) | 1, 0, count=max_steps)
        return self.stopped_at_return

    def finish_call(self, max_steps=2000000):
        self.stopped_at_return = False
        self.cpu.emu_start(self.cpu.reg_read(UC_ARM_REG_PC) | 1, 0, count=max_steps)
        assert self.stopped_at_return, 'resumed call failed to return'

    def write(self, name, value):
        self.cpu.mem_write(self.symbols[name], struct.pack('<I', value & 0xFFFFFFFF))

    def read(self, name, count=1, signed=False):
        values = struct.unpack('<' + ('i' if signed else 'I') * count, self.cpu.mem_read(self.symbols[name], count * 4))
        return values[0] if count == 1 else list(values)


def slotpool_point_cases(target):
    # The low task stops between every pair of steps; the "interrupt" runs
    # between the steps and must never be blocked by the held slot.
    target.call('SpInit2Empty')
    target.call('SpLowAcquire')
    target.call('SpHighGet')
    result = dict(test='sp_point_after_acquire', high_get=target.read('sp_high_get_status', signed=True))
    assert result['high_get'] == -13, 'EMPTY must be accurate: nothing published yet'
    target.write('sp_high_put_value', 9)
    target.call('SpHighPut')
    result['high_put'] = target.read('sp_high_put_status', signed=True)
    assert result['high_put'] == 0, 'Put from the interrupt must succeed: a free slot exists'
    target.write('sp_low_value', 7)
    target.call('SpLowWrite')
    target.call('SpLowPublish')
    target.call('SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 9
    target.call('SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 7
    target.call('SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == -13

    target.call('SpInit2Empty')
    target.call('SpLowAcquire')
    target.write('sp_low_value', 7)
    target.call('SpLowWrite')
    target.write('sp_high_put_value', 9)
    target.call('SpHighPut')
    target.call('SpHighGet')
    result = dict(test='sp_point_after_write', high_put=target.read('sp_high_put_status', signed=True),
                  high_get=target.read('sp_high_get_status', signed=True), high_value=target.read('sp_high_get_value'))
    assert result['high_put'] == 0 and result['high_get'] == 0 and result['high_value'] == 9
    target.call('SpLowPublish')
    target.call('SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 7

    target.call('SpInit2Full')
    target.call('SpLowTake')
    target.call('SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 1001
    target.write('sp_high_put_value', 9)
    target.call('SpHighPut')
    assert target.read('sp_high_put_status', signed=True) == 0, 'Put must succeed after the interrupt released a slot'
    target.call('SpLowRead')
    assert target.read('sp_low_value') == 1000
    target.call('SpLowRelease')
    target.call('SpHighDrain2')
    result = dict(test='sp_point_after_take', high_get_value=target.read('sp_high_get_value'),
                  high_put=target.read('sp_high_put_status', signed=True),
                  drain=[target.read('sp_drain_status', 2, signed=True), target.read('sp_drain_value', 2)])
    assert result['drain'] == [[0, -13], [9, 0]], result['drain']

    target.call('SpInit2Full')
    target.call('SpLowTake')
    target.call('SpLowRead')
    assert target.read('sp_low_value') == 1000
    target.call('SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 1001
    target.write('sp_high_put_value', 9)
    target.call('SpHighPut')
    assert target.read('sp_high_put_status', signed=True) == 0
    target.call('SpLowRelease')
    target.call('SpHighDrain2')
    result = dict(test='sp_point_before_release', drain=[target.read('sp_drain_status', 2, signed=True), target.read('sp_drain_value', 2)])
    assert result['drain'] == [[0, -13], [9, 0]], result['drain']

    target.call('SpInit2Full')
    target.call('SpLowTake')
    target.write('sp_high_put_value', 9)
    target.call('SpHighPut')
    accurate_full = target.read('sp_high_put_status', signed=True)
    assert accurate_full == -14, 'FULL must be accurate while both slots are genuinely held'
    target.call('SpLowRead')
    target.call('SpLowRelease')
    target.call('SpHighPut')
    assert target.read('sp_high_put_status', signed=True) == 0, 'the pool must recover once the interrupted op releases'
    target.call('SpHighDrain2')
    result = dict(test='sp_accurate_full_then_recovery', accurate_full=accurate_full,
                  drain=[target.read('sp_drain_status', 2, signed=True), target.read('sp_drain_value', 2)])
    assert result['drain'] == [[0, 0], [1001, 9]], result['drain']

    target.call('SpInit2FullWrap')
    target.call('SpLowTake')
    target.call('SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 1001
    target.call('SpLowRead')
    result = dict(test='sp_wraparound_order', high_value=target.read('sp_high_get_value'), low_value=target.read('sp_low_value'))
    assert result['high_value'] == 1001 and result['low_value'] == 1000, 'sequence order must survive wraparound'


def slotpool_preemption_cases(target):
    # Interrupted Put (mid-write): the pre-published item stays visible to the
    # interrupt's Get; nothing is hidden by the in-flight slot.
    target.call('SpInit2One')
    target.write('sp_low_value', 1002)
    target.run_preempted('SpLowPut', 'SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 1000
    target.write('sp_high_put_value', 9)
    target.call('SpHighPut')
    assert target.read('sp_high_put_status', signed=True) == 0
    target.call('SpHighDrain2')
    result = dict(test='sp_interrupted_put_not_blocking', high_value=target.read('sp_high_get_value'),
                  drain=[target.read('sp_drain_status', 2, signed=True), target.read('sp_drain_value', 2)])
    assert result['drain'] == [[0, 0], [1002, 9]], result['drain']

    # Interrupted Get (mid-read): the other ready slot stays available to the
    # interrupt's Get and Put.
    target.call('SpInit2Full')
    target.run_preempted('SpLowGet', 'SpHighGet')
    assert target.read('sp_high_get_status', signed=True) == 0 and target.read('sp_high_get_value') == 1001
    assert target.read('sp_low_status', signed=True) == 0 and target.read('sp_low_value') == 1000
    target.write('sp_high_put_value', 9)
    target.call('SpHighPut')
    assert target.read('sp_high_put_status', signed=True) == 0
    target.call('SpHighDrain2')
    result = dict(test='sp_interrupted_get_not_blocking', low_value=target.read('sp_low_value'),
                  drain=[target.read('sp_drain_status', 2, signed=True), target.read('sp_drain_value', 2)])
    assert result['drain'] == [[0, -13], [9, 0]], result['drain']

    # Three published items with one push in flight must all drain.
    target.call('SpInit4TwoPublished')
    target.write('sp_low_value', 1002)
    target.write('sp_high_put_value', 1003)
    target.run_preempted('SpLowPut', 'SpHighPutThenDrain3')
    assert target.read('sp_high_put_status', signed=True) == 0
    result = dict(test='sp_interrupted_put_hides_nothing', put=target.read('sp_high_put_status', signed=True),
                  drain_status=target.read('sp_drain_status', 3, signed=True),
                  drain_value=target.read('sp_drain_value', 3))
    assert result['drain_status'] == [0, 0, 0] and result['drain_value'] == [1000, 1001, 1003], result


def _run_stale_take_probe(target, k, m, m2=None):
    target.call('SpInit2One')
    if target.start_steps('SpLowTake', k):
        return True, False, (0, 0, None, 0, -13, 0, None)

    ctx1 = target.cpu.context_save()
    target.cpu.reg_write(UC_ARM_REG_SP, target.cpu.reg_read(UC_ARM_REG_SP) - 256)
    target.active_high = True
    target.call('SpHighTakeAThenPublishBC')
    target.active_high = False
    high1_status = target.read('sp_high_get_status', signed=True)
    target.cpu.context_restore(ctx1)

    finished_m = target.resume_steps(m)

    ctx2 = target.cpu.context_save()
    target.cpu.reg_write(UC_ARM_REG_SP, target.cpu.reg_read(UC_ARM_REG_SP) - 256)
    target.active_high = True
    target.call('SpHighGet')
    target.active_high = False
    high2_status = target.read('sp_high_get_status', signed=True)
    high2_value = target.read('sp_high_get_value')
    h2_reading_mask = target.read('sp_reading_mask_before_get')
    target.cpu.context_restore(ctx2)

    high3_status = -13
    high3_value = None
    finished_m2 = finished_m
    if m2 is not None and not finished_m:
        finished_m2 = target.resume_steps(m2)
        ctx3 = target.cpu.context_save()
        target.cpu.reg_write(UC_ARM_REG_SP, target.cpu.reg_read(UC_ARM_REG_SP) - 256)
        target.active_high = True
        target.call('SpHighGet')
        target.active_high = False
        high3_status = target.read('sp_high_get_status', signed=True)
        high3_value = target.read('sp_high_get_value')
        target.cpu.context_restore(ctx3)

    if not finished_m2:
        target.finish_call()

    low_status = target.read('sp_low_status', signed=True)
    low_val = None
    if low_status == 0:
        target.call('SpLowRead')
        low_val = target.read('sp_low_value')
        target.call('SpLowRelease')

    claimed = []
    if high1_status == 0:
        claimed.append(1000)
    if high2_status == 0:
        claimed.append(high2_value)
    if high3_status == 0:
        claimed.append(high3_value)
    if low_val is not None:
        claimed.append(low_val)

    target.call('SpHighDrain2')
    d_st = target.read('sp_drain_status', 2, signed=True)
    d_val = target.read('sp_drain_value', 2)
    for idx in range(2):
        if d_st[idx] == 0:
            claimed.append(d_val[idx])

    expected = [1000, 2000, 3000] if high1_status == 0 else [1000]
    assert sorted(claimed) == expected, (
        f'k={k}, m={m}, m2={m2}: lost or duplicated item: {claimed} != {expected}')

    return False, finished_m2, (
        high1_status, high2_status, high2_value, h2_reading_mask, high3_status, high3_value, low_val)


def slotpool_multi_consumer_stale_take_case(target):
    # Preempt production SlotPoolBase::Take() at every instruction k in SpLowTake,
    # recycle A=1000 -> reuse slot 0 with B=2000 and slot 1 with C=3000, then resume
    # SpLowTake for m instructions before preempting with SpHighGet() (high2), and
    # whenever high2 claims C=3000 also sweep m2 with another SpHighGet() (high3).
    # In valid execution:
    # - if high2 gets C=3000, SpLowTake must already hold/keep B=2000 (high3 never sees B=2000);
    # - if SpLowTake finished before high2 ran, low_val must be B=2000 (never C=3000);
    # - if high2 gets B=2000, slot 1 (C=3000) must not already be in SLOT_READING before high2.
    saw_claimed_not_returned = False
    saw_returned = False
    for k in range(1, 300):
        finished_k, _, probe_res = _run_stale_take_probe(target, k, 1)
        if finished_k:
            break
        if probe_res[0] != 0:
            # Once k is past SpLowTake's claim of A=1000, high1 cannot recycle B/C.
            continue

        checked_m2 = False
        for m in range(1, 400):
            _, finished_m, res = _run_stale_take_probe(target, k, m)
            _, high2_status, high2_value, h2_reading_mask, _, _, low_val = res

            if finished_m:
                saw_returned = True
            elif (h2_reading_mask & (1 << 0)) != 0:
                saw_claimed_not_returned = True

            if finished_m:
                assert low_val == 2000, (
                    f'k={k}, m={m}: low Take returned before high2 with {low_val} instead of B=2000')

            if high2_status == 0 and high2_value == 2000:
                assert (h2_reading_mask & (1 << 1)) == 0, (
                    f'k={k}, m={m}: low consumer had already claimed C=3000 (slot 1 READING, '
                    f'mask={h2_reading_mask:#x}) before high2 claimed B=2000')

            if high2_status == 0 and high2_value == 3000:
                assert low_val == 2000, (
                    f'k={k}, m={m}: high2 claimed C=3000 while B=2000 was left unclaimed '
                    f'(low_val={low_val})')
                if not checked_m2:
                    checked_m2 = True
                    for m2 in range(1, 200):
                        _, finished_m2, res3 = _run_stale_take_probe(target, k, m, m2)
                        _, h2s, h2v, _, h3s, h3v, lv3 = res3
                        assert not (h3s == 0 and h3v == 2000), (
                            f'k={k}, m={m}, m2={m2}: out-of-order FIFO — high2 claimed C={h2v} '
                            f'before high3 claimed B={h3v} (low_val={lv3})')
                        if finished_m2:
                            break

            if finished_m:
                break

    assert saw_claimed_not_returned, 'never hit post-claim pre-return window under preemption'
    assert saw_returned, 'never hit SpLowTake-returned window under preemption'


def slotpool_half_cycle_ring_case(target):
    # Preempt production SlotPoolBase::Take() at every instruction k across
    # [X:0, A:H-3, WRITING, B:H-2] (pass_begin = H - 1): high priority takes X,
    # publishes H - 1 into slot 0 and C:H into slot 2. Resumed Take() must claim
    # A=2000 (if high took X) or X=1000 (if low already won X), never B=3000.
    for k in range(1, 400):
        target.call('SpInit4HalfCycleRing')
        if target.start_steps('SpLowTake', k):
            break

        ctx = target.cpu.context_save()
        target.cpu.reg_write(UC_ARM_REG_SP, target.cpu.reg_read(UC_ARM_REG_SP) - 256)
        target.active_high = True
        target.call('SpHighTriggerHalfCycleRing')
        target.active_high = False
        high_status = target.read('sp_high_get_status', signed=True)
        high_val = target.read('sp_high_get_value')
        target.cpu.context_restore(ctx)

        target.finish_call()
        low_status = target.read('sp_low_status', signed=True)
        assert low_status == 0, f'k={k}: low Take returned {low_status}'
        target.call('SpLowRead')
        low_val = target.read('sp_low_value')
        target.call('SpLowRelease')

        if high_status == 0 and high_val == 1000:
            assert low_val == 2000, (
                f'k={k}: half-cycle non-transitive ring claimed B/other={low_val} before A=2000')
        else:
            assert low_val == 1000, f'k={k}: expected low_val=1000, got {low_val}'
            if high_status == 0:
                assert high_val == 2000, (
                    f'k={k}: high claimed B/other={high_val} before A=2000')


results = []
for mode in ('debug', 'release'):
    build(mode)
    elf = WORK / f'{mode}.elf'

    target = Target(elf)
    slotpool_point_cases(target)
    results.append(dict(mode=mode, variant='slotpool', test='intermediate_points', status='PASS'))

    target = Target(elf)
    slotpool_preemption_cases(target)
    results.append(dict(mode=mode, variant='slotpool', test='preempted_put_get', status='PASS'))

    target = Target(elf)
    slotpool_multi_consumer_stale_take_case(target)
    results.append(dict(mode=mode, variant='slotpool', test='multi_consumer_stale_take', status='PASS'))

    target = Target(elf)
    slotpool_half_cycle_ring_case(target)
    results.append(dict(mode=mode, variant='slotpool', test='half_cycle_ring', status='PASS'))

print(json.dumps(dict(status='PASS', cases=len(results), output_dir=str(WORK), results=results), indent=2))
(WORK / 'results.json').write_text(json.dumps(dict(status='PASS', cases=len(results), results=results), indent=2) + '\n')
