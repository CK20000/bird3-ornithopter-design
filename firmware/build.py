#!/usr/bin/env python3
"""Build the bird3 firmware, run the same control code against ornithopter_core,
and compare board.h with the KiCad project of the flight controller board.

  pcb    read the KiCad project (schematic, netlist, board) and compare board.h with it
  test   host tests and closed-loop flights in the simulator (--airframe FILE: with that
         copy of the aircraft data, e.g. airframe_reference.json, instead of the simulator's)
  board  cross-build the STM32F405 image and check its vector table
  all    pcb (when the project folder is there), test, board

Requires Python 3.9+, Arm GNU Toolchain with newlib-nano for 'board', and
native GCC/G++ for 'test'. No Python packages needed; no programmer is invoked.
Nothing is written outside the firmware folder.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor

sys.dont_write_bytecode = True
import pcb_check  # noqa: E402  (beside this file)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent / 'ornithopter-v3'  # read-only simulator and airframe
PCB = HERE.parent / 'bird3-fc-pcb'     # read-only KiCad project of the board
OUTPUT = HERE / 'build'
SHARED = ['control.c', 'wire.c', 'storage.c']
VENDOR_SHA256 = '52b8b782c83669dab0d683f78dd01d2c3f6a9baab051f30a068ce4a6ec09d8dc'
ARM_URL = ('https://developer.arm.com/-/media/Files/downloads/gnu/13.3.rel1/binrel/'
           'arm-gnu-toolchain-13.3.rel1-mingw-w64-i686-arm-none-eabi.zip')
ARM_SHA256 = 'e46fda043c0ce83582bc8db4b3ef85f77f4beb7333344c2f4193c17e1167a095'
ARM_CACHE = HERE / '.tools' / 'bird3-gcc-13.3'
AIRFRAME = ROOT / 'airframes' / 'bird3' / 'airframe.json'
WARN = ['-Wall', '-Wextra', '-Wshadow', '-Werror']


def run(*args, capture=False):
    command = [str(s) for s in args]
    return subprocess.run(command, check=True, cwd=HERE, text=True, capture_output=capture)


def verified_extract(archive, target, expected):
    sha = hashlib.sha256()
    with archive.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            sha.update(block)
    if sha.hexdigest() != expected:
        raise ValueError('Unexpected SHA-256 for ' + str(archive))
    with zipfile.ZipFile(archive) as bundle:
        for name in bundle.namelist():
            if not (target / name).resolve().is_relative_to(target.resolve()):
                raise ValueError('Invalid archive path: ' + name)
            if '/share/doc/' not in name:
                bundle.extract(name, target)


def arm_tools(args, tmp):
    directory = args.arm_bin
    if not directory:
        installed = shutil.which('arm-none-eabi-gcc')
        cached = next(ARM_CACHE.glob('*/bin/arm-none-eabi-gcc.exe'), None)
        if installed:
            directory = Path(installed).parent
        elif cached:
            directory = cached.parent
        elif args.fetch_gcc and sys.platform == 'win32':
            archive = tmp / 'arm.zip'
            print('Downloading optional Arm GNU Toolchain for Windows ...', flush=True)
            with urllib.request.urlopen(ARM_URL, timeout=180) as response:
                with archive.open('wb') as dst:
                    shutil.copyfileobj(response, dst)
            verified_extract(archive, ARM_CACHE, ARM_SHA256)
            directory = next(ARM_CACHE.glob('*/bin/arm-none-eabi-gcc.exe')).parent
        else:
            raise RuntimeError('Supply --arm-bin DIR, add arm-none-eabi-gcc to PATH, '
                               'or use --fetch-gcc on Windows.')
    suffix = '.exe' if os.name == 'nt' else ''

    def tool(name):
        return directory.resolve() / ('arm-none-eabi-' + name + suffix)

    return tool


def parallel_compile(sources, compiler, options, tmp, workers):
    def one(src):
        obj = tmp / (src.stem + '.o')
        run(compiler, *options, '-c', src, '-o', obj)
        return obj

    with ThreadPoolExecutor(max_workers=workers) as pool:
        return list(pool.map(one, sources))


def check_image(binary, symbols):
    # The stack must point to SRAM1/2, and every handler must be Thumb code
    # inside this image. Check the actual IRQ bindings, not just the link status.
    data = binary.read_bytes()
    vectors = struct.unpack_from('<98I', data)
    if len(data) > 1024 * 1024 or vectors[0] != 0x20020000:
        raise ValueError('bad STM32F405 image size or stack')
    for v in vectors[1:]:
        if not (v & 1 and 0x08000000 <= v < 0x08000000 + len(data)):
            raise ValueError(f'invalid Thumb vector 0x{v:08x}')
    names = {}
    for line in symbols.splitlines():
        fields = line.split()
        if len(fields) == 3:
            names[fields[2]] = int(fields[0], 16)
    # 16 + IRQ number: EXTI4 (PC4, IMU 1 data ready), EXTI9_5 (PC5, IMU 2),
    # USART1, USART2, TIM6, OTG_FS.
    for i, name in [(1, 'Reset_Handler'), (26, 'imu1_drdy_irq'), (39, 'imu2_drdy_irq'),
                    (53, 'receiver_irq'), (54, 'gps_irq'), (70, 'tick_irq'), (83, 'OTG_FS_IRQHandler')]:
        if vectors[i] != names[name] | 1:
            raise ValueError(f'incorrect interrupt vector for {name}')
    print('Image/vector checks passed. SHA-256:', hashlib.sha256(data).hexdigest())


def board(args, tmp):
    tool = arm_tools(args, tmp)
    print(run(tool('gcc'), '--version', capture=True).stdout.splitlines()[0])
    verified_extract(HERE / 'vendor.zip', tmp, VENDOR_SHA256)
    usb = tmp / 'usb' / 'src'
    arch = ['-mcpu=cortex-m4', '-mthumb', '-mfpu=fpv4-sp-d16', '-mfloat-abi=hard']
    options = arch + ['-DSTM32F405xx', '-std=gnu11', '-O2', '-g', '-fno-common',
                      '-ffunction-sections', '-fdata-sections', '-fno-strict-aliasing',
                      '-fno-math-errno', '--specs=nano.specs', '-I', HERE,
                      '-isystem', tmp / 'include', '-isystem', usb,
                      '-DBIRD3_COMMISSIONED=' + str(int(args.commissioned))]
    own = [HERE / name for name in SHARED + ['board.c', 'sensors.c', 'main.c']]
    objs = parallel_compile(own, tool('gcc'), options + WARN, tmp, args.jobs)
    objs += parallel_compile(sorted(usb.rglob('*.c')), tool('gcc'), options, tmp, args.jobs)
    name = 'A3-v4-' + hashlib.sha256((PCB/'bird3_fc-routed.kicad_pcb').read_bytes()).hexdigest()[:8] + '-' + hashlib.sha256(AIRFRAME.read_bytes()).hexdigest()[:8] + '-locked'
    elf = tmp / (name + '.elf')
    binary = tmp / (name + '.bin')
    run(tool('gcc'), *arch, '-nostartfiles', '--specs=nano.specs', '--specs=nosys.specs',
        '-T', HERE / 'stm32f405.ld', '-Wl,--gc-sections,--print-memory-usage',
        *objs, '-lm', '-o', elf)
    run(tool('size'), elf)
    run(tool('objcopy'), '-O', 'binary', elf, binary)
    check_image(binary, run(tool('nm'), elf, capture=True).stdout)
    for path in (elf, binary):
        target = args.out / path.name
        path.replace(target)
        print(target)


def test(args, tmp):
    cc = os.environ.get('CC', 'gcc')
    cxx = os.environ.get('CXX', 'g++')
    verified_extract(HERE / 'vendor.zip', tmp, VENDOR_SHA256)
    host = ['-O2', '-std=c11', '-pedantic', *WARN, '-I', tmp / 'include']
    shared = [HERE / name for name in SHARED + ['sensors.c']]
    objects = parallel_compile(shared, cc, host, tmp, args.jobs)
    includes = ['-std=c++17', '-O2', '-I', ROOT / 'core' / 'include']
    if args.sim_lib:
        objects.append(args.sim_lib.resolve())
    else:
        sources = sorted((ROOT / 'core' / 'src').glob('*.cpp'))
        objects += parallel_compile(sources, cxx, includes, tmp, args.jobs)
    # board.c itself, run on this PC against plain memory in place of the STM32
    # peripherals: the pin states it leaves behind are compared with the netlist.
    model = tmp / 'model'
    model.mkdir()
    for name in ('stm32f405xx.h', 'system_stm32f4xx.h'):
        shutil.copyfile(tmp / 'include' / name, model / name)
    shutil.copyfile(HERE / 'model_core_cm4.h', model / 'core_cm4.h')
    suffix = '.exe' if os.name == 'nt' else ''
    board_model = tmp / ('board_model' + suffix)
    run(cc, '-std=gnu11', '-O1', '-Wall', '-Wextra', '-Wshadow', '-Werror', '-Wno-pointer-to-int-cast',
        '-DSTM32F405xx', '-I', model, '-I', HERE, HERE / 'board_model.c', *objects[:3], '-lm', '-o', board_model)
    run(board_model)
    executable = tmp / ('tests.exe' if os.name == 'nt' else 'tests')
    static = ['-static'] if os.name == 'nt' else []
    run(cxx, *includes, *WARN, HERE / 'tests.cpp', *objects, *static, '-o', executable)
    trace = tmp / 'A3-v4-SIL.csv'
    opts = ['-v'] if args.verbose else []
    if args.trace:
        opts += ['--trace', trace]
    print('Testing airframe:', args.airframe.resolve(), flush=True)
    run(executable, args.airframe.resolve(), *opts)
    if args.trace:
        target = args.out / trace.name
        trace.replace(target)
        print(target)


def pcb(args, tmp):
    kicad_cli = args.kicad_cli or shutil.which('kicad-cli')
    if pcb_check.compare(HERE, args.pcb.resolve(), tmp, kicad_cli=kicad_cli, accept=args.accept):
        raise SystemExit('board.h and the KiCad project disagree: nothing was built')


def check_baseline(args):
    """Block drift even when an individual target is built directly."""
    if args.commissioned:
        raise SystemExit('HOLD: the A3 v4 controller is for isolated bench validation only.')
    if args.pcb.resolve() != PCB.resolve() or not PCB.is_dir():
        raise SystemExit('Expected the sibling v4 KiCad project.')
    paths = [AIRFRAME, ROOT/'ros2/models/bird3/airframe.json', HERE/'airframe_reference.json', args.airframe]
    if len({p.read_bytes() for p in paths}) != 1:
        raise SystemExit('Model mismatch: rebuild/review model, ROS and controller together.')
    air = json.loads(AIRFRAME.read_bytes())
    mechanism = json.loads((ROOT/'cad/bird3_mechanism.json').read_bytes())
    master = ROOT/'cad/bird3_flapping_mechanism.FCStd'
    if (mechanism.get('format') != 'ornithopter-mechanism/2'
            or mechanism['master_sha256'] != hashlib.sha256(master.read_bytes()).hexdigest()
            or mechanism['four_bar'] != air['drive']['four_bar']
            or round(mechanism['exact_ratio'], 4) != air['drive']['motor']['gear_ratio']):
        raise SystemExit('A3 mechanism mismatch. Do not mix the historical and active exports.')
    if args.target != 'pcb' or not args.accept:
        identity = json.loads((HERE/'pcb_reference.json').read_bytes())
        if set(identity['sha256']) != set(pcb_check.SOURCES):
            raise SystemExit('Incomplete board reference.')
        for name, checksum in identity['sha256'].items():
            if hashlib.sha256((PCB/name).read_bytes()).hexdigest() != checksum:
                raise SystemExit('Board changed: recheck and review ' + name + ' before renewing the reference.')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('target', choices=('pcb', 'board', 'test', 'all'))
    parser.add_argument('--out', type=Path, default=OUTPUT)
    parser.add_argument('--pcb', type=Path, default=PCB, help='KiCad project folder of the board (only read)')
    parser.add_argument('--kicad-cli', type=Path, help='kicad-cli: also export the netlist from a copy of the schematic')
    parser.add_argument('--accept', action='store_true', help='pcb: record the hashes of the compared KiCad files')
    parser.add_argument('--arm-bin', type=Path, help='directory containing arm-none-eabi-gcc')
    parser.add_argument('--fetch-gcc', action='store_true', help='download verified portable Windows GCC if missing')
    parser.add_argument('--commissioned', action='store_true', help='enable the RC arming path, only after hardware checks')
    parser.add_argument('--sim-lib', type=Path, help='reuse an ABI-compatible, up-to-date ornithopter_core static library')
    parser.add_argument('--airframe', type=Path, default=AIRFRAME,
                        help='aircraft data for the simulated flights (only read); default: the simulator\'s bird3')
    parser.add_argument('--jobs', type=int, default=min(4, os.cpu_count() or 1))
    parser.add_argument('--trace', action='store_true', help='save 50 Hz SIL traces after all tests pass')
    parser.add_argument('-v', '--verbose', action='store_true')
    args = parser.parse_args()
    if args.accept and args.target != 'pcb':
        parser.error('--accept only applies to an explicit board comparison')
    check_baseline(args)
    args.out = args.out.resolve()
    if not args.out.is_relative_to(HERE) or not ARM_CACHE.resolve().is_relative_to(HERE):
        parser.error('Build files must stay in the firmware directory.')
    args.out.mkdir(parents=True, exist_ok=True)
    steps = {'pcb': pcb, 'test': test, 'board': board}
    for target, action in steps.items():
        if args.target not in (target, 'all') and args.target != 'board':
            continue
        if target == 'pcb' and args.target == 'all' and not args.pcb.is_dir():
            print('KiCad project not found at', args.pcb, '- board.h was not compared with it')
            continue
        with tempfile.TemporaryDirectory(dir=args.out) as name:
            tmp = Path(name)
            os.environ.update(TEMP=name, TMP=name, TMPDIR=name)
            action(args, tmp)


if __name__ == '__main__':
    main()
