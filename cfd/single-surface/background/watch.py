# SPDX-License-Identifier: Apache-2.0
"""Bird3: an user-session, no-input, AC-aware Windows CFD watcher."""
from __future__ import annotations

import ctypes as ct
from ctypes import wintypes as w
from datetime import datetime
from pathlib import Path
import json
import math
import os
import re
import subprocess
import sys
import time
import traceback
import uuid

HERE = Path(__file__).resolve().parent
HOME = HERE.parent
WORK = HOME / 'work'
SETTINGS = HERE / 'settings.local.json'
if not SETTINGS.is_file():
    SETTINGS = HERE / 'settings.json'
LOG = HERE / 'watcher.log'
OUTPUT = HERE / 'campaign.log'
STATUS = HERE / 'status.json'
OFF = HERE / 'watcher.off'
STOP = WORK / 'STOP'
LOCK = WORK / 'active.lock'
PYTHON = Path(sys.executable).with_name('python.exe')
COMMAND = [str(PYTHON), '-B', str(HOME / 'continue-campaign.py')]
K = ct.WinDLL('kernel32', use_last_error=True)
PDH = ct.WinDLL('pdh')
P = ct.c_void_p
D = w.DWORD


def bind(lib, name, result, *args):
    fn = getattr(lib, name)
    fn.argtypes = args
    fn.restype = result
    return fn


def stamp():
    return datetime.now().astimezone().isoformat(timespec='seconds')


def log(message):
    with LOG.open('a', encoding='utf8') as f:
        print(stamp(), message, file=f, flush=True)


def current(path):
    return json.loads(path.read_bytes())


class Adapter(ct.Structure):
    _fields_ = [('name', w.WCHAR * 128), ('vendor', D), ('device', D),
                ('subsystem', D), ('revision', D), ('video', ct.c_size_t),
                ('system', ct.c_size_t), ('shared', ct.c_size_t),
                ('low', D), ('high', D), ('flags', D)]


def com_call(obj, slot, *args):
    table = ct.cast(obj, ct.POINTER(ct.POINTER(P))).contents
    return ct.WINFUNCTYPE(ct.c_long, P, *args)(table[slot])


def nvidia_luids():
    # The Windows WDDM identifiers can change at boot. Never guess a GPU index.
    factory = P()
    dxgi = ct.WinDLL('dxgi')
    create = bind(dxgi, 'CreateDXGIFactory1', ct.c_long, P, ct.POINTER(P))
    iid = ct.create_string_buffer(uuid.UUID('770aae78-f26f-4dba-a829-253c83d1b387').bytes_le)
    if create(iid, ct.byref(factory)) != 0:
        raise OSError('DXGI factory unavailable')
    found = {}
    try:
        for i in range(32):
            adapter = P()
            result = com_call(factory, 12, D, ct.POINTER(P))(factory, i, ct.byref(adapter))
            if result & 0xffffffff == 0x887a0002:
                break
            if result:
                raise OSError('Cannot enumerate display adapters')
            try:
                desc = Adapter()
                if com_call(adapter, 10, P)(adapter, ct.byref(desc)) == 0 and desc.vendor == 0x10de:
                    found[(desc.high, desc.low)] = desc.name
            finally:
                com_call(adapter, 2)(adapter)
    finally:
        com_call(factory, 2)(factory)
    if not found:
        raise OSError('No NVIDIA display adapter registered')
    return found


class Power(ct.Structure):
    _fields_ = [('ac', w.BYTE), ('flag', w.BYTE), ('percent', w.BYTE),
                ('saving', w.BYTE), ('left', D), ('total', D)]


power_status = bind(K, 'GetSystemPowerStatus', w.BOOL, ct.POINTER(Power))
execution_state = bind(K, 'SetThreadExecutionState', D, D)
close = bind(K, 'CloseHandle', w.BOOL, P)


def plugged_in():
    value = Power()
    return bool(power_status(ct.byref(value)) and value.ac == 1)


class ProcessInfo(ct.Structure):
    _fields_ = [('size', D), ('uses', D), ('pid', D), ('heap', ct.c_size_t),
                ('module', D), ('threads', D), ('parent', D), ('priority', w.LONG),
                ('flags', D), ('exe', w.WCHAR * 260)]


snapshot = bind(K, 'CreateToolhelp32Snapshot', P, D, D)
first = bind(K, 'Process32FirstW', w.BOOL, P, P)
following = bind(K, 'Process32NextW', w.BOOL, P, P)


def listed_game(names):
    if not names:
        return None
    handle = snapshot(2, 0)
    if handle == P(-1).value:
        raise ct.WinError(ct.get_last_error())
    item = ProcessInfo()
    item.size = ct.sizeof(item)
    try:
        if not first(handle, ct.byref(item)):
            raise ct.WinError(ct.get_last_error())
        while True:
            if item.exe.casefold() in names:
                return item.exe
            if not following(handle, ct.byref(item)):
                if ct.get_last_error() != 18:
                    raise ct.WinError(ct.get_last_error())
                return None
    finally:
        close(handle)


# English wildcard counters avoid requiring an English Windows display language.
class ItemValue(ct.Structure):
    _fields_ = [('status', D), ('value', ct.c_double)]


class CounterItem(ct.Structure):
    _fields_ = [('name', w.LPWSTR), ('sample', ItemValue)]


create_query = bind(PDH, 'PdhOpenQueryW', D, w.LPCWSTR, ct.c_size_t, P)
add_counter = bind(PDH, 'PdhAddEnglishCounterW', D, P, w.LPCWSTR, ct.c_size_t, P)
collect = bind(PDH, 'PdhCollectQueryData', D, P)
read_array = bind(PDH, 'PdhGetFormattedCounterArrayW', D, P, D, P, P, P)
close_query = bind(PDH, 'PdhCloseQuery', D, P)
ENGINE = re.compile(r'luid_0x([a-f0-9]+)_0x([a-f0-9]+)_phys_(\d+)_eng_(\d+)_engtype_3D(?:#\d+)?$', re.I)


def pdh_check(code):
    if code:
        raise OSError(f'Windows GPU counter status 0x{code:08x}')


class Gpu:
    def __init__(self):
        self.devices = nvidia_luids()
        self.handle = P()
        self.counter = P()
        pdh_check(create_query(None, 0, ct.byref(self.handle)))
        try:
            path = r'\GPU Engine(*)\Utilization Percentage'
            pdh_check(add_counter(self.handle, path, 0, ct.byref(self.counter)))
            pdh_check(collect(self.handle))
        except Exception:
            self.close()
            raise

    def close(self):
        if self.handle:
            close_query(self.handle)
            self.handle = P()

    def read(self):
        pdh_check(collect(self.handle))
        size, count = D(), D()
        for _ in range(4):
            buffer = ct.create_string_buffer(size.value + 16384) if size.value else None
            if buffer is not None:
                size.value = len(buffer)
            code = read_array(self.counter, 0x8200, ct.byref(size), ct.byref(count), buffer)
            if code != 0x800007d2:  # PDH_MORE_DATA
                pdh_check(code)
                break
        if not buffer or not count.value or code:
            raise OSError('GPU performance counters unavailable')
        items = ct.cast(buffer, ct.POINTER(CounterItem))
        engines = {}
        for i in range(count.value):
            item = items[i]
            match = ENGINE.search(item.name or '')
            if not match or item.sample.status not in (0, 1):
                continue
            luid = (int(match[1], 16), int(match[2], 16))
            if luid not in self.devices:
                continue
            engine = (luid, match[3], match[4])
            if math.isfinite(item.sample.value):
                engines[engine] = engines.get(engine, 0.) + max(0., item.sample.value)
        if not engines:
            raise OSError('No valid NVIDIA 3D counter sample')
        # Sum clients of the same hardware engine. Do not add parallel engines.
        return min(100., max(engines.values()))


def settings():
    cfg = current(SETTINGS)
    if not (0 < cfg['resume_below_percent'] < cfg['pause_above_percent'] <= 100):
        raise ValueError('Invalid GPU thresholds')
    if not (0.5 <= cfg['sample_seconds'] <= 10 and cfg['pause_after_seconds'] > 0 and cfg['resume_after_seconds'] > 0):
        raise ValueError('Invalid monitoring times')
    if not isinstance(cfg['game_executables'], list):
        raise ValueError('game_executables must be a list')
    cfg['names'] = {s.strip().casefold() for s in cfg['game_executables']}
    if not all(name.endswith('.exe') and Path(name).name == name for name in cfg['names']):
        raise ValueError('Use game executable names, not paths')
    return cfg


def stop_id():
    try:
        item = STOP.stat()
    except FileNotFoundError:
        return None
    return f'{item.st_ino}:{item.st_mtime_ns}:{item.st_size}'


def request_stop():
    try:
        with STOP.open('xb'):
            pass
    except (FileExistsError, FileNotFoundError):
        return None
    return stop_id()


def write_status(data):
    tmp = STATUS.with_suffix('.tmp')
    with tmp.open('w', encoding='utf8') as stream:
        json.dump(data, stream, indent=2)
        stream.write('\n')
    for i in range(30):
        try:
            tmp.replace(STATUS)
            return
        except PermissionError:
            time.sleep(.1)
    raise OSError('Cannot update watcher status')


class GameClock:
    def __init__(self):
        self.high = None
        self.low = None
        self.last = None

    def update(self, cfg, now, usage, game):
        if self.last is None or now - self.last > max(6, 3 * cfg['sample_seconds']):
            self.high = None
            self.low = None
        self.last = now
        if usage is None or usage <= cfg['pause_above_percent']:
            self.high = None
        elif self.high is None:
            self.high = now
        if game or usage is None or usage >= cfg['resume_below_percent']:
            self.low = None
        elif self.low is None:
            self.low = now
        if game:
            return 'listed game ' + game
        if self.high is not None and now - self.high > cfg['pause_after_seconds']:
            return (f"NVIDIA 3D > {cfg['pause_above_percent']}% for "
                    f"{now - self.high:.1f}s (now {usage:.1f}%)")
        return None

    def ready(self, cfg, now):
        return self.low is not None and now - self.low >= cfg['resume_after_seconds']


class Campaign:
    def __init__(self):
        self.proc = None
        self.awake = False
        self.running = False
        self.last_write = 0.
        self.last_reason = ''
        self.last_issue = ''
        self.state = current(STATUS) if STATUS.is_file() else {'mode': 'ready'}
        self.mode = self.state['mode']
        self.marker = self.state.get('authorized_stop')
        self.state['watcher_pid'] = os.getpid()
        self.state['settings'] = SETTINGS.name
        self.state['watcher'] = 'running'
        self.game_time = GameClock()
        prior_pid = self.state.get('launcher_pid')
        if self.mode in ('running', 'stopping'):
            if LOCK.exists() and prior_pid:
                self.running = True
                self.hold(True)
                log('Monitoring existing campaign; no duplicate start.')
            else:
                self.finished('Recovered after watcher exit')

    def hold(self, active):
        if active == self.awake:
            return
        if not execution_state(0x80000000 | int(active)):
            raise ct.WinError(ct.get_last_error())
        self.awake = active

    def report(self, reason, force=False):
        now = time.monotonic()
        changed = reason != self.last_reason
        if changed:
            log(f'{self.mode}: {reason}')
            self.last_reason = reason
        if force or changed or now - self.last_write >= 15:
            self.state.update(updated=stamp(), mode=self.mode, reason=reason,
                              authorized_stop=self.marker, sleep_blocked=self.awake)
            write_status(self.state)
            self.last_write = now

    def start(self, reason):
        if OFF.exists() or LOCK.exists() or not plugged_in() or stop_id() != self.marker:
            return
        record = WORK / 'progress.json'
        stage = current(record).get('stage') if record.is_file() else None
        fresh = stage is None and self.marker is None
        authorized = stage == 'stopped' and self.marker is not None
        if not (fresh or authorized):
            self.mode = 'complete' if stage == 'complete' else 'hold'
            self.report('No authorized start; check the local progress record.')
            return
        self.hold(True)
        env = dict(os.environ, BIRD3_BACKGROUND='1', PYTHONIOENCODING='utf-8',
                   BIRD3_STOP_ID=self.marker or '', PYTHONUNBUFFERED='1')
        try:
            with OUTPUT.open('ab') as out:
                out.write(f'\n{stamp()} START: {reason}\n'.encode('utf8'))
                out.flush()
                self.proc = subprocess.Popen(
                    COMMAND, cwd=HOME, env=env, stdin=subprocess.DEVNULL,
                    stdout=out, stderr=subprocess.STDOUT,
                    creationflags=subprocess.CREATE_NO_WINDOW | subprocess.BELOW_NORMAL_PRIORITY_CLASS
                )
        except BaseException:
            self.hold(False)
            self.mode = 'hold'
            raise
        self.running = True
        self.mode = 'running'
        self.state.update(launcher_pid=self.proc.pid, last_start=stamp(), start_reason=reason)
        self.report('START ' + reason, True)

    def finished(self, reason):
        self.running = False
        self.proc = None
        self.hold(False)
        progress = current(WORK / 'progress.json') if (WORK / 'progress.json').exists() else {}
        stage = progress.get('stage')
        error = progress.get('error', '')
        detail = f'{reason}; {stage}: {error}'
        self.state.update(launcher_pid=None, last_stop=stamp(), stop_reason=detail)
        if stage == 'complete':
            self.mode = 'complete'
        elif (self.mode == 'stopping' and stage == 'stopped' and self.marker
              and stop_id() == self.marker and not LOCK.exists()
              and error in ('Stopped by local marker', 'Local STOP set', 'STOP marker present',
                            'Paused at verified checkpoint')):
            self.mode = 'cooldown'
        else:
            self.mode = 'hold'
        self.report('STOP ' + detail, True)

    def tick(self, cfg, usage, game, issue):
        now = time.monotonic()
        active = self.game_time.update(cfg, now, usage, game)
        ac = plugged_in()
        self.state.update(ac=ac, gpu_3d_percent=None if usage is None else round(usage, 1),
                          game=game, telemetry=issue or 'OK',
                          below_seconds=int(now - (self.game_time.low or now)))
        if self.running:
            if self.proc is not None:
                code = self.proc.poll()
                if code is not None and not LOCK.exists():
                    self.finished(f'launcher exited {code}')
                elif code is not None and LOCK.exists():
                    self.report('Controller lock still held; not starting a second instance.')
                    return True
            elif not LOCK.exists():
                self.finished('Existing controller released its lock')
        if OFF.exists() and not self.running:
            self.mode = 'hold'
            self.report('Watcher disabled by user.', True)
            return False
        if self.running:
            if self.mode == 'running':
                if OFF.exists():
                    active = 'watcher removal requested by user'
                if STOP.exists() and stop_id() != self.marker:
                    self.mode = 'manual'
                    self.marker = None
                    self.report('External stop request; automatic restart disabled.')
                elif active and not STOP.exists():
                    new_marker = request_stop()
                    if new_marker:
                        self.marker = new_marker
                        self.mode = 'stopping'
                        self.state['pause_reason'] = active
                        self.report('STOP requested: ' + active, True)
                elif not active:
                    self.report('Monitoring campaign')
            else:
                self.report('Waiting for the supervisor to close the checkpoint')
            return True
        if self.mode in ('hold', 'complete', 'manual'):
            return False
        if self.mode not in ('ready', 'cooldown') or LOCK.exists() or self.marker != stop_id():
            self.mode = 'hold'
            self.report('Unrecognized stop or active controller; not starting automatically.', True)
            return False
        if active:
            if self.mode != 'cooldown':
                log('Start deferred: ' + active)
            self.mode = 'cooldown'
            self.report('Game or sustained high GPU activity')
        elif issue or usage is None:
            self.report('Waiting for reliable sensors')
        elif not ac:
            self.report('Waiting for AC power')
        elif self.mode == 'cooldown' and not self.game_time.ready(cfg, now):
            self.report('Waiting for continuous low GPU load with no listed game')
        elif usage > cfg['pause_above_percent']:
            self.report('Sampling higher GPU load before starting')
        else:
            reason = ('AC online; no listed game or sustained GPU load' if self.mode == 'ready' else
                      f"no listed game and NVIDIA 3D below {cfg['resume_below_percent']}% "
                      f"for {cfg['resume_after_seconds']}s; AC online")
            self.start(reason)
        return True


def main():
    if OFF.exists():
        log('Disabled by watcher.off; no start.')
        return
    if not (WORK / 'release.sha256').is_file():
        log('Run the public launcher with --prepare first. No start.')
        return
    create_mutex = bind(K, 'CreateMutexW', P, P, w.BOOL, w.LPCWSTR)
    mutex = create_mutex(None, False, r'Local\Bird3.Public.SingleSurface.Watcher')
    if not mutex:
        raise ct.WinError(ct.get_last_error())
    if ct.get_last_error() == 183:
        close(mutex)
        return
    gpu = None
    campaign = None
    try:
        log('Watcher started by user-session task')
        campaign = Campaign()
        cfg = settings()
        last_error = ''
        next_sensor_try = 0.
        while True:
            issue = ''
            game = None
            usage = None
            try:
                cfg = settings()
                game = listed_game(cfg['names'])
            except Exception as problem:
                issue = f'Settings or process reader: {problem}'
            if not issue:
                try:
                    if gpu is not None:
                        usage = gpu.read()
                    elif time.monotonic() >= next_sensor_try:
                        gpu = Gpu()
                        log('GPU reader ready: ' + ', '.join(gpu.devices.values()))
                except Exception as problem:
                    issue = f'GPU reader: {problem}'
                    if gpu:
                        gpu.close()
                        gpu = None
                    next_sensor_try = time.monotonic() + 10
            if issue and issue != last_error:
                log(issue)
                last_error = issue
            if usage is not None:
                last_error = ''
            if not campaign.tick(cfg, usage, game, issue):
                break
            time.sleep(cfg['sample_seconds'])
    finally:
        if campaign:
            campaign.hold(False)
            campaign.state.update(watcher='stopped', sleep_blocked=False, updated=stamp())
            write_status(campaign.state)
        if gpu:
            gpu.close()
        close(mutex)
        log('Watcher finished')


if __name__ == '__main__':
    try:
        main()
    except BaseException:
        log(traceback.format_exc())
        raise
