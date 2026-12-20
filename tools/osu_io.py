"""Local readout for the mini7. Win32 imports are deferred until explicit capture.

The fast path stores a host timestamp, one completion flag and a 12-byte
report. Conversion to the original CSV format happens after closing HID.
"""
from __future__ import annotations

import contextlib
import csv
import ctypes
from ctypes import wintypes as w
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import queue
import re
import signal
import struct
import sys
import threading
import time

from osu_stats import GUIDE

HEADER = ['seq', 't_us', 'dt_us', 'kind', 'status_hex', 'x', 'y',
          'pressure', 'tilt_x', 'tilt_y', 'dbg0', 'dbg1']
MAGIC = b'MINI7-LOG-1\n'
RECORD = struct.Struct('<QB12s')
CHUNK = 256
LOGGER_VERSION = '1.1'
PAIRED_RELEASES = ('26-12-18_mini7-v36', '26-12-19_mini7-v37')
TAGS = re.compile(r'[A-Za-z0-9_-]{1,48}')


def firmware_version(release):
    match = re.fullmatch(r'\d\d-\d\d-\d\d_mini7-v(\d{1,4})', release)
    if not match:
        raise ValueError(f'Неизвестная версия для XY-логгера {release!r}.')
    return int(match.group(1))


def file_digest(path):
    with path.open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def decode(raw):
    """Same field order as the existing project logger."""
    if len(raw) != 12:
        raise ValueError('Ожидался отчёт из 12 байт')
    report_id, status, x, y, pressure, tx, ty, d0, d1 = struct.unpack('<BBHHHbbBB', raw)
    if report_id != 2:
        return ('OTHER', status, 0, 0, 0, 0, 0, 0, 0)
    if 0xa0 <= status <= 0xaf:
        return ('PEN', status, x, y, pressure, tx, ty, d0, d1)
    if status == 0xc0:
        return ('LEAVE', status, 0, 0, 0, 0, 0, d0, d1)
    if status == 0xf0:
        return ('KEYS', status, raw[2], 0, 0, 0, 0, d0, d1)
    return ('OTHER', status, x, y, 0, 0, 0, d0, d1)


def metadata_path(csv_path):
    return csv_path.with_suffix('.meta.json')


def reserve(directory, stamp, version, mode, tag):
    """Exclusive creation, including for two starts in the same second."""
    if tag and not TAGS.fullmatch(tag):
        raise ValueError('Метка допускает латинские буквы, цифры, дефис и подчёркивание, до 48 знаков.')
    directory.mkdir(parents=True, exist_ok=True)
    suffix = f'_v{version}' if version else '_unknown'
    base = 'pen_'+stamp+suffix+'_'+('osu' if mode == 'normal' else mode)+('_'+tag if tag else '')
    for i in range(1000):
        stem = base + (f'_{i:03d}' if i else '')
        raw = directory/(stem+'.m7raw')
        if any((directory/(stem+ext)).exists() for ext in ('.csv', '.meta.json', '.osu.html', '.osu.json')):
            continue
        try:
            return raw, raw.open('xb', buffering=0)
        except FileExistsError:
            pass
    raise FileExistsError('Не удалось подобрать свободное имя лога')


class Recorder:
    """Bounded writer queue. A full queue interrupts recording with an explicit error."""
    def __init__(self, stream, metadata):
        self.stream = stream
        self.q = queue.Queue(256)
        self.count = 0
        self.error = None
        self.block = bytearray(CHUNK*RECORD.size)
        self.used = 0
        self.closed = False
        header = MAGIC + json.dumps(metadata, ensure_ascii=True, allow_nan=False).encode('ascii')+b'\n'
        if stream.write(header) != len(header):
            raise OSError('Не удалось записать заголовок')
        self.thread = threading.Thread(target=self.worker, name='mini7-disk')
        self.thread.start()

    def worker(self):
        try:
            while True:
                block = self.q.get()
                if block is None:
                    return
                if self.stream.write(block) != len(block):
                    raise OSError('Записаны не все данные')
        except Exception as exc:
            self.error = exc

    def enqueue(self, stop=False):
        while self.error is None:
            try:
                self.q.put(None if stop else bytes(self.block[:self.used]), timeout=.2)
                self.used = 0
                return
            except queue.Full:
                if not stop:
                    raise OSError('Диск не успевает сохранять пакеты')
        raise OSError('Ошибка записи на диск') from self.error

    def add(self, ns, immediate, report):
        if len(report) != 12 or self.closed:
            raise ValueError('Некорректный пакет или запись завершена')
        RECORD.pack_into(self.block, self.used, ns, immediate, report)
        self.used += RECORD.size
        self.count += 1
        if self.used == len(self.block):
            self.enqueue()

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self.used:
                self.enqueue()
        finally:
            try:
                self.enqueue(stop=True)
            finally:
                self.thread.join()
        if self.error is not None:
            raise OSError('Не удалось завершить запись') from self.error
        self.stream.flush()


def export(raw, reason='recovered', expected=None):
    """Convert an interrupted or complete file without replacing an earlier CSV."""
    if raw.suffix.lower() != '.m7raw':
        raise ValueError('Ожидается файл .m7raw')
    dest = raw.with_suffix('.csv')
    for index in range(1000):
        if not (dest.exists() or metadata_path(dest).exists()):
            break
        dest = raw.with_name(raw.stem+f'_recovered_{index:03d}.csv')
    else:
        raise FileExistsError('Слишком много одноимённых файлов')
    seq = 0
    t0 = prev = None
    sync = 0
    sampled_gaps = []
    tail = 0
    with raw.open('rb') as src:
        if src.readline(32) != MAGIC:
            raise ValueError('Другой формат записи')
        meta = json.loads(src.readline(16384))
        if not isinstance(meta, dict) or meta.get('mode') not in ('normal', 'paired'):
            raise ValueError('Неверные метаданные записи')
        with dest.open('x', encoding='utf-8', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(HEADER)
            while block := src.read(RECORD.size*4096):
                tail = len(block) % RECORD.size
                for ns, immediate, report in RECORD.iter_unpack(block[:len(block)-tail]):
                    if t0 is None:
                        t0 = prev = ns
                    if ns < prev or immediate > 1:
                        raise ValueError(f'Некорректная запись {seq}')
                    dt = ns-prev
                    if dt > 2_350_000 and len(sampled_gaps) < 1024:
                        sampled_gaps.append([seq, round(dt/1000., 1), bool(immediate)])
                    sync += immediate
                    kind, status, *fields = decode(report)
                    writer.writerow([seq, f'{(ns-t0)/1000:.1f}', f'{dt/1000:.1f}',
                                     kind, f'0x{status:02X}', *fields])
                    prev = ns
                    seq += 1
    meta.update(count=seq, first_offset_s=(t0 or 0)/1e9, immediate=sync, stop=reason,
                incomplete_bytes=tail, read_gaps=sampled_gaps, sha256=file_digest(dest))
    if expected is not None and (seq != expected or tail):
        raise OSError(f'Записано {seq} из {expected} отчётов. Исходный .m7raw сохранён.')
    with metadata_path(dest).open('x', encoding='utf-8') as f:
        json.dump(meta, f, ensure_ascii=False, indent=2, allow_nan=False)
    return dest


@contextlib.contextmanager
def diagnostic(m, path, tag, mode, control):
    """Normal mode opens no write handle. Paired mode is limited to the two builds sharing the wire format."""
    if mode == 'normal':
        yield
        return
    if mode != 'paired' or tag not in PAIRED_RELEASES:
        raise ValueError('Парная диагностика предназначена для v36 и v37. Команды не отправлены.')
    h = m.kernel32.CreateFileW(path, 0x40000000, m.FILE_SHARE_READ_WRITE,
                               None, m.OPEN_EXISTING, 0, None)
    if h == m.INVALID_HANDLE_VALUE:
        raise ctypes.WinError()
    try:
        if control.identity(m) != (path, tag):
            raise RuntimeError('Устройство изменилось до включения диагностики')
        try:
            control.send_mode(m, h, 2)
            yield
        finally:
            try:
                control.send_mode(m, h, 0)
            except OSError as exc:
                raise RuntimeError('Не подтверждена отправка команды выключения диагностики. '
                                   'При подключённом USB она ограничена 360000 кадрами SOF.') from exc
    finally:
        m.kernel32.CloseHandle(h)


class Reader:
    """One outstanding overlapped read, drained before freeing memory or the event."""
    def __init__(self, m, h):
        self.m = m
        self.h = h
        self.k = m.kernel32
        self.data = (ctypes.c_ubyte*12)()
        self.n = w.DWORD()
        self.ov = m.OVERLAPPED()
        self.event = self.k.CreateEventW(None, True, False, None)
        if not self.event:
            raise ctypes.WinError()
        self.ov.hEvent = self.event
        self.pending = False

    def next(self, timeout=40):
        if not self.pending:
            if not self.k.ResetEvent(self.event):
                raise ctypes.WinError()
            self.ov.Internal = self.ov.InternalHigh = 0
            self.n.value = 0
            if self.k.ReadFile(self.h, ctypes.byref(self.data), 12, ctypes.byref(self.n), ctypes.byref(self.ov)):
                ns = time.perf_counter_ns()
                immediate = True
            else:
                err = ctypes.GetLastError()
                if err != self.m.ERROR_IO_PENDING:
                    raise ctypes.WinError(err)
                self.pending = True
        if self.pending:
            rc = self.k.WaitForSingleObject(self.event, timeout)
            if rc == self.m.WAIT_TIMEOUT:
                return None
            if rc != self.m.WAIT_OBJECT_0:
                raise ctypes.WinError()
            ns = time.perf_counter_ns()
            if not self.k.GetOverlappedResult(self.h, ctypes.byref(self.ov), ctypes.byref(self.n), False):
                raise ctypes.WinError()
            self.pending = False
            immediate = False
        if self.n.value != 12:
            raise OSError(f'Неполный HID-отчёт из {self.n.value} байт')
        return ns, immediate, bytes(self.data)

    def close(self):
        if self.event:
            if self.pending:
                self.k.CancelIoEx(self.h, ctypes.byref(self.ov))
                self.k.GetOverlappedResult(self.h, ctypes.byref(self.ov), ctypes.byref(self.n), True)
                self.pending = False
            self.k.CloseHandle(self.event)
            self.event = None


def record_loop(reader, writer, seconds, guided, quiet, stop, now=time.perf_counter_ns):
    start = now()
    end = start+int(seconds*1e9) if seconds else None
    next_status = start
    next_key = start
    previous_phase = None
    while True:
        t = now()
        if end is not None and t >= end:
            return 'timer'
        if t >= next_key:
            next_key = t+40_000_000
            if stop():
                return 'manual'
        if t >= next_status:
            elapsed = (t-start)/1e9
            if guided:
                phase = next((p for p in GUIDE if p[0] <= elapsed < p[1]), None)
                if phase and previous_phase != phase:
                    print(f'\n{phase[0]:02}–{phase[1]:02} с   {phase[2]}', flush=True)
                previous_phase = phase
            if not quiet:
                print(f'\r  {elapsed:5.1f} с    {writer.count:8d} пакетов    Enter для остановки   ',
                      end='', flush=True)
            next_status = t+250_000_000 if guided else t+1_000_000_000
        packet = reader.next()
        if packet is not None:
            ns, immediate, data = packet
            if end is not None and ns >= end:
                return 'timer'
            writer.add(ns-start, immediate, data)


def record(root, directory, mode, seconds, tag, guided, quiet):
    if sys.platform != 'win32':
        raise RuntimeError('Запись через HID доступна в Windows')
    import msvcrt
    import capture as control
    if mode not in ('normal', 'paired') or (mode == 'paired' and not 0 < seconds <= 330):
        raise ValueError('Для парной записи нужен предел от 1 до 330 секунд')
    if guided and (mode != 'paired' or seconds != 90):
        raise ValueError('Сценарий занимает 90 секунд в режиме paired')
    if tag and not TAGS.fullmatch(tag):
        raise ValueError('Некорректная метка файла')
    m = control.load_logger(root)
    path, release = control.identity(m)
    version = firmware_version(release)
    if mode == 'paired' and release not in PAIRED_RELEASES:
        raise ValueError('Для парной записи нужна установленная v36 или v37')
    flags = {'stop': False}
    def stop():
        if flags['stop']:
            return True
        return sys.stdin.isatty() and msvcrt.kbhit() and msvcrt.getwch() in ('\r','\n','q','Q','\x1b')
    def cancel(*_):
        flags['stop'] = True
    raw = None
    problem = None
    reason = 'error'
    count = None
    old = signal.signal(signal.SIGINT, cancel)
    try:
        with diagnostic(m, path, release, mode, control):
            h, opened, caps = m.open_vendor_hid(control.VID, control.PID, control.MI)
            try:
                if (path != opened or caps.UsagePage != 0xff0a or caps.Usage != 1
                        or caps.InputReportByteLength != 12 or caps.OutputReportByteLength != 12):
                    raise RuntimeError('Изменился HID-интерфейс')
                buffers = w.ULONG()
                known = m.hid.HidD_GetNumInputBuffers(h, ctypes.byref(buffers))
                created = datetime.now().astimezone()
                meta = dict(logger=LOGGER_VERSION, firmware=release, version=version, mode=mode,
                            guided=guided, duration_s=seconds, created=created.isoformat(),
                            timestamp='Windows perf_counter_ns at ReadFile or event completion',
                            hid='28BD:0928 MI_02 FF0A:01', buffers=int(buffers.value) if known else None)
                print(f'{release}   {mode}   Enter или Ctrl+C для остановки', flush=True)
                if mode == 'paired':
                    print('Временная диагностика включена. После остановки будет отправлена команда возврата.')
                with contextlib.closing(Reader(m, h)) as reader:
                    raw, stream = reserve(directory, created.strftime('%Y%m%d_%H%M%S'), version, mode, tag)
                    with stream:
                        print('Файл', raw.with_suffix('.csv'), flush=True)
                        with contextlib.closing(Recorder(stream, meta)) as writer:
                            reason = record_loop(reader, writer, seconds, guided, quiet, stop)
                            count = writer.count
            finally:
                m.kernel32.CloseHandle(h)
    except Exception as exc:
        if raw is None:
            raise
        problem = exc
        reason = 'interrupted'
    finally:
        signal.signal(signal.SIGINT, old)
    print('\nОбрабатываю запись…')
    try:
        dest = export(raw, reason, count)
    except BaseException:
        print('Для восстановления сохранился файл', raw, file=sys.stderr)
        raise
    if problem is None:
        # Only the temporary spool exclusively created for this invocation.
        try:
            raw.unlink()
        except OSError as exc:
            print(f'Осталась резервная запись {raw} ({exc})', file=sys.stderr)
    else:
        print(f'Запись прервана. {problem}\nОсталась исходная запись {raw}', file=sys.stderr)
    return dest, problem is None
