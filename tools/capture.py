"""Read the build string or capture the validated 28BD:0928 interface on Windows.
This script never enters DFU. Trace mode is RAM-only and is cleared in finally.
"""
import argparse
import ctypes
from ctypes import wintypes as w
import importlib.util
from pathlib import Path
import sys
import hashlib

TAG = '26-12-19_mini7-v37'
VID, PID, MI = '28bd','0928','mi_02'
MODES = {'normal':0, 'coils':1, 'paired':2}
LOGGER = '15423cda2ddc93a3f863136e850ccd6df549b67e53d8b17be14c9f68f3bbf35a'

def load_logger(root):
    path = root/'pen_logger.py'
    if hashlib.sha256(path.read_bytes()).hexdigest() != LOGGER:
        raise RuntimeError('pen_logger.py differs from the version used for this release')
    spec = importlib.util.spec_from_file_location('pen_logger',path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m

def identity(m):
    matches = [p for p in m.enumerate_tablet_hid_paths(VID,PID) if MI in p.lower()]
    if len(matches) != 1:
        raise RuntimeError(f'Expected exactly one mini7 MI_02, found {len(matches)}')
    h,path,caps = m.open_vendor_hid(VID,PID,MI)
    try:
        if path != matches[0] or caps.UsagePage != 0xff0a or caps.Usage != 1:
            raise RuntimeError('Unexpected tablet HID Usage or path')
        if caps.InputReportByteLength != 12 or caps.OutputReportByteLength != 12:
            raise RuntimeError('Unexpected HID report size')
        get = m.hid.HidD_GetIndexedString
        get.argtypes = [w.HANDLE,w.ULONG,ctypes.c_void_p,w.ULONG]
        get.restype = ctypes.c_ubyte
        buf = ctypes.create_unicode_buffer(128)
        if not get(h,5,ctypes.byref(buf),ctypes.sizeof(buf)):
            raise ctypes.WinError()
        return path,buf.value
    finally:
        m.kernel32.CloseHandle(h)

def send_mode(m,h,mode):
    if mode not in MODES.values():
        raise ValueError('invalid trace mode')
    pkt = b'\x02\xf9M7TRACE\x24'+bytes([mode,0])
    written = w.DWORD()
    write = m.kernel32.WriteFile
    write.argtypes = [w.HANDLE,ctypes.c_void_p,w.DWORD,ctypes.POINTER(w.DWORD),ctypes.c_void_p]
    write.restype = w.BOOL
    if not write(h,ctypes.create_string_buffer(pkt),len(pkt),ctypes.byref(written),None):
        raise ctypes.WinError()
    if written.value != 12:
        raise RuntimeError('Short vendor HID write')

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',required=True,type=Path,help='xppen_work with the shared pen_logger.py')
    parser.add_argument('--probe',action='store_true',help='only read the device identity, never write')
    parser.add_argument('--seconds',type=int,default=60,choices=range(1,331),metavar='1..330')
    parser.add_argument('--mode',choices=MODES,default='normal')
    parser.add_argument('--out-dir',type=Path)
    args = parser.parse_args()
    m = load_logger(args.root)
    path,tag = identity(m)
    print(f'28BD:0928 MI_02, FF0A:01, IN/OUT 12 bytes, release {tag!r}',flush=True)
    if args.probe:
        return 0
    if tag != TAG:
        raise RuntimeError('Capture requires the identified v37 build. Nothing was written.')
    out = args.out_dir or args.root/'pen_logs'
    out.mkdir(exist_ok=True,parents=True)
    h = m.kernel32.CreateFileW(path,0x40000000,m.FILE_SHARE_READ_WRITE,None,m.OPEN_EXISTING,0,None)
    if h == m.INVALID_HANDLE_VALUE:
        raise ctypes.WinError()
    try:
        if identity(m)!=(path,TAG):
            raise RuntimeError('Device changed before capture')
        try:
            send_mode(m,h,MODES[args.mode])
            print(f'Temporary trace mode {args.mode} for {args.seconds} s',flush=True)
            return m.run_logger(argparse.Namespace(vid=VID,pid=PID,mi=MI,seconds=args.seconds,
                                tag='v37_'+args.mode,out_dir=str(out),quiet=True))
        finally:
            send_mode(m,h,0)
            print('Normal mode requested.',flush=True)
    finally:
        m.kernel32.CloseHandle(h)

if __name__ == '__main__':
    sys.dont_write_bytecode=True
    raise SystemExit(main())
