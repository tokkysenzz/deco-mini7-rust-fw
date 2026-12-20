"""MIPS acceptance matrix. Only works on an ELF image, with simulated I/O."""
import argparse
from contextlib import redirect_stdout
import io
from pathlib import Path
import traceback
from simulate import Board

def checks():
    yield {'recovery': True}
    yield {'reset': True,'fringe': True}
    yield {'events': True}
    yield {'events': True,'reset': True,'fringe': True}
    for speed in [1.5, 3]:
        yield dict(cpi=speed,approach=True)
        yield dict(cpi=speed,weak_entry=True,fringe=True)
    for cpi in [1.5, 2, 3]:
        for freq in range(14,20):
            yield dict(cpi=cpi,freq=freq,phase=0,fringe=True)
    for freq in (14,15,16):
        for phase in (1500,3000):
            yield dict(cpi=3,freq=freq,phase=phase)
    for phase in [12000,30000,48000]:
        yield dict(cpi=2,freq=16,phase=phase)

def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--elf',type=Path,default=Path(__file__).resolve().parents[1]/'target/mipsel-unknown-none/release/mini7-fw')
    a = p.parse_args()
    passed=failed=0
    for opts in checks():
        b = Board(a.elf,**opts)
        buf=io.StringIO()
        try:
            with redirect_stdout(buf):
                b.run()
            print('PASS',opts, ' '.join(x for x in buf.getvalue().splitlines() if 'model ticks' in x), flush=True)
            passed+=1
        except Exception:
            failed+=1
            print('FAIL',opts,buf.getvalue(),flush=True)
            traceback.print_exc()
    print('MIPS cases passed',passed,'failed',failed)
    return 1 if failed else 0
if __name__ == '__main__':
    raise SystemExit(main())
