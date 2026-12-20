"""Build, check and export a complete IC-901 application. Offline, no device access."""
from pathlib import Path
import argparse
import hashlib
import struct
import subprocess
import sys
import tempfile
from elftools.elf.elffile import ELFFile

HERE = Path(__file__).resolve().parents[1]
ELF = HERE / 'target/mipsel-unknown-none/release/mini7-fw'
BASE = 0x1d006000
SIZE = 0x19000
END = BASE + SIZE
TAG = '26-12-19_mini7-v37'
STEM = 'mini7_rust_v37_osu'
PREVIOUS = '4e898b9d3d3c33c51c202807238692e91fa6852008ff69aa8fffcd657fd34413'
STOCK = 'ac0debfecbef9d53eaee3d85f2b73a46802b2e22e267c80f52693e438b934cc5'
UTILITY = 'dd00dca61538ec6e0742210bd04a202906d37b77613a85c05e066dcc7b35fac7'

def require(ok, message):
    if not ok:
        raise ValueError(message)

def sha(b):
    return hashlib.sha256(b).hexdigest()

def verified(path, expected):
    data = path.read_bytes()
    require(sha(data) == expected, f'Unexpected SHA-256 for {path}')
    return data

def decode_hex(data):
    """Only allow full, contiguous 100 KiB images at the physical IC-901 base."""
    buf = bytearray()
    high = None
    eof = False
    for line in data.decode('ascii').splitlines():
        require(not eof and line.startswith(':'), 'data after EOF or invalid record')
        p = bytes.fromhex(line[1:])
        require(len(p) >= 5 and p[0]+5 == len(p) and sum(p)%256 == 0, 'bad record size or checksum')
        lo = int.from_bytes(p[1:3], 'big')
        if p[3] == 4:
            require(lo == 0 and p[0] == 2, 'invalid extended linear address')
            high = int.from_bytes(p[4:6], 'big') << 16
            require(high in (BASE & ~65535, (END-1) & ~65535), 'invalid high address')
        elif p[3] == 0:
            require(high is not None and high+lo == BASE+len(buf), 'wrong base, hole or overlap')
            require(p[0] > 0 and lo + p[0] <= 65536 and len(buf)+p[0] <= SIZE, 'outside application')
            buf.extend(p[4:-1])
        elif p[3] == 1:
            require(lo == p[0] == 0 and len(buf) == SIZE, 'bad EOF or truncated image')
            eof = True
        else:
            raise ValueError(f'Unsupported HEX record {p[3]}')
    require(eof, 'missing EOF')
    return bytes(buf)

def check_reference(root):
    tool = root/'rel/win/xppen-tools.exe'
    verified(tool, UTILITY)
    stock = decode_hex(verified(root/'backup_mini7/ic901-stock.hex', STOCK))
    previous = decode_hex(verified(root/'out_mini7/mini7_rust_best_pen.hex', PREVIOUS))
    require(stock == (root/'backup_mini7/ic901-code.bin').read_bytes(), 'factory HEX/BIN mismatch')
    require(previous == (root/'out_mini7/mini7_rust_m2_pen.bin').read_bytes(), 'previous HEX/BIN mismatch')
    return tool, previous

def inspect_elf(path, previous):
    expected = bytearray(b'\xff'*SIZE)
    with path.open('rb') as f:
        elf = ELFFile(f)
        require(elf.little_endian and elf.elfclass == 32 and elf['e_machine'] == 'EM_MIPS', 'wrong CPU')
        require(elf['e_entry'] == 0x9d007000, 'wrong entry')
        bdt = elf.get_section_by_name('.usb_bdt')
        require(bdt['sh_addr'] == 0xa0000800 and bdt.data_size == 512, 'USB BDT')
        bss = elf.get_section_by_name('.bss')
        require(bss['sh_addr'] == 0xa0000000 and bss.data_size <= 2048, 'SRAM overlap')
        end = 0
        for sec in elf.iter_sections():
            if not sec['sh_flags'] & 2 or not sec.data_size:
                continue
            if sec['sh_type'] == 'SHT_NOBITS':
                require(sec.name in ('.usb_bdt','.bss'), 'unexpected BSS')
                continue
            off = sec['sh_addr'] - 0x80000000 - BASE
            require(0 <= end <= off < off+sec.data_size <= SIZE-4096, f'section layout: {sec.name}')
            end = off + sec.data_size
            expected[off:end] = sec.data()
        require(previous[:4096] == expected[:4096], 'vector table changed')
        require(TAG.encode('utf-16le') in expected[:end], 'missing release descriptor')
        symbols = list(elf.get_section_by_name('.symtab').iter_symbols())
        for name, old, size in [('tx_sample_fast',0x9d00b080,1596),('nvm_exec',0x9d00c7f0,228)]:
            sym, = [s for s in symbols if s.name.endswith(name)]
            start = sym['st_value']
            require(sym['st_size'] == size, f'{name} size changed')
            for pos in range(0,size,4):
                a, = struct.unpack_from('<I',previous,old-BASE-0x80000000+pos)
                b, = struct.unpack_from('<I',expected,start-BASE-0x80000000+pos)
                if a != b:
                    require(a>>26 == b>>26 == 2, f'{name} instruction changed at {pos}')
                    target = 0x90000000 | ((a & 0x3ffffff) << 2)
                    require(0 <= target-old < size and (b-a)*4 == start-old, f'{name} jump at {pos}')
            print(f'v34 {name} verified ({size} bytes, internal jump relocation allowed)')
        print(f'Entry {elf["e_entry"]:#x}, {end} bytes before padding, BSS {bss.data_size}, BDT {bdt.data_size}')
    return bytes(expected)

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',required=True,type=Path,help='local xppen_work with verified rollback files')
    parser.add_argument('--out',required=True,type=Path,help='output folder for new bin and hex')
    args=parser.parse_args()
    tool,previous = check_reference(args.root.resolve())
    out = args.out.resolve()
    def rustc(*args):
        return subprocess.check_output(['rustc',*args],cwd=HERE,text=True).strip()
    print(rustc('-V'))
    host = next(line.split(': ',1)[1] for line in rustc('-vV').splitlines() if line.startswith('host: '))
    objcopy = Path(rustc('--print','sysroot'))/'lib/rustlib'/host/'bin'/('llvm-objcopy.exe' if sys.platform=='win32' else 'llvm-objcopy')
    subprocess.run(['cargo','build','--frozen','--release','--bins'],check=True,cwd=HERE)
    expected = inspect_elf(ELF,previous)
    with tempfile.TemporaryDirectory(prefix='mini7-build-') as tmp:
        tmp=Path(tmp)
        tests=tmp/('host.exe' if sys.platform=='win32' else 'host')
        subprocess.run(['rustc','--edition=2024','--test','-C','overflow-checks=yes','-O','tests/host.rs','-o',tests],check=True,cwd=HERE)
        subprocess.run([tests],check=True)
        raw,hexfile=tmp/(STEM+'.bin'),tmp/(STEM+'.hex')
        subprocess.run([objcopy,'-O','binary','--gap-fill=0xff',ELF,raw],check=True)
        padded=raw.read_bytes().ljust(SIZE,b'\xff')
        require(padded==expected and padded[-4096:]==b'\xff'*4096,'ELF, objcopy or DFU page differs')
        raw.write_bytes(padded)
        subprocess.run([tool,'ihex',raw,'--ic','901','-o',hexfile],check=True)
        require(decode_hex(hexfile.read_bytes())==expected,'HEX round trip failed')
        out.mkdir(exist_ok=True,parents=True)
        for file in (raw,hexfile):
            dest=out/file.name
            require(not dest.exists() or file.read_bytes()==dest.read_bytes(),f'Different image already exists: {dest}')
        for file in (raw,hexfile):
            dest=out/file.name
            if not dest.exists():
                with dest.open('xb') as f:
                    f.write(file.read_bytes())
            print(sha(dest.read_bytes()),dest)
    print('All checks passed. No device commands executed.')

if __name__ == '__main__':
    main()
