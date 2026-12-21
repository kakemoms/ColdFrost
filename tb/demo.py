"""Replay the demo's bare-metal binaries from tb/build/demo."""
from pathlib import Path
import subprocess as sp
import sys
import struct
import re
from emac_reference import compare

def illegal_probes():
    # Each excluded CHECK uses one opcode (the last uses BYTEREV twice).
    src = Path('test_instructions.c').read_text()
    excluded = src.split('test_legacy(void)',1)[1].split('test_emac(void)',1)[0]
    checks = excluded.split('CHECK(')[:-1]
    assert len(checks) == 13
    for block in checks:
        opcode = re.findall(r'\.short 0x([0-9A-Fa-f]+)',block)[-1]
        Path('probe.hex').write_text('@4000\n'+opcode+'4e40\n')
        out = sp.check_output(['vvp','demo.vvp','+image=probe.hex'], text=True)
        print(opcode, out.splitlines()[0])
        if 'EXIT vector=4 pc=00010000 ' not in out:
            return False
    return True

def run(name):
    elf = name + '.elf'
    syms = {r[2]: int(r[0],16) for line in sp.check_output(
        ['m68k-linux-gnu-nm',elf],text=True).splitlines() if len(r:=line.split())==3}
    assert syms['_start']==0x10000
    sp.run(['m68k-linux-gnu-objcopy','-O','binary',elf,name+'.bin'],check=True)
    data = Path(name+'.bin').read_bytes()
    data += bytes(syms['__bss_end']-0x10000-len(data))
    data += bytes(-len(data)%4)
    words = [x for x, in struct.iter_unpack('>I',data)]
    Path(name+'.hex').write_text('@4000\n'+''.join(f'{x:08x}\n' for x in words))
    ram = dict(zip(range(65536,65536+len(data),4),words))
    with open(name+'.log','w') as log:
        sp.run(['vvp','demo.vvp','+image='+name+'.hex','+trace'],stdout=log,check=True)
    exit_line = 'no exit'
    for line in Path(name+'.log').read_text().splitlines():
        if line.startswith('EXIT'): exit_line=line
        if line.startswith('W '):
            a,v,m,pc = (int(x,16) for x in line.split()[1:])
            a &= ~3
            ram[a] = ram.get(a,0)&~m | v&m
    print(name,exit_line)
    def get(key): return ram[syms[key]]
    ok = 'vector=32 ' in exit_line
    if name == 'test_instructions':
        return ('vector=4 ' in exit_line and get('g_pass')==138 and get('g_fail')==0
                and data[int(exit_line.split('pc=')[1][:8],16)-65536:][:2] == bytes.fromhex('c141'))
    if 'emac_count' in syms:
        ref = Path('emac-full.txt' if 'full' in name else 'emac-qemu.txt').read_text().splitlines()
        matches=0
        rows=[]
        if get('emac_count')!=len(ref): return False
        for i in range(get('emac_count')):
            row = ' '.join(f'{ram[syms["emac_results"]+12*i+4*j]:08x}' for j in range(3))
            rows.append(row)
            if row==ref[i]: matches+=1
        Path(name+'.rtl.txt').write_text('\n'.join(rows)+'\n')
        print('C emulator' if 'full' in name else 'QEMU', 'matching records',matches,'/',len(ref))
        if 'full' in name:
            ok &= compare(rows,ref,'demo_emac.csv')
        else:
            ok &= matches==len(ref)==12
    elif 'result_pass' in syms:
        print('pass/fail',get('result_pass'),get('result_fail'),'intermediate',get('g_pass'),get('g_fail'))
        ok &= get('result_fail')==0 and get('result_pass')==149
    else:
        values=[get('result_'+k) for k in ['fib','gcd','sum','bits','sqrt_i']]
        print(values)
        ok &= values==[55,21,5050,2645,1414]
    return ok

if __name__ == '__main__':
    results = [run(n) for n in sys.argv[1:]]
    sys.exit(not (illegal_probes() and all(results)))
