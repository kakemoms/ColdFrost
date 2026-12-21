#!/usr/bin/env python3
"""ColdFire V4e (ISA_B) subset using AP68060 microcode routines.

Every entry is one opcode pattern:

  pat    16 characters, MSB first: '0'/'1' fixed, anything else free
  name   WinUAE mnemonic (readcpu lookuptab), used for the oracle check
  rt     microcode routine name (see ucode.py)
  sz     operation size: 'B' 'W' 'L', 'z' (bits 7:6, 11 excluded),
         'Z' (MOVE, bits 13:12: 01 B, 11 W, 10 L), 'U' unsized
  ea0    allowed modes of the EA in bits 5:0, or None
  ea1    allowed modes of the MOVE destination EA (bits 11:6), or None
  nfix   fixed extension words that follow the operation word
  imm    immediate field kind that follows the fixed words:
           None, 'z' (op size), 'B' (1 word), 'W', 'L',
           'bcc' (8-bit displacement, $00 -> word, $FF -> long),
           'trapcc' (opword bits 2:0: 010 word, 011 long, 100 none),
           'fbcc' (bit 6: 0 word, 1 long)
  priv   privileged (vector 8 in user mode)
  esz    size of an immediate EA (#<data>) if it differs from sz
  fea    fixed EAs: 1 = (Ay)+,(Ax)+ (CMPM), 2 = -(Ay),-(Ax) (ADDX etc.),
         3 = MOVE16 operands

D1 checks extension words separately.
"""

# addressing mode index order
MODES = ['Dn', 'An', 'Ai', 'Aip', 'Apd', 'Ad16', 'Ax', 'absW', 'absL',
         'pc16', 'pcx', 'imm']
ALL   = set(MODES)
DATA  = ALL - {'An'}
MEM   = ALL - {'Dn', 'An'}
ALT   = {'Dn', 'An', 'Ai', 'Aip', 'Apd', 'Ad16', 'Ax', 'absW', 'absL'}
DALT  = ALT - {'An'}
MALT  = ALT - {'Dn', 'An'}
CTL   = {'Ai', 'Ad16', 'Ax', 'absW', 'absL', 'pc16', 'pcx'}
CALT  = {'Ai', 'Ad16', 'Ax', 'absW', 'absL'}
DN    = {'Dn'}
AN    = {'An'}


class I:
    def __init__(self, pat, name, rt, sz='U', ea0=None, ea1=None, nfix=0,
                 imm=None, priv=False, esz=None, fea=0):
        pat = pat.replace(' ', '')
        assert len(pat) == 16, pat
        self.pat, self.name, self.rt, self.sz = pat, name, rt, sz
        self.ea0, self.ea1, self.nfix, self.imm = ea0, ea1, nfix, imm
        self.priv, self.esz = priv, esz
        # fixed EAs: 1 (Ay)+,(Ax)+  2 -(Ay),-(Ax)  (registers in 2:0 and 11:9)
        self.fea = fea

    def match(self, op):
        for i, c in enumerate(self.pat):
            b = (op >> (15 - i)) & 1
            if c == '0' and b:
                return False
            if c == '1' and not b:
                return False
        return True


def ea_index(mode, reg):
    if mode < 7:
        return mode
    if reg <= 4:
        return 7 + reg
    return None


def ea_name(mode, reg):
    i = ea_index(mode, reg)
    return None if i is None else MODES[i]


T = []
def add(*a, **k):
    T.append(I(*a, **k))


SHORT_EA = {'Dn', 'Ai', 'Aip', 'Apd', 'Ad16'}
for prefix, name in [('0000', 'OR'), ('0010', 'AND'), ('0100', 'SUB'),
                     ('0110', 'ADD'), ('1010', 'EOR')]:
    add('0000' + prefix + '10......', name, 'IMM_OP', 'L', ea0=DN, imm='z')
add('0000 1100 .... ....', 'CMP', 'IMM_CMP', 'z', ea0=DN, imm='z')
for bits, name in [('00', 'BTST'), ('01', 'BCHG'), ('10', 'BCLR'), ('11', 'BSET')]:
    routine = 'BTST' if name == 'BTST' else 'BIT'
    add('00001000' + bits + '......', name, routine + '_IMM', 'B', ea0=SHORT_EA, imm='B')
    add('0000...1' + bits + '......', name, routine + '_DYN', 'B',
        ea0=DATA - {'imm'} if name == 'BTST' else DALT)

for prefix, size in [('0001', 'B'), ('0010', 'L'), ('0011', 'W')]:
    sources = DATA if size == 'B' else ALL
    simple = sources & {'Dn', 'An', 'Ai', 'Aip', 'Apd'}
    displacement = simple | {'Ad16', 'pc16'}
    if size != 'L':
        displacement |= {'imm'}
    add(prefix + '............', 'MOVE', 'MOVE', size, ea0=sources, ea1=DALT)
    add(prefix + '...101......', 'MOVE', 'MOVE', size, ea0=displacement, ea1={'Ad16'})
    add(prefix + '...11.......', 'MOVE', 'MOVE', size, ea0=simple, ea1={'Ax', 'absW', 'absL'})
    if size != 'B':
        add(prefix + '...001......', 'MOVEA', 'MOVEA', size, ea0=ALL)

for prefix, name in [('0000', 'NEGX'), ('0100', 'NEG'), ('0110', 'NOT')]:
    add('0100' + prefix + '10......', name, 'UNARY', 'L', ea0=DN)
add('0100 0010 .... ....', 'CLR', 'CLR_W', 'z', ea0=DALT)
for bits in ('00', '01', '10'):
    add('01001010' + bits + '......', 'TST', 'TST', 'z', ea0=DATA if bits == '00' else ALL)
add('0100 0000 11.. ....', 'MVSR2', 'MOVE_FROM_SR', 'W', ea0=DN, priv=True)
add('0100 0010 11.. ....', 'MVSR2', 'MOVE_FROM_CCR', 'W', ea0=DN)
add('0100 0100 11.. ....', 'MV2SR', 'MOVE_TO_CCR', 'W', ea0=DN | {'imm'})
add('0100 0110 11.. ....', 'MV2SR', 'MOVE_TO_SR', 'W', ea0=DN | {'imm'}, priv=True)
add('0100 1000 0100 0...', 'SWAP', 'SWAP', 'W')
add('0100 1000 01.. ....', 'PEA', 'PEA', 'L', ea0=CTL)
add('0100 1000 1000 0...', 'EXT', 'EXT', 'W')
add('0100 1000 1100 0...', 'EXT', 'EXT', 'L')
add('0100 1001 1100 0...', 'EXT', 'EXTB', 'L')
add('0100 1000 11.. ....', 'MVMLE', 'MOVEM_RM', 'L', ea0={'Ai', 'Ad16'}, nfix=1)
add('0100 1100 11.. ....', 'MVMEL', 'MOVEM_MR', 'L', ea0={'Ai', 'Ad16'}, nfix=1)
add('0100 1010 11.. ....', 'TAS', 'TAS', 'B', ea0=DALT)
add('0100 1010 1111 1100', 'ILLG', 'ILLEGAL')
add('0100 1010 1100 1000', 'HALT', 'HALT', priv=True)
add('0100 1010 1100 1100', 'PULSE', 'PULSE')
add('0100 1100 00.. ....', 'MULL', 'MULL', 'L', ea0=SHORT_EA, nfix=1)
add('0100 1100 01.. ....', 'DIVL', 'DIVL', 'L', ea0=SHORT_EA, nfix=1)
add('0100 1100 1000 0...', 'SATS', 'SATS', 'L')
add('0100 1110 0100 ....', 'TRAP', 'TRAP')
add('0100 1110 0101 0...', 'LINK', 'LINK', 'W', imm='W')
add('0100 1110 0101 1...', 'UNLK', 'UNLK', 'L')
add('0100 1110 0111 0001', 'NOP', 'NOP')
add('0100 1110 0111 0010', 'STOP', 'STOP', imm='W', priv=True)
add('0100 1110 0110 0...', 'MOVE2USP', 'MOVE_TO_USP', 'L', priv=True)
add('0100 1110 0110 1...', 'MOVEUSP', 'MOVE_FROM_USP', 'L', priv=True)
add('0100 1110 0111 0011', 'RTE', 'RTE', priv=True)
add('0100 1110 0111 0101', 'RTS', 'RTS')
add('0100 1110 0111 1011', 'MOVE2C', 'MOVEC_WR', 'L', nfix=1, priv=True)
add('1111 0010 00.. ....', 'FPU', 'FPU_GEN', 'L', ea0={'Dn', 'Ai', 'Aip', 'Apd', 'Ad16', 'pc16'}, nfix=1)
add('1111 0010 1.0. ....', 'FBcc', 'FBCC', imm='fbcc')
add('1111 0011 00.. ....', 'FSAVE', 'FSAVE', 'L', ea0={'Ai', 'Ad16'}, priv=True)
add('1111 0011 01.. ....', 'FRESTORE', 'FRESTORE', 'L', ea0={'Ai', 'Ad16', 'pc16'}, priv=True)
add('0100 1110 10.. ....', 'JSR', 'JSR', ea0=CTL)
add('0100 1110 11.. ....', 'JMP', 'JMP', ea0=CTL)
add('0100 ...1 11.. ....', 'LEA', 'LEA', 'L', ea0=CTL)

add('0101 ...0 10.. ....', 'ADD', 'QUICK', 'L', ea0=DALT)
add('0101 ...1 10.. ....', 'SUB', 'QUICK', 'L', ea0=DALT)
add('0101 ...0 1000 1...', 'ADDA', 'QUICK_A', 'L')
add('0101 ...1 1000 1...', 'SUBA', 'QUICK_SA', 'L')
add('0101 .... 11.. ....', 'Scc', 'SCC', 'B', ea0=DN)
for suffix in ('010', '011', '100'):
    add('0101 0001 1111 1' + suffix, 'TRAPcc', 'TRAPCC', imm='trapcc')
add('0110 0001 .... ....', 'BSR', 'BSR', imm='bcc')
add('0110 .... .... ....', 'Bcc', 'BCC', imm='bcc')
add('0111 ...0 .... ....', 'MOVE', 'MOVEQ', 'L')
add('0111 ...1 00.. ....', 'MVS', 'MVS', 'B', ea0=ALL)
add('0111 ...1 01.. ....', 'MVS', 'MVS', 'W', ea0=ALL)
add('0111 ...1 10.. ....', 'MVZ', 'MVZ', 'B', ea0=ALL)
add('0111 ...1 11.. ....', 'MVZ', 'MVZ', 'W', ea0=ALL)
add('1010 ...0 ..00 ....', 'MAC', 'MAC', 'L', nfix=1)
add('1010 ...0 .... ....', 'MAC', 'MAC_LOAD', 'L', ea0={'Ai', 'Aip', 'Apd', 'Ad16'}, nfix=1)
add('1010 0..1 0001 00..', 'MOVE', 'COPY_ACC', 'L')
add('1010 0..1 1100 ....', 'MOVCLR', 'CLEAR_ACC', 'L')
for prefix, register in [('0..1', 'ACC'), ('1001', 'MACSR'), ('1101', 'MASK'), ('1.11', 'ACCEXT')]:
    add('1010' + prefix + '00......', 'MOVE', 'TO_' + register, 'L', ea0={'Dn', 'An', 'imm'})
    add('1010' + prefix + '1000....', 'MOVE', 'FROM_' + register, 'L')
add('1010 1001 1100 0000', 'MOVE', 'MAC_CCR', 'L')
add('1010 ...1 01.. ....', 'MOV3Q', 'MOV3Q', 'L', ea0=ALT)

for prefix, name in [('1000', 'OR'), ('1100', 'AND'), ('1001', 'SUB'), ('1101', 'ADD')]:
    add(prefix + '...010......', name, 'OP_EA_DN', 'L', ea0=ALL if name in ('ADD', 'SUB') else DATA)
    add(prefix + '...110......', name, 'OP_DN_EA', 'L', ea0=MALT)
    if name in ('ADD', 'SUB'):
        add(prefix + '...110000...', name + 'X', 'ADDX_R', 'L')
        add(prefix + '...111......', name + 'A', name + 'A', 'L', ea0=ALL)
add('1011 ...0 .... ....', 'CMP', 'CMP_EA_DN', 'z', ea0=ALL)
add('1011 ...1 10.. ....', 'EOR', 'OP_DN_EA', 'L', ea0=DALT)
add('1011 ...0 11.. ....', 'CMPA', 'CMPA', 'W', ea0=ALL)
add('1011 ...1 11.. ....', 'CMPA', 'CMPA', 'L', ea0=ALL)
add('1000 ...0 11.. ....', 'DIVU', 'DIVW', 'W', ea0=DATA)
add('1000 ...1 11.. ....', 'DIVS', 'DIVW', 'W', ea0=DATA)
add('1100 ...0 11.. ....', 'MULU', 'MULW', 'W', ea0=DATA)
add('1100 ...1 11.. ....', 'MULS', 'MULW', 'W', ea0=DATA)
for kind, name in [('00', 'AS'), ('01', 'LS')]:
    for direction, suffix in [('0', 'R'), ('1', 'L')]:
        add('1110...' + direction + '10.' + kind + '...', name + suffix, 'SHIFT_R', 'L')
for cache in ('01', '10', '11'):
    add('11110100' + cache + '101...', 'CPUSHL', 'CACHE_OP', priv=True)


def bits_match(op):
    """The entry whose bit pattern is the most specific match (this is the
    hardware's priority casez), ignoring EA legality."""
    best = None
    for e in T:
        if not e.match(op):
            continue
        if e.sz == 'z' and ((op >> 6) & 3) == 3:
            continue
        fixed = sum(c in '01' for c in e.pat)
        assert best is None or fixed != best[0] or best[1] is e, \
            'equal-specificity overlap %04x' % op
        if best is None or fixed > best[0]:
            best = (fixed, e)
    return None if best is None else best[1]


def ea_legal(e, op):
    if e.ea0 is not None:
        n = ea_name((op >> 3) & 7, op & 7)
        if n is None or n not in e.ea0:
            return False
    if e.ea1 is not None:
        n = ea_name((op >> 6) & 7, (op >> 9) & 7)
        if n is None or n not in e.ea1:
            return False
    return True


# the 68060 has no trace on change of flow (T0): nothing is on its list
T0_RT = set()


def lookup(op):
    """Decode exactly as the hardware does: most specific bit pattern, then
    that entry's EA legality; None is an illegal/unimplemented opcode."""
    e = bits_match(op)
    if e is None or not ea_legal(e, op):
        return None
    return e
