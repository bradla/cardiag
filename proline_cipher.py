# Port of ScanTool.exe 0xDA1080-0xDA1425 (packet cipher used for the ProLine VCI).
SBOX = [0xE,0x4,0xD,0x1,0x2,0xF,0xB,0x8,0x3,0xA,0x6,0xC,0x5,0x9,0x0,0x7]
INV  = [0xE,0x3,0x4,0x8,0x1,0xC,0xA,0xF,0x7,0xD,0x9,0x6,0xB,0x2,0x0,0x5]
MUL2 = [0x0,0x2,0x4,0x6,0x8,0xA,0xC,0xE,0x3,0x1,0x7,0x5,0xB,0x9,0xF,0xD]
VCI_KEY = 0x4DA8

def round_keys(k0):
    lo, hi = k0 & 0xFF, k0 >> 8
    a = ((hi >> 4) ^ 1) ^ SBOX[lo & 0xF]
    k1hi = (a << 4) | (a ^ (hi & 0xF))
    b2 = a ^ (hi & 0xF) ^ (lo >> 4)
    b3 = b2 ^ (lo & 0xF)
    k1lo = (b2 << 4) | b3
    c0 = ((k1hi >> 4) ^ 2) ^ SBOX[b3]
    c1 = c0 ^ (k1hi & 0xF)
    k2hi = (c0 << 4) | c1
    c2 = c1 ^ (k1lo >> 4)
    k2lo = (c2 << 4) | ((k1lo & 0xF) ^ c2)
    return k0, (k1hi << 8) | k1lo, (k2hi << 8) | k2lo

def _key(p, k): p[0] ^= k >> 8; p[1] ^= k & 0xFF
def _sub(p, t):
    for i in (1, 0): p[i] = (t[p[i] >> 4] << 4) | t[p[i] & 0xF]
def _shift(p):
    a, b = p
    p[0] = (a & 0xF0) | (b & 0x0F); p[1] = (b & 0xF0) | (a & 0x0F)
def _mix(p):
    for i in (1, 0):
        t = MUL2[(p[i] >> 4) ^ (p[i] & 0xF)]
        p[i] ^= (t << 4) | t

def encrypt(data, key=VCI_KEY):
    k0, k1, k2 = round_keys(key); out = bytearray(data)
    for i in range(0, len(out) - 1, 2):
        p = out[i:i+2]
        _key(p, k0); _sub(p, SBOX); _shift(p); _mix(p)
        _key(p, k1); _sub(p, SBOX); _shift(p); _key(p, k2)
        out[i:i+2] = p
    return bytes(out)

def decrypt(data, key=VCI_KEY):
    k0, k1, k2 = round_keys(key); out = bytearray(data)
    for i in range(0, len(out) - 1, 2):
        p = out[i:i+2]
        _key(p, k2); _shift(p); _sub(p, INV); _key(p, k1)
        _mix(p); _shift(p); _sub(p, INV); _key(p, k0)
        out[i:i+2] = p
    return bytes(out)
