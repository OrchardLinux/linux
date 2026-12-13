#!/usr/bin/env python3
"""Generate sound/soc/apple/maggie_act_profile.h from a local kernelcache.

The actuator coefficient tables and gain constants are Apple data: they
must never be committed. This script (our code) reads them from a LOCAL
D111 kernelcache copy and emits a build-local header that is gitignored.
Anyone rebuilding the actuator path runs their own copy through this.

Usage: maggie_act_gen.py <kernelcache> [output-header]
Exit nonzero unless every structural check passes.
"""
import struct
import sys

N_F0 = 46
F0_MIN, F0_MAX = 110, 155
FIXED_OFFS = [926, 1018, 1110, 1202, 1294, 1386, 1478,
              1570, 1662, 1754, 1846, 1938]
FIXED_REGS = [0x05, 0x06, 0x07, 0x08, 0x09, 0x44, 0x45,
              0x0A, 0x0B, 0x11, 0x12, 0x16]
VAR_REGS = [0x19 + i for i in range(13)]
VAR_OFFS = [2030 + 92 * i for i in range(13)]
REGS = FIXED_REGS + VAR_REGS

VMA_F0 = 0xFFFFFFF0055C9E96
VMA_C0 = 0xFFFFFFF0055C9DC0
VMA_TBASE = 0xFFFFFFF0055CA000


def parse_segments(blob):
    magic = struct.unpack("<I", blob[:4])[0]
    assert magic in (0xFEEDFACF, 0xCAFEBABE, 0xCAFEBABF), "not a Mach-O/FAT image"
    off = 4
    if magic in (0xCAFEBABE, 0xCAFEBABF):
        (narch,) = struct.unpack(">I", blob[off:off + 4])
        off += 4
        for _ in range(narch):
            cputype, _, fo, _, _, _, _ = struct.unpack(">7I", blob[off:off + 28])
            if cputype == 0x0100000C:
                blob = blob[fo:]
                break
            off += 28
        (magic,) = struct.unpack("<I", blob[:4])
        assert magic == 0xFEEDFACF, "no arm64 slice found"
    (ncmds,) = struct.unpack("<I", blob[16:20])
    off = 32
    segs = []
    for _ in range(ncmds):
        cmd, clen = struct.unpack("<2I", blob[off:off + 8])
        if cmd == 0x19:
            name = blob[off + 8:off + 24].split(b"\0")[0].decode()
            vmaddr, vmsize, fo, _ = struct.unpack(
                "<4Q", blob[off + 24:off + 56])
            segs.append((name, vmaddr, fo))
        off += clen
    return blob, segs


def vma_to_fileoff(segs, vma):
    # resolve via segment list recorded with sizes
    for name, vmaddr, fo, size in segs:
        if vmaddr <= vma < vmaddr + size:
            return fo + (vma - vmaddr)
    raise KeyError("VMA %#x in no segment" % vma)


def main():
    kc_path = sys.argv[1]
    out_path = (sys.argv[2] if len(sys.argv) > 2
                else "maggie_act_profile.h")
    blob = open(kc_path, "rb").read()
    blob, raw = parse_segments(blob)
    # re-parse with sizes
    (ncmds,) = struct.unpack("<I", blob[16:20])
    off = 32
    segs = []
    for _ in range(ncmds):
        cmd, clen = struct.unpack("<2I", blob[off:off + 8])
        if cmd == 0x19:
            vmaddr, vmsize, fo, _ = struct.unpack(
                "<4Q", blob[off + 24:off + 56])
            segs.append(("", vmaddr, fo, vmsize))
        off += clen

    def at(vma, n):
        fo = vma_to_fileoff(segs, vma)
        return blob[fo:fo + n]

    grid = list(struct.unpack("<%dH" % N_F0, at(VMA_F0, N_F0 * 2)))
    assert grid == list(range(F0_MIN, F0_MAX + 1)), "f0 grid mismatch"

    consts = []
    for i in range(3):
        bits, = struct.unpack("<I", at(VMA_C0 + 4 * i, 4))
        assert (bits >> 23) & 0xFF != 0xFF, "non-finite constant"
        consts.append(bits)
    c0b, c1b, c2b = consts

    def norm24(bits):
        neg = (bits >> 31) & 1
        ef = (bits >> 23) & 0xFF
        frac = bits & 0x7FFFFF
        assert ef not in (0, 0xFF), "constant not normal f32"
        mant = (1 << 23) | frac
        return (-mant if neg else mant), ef - 150

    tabs = {}
    for reg, o in zip(FIXED_REGS, FIXED_OFFS):
        tabs[reg] = list(struct.unpack(
            "<%dH" % N_F0, at(VMA_TBASE + o, N_F0 * 2)))
    for reg, o in zip(VAR_REGS, VAR_OFFS):
        tabs[reg] = list(struct.unpack(
            "<%dH" % N_F0, at(VMA_TBASE + o, N_F0 * 2)))

    with open(out_path, "w") as f:
        f.write("/* GENERATED LOCALLY by maggie_act_gen.py - NEVER COMMIT.\n"
                " * D11 (self+0x1cc == 0) actuator coefficient tables,\n"
                " * verbatim from a local kernelcache. f0 grid 110..155.\n"
                " * Slot order matches maggie_act_regs[] below. */\n"
                "#define MAGGIE_ACT_F0_MIN %d\n"
                "#define MAGGIE_ACT_F0_MAX %d\n"
                "#define MAGGIE_ACT_NF0 %d\n" % (F0_MIN, F0_MAX, N_F0))
        f.write("static const u16 maggie_act_grid[MAGGIE_ACT_NF0] = {\n")
        f.write("".join("\t%s\n" % ", ".join(
            str(v) for v in grid[i:i + 8]) + ("," if i + 8 < N_F0 else "")
            for i in range(0, N_F0, 8)))
        f.write("};\n")
        f.write("static const u16 maggie_act_regs[%d] = {\n" % len(REGS))
        f.write("\t%s\n" % ", ".join("0x%02x" % r for r in REGS))
        f.write("};\n")
        f.write("static const u16 maggie_act_tabs[%d]"
                "[MAGGIE_ACT_NF0] = {\n" % len(REGS))
        for r in REGS:
            t = tabs[r]
            f.write("\t{ /* reg 0x%02x */\n" % r)
            for i in range(0, N_F0, 8):
                row = t[i:i + 8]
                f.write("\t\t%s%s\n" % (
                    ", ".join("0x%04x" % v for v in row),
                    "," if i + 8 < N_F0 else ""))
            f.write("\t},\n")
        f.write("};\n")
        names = ["C0", "C1", "C2"]
        for nm, b in zip(names, consts):
            sig, exp = norm24(b)
            f.write("/* %s f32 bits 0x%08x */\n"
                    "static const s32 maggie_act_%s_sig = %d;\n"
                    "static const int maggie_act_%s_exp = %d;\n"
                    % (nm, b, nm, sig, nm, exp))
    print("wrote %s: %d regs x %d entries, C0/C1/C2 bits %08x/%08x/%08x"
          % (out_path, len(REGS), N_F0, c0b, c1b, c2b))


main()
