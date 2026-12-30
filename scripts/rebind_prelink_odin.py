#!/usr/bin/env python3
"""Rebind prelinked 23F77 kexts from reference unstripped kernel onto freshly source-built xnu-12377.121.6."""
import bisect
import plistlib
import struct
import sys
from collections import Counter
from pathlib import Path

OLD_P = Path("/home/wjf/.gemini/antigravity/scratch/polaris-ios177/kernel-ios177.macho.before_slim")
NEW_P = Path("/home/wjf/.gemini/antigravity/scratch/odin-ios/out-kernel/mach.odin.unstripped")
OUT_P = Path("/home/wjf/.gemini/antigravity/scratch/odin-ios/out-kernel/kernel-ios177-odin.macho")

def align_up(v, a=0x4000):
    return (v + a - 1) & ~(a - 1)

def parse_macho(d, base=0):
    ncmds, _ = struct.unpack_from("<II", d, base + 16)
    off = base + 32
    segs = {}
    sects = []
    symtab = None
    for _ in range(ncmds):
        cmd, sz = struct.unpack_from("<II", d, off)
        if cmd == 0x19:
            sn = d[off+8:off+24].split(b"\x00", 1)[0].decode("ascii", "replace")
            vm, vmsz, fo, fsz = struct.unpack_from("<QQQQ", d, off+24)
            nsects, = struct.unpack_from("<I", d, off+64)
            segs[sn] = (vm, vmsz, fo, fsz, off, nsects)
            soff = off + 72
            for _ in range(nsects):
                sectname = d[soff:soff+16].split(b"\x00", 1)[0].decode("ascii", "replace")
                segname = d[soff+16:soff+32].split(b"\x00", 1)[0].decode("ascii", "replace")
                saddr, ssize = struct.unpack_from("<QQ", d, soff+32)
                sfo, salign, _, _, sflags = struct.unpack_from("<IIIII", d, soff+48)
                sects.append((segname, sectname, saddr, ssize, sfo, sflags))
                soff += 80
        elif cmd == 0x2:
            symtab = struct.unpack_from("<4I", d, off+8)
        off += sz
    return segs, sects, symtab

def load_syms(d, symtab):
    symoff, nsyms, stroff, strsz = symtab
    strs = d[stroff:stroff+strsz]
    by_name = {}
    by_addr = {}
    for i in range(nsyms):
        strx, n_type, _, _, n_val = struct.unpack_from("<IBBHQ", d, symoff + i * 16)
        if (n_type & 0x0E) != 0x0E or n_val == 0 or strx == 0:
            continue
        nm = strs[strx:strs.find(b"\x00", strx)].decode("utf-8", "replace")
        if not nm:
            continue
        is_ext = bool(n_type & 0x01)
        if nm not in by_name or is_ext:
            by_name[nm] = n_val
        if n_val not in by_addr or (is_ext and not by_addr[n_val][1]):
            by_addr[n_val] = (nm, is_ext)
    return by_name, by_addr, sorted(by_addr.keys())

def encode_branch(pc, target, is_bl):
    diff = target - pc
    if (diff & 3) or not (-(1 << 27) <= diff < (1 << 27)):
        raise ValueError(f"Branch out of range: pc={hex(pc)} target={hex(target)} diff={hex(diff)}")
    return (0x94000000 if is_bl else 0x14000000) | ((diff >> 2) & 0x03FFFFFF)

def main():
    old_d = OLD_P.read_bytes()
    new_d = NEW_P.read_bytes()
    old_segs, _, old_st = parse_macho(old_d)
    new_segs, _, new_st = parse_macho(new_d)
    old_by_name, old_by_addr, old_addrs = load_syms(old_d, old_st)
    new_by_name, new_by_addr, new_addrs = load_syms(new_d, new_st)

    k_lo = old_segs["__TEXT"][0]
    k_hi = max(vm + vmsz for sn, (vm, vmsz, fo, fsz, _, _) in old_segs.items() if not sn.startswith("__P") and sn != "__LINKEDIT")
    k_exec_lo, k_exec_sz = old_segs["__TEXT_EXEC"][0], old_segs["__TEXT_EXEC"][1]
    k_exec_hi = k_exec_lo + k_exec_sz

    def resolve_old_va(va):
        if va in old_by_addr:
            nm = old_by_addr[va][0]
            if nm in new_by_name:
                return new_by_name[nm], nm
            if ".cold." in nm:
                base = nm.split(".cold.", 1)[0]
                if base in new_by_name:
                    return new_by_name[base], base
            return None, f"MISSING_IN_NEW:{nm}"
        idx = bisect.bisect_right(old_addrs, va) - 1
        if idx >= 0:
            base_va = old_addrs[idx]
            delta = va - base_va
            if delta < 0x1000:
                nm = old_by_addr[base_va][0]
                if nm in new_by_name:
                    return new_by_name[nm] + delta, f"{nm}+{hex(delta)}"
                return None, f"MISSING_BASE:{nm}+{hex(delta)}"
        return None, f"UNMAPPED_OLD:{hex(va)}"

    # Extract kext executable code ranges from embedded MH_KEXT_BUNDLE headers in __PRELINK_TEXT
    tv, tvsz, tfo, tfsz, _, _ = old_segs["__PRELINK_TEXT"]
    ev, evsz, efo, efsz, _, _ = old_segs["__PLK_TEXT_EXEC"]
    dcv, dcvsz, dcfo, dcfsz, _, _ = old_segs["__PLK_DATA_CONST"]
    dv, dvsz, dfo, dfsz, _, _ = old_segs["__PRELINK_DATA"]
    iv, ivsz, ifo, ifsz, _, _ = old_segs["__PRELINK_INFO"]

    info_raw = old_d[ifo:ifo+ifsz].split(b"\x00", 1)[0]
    pl = plistlib.loads(b'<?xml version="1.0" encoding="UTF-8"?><plist version="1.0">' + info_raw + b'</plist>')
    code_ranges = []
    for it in pl.get("_PrelinkInfoDictionary", []):
        load_va = it.get("_PrelinkExecutableLoadAddr")
        if load_va and tv <= load_va < tv + tfsz:
            hdr_off = tfo + (load_va - tv)
            if struct.unpack_from("<I", old_d, hdr_off)[0] == 0xFEEDFACF:
                _, ksects, _ = parse_macho(old_d, hdr_off)
                for sg, sn, saddr, ssize, _, sflags in ksects:
                    if sg == "__TEXT_EXEC" and ssize > 0 and (sn == "__text" or (sflags & 0x80000400)):
                        code_ranges.append((saddr, saddr + ssize, it.get("CFBundleIdentifier", "?"), sn))
    print(f"Found {len(code_ranges)} kext executable code sections in __PLK_TEXT_EXEC")

    # Copy prelink buckets
    text_buf = bytearray(old_d[tfo:tfo+tfsz])
    exec_buf = bytearray(old_d[efo:efo+efsz])
    dconst_buf = bytearray(old_d[dcfo:dcfo+dcfsz])
    data_buf = bytearray(old_d[dfo:dfo+dfsz])
    info_buf = bytearray(old_d[ifo:ifo+ifsz])

    # 1. Rebind BL/B in all kext code sections
    bl_ok = 0
    bl_miss = Counter()
    for lo, hi, kid, sn in code_ranges:
        for pc in range(lo, hi, 4):
            rel = pc - ev
            insn, = struct.unpack_from("<I", exec_buf, rel)
            top6 = insn >> 26
            if top6 in (0x05, 0x25):
                imm = insn & 0x03FFFFFF
                if imm & 0x02000000:
                    imm -= 0x04000000
                tgt = pc + (imm << 2)
                if k_exec_lo <= tgt < k_exec_hi and tgt in old_by_addr:
                    nva, sym = resolve_old_va(tgt)
                    if nva is not None:
                        struct.pack_into("<I", exec_buf, rel, encode_branch(pc, nva, top6 == 0x25))
                        bl_ok += 1
                    else:
                        bl_miss[f"{kid}:{sym}"] += 1

    # 2. Rebind 8-byte pointers in __PLK_DATA_CONST and __PRELINK_DATA
    ptr_ok = 0
    ptr_miss = Counter()
    for name, buf in (("__PLK_DATA_CONST", dconst_buf), ("__PRELINK_DATA", data_buf)):
        for off in range(0, len(buf), 8):
            val, = struct.unpack_from("<Q", buf, off)
            if k_lo <= val < k_hi:
                nva, sym = resolve_old_va(val)
                if nva is not None:
                    struct.pack_into("<Q", buf, off, nva)
                    ptr_ok += 1
                else:
                    ptr_miss[f"{name}:{sym}"] += 1

    print(f"Rebound BL/B: {bl_ok} (missing: {len(bl_miss)})")
    print(f"Rebound PTRs: {ptr_ok} (missing: {len(ptr_miss)})")

    # Patch broken apfs_lowdisk_check_volume BL -> 0xfffffff004851cf0 (zeroed __PRELINK_DATA in reference kernel)
    # to MOV X0, #0 (0xD2800000) so low-disk APFS check never causes Kernel instruction fetch abort.
    for lowdisk_pc in (0xfffffff0044663ac, 0xfffffff0044834a0):
        rel = lowdisk_pc - ev
        if 0 <= rel <= len(exec_buf) - 4:
            cur = struct.unpack_from("<I", exec_buf, rel)[0]
            if (cur >> 26) == 0x25:
                struct.pack_into("<I", exec_buf, rel, 0xD2800000)
                print(f"Patched APFS lowdisk broken BL @ 0x{lowdisk_pc:x} -> MOV X0, #0")
    if bl_miss or ptr_miss:
        print("BL missing:", bl_miss.most_common(10))
        print("PTR missing:", ptr_miss.most_common(10))
        sys.exit(1)

    # 3. Assemble output Mach-O
    out = bytearray(new_d)
    while len(out) % 0x4000:
        out.append(0)

    fo_text = len(out); out.extend(text_buf)
    fo_exec = len(out); out.extend(exec_buf)
    fo_dconst = len(out); out.extend(dconst_buf)
    fo_data = len(out); out.extend(data_buf)
    fo_info = len(out); out.extend(info_buf)

    le_end = max(vm + vmsz for sn, (vm, vmsz, _, _, _, _) in new_segs.items() if vmsz > 0 and not sn.startswith("__P"))
    plk_info_va = align_up(le_end, 0x4000)

    updates = {
        "__PRELINK_TEXT":   (tv, tvsz, fo_text, len(text_buf)),
        "__PLK_TEXT_EXEC":  (ev, evsz, fo_exec, len(exec_buf)),
        "__PLK_DATA_CONST": (dcv, dcvsz, fo_dconst, len(dconst_buf)),
        "__PRELINK_DATA":   (dv, dvsz, fo_data, len(data_buf)),
        "__PRELINK_INFO":   (plk_info_va, len(info_buf), fo_info, len(info_buf)),
    }
    for sn, (va, vsz, fo, fsz) in updates.items():
        _, _, _, _, cmd_off, nsects = new_segs[sn]
        struct.pack_into("<QQQQ", out, cmd_off + 24, va, vsz, fo, fsz)
        if sn == "__PRELINK_INFO" and nsects >= 1:
            struct.pack_into("<QQI", out, cmd_off + 72 + 32, va, len(info_raw) + 1, fo)

    OUT_P.write_bytes(out)
    print(f"Wrote {OUT_P} ({len(out)} bytes = {len(out)/(1024*1024):.2f} MB)")

if __name__ == "__main__":
    main()
