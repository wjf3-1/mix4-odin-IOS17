#!/usr/bin/env python3
"""Build Xiaomi MIX 4 (odin) UniXNU UEFI + iOS 17.7 fastboot boot image.

Combines:
  1. Mu-Silicium BootShim (FD_BASE=0x9fd00000, FD_SIZE=0x200000, REQUIRES_KERNEL_HEADER=1)
  2. MIX 4 SILICIUM_UEFI.fd (with vendor DXEs, OdinKeyInputDxe, OdinBootMemoryDxe,
     UniXNURamDiskDxe, UniXNUDxe, UniXNU.efi, DarwinBoot.efi)
  3. Base SoC DTB (odin.dtb) appended after gzip(BootShim + SILICIUM_UEFI.fd)
  4. 80 MiB FAT32 UniXNU payload ramdisk containing:
     - /EFI/UniXNU/unixnu.toml
     - /Payloads/kernel.macho
     - /Payloads/kernel.macho.adt (DarwinBoot-ready MIX 4 iOS 17.7 ADT)
     - /Payloads/kernel.macho.trustcache
"""
import gzip
import os
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path("/home/wjf/.gemini/antigravity/scratch/odin-ios")
UEFI = ROOT / "uefi-work/Mu-Silicium"
WORK = ROOT / "uefi-work"
OUT = ROOT / "out-boot"
VENUS_TOOLS = ROOT / "refs/venus-xnu-build/venus-ios-port/tools"
sys.path.insert(0, str(VENUS_TOOLS))

import adt  # noqa: E402
from pyfatfs.PyFat import PyFat  # noqa: E402
from pyfatfs.PyFatFS import PyFatFS  # noqa: E402


def set_prop(node, key: str, val: bytes) -> None:
    for i, (k, f, v) in enumerate(node.props):
        if k == key:
            node.props[i] = (k, f, val)
            return
    node.props.append((key, 0, val))


def build_bootshim(out_bin: Path) -> bytes:
    src = UEFI / "BootShim/BootShim.S"
    obj = WORK / "BootShim.o"
    elf = WORK / "BootShim.elf"
    subprocess.run(
        [
            "clang",
            "--target=aarch64-none-elf",
            "-DFD_BASE=0x9fd00000",
            "-DFD_SIZE=0x200000",
            "-DREQUIRES_KERNEL_HEADER=1",
            "-c",
            str(src),
            "-o",
            str(obj),
        ],
        check=True,
    )
    subprocess.run(
        ["ld.lld", "--image-base=0x0", "-Ttext=0x0", str(obj), "-o", str(elf)],
        check=True,
    )
    subprocess.run(
        ["llvm-objcopy", "-O", "binary", str(elf), str(out_bin)],
        check=True,
    )
    data = out_bin.read_bytes()
    assert data[56:60] == b"ARMd", f"BootShim missing ARM64 magic: {data[56:60]!r}"
    print(f"[bootshim] built {out_bin} ({len(data)} bytes)")
    return data


def build_darwinboot_adt(out_path: Path) -> bytes:
    """Adapt proven iOS 17.7 ADT for MIX 4 (odin) under DarwinBoot."""
    ref_adt = OUT / "polaris-esp/kernel.macho.adt"
    root, _ = adt.parse(ref_adt.read_bytes())

    # Drop /pram so check_for_panic_log() never dc-zva faults on SM8350
    root.children = [c for c in root.children if c.name != "pram"]

    for c in root.children:
        if c.name == "chosen":
            # Match OdinBootMemoryDxe ADD_LIMIT (2 GiB) and working polaris-17.7 kernel-6gb ADT
            set_prop(c, "darwinboot-memory-size", struct.pack("<Q", 0x80000000))
            # Match root APFS volume regardless of whether UFS enumerates it as disk1s1 or disk3s1
            set_prop(
                c,
                "root-matching",
                b'<dict><key>IOProviderClass</key><string>AppleAPFSVolume</string>'
                b'<key>IOPropertyMatch</key><dict><key>BSD Major</key><integer size="32">1</integer></dict></dict>\x00',
            )
            for sub in c.children:
                if sub.name == "memory-map":
                    # DarwinBoot fills in TrustCache (no RAMDisk so UFS windows are always disk0..2 -> APFS disk3s1)
                    sub.props = [(k, f, v) for (k, f, v) in sub.props if k not in ("TrustCache", "RAMDisk")]
                    sub.props.append(("TrustCache", 0, b"\x00" * 16))
        elif c.name == "sweet-fbcon":
            set_prop(c, "reg", struct.pack("<2Q", 0xEA600000, 0x02400000))
            set_prop(c, "width", struct.pack("<I", 1080))
            set_prop(c, "height", struct.pack("<I", 2400))
            set_prop(c, "stride", struct.pack("<I", 1080 * 4))
        elif c.name == "arm-io":
            c.children = [
                sub for sub in c.children
                if sub.name not in ("pmgr", "i2c@a98000")
            ]
            for sub in c.children:
                if sub.name == "wlan":
                    set_prop(sub, "device_type", b"wlan\x00")
                    set_prop(sub, "compatible", b"odin,qca6490\x00")
                elif sub.name == "intc":
                    # Keep /arm-io/intc node (ADT interrupt-parent phandle target) at dummy 0x17900000
                    # so legacy libArmCpu.a fails mapGic() and stays inactive; otherwise
                    # ArmCpu::initDistributor() writes GICD_ICENABLER at 0x17A00184 -> SM8350 SError.
                    # Real SM8350 GICv3 (0x17A00000 / 0x17A60000) is driven safely by PolarisCPU + cpu.c.
                    set_prop(sub, "reg", struct.pack("<4Q", 0x17900000, 0x10000, 0x17960000, 0x100000))
                    set_prop(sub, "virtual-timer-intid", struct.pack("<I", 27))
                elif sub.name == "disp0":
                    set_prop(sub, "canvas-width", struct.pack("<I", 1080))
                    set_prop(sub, "canvas-height", struct.pack("<I", 2400))
        elif c.name == "cpus":
            # SM8350-AC (MIX 4): 4x Cortex-A55 (cpu0-3), 3x Cortex-A78 (cpu4-6), 1x Cortex-X1 (cpu7)
            for sub in c.children:
                if sub.name in ("cpu4", "cpu5", "cpu6"):
                    set_prop(sub, "compatible", b"arm,cortex-a78\x00")
                elif sub.name == "cpu7":
                    set_prop(sub, "compatible", b"arm,cortex-x1\x00")

    blob = adt.serialize(root)
    out_path.write_bytes(blob)
    print(f"[adt] wrote {out_path} ({len(blob)} bytes)")
    return blob


UNIXNU_TOML = """version = 1

[boot]
timeout = 1
rotate = 0
fallback_timeout = 1
connect_all = false
default = "ios177"

[ui]
title = "UniXNU (MIX 4 RAMDisk)"
scale = 0
logo = true
layout = "auto"
portrait_below = 800
console = "auto"
theme = "oc-like"

[[entry]]
id = "ios177"
title = "iOS 17.7 (MIX 4 8-Core + 120Hz + TurnipMetal)"
type = "xnu"
path = "Payloads/kernel.macho"
args = "cpus=1 polaris_cpus=8 odin-turnip=1 sweetfb_noconsole=1 sweetusbdma=0x9be27000 sweetpmem=0 interrupt-masked-debug-mode=0 fips_mode=68 debug=0x14e sheng-pmgr=2 native-ufs-userdata=1 rd=disk1s1 launchdsuffix=release -apfs_shared_datavolume amfi_get_out_of_my_way=1 sheng-mac-allow=1 cs_enforcement_disable=1 validation_disables=0x20000 ipc_control_port_options=0 task_exc_guard_default=0"
enabled = true

[[entry]]
id = "ios177-native"
title = "iOS 17.7 (MIX 4 8-Core + NativeAdrenoMetal Fallback)"
type = "xnu"
path = "Payloads/kernel.macho"
args = "cpus=1 polaris_cpus=8 gpu-maint-all=1 sweetfb_noconsole=1 sweetusbdma=0x9be27000 sweetpmem=0 interrupt-masked-debug-mode=0 fips_mode=68 debug=0x14e sheng-pmgr=2 native-ufs-userdata=1 rd=disk1s1 launchdsuffix=release -apfs_shared_datavolume amfi_get_out_of_my_way=1 sheng-mac-allow=1 cs_enforcement_disable=1 validation_disables=0x20000 ipc_control_port_options=0 task_exc_guard_default=0"
enabled = true

[[entry]]
id = "ios177-4cpu"
title = "iOS 17.7 (MIX 4 4-Core A55 SMP + Touch + Keys)"
type = "xnu"
path = "Payloads/kernel.macho"
args = "cpus=1 polaris_cpus=4 gpu-maint-all=1 sweetfb_noconsole=1 sweetusbdma=0x9be27000 sweetpmem=0 interrupt-masked-debug-mode=0 fips_mode=68 debug=0x14e sheng-pmgr=2 native-ufs-userdata=1 rd=disk1s1 launchdsuffix=release -apfs_shared_datavolume amfi_get_out_of_my_way=1 sheng-mac-allow=1 cs_enforcement_disable=1 validation_disables=0x20000 ipc_control_port_options=0 task_exc_guard_default=0"
enabled = true

[[entry]]
id = "ios177-1cpu"
title = "iOS 17.7 (MIX 4 1-Core Touch + Keys Safe)"
type = "xnu"
path = "Payloads/kernel.macho"
args = "cpus=1 polaris_cpus=1 gpu-maint-all=1 sweetfb_noconsole=1 sweetusbdma=0x9be27000 sweetpmem=0 interrupt-masked-debug-mode=0 fips_mode=68 debug=0x14e sheng-pmgr=2 native-ufs-userdata=1 rd=disk1s1 launchdsuffix=release -apfs_shared_datavolume amfi_get_out_of_my_way=1 sheng-mac-allow=1 cs_enforcement_disable=1 validation_disables=0x20000 ipc_control_port_options=0 task_exc_guard_default=0"
enabled = true

[[entry]]
id = "reboot"
title = "Reboot"
type = "action"
action = "reset"
enabled = true

[[entry]]
id = "shutdown"
title = "Shutdown"
type = "action"
action = "shutdown"
enabled = true
"""


def build_payload_fat(out_fat: Path, kernel: Path, adt_path: Path, tc_path: Path, size_mib: int = 80) -> None:
    if out_fat.exists():
        out_fat.unlink()
    with open(out_fat, "wb") as f:
        f.truncate(size_mib * 1024 * 1024)
    subprocess.run(
        ["/usr/sbin/mkfs.vfat", "-F", "32", "-n", "ODIN", str(out_fat)],
        check=True,
        stdout=subprocess.PIPE,
    )
    with PyFatFS(filename=str(out_fat)) as fs:
        fs.makedirs("/EFI/UniXNU/Payloads", recreate=True)
        fs.writetext("/EFI/UniXNU/odin-ramdisk.toml", UNIXNU_TOML)
        fs.writetext("/EFI/UniXNU/unixnu.toml", UNIXNU_TOML)
        fs.writebytes("/EFI/UniXNU/Payloads/kernel.macho", kernel.read_bytes())
        fs.writebytes("/EFI/UniXNU/Payloads/kernel.macho.adt", adt_path.read_bytes())
        fs.writebytes("/EFI/UniXNU/Payloads/kernel.macho.trustcache", tc_path.read_bytes())
    subprocess.run(["/usr/sbin/fsck.vfat", "-a", str(out_fat)], check=False, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    print(f"[payload] built {out_fat} ({size_mib} MiB FAT32)")


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    fd_path = UEFI / "Build/odinPkg/RELEASE_CLANGPDB/FV/SILICIUM_UEFI.fd"
    assert fd_path.is_file(), f"Missing {fd_path}"
    fd_bytes = fd_path.read_bytes()
    assert len(fd_bytes) == 0x200000, f"FD size must be 0x200000, got {hex(len(fd_bytes))}"

    shim_bytes = build_bootshim(WORK / "BootShim.bin")
    uefi_gz = gzip.compress(shim_bytes + fd_bytes, compresslevel=6)
    dtb_bytes = (WORK / "odin.dtb").read_bytes()
    kernel_blob = WORK / "odin-uefi-kernel.gz-dtb"
    kernel_blob.write_bytes(uefi_gz + dtb_bytes)
    print(f"[uefi-kernel] gz={len(uefi_gz)} + dtb={len(dtb_bytes)} -> {len(uefi_gz)+len(dtb_bytes)} bytes")

    adt_path = WORK / "kernel.macho.adt"
    build_darwinboot_adt(adt_path)

    kernel_macho = ROOT / "out-kernel/kernel-ios177-odin.macho"
    tc_path = OUT / "polaris-esp/kernel.macho.trustcache"
    assert kernel_macho.is_file(), f"Missing {kernel_macho}"
    assert tc_path.is_file(), f"Missing {tc_path}"

    payload_fat = WORK / "odin-payload.fat"
    build_payload_fat(payload_fat, kernel_macho, adt_path, tc_path, size_mib=48)

    boot_img = OUT / "odin-unixnu-boot.img"
    mkbootimg = UEFI / "Resources/Scripts/mkbootimg.py"
    subprocess.run(
        [
            sys.executable,
            str(mkbootimg),
            "--kernel", str(kernel_blob),
            "--ramdisk", str(payload_fat),
            "--header_version", "1",
            "--base", "0x0",
            "--kernel_offset", "0x8000",
            "--ramdisk_offset", "0x1000000",
            "--tags_offset", "0x1e00000",
            "--pagesize", "4096",
            "-o", str(boot_img),
        ],
        check=True,
    )
    print(f"[bootimg] SUCCESS: {boot_img} ({boot_img.stat().st_size} bytes, {boot_img.stat().st_size/1048576:.2f} MiB)")


if __name__ == "__main__":
    main()
