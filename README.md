# MIX 4 (odin) × iOS 17.7 (21H16) 移植版

> 基于自编译 XNU 内核（`xnu-12377.121.6`）+ UniXNU UEFI 引导，运行于 **小米 MIX 4（代号 `odin`，高通骁龙 888+ / SM8350-AC）** 平台，支持 8 核 SMP、120Hz 零拷贝显示、Adreno 660 `TurnipMetal` 硬件加速、120W MiPPS 快充、双 CS35L41 立体声外放以及 QCA6490 Wi-Fi + 蓝牙 5.2 共存。

---

## 一、当前已打通并实机验收的特性

- **计算、存储与引导**
  - SM8350-AC 8 核 SMP（4×A55 + 3×A78 + 1×X1）+ EPSS 动态调频
  - 原生 UFS APFS 根目录启动（UniXNU UEFI + DarwinBoot）
  - USB ECM 调试网卡（`192.168.7.2`）与实时 UDP `5140` 内核日志流
- **显示与图形加速**
  - 原生 `1080×2400 @3x` 120Hz TE 同步零拷贝 DPU 直扫显示、亮度调节、息屏/亮屏
  - Adreno 660 KMD + `TurnipMetal` 硬件加速
- **输入、交互与键盘修复**
  - 触摸屏、物理按键（电源/音量）、震动马达
  - 内核自动部署并注入 [libodin_kbfix.dylib](src/userland/odin_kbfix.c)（仅依赖 `libSystem.B.dylib`）：
    - 修复 `360.0 pt` 屏幕下 iOS 17.7 键盘误回落 `320.0 pt` 导致的右侧裁切与偏移
    - 截断 `UISystemKeyboardDockController ↔ AssistantServices` 听写状态 100% CPU 死循环，打字流畅不卡顿
- **电源与快充**
  - SM8350 ADSP / PMIC GLINK 通道 + **120W MiPPS 快充**
  - 实时电量百分比刷新、锁屏原生样式实时充电功率显示
- **音频**
  - ADSP + 双 **CS35L41** 立体声扬声器外放
  - 系统音效、电话铃声、闹钟铃声正常播放
- **无线连接（QCA6490 Wi-Fi + 蓝牙 5.2 共存）**
  - **Wi-Fi（`ath11k` + SM8350 PCIe/MHI/QMI/QRTR → `en0`）**：设置中完整开关、2.4GHz/5GHz 扫描、WPA2 关联（适配 iOS 17.7 `856` 字节 `ASSOCIATE` 结构体）、DHCP 获取 IPv4 及外网访问
  - **蓝牙 5.2（3.2 Mbps UART + Skywalk `com.apple.uart.sk.bluetooth`）**：经典蓝牙查询扫描 + BLE 扫描，与 Wi-Fi 共享 RPMh 供电零冲突同时在线

---

## 二、待完善项目

- **传感器**：SLPI/ADSP 陀螺仪、加速度计、环境光、距离传感器、指南针接入
- **录音与蓝牙音频**：ADSP 麦克风录音链路、蓝牙耳机 A2DP/HFP
- **相机与闪光灯**：SM8350 Spectra/CCI/CSIPHY 相机管线与手电筒驱动
- **蜂窝基带与定位**：SDX55/SM8350 Modem / IPA 数据通道与 GNSS

---

## 三、目录结构

| 目录 / 文件 | 说明 |
|---|---|
| `boot/odin-unixnu-boot.img` | 可直接刷入 `boot_a` 的完整 UniXNU + iOS 17.7 引导镜像（`49.30 MiB`） |
| `payloads/` | 重绑定预链接后的 `kernel-ios177-odin.macho`、MIX 4 `kernel.macho.adt`、`TrustCache` |
| `userland/` | `libodin_kbfix.dylib`（键盘宽度 + 听写防卡死）、`libpolaris_uifix.dylib`（锁屏功率/UI） |
| `scripts/` | 刷入脚本（Linux/Windows）、XNU 编译脚本、预链接重绑定与 `boot.img` 打包脚本 |
| `src/wireless/` | QCA6490 蓝牙 5.2（`polaris_bt.c`）与 Wi-Fi（`sweet_*.c`、`hakios.*.h`、`lx_more.h`）内核源码 |
| `src/adsp/` | SM8350 ADSP 音频（双 CS35L41）与 120W 充电驱动源码 |
| `src/drivers/` | Adreno 660 KMD、TurnipMetal 桥接、Tier1 输入/显示运行时与 ADSP GLINK/RPMh 源码 |
| `src/userland/` | `odin_kbfix.c`、`polaris_wp_wrapper.c` 用户态注入库源码 |

---

## 四、快速刷入（已有 iOS 17.7 APFS 根目录）

1. 将小米 MIX 4 进入 **Fastboot** 模式并连接电脑。
2. Linux 运行 `./scripts/flash_linux.sh`（Windows 双击 `scripts/flash_windows.bat`），或手动执行：
   ```bash
   fastboot flash boot_a boot/odin-unixnu-boot.img
   fastboot reboot
   ```
3. 启动后，内核会自动将 `/usr/lib/libodin_kbfix.dylib` 写入系统并注入应用；Wi-Fi 固件需放置在 `/private/var/local/fw/wifi/`（`amss.bin`、`m3.bin`、`regdb.bin`、`bdwlan.e01`），蓝牙固件放置在 `/private/var/local/fw/bt/`（`hpbtfw10.tlv`、`hpnv10.bin`）。
