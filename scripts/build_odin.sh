#!/bin/bash
set -euo pipefail
export DEVELOPER_DIR=/Applications/Xcode.app/Contents/Developer
export MIGCOM=/Users/wjf/hackios/xnu-deps/host/bin/migcom
LINKARCHIVES="-L/Volumes/XNUBuild/sdk/iPhoneOS18.0.xnu.sdk/usr/local/lib/kernel -lfirehose_kernel"
for lib in libArmDTPlatform.a libArmCpu.a libIOBlockStorageDevice.a libShengPlatformPower.a libNativeRamBlock.a libOdinUfs.a libOdinStubs.a; do
  LINKARCHIVES="$LINKARCHIVES -Wl,-force_load,/Volumes/XNUBuild/libs/$lib"
done
LINKARCHIVES="$LINKARCHIVES -Wl,-force_load,/Volumes/XNUBuild/drivers/odin-a660-kmd/libOdinA660Kmd.a"
LINKARCHIVES="$LINKARCHIVES /Volumes/XNUBuild/libs/ath11k.o"
exec make -C /Volumes/XNUBuild/xnu-12377.121.6 build \
  MIG=/Users/wjf/hackios/xnu-deps/host/bin/mig \
  MIGCOM=/Users/wjf/hackios/xnu-deps/host/bin/migcom \
  SDKROOT=iphoneos ARCH_CONFIGS=ARM64 MACHINE_CONFIGS=BCM2837 KERNEL_CONFIGS=DEVELOPMENT \
  ARCH_STRING_FOR_CURRENT_MACHINE_CONFIG=arm64 \
  LARGE_MEMORY_DEFINE="-UARM_LARGE_MEMORY -UARM_LARGE_MEMORY_KERNONLY" \
  ARM64_LINK_ADDR=0xfffffff007004000 ARM64_PLKSEG_ADDR=0xfffffff004004000 \
  DEPLOYMENT_TARGET_FLAGS="-miphoneos-version-min=17.4 -DXNU_TARGET_OS_IOS" \
  LD_KERNEL_ARCHIVES="$LINKARCHIVES" \
  RC_DARWIN_KERNEL_VERSION=25.5.0 RC_ProjectSourceVersion=12377.121.6 \
  BUILD_LTO=0 BOUND_CHECKS=0 BUILD_WERROR=0 MAKEJOBS=-j4 \
  OBJROOT=/Volumes/XNUBuild/obj \
  SYMROOT=/Volumes/XNUBuild/obj \
  DSTROOT=/Volumes/XNUBuild/dst
