#!/usr/bin/env bash
set -euo pipefail
DIR="$(cd "$(dirname "$0")/.." && pwd)"
IMG="$DIR/boot/odin-unixnu-boot.img"

if [[ ! -f "$IMG" ]]; then
  echo "Missing $IMG" >&2
  exit 1
fi

fastboot devices
fastboot flash boot_a "$IMG"
fastboot reboot
