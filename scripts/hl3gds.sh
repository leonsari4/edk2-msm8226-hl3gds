#!/bin/bash
# based on the instructions from edk2-platform
set -e
. ./scripts/build_common.sh
# not actually GCC5; it's GCC7 on Ubuntu 18.04.
GCC5_ARM_PREFIX=arm-linux-gnueabi- build -j$(nproc) -s -n 0 -a ARM -t GCC5 -b DEBUG -p MSM8909Pkg/Devices/hl3gds.dsc
./scripts/build_bootshim.sh
cat BootShim/BootShim.bin workspace/Build/MSM8909Pkg/DEBUG_GCC5/FV/MSM8909PKG_UEFI.fd > workspace/bootpayload.bin
gzip -c < workspace/bootpayload.bin > workspace/zImage
cat workspace/zImage device_specific/hl3gds.dtb > workspace/boot.img
# Android boot image for lk2nd: fastboot boot workspace/n7502-uefi-lk2nd.img
python3 ./scripts/mkbootimg-lk2nd.py workspace/boot.img workspace/n7502-uefi-lk2nd.img
ls -l workspace/Build/MSM8909Pkg/DEBUG_GCC5/FV/MSM8909PKG_UEFI.fd workspace/boot.img workspace/n7502-uefi-lk2nd.img
