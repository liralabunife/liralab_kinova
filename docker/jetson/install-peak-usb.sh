#!/bin/bash
# The JetPack 7 kernel (6.8 tegra) has no peak_usb driver (CONFIG_CAN_PEAK_USB is not set): without it the PCAN-USB
# of the F/T sensor gets no CAN interface. This builds it from the mainline sources of the same kernel version and
# installs it in /lib/modules/<kernel>/updates (loaded automatically when the PCAN is plugged in), plus the udev rule
# that names it pcan0. Run again after a kernel update. Remove: sudo rm .../updates/peak_usb.ko && sudo depmod -a
set -e
K=$(uname -r)
V=$(make -s -C /lib/modules/$K/build kernelversion 2>/dev/null | cut -d. -f1,2)
D=$(mktemp -d)
B=https://raw.githubusercontent.com/torvalds/linux/v$V/drivers/net/can/usb/peak_usb
cd "$D"
for f in pcan_usb.c pcan_usb_core.c pcan_usb_core.h pcan_usb_fd.c pcan_usb_pro.c pcan_usb_pro.h; do curl -sfSLO "$B/$f"; done
printf "obj-m := peak_usb.o\npeak_usb-y := pcan_usb_core.o pcan_usb.o pcan_usb_pro.o pcan_usb_fd.o\n" > Kbuild
make -s -C /lib/modules/$K/build M="$D" modules
sudo mkdir -p /lib/modules/$K/updates
sudo cp peak_usb.ko /lib/modules/$K/updates/
sudo depmod -a
sudo cp "$(dirname "$(readlink -f "$0")")/80-pcan.rules" /etc/udev/rules.d/
sudo udevadm control --reload
sudo modprobe -r peak_usb 2>/dev/null || true
sudo modprobe peak_usb
sleep 1
ip -br link | grep -E "^(pcan|can)" || true
echo "peak_usb installed for $K (Linux v$V sources)"
