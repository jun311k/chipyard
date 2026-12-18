#!/usr/bin/env bash
set -eo pipefail

CHIPYARD_ROOT=/home/esca/chipyard
FM_ROOT="$CHIPYARD_ROOT/software/firemarshal"
LINUX_SRC="$FM_ROOT/boards/default/linux"
OPENSBI_SRC="$FM_ROOT/boards/default/firmware/opensbi"
BASE_OUT="$FM_ROOT/images/prototype/br-base"
OUT="$FM_ROOT/images/prototype/motor-boot"
BASE_KFRAG="$FM_ROOT/boards/prototype/base-workloads/br-base/linux-config"
MOTOR_KFRAG="$CHIPYARD_ROOT/software/motor-linux/linux-boot-kfrag"
MOTOR_SW="$CHIPYARD_ROOT/software/motor-linux"

mkdir -p "$OUT"

# Build the statically linked motor controller before packing the rootfs.
cd "$CHIPYARD_ROOT"
source env.sh >/dev/null 2>&1
set -u
make -C "$MOTOR_SW" clean all

# Reuse the complete Buildroot userspace and append a newc overlay. The Linux
# initramfs unpacker accepts concatenated archives and installs these commands
# in /usr/bin without requiring FireMarshal's guestmount/supermin path.
cp "$BASE_OUT/initramfs.cpio" "$OUT/initramfs.cpio"
OVERLAY="$OUT/rootfs-overlay"
rm -rf "$OVERLAY"
mkdir -p "$OVERLAY/usr/bin" "$OVERLAY/etc/init.d"
install -m 0755 "$MOTOR_SW/motorctl" "$OVERLAY/usr/bin/motorctl"
install -m 0755 "$MOTOR_SW/S10mdev" "$OVERLAY/etc/init.d/S10mdev"
ln -s motorctl "$OVERLAY/usr/bin/sx"
ln -s motorctl "$OVERLAY/usr/bin/vx"
ln -s motorctl "$OVERLAY/usr/bin/cx"
(
  cd "$OVERLAY"
  find . -mindepth 1 -print0 | LC_ALL=C sort -z |
    cpio --null -o --format=newc --owner=0:0
) >> "$OUT/initramfs.cpio"
cat > "$OUT/initramfs.kfrag" <<EOF
CONFIG_BLK_DEV_INITRD=y
CONFIG_INITRAMFS_SOURCE="$OUT/initramfs.cpio"
EOF

export ARCH=riscv
export CROSS_COMPILE=riscv64-unknown-linux-gnu-

cd "$LINUX_SRC"
make defconfig
scripts/kconfig/merge_config.sh -m \
  .config \
  "$BASE_KFRAG" \
  "$MOTOR_KFRAG" \
  "$OUT/initramfs.kfrag"
make olddefconfig
make vmlinux Image -j4

cp .config "$OUT/linux_config"
cp vmlinux "$OUT/motor-boot-bin-dwarf-nodisk"

PAYLOAD_SIZE=$(python3 - "$LINUX_SRC/vmlinux" "$LINUX_SRC/arch/riscv/boot/Image" <<'PY'
import pathlib
import subprocess
import sys

vmlinux = pathlib.Path(sys.argv[1])
image = pathlib.Path(sys.argv[2])
size = image.stat().st_size
segments = subprocess.check_output(
    ["readelf", "--segments", "--wide", str(vmlinux)], text=True
)
for line in segments.splitlines():
    if "LOAD" not in line:
        continue
    cols = line.split()
    base = int(cols[3], 16)
    memsize = int(cols[5], 16)
    size = max(size, base + memsize)
size = ((size + 0xFFFFF) // 0x100000) * 0x100000
print(hex(size))
PY
)

cd "$OPENSBI_SRC"
FDT_ARG='FW_PAYLOAD_FDT_ADDR=0x$(shell printf "%X" $$(( $(FW_TEXT_START) + $(FW_PAYLOAD_OFFSET) + '"$PAYLOAD_SIZE"' )))'
make ARCH=riscv CROSS_COMPILE=riscv64-unknown-linux-gnu- \
  PLATFORM=generic \
  FW_PAYLOAD_PATH="$LINUX_SRC/arch/riscv/boot/Image" \
  "$FDT_ARG"

FW_ELF="$OPENSBI_SRC/build/platform/generic/firmware/fw_payload.elf"
cp "$FW_ELF" "$OUT/motor-boot-bin-nodisk"
riscv64-unknown-elf-objcopy -S -O binary \
  --change-addresses -0x80000000 \
  "$FW_ELF" "$OUT/motor-boot-bin-nodisk-flat"

BYTES=$(stat -c %s "$OUT/motor-boot-bin-nodisk-flat")
if (( BYTES > 30 * 1024 * 1024 )); then
  echo "ERROR: flat image is larger than 30 MiB: $BYTES bytes" >&2
  exit 1
fi

sha256sum "$OUT/motor-boot-bin-nodisk-flat"
echo "Built $OUT/motor-boot-bin-nodisk-flat ($BYTES bytes)"
