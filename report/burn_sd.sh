#!/usr/bin/env bash
# =============================================================================
# VCU118 모터 리눅스 SD 굽기 스크립트
#   - p1(섹터34 raw 부트영역)에 firemarshal flat payload를 dd
#   - p2(ext4)에 motor_linux 복사
#   반드시 root로 실행:  sudo bash burn_sd.sh
#   안전장치: 대상 디스크/시작섹터/크기 전부 검증 후에만 write. 하나라도 어긋나면 중단.
# =============================================================================
set -euo pipefail

DISK=/dev/mmcblk0
P1=${DISK}p1
P2=${DISK}p2
IMG=/home/esca/chipyard/software/firemarshal/images/prototype/br-base/br-base-bin-nodisk-flat
MOTOR=/home/esca/chipyard/software/motor-linux/motor_linux
EXPECT_START=34          # 부트롬이 읽는 섹터
DISK_MODEL_SYS=/sys/block/mmcblk0/device/name

red(){ printf '\033[31m%s\033[0m\n' "$*"; }
grn(){ printf '\033[32m%s\033[0m\n' "$*"; }
ylw(){ printf '\033[33m%s\033[0m\n' "$*"; }

# --- 0) root 확인 ---
[ "$(id -u)" -eq 0 ] || { red "root로 실행하세요:  sudo bash $0"; exit 1; }

# --- 1) 입력 파일 존재 확인 ---
[ -f "$IMG" ]   || { red "부트 이미지 없음: $IMG"; exit 1; }
[ -f "$MOTOR" ] || { red "모터 바이너리 없음: $MOTOR"; exit 1; }

# --- 2) 대상 디스크가 진짜 SD(mmcblk0)이고 시스템디스크(sda) 아님 확인 ---
[ -b "$DISK" ] || { red "블록장치 아님: $DISK"; exit 1; }
ROOTDEV=$(findmnt -no SOURCE / | sed 's/[0-9]*$//')
if [ "$ROOTDEV" = "$DISK" ]; then red "치명: $DISK 가 루트 디스크입니다. 중단."; exit 1; fi

# --- 3) p1 시작섹터 == 34 검증 (부트롬 요구) ---
START=$(cat /sys/block/mmcblk0/mmcblk0p1/start)
if [ "$START" != "$EXPECT_START" ]; then
  red "p1 시작섹터가 $START (기대: $EXPECT_START). 부트롬이 payload를 못 찾습니다. 중단."
  red "→ gdisk로 p1을 섹터34에서 시작하도록 다시 만들어야 합니다."
  exit 1
fi

# --- 4) 이미지가 p1 용량 안에 들어가는지 ---
IMG_SZ=$(stat -c %s "$IMG")
P1_BYTES=$(( $(cat /sys/block/mmcblk0/mmcblk0p1/size) * 512 ))
if [ "$IMG_SZ" -gt "$P1_BYTES" ]; then
  red "이미지($IMG_SZ B)가 p1($P1_BYTES B)보다 큽니다. 중단."; exit 1
fi

echo "======================================================================"
grn "검증 통과. 아래 내용으로 진행합니다:"
echo "  대상 부트영역 : $P1  (시작섹터 $START, 용량 $((P1_BYTES/1024/1024))MB)"
echo "  부트 이미지   : $IMG  ($((IMG_SZ/1024/1024))MB)"
echo "  모터 바이너리 : $MOTOR  → $P2(ext4)"
ylw "  ⚠️ $P1 의 기존 내용은 덮어써집니다 (p2 ext4 파일시스템은 보존)."
echo "======================================================================"
read -r -p "계속하려면 'yes' 입력: " ANS
[ "$ANS" = "yes" ] || { ylw "취소됨."; exit 0; }

# --- 5) p1에 부트 payload dd ---
grn "[1/3] 부트 payload를 $P1 에 기록 중..."
dd if="$IMG" of="$P1" bs=1M conv=fsync status=progress
sync

# --- 6) p2 마운트 확인 후 motor_linux 복사 ---
grn "[2/3] motor_linux 를 p2(ext4)에 복사 중..."
MP=$(findmnt -no TARGET "$P2" || true)
UMOUNT_AFTER=0
if [ -z "$MP" ]; then
  MP=/mnt/motor_p2
  mkdir -p "$MP"
  mount "$P2" "$MP"
  UMOUNT_AFTER=1
fi
cp -f "$MOTOR" "$MP/motor_linux"
chmod +x "$MP/motor_linux"
sync
grn "복사 완료: $MP/motor_linux"
ls -l "$MP/motor_linux"

# --- 7) 검증: p1 앞부분이 이미지와 일치하는지 ---
grn "[3/3] 기록 검증 중..."
if cmp -n "$IMG_SZ" "$IMG" "$P1"; then
  grn "✅ p1 부트영역 = 이미지 바이트 일치."
else
  red "❌ p1 검증 실패 — 다시 확인 필요."; exit 1
fi

[ "$UMOUNT_AFTER" = "1" ] && { umount "$MP"; rmdir "$MP"; }
sync

echo "======================================================================"
grn "🎉 SD 굽기 완료."
echo "다음: SD 안전 제거 → VCU118에 삽입 → .bit JTAG 프로그램 → 부팅(~10분)"
echo "  로그인(빈 비번) 후:"
echo "    mount /dev/mmcblk0p2 /media   (또는 자동마운트)"
echo "    /media/motor_linux 2500 0     # 정회전 50%"
echo "======================================================================"
