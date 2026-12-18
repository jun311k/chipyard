#!/usr/bin/env bash
# =============================================================================
# 베어메탈 모니터를 SD 부트영역(p1, 섹터34)에 굽는다.
#
#   sudo bash burn.sh [payload.bin]
#
# 부트롬(sdboot)은 섹터34부터 PAYLOAD_SIZE_B 만큼 0x80000000 으로 복사하고 점프한다.
# 리눅스 때와 달리 p2(ext4)는 건드리지 않는다 — 베어메탈은 파일시스템을 안 쓴다.
#
# ⚠ p1 을 덮어쓰므로 기존 리눅스 부트 payload 는 지워진다.
#   리눅스로 돌아가려면 report/burn_sd.sh 로 다시 구우면 된다.
#
# 안전장치: 대상 디스크/시작섹터/크기를 전부 검증한 뒤에만 write. 하나라도 어긋나면 중단.
# =============================================================================
set -euo pipefail

DISK=/dev/mmcblk0
P1=${DISK}p1
DEFAULT_IMG="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/build/monitor.bin"
IMG="${1:-$DEFAULT_IMG}"
EXPECT_START=34          # 부트롬이 읽기 시작하는 섹터

red(){ printf '\033[31m%s\033[0m\n' "$*"; }
grn(){ printf '\033[32m%s\033[0m\n' "$*"; }
ylw(){ printf '\033[33m%s\033[0m\n' "$*"; }

# --- 0) root ---
[ "$(id -u)" -eq 0 ] || { red "root로 실행하세요:  sudo bash $0"; exit 1; }

# --- 1) payload 존재 ---
[ -f "$IMG" ] || {
  red "payload 없음: $IMG"
  red "→ 먼저 빌드:  cd ~/chipyard && source env.sh && make -C software/motor-baremetal"
  exit 1
}

# --- 2) 대상이 진짜 SD 이고 루트 디스크가 아닌지 ---
[ -b "$DISK" ] || { red "블록장치 아님: $DISK"; exit 1; }
ROOTDEV=$(findmnt -no SOURCE / | sed 's/[0-9]*$//')
if [ "$ROOTDEV" = "$DISK" ]; then red "치명: $DISK 가 루트 디스크입니다. 중단."; exit 1; fi

# --- 3) p1 시작섹터 == 34 (부트롬 요구) ---
START=$(cat /sys/block/mmcblk0/mmcblk0p1/start)
if [ "$START" != "$EXPECT_START" ]; then
  red "p1 시작섹터가 $START (기대: $EXPECT_START). 부트롬이 payload 를 못 찾습니다. 중단."
  red "→ gdisk 로 p1 을 섹터34에서 시작하도록 다시 만들어야 합니다."
  exit 1
fi

# --- 4) 크기 ---
IMG_SZ=$(stat -c %s "$IMG")
P1_BYTES=$(( $(cat /sys/block/mmcblk0/mmcblk0p1/size) * 512 ))
if [ "$IMG_SZ" -gt "$P1_BYTES" ]; then
  red "payload($IMG_SZ B)가 p1($P1_BYTES B)보다 큽니다. 중단."; exit 1
fi

# --- 5) 부트롬이 읽을 크기보다 payload 가 크면 잘린다 ---
#     RocketMotorBaremetalVCU118Config 는 WithSDBootPayloadBytes(1<<20) = 1MiB
PAYLOAD_LIMIT=$((1024 * 1024))
if [ "$IMG_SZ" -gt "$PAYLOAD_LIMIT" ]; then
  red "payload($IMG_SZ B)가 부트롬이 읽는 크기($PAYLOAD_LIMIT B)보다 큽니다."
  red "→ Configs.scala 의 WithSDBootPayloadBytes 를 키우고 비트스트림을 다시 구워야 합니다. 중단."
  exit 1
fi

echo "======================================================================"
grn "검증 통과. 아래 내용으로 진행합니다:"
echo "  대상 부트영역 : $P1  (시작섹터 $START, 용량 $((P1_BYTES/1024/1024))MB)"
echo "  payload       : $IMG  ($IMG_SZ B)"
echo "  부트롬 읽기량 : $((PAYLOAD_LIMIT/1024))KB → SPI 400kHz 기준 약 $((PAYLOAD_LIMIT*8/400000))초"
ylw "  ⚠ $P1 의 기존 내용(리눅스 부트 payload)은 덮어써집니다."
echo "======================================================================"
read -r -p "계속하려면 'yes' 입력: " ANS
[ "$ANS" = "yes" ] || { ylw "취소됨."; exit 0; }

grn "[1/2] payload 기록 중..."
dd if="$IMG" of="$P1" bs=1M conv=fsync status=none
sync

grn "[2/2] 검증 중..."
if cmp -n "$IMG_SZ" "$IMG" "$P1"; then
  grn "✅ 바이트 일치."
else
  red "❌ 검증 실패 — 다시 확인 필요."; exit 1
fi
sync

echo "======================================================================"
grn "🎉 완료."
echo "  SD 안전 제거 → VCU118 삽입 → .bit JTAG 프로그램 → 시리얼 콘솔(115200 8N1)"
echo "  부트롬이 INIT/LOADING/BOOT 를 찍고 나면 'motor>' 프롬프트가 뜹니다."
echo "======================================================================"
