#!/bin/bash
# Jetson(G1 PC4, Orin NX) 저장장치·PCIe 슬롯 실태 조사 — 읽기만 한다.
J=unitree@192.168.50.119
timeout 40 ssh -o BatchMode=yes -o StrictHostKeyChecking=no -o ConnectTimeout=8 "$J" '
echo "=== 보드 모델 ==="; tr -d "\0" < /proc/device-tree/model; echo
echo; echo "=== L4T / JetPack ==="; head -1 /etc/nv_tegra_release 2>/dev/null
echo; echo "=== PCIe 장치 (여기 NVMe 컨트롤러가 보이면 이미 꽂혀 있다) ==="
lspci 2>/dev/null || echo "(lspci 없음)"
echo; echo "=== PCIe 컨트롤러 노드 — 보드가 내놓은 PCIe 개수 ==="
for d in /proc/device-tree/pcie@*; do
  [ -e "$d" ] || continue
  st=$(tr -d "\0" < "$d/status" 2>/dev/null)
  echo "  $(basename $d)  status=${st:-?}"
done
echo; echo "=== 블록 장치 ==="; lsblk -o NAME,SIZE,MODEL,TRAN,TYPE,MOUNTPOINT 2>/dev/null
echo; echo "=== NVMe 컨트롤러 ==="; ls -1 /sys/class/nvme/ 2>/dev/null || echo "  (없음 — NVMe 미장착)"
for n in /sys/class/nvme/nvme*; do
  [ -e "$n" ] || continue
  echo "  $(basename $n): $(cat $n/model 2>/dev/null) / $(cat $n/firmware_rev 2>/dev/null)"
  l=$(readlink -f $n/device 2>/dev/null)
  echo "    링크: $(cat $l/current_link_speed 2>/dev/null) x$(cat $l/current_link_width 2>/dev/null)"
done
echo; echo "=== 부팅 디스크 (여기가 nvme 면 슬롯이 이미 시스템용) ==="
findmnt -n -o SOURCE / 2>/dev/null
echo; echo "=== 용량 ==="; df -h / /mnt/* 2>/dev/null | grep -v tmpfs
echo; echo "=== USB 컨트롤러·속도 (분해 대안) ==="
lsusb -t 2>/dev/null | head -20
' 2>&1
