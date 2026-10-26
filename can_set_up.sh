#!/usr/bin/env bash
set -euo pipefail

# 关闭接口后再修改配置
ip link set can1 down

# CAN FD：仲裁段 1 Mbps，数据段 5 Mbps
ip link set can1 type can \
  bitrate 1000000 \
  sample-point 0.75 \
  dbitrate 5000000 \
  dsample-point 0.875 \
  fd on

# 开启接口并查看实际配置
ip link set can1 up
ip -details -statistics link show can1