#!/usr/bin/env bash
# Jetson #2 で、主UnoのUSBシリアル中継(uno_serial_gateway.py)を起動する。sudo不要・冪等。PIDファイルで管理。
#   使い方: UNO_GATEWAY_LISTEN_ADDR=<有線LANのIP> UNO_GATEWAY_ALLOW=<1台目のIP> bash ~/start_uno_gateway.sh
#   環境変数: UNO_GATEWAY_LISTEN_ADDR(既定127.0.0.1=外に公開しない) UNO_GATEWAY_PORT(既定5004) UNO_GATEWAY_ALLOW(許可IP、空白/カンマ区切り)
#             UNO_SERIAL_PORT(省略時は by-id から ...121C010 を探す) VENV GATEWAY(スクリプトの場所)
#   外に公開する(LISTEN_ADDRが127.0.0.1以外)のに ALLOW が空なら、ゲートウェイが起動を拒否する。
#   停止: bash ~/stop_uno_gateway.sh   ログ: ~/uno_gateway.log
set -u
VENV="${VENV:-$HOME/nokosahen_venv}"
GATEWAY="${GATEWAY:-$HOME/mirs2603_nokosahen/scripts/jetson2_setup/uno_serial_gateway.py}"
PIDFILE="${UNO_GATEWAY_PIDFILE:-$HOME/.uno_gateway.pid}"
LOG="$HOME/uno_gateway.log"
PY="$VENV/bin/python"; [ -x "$PY" ] || PY=python3
log() { echo "[start_uno_gateway $(date +%H:%M:%S)] $*"; }

if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
  log "起動済み(pid=$(cat "$PIDFILE"))"; exit 0
fi
export UNO_GATEWAY_LISTEN_ADDR="${UNO_GATEWAY_LISTEN_ADDR:-127.0.0.1}"
export UNO_GATEWAY_PORT="${UNO_GATEWAY_PORT:-5004}"
export UNO_GATEWAY_ALLOW="${UNO_GATEWAY_ALLOW:-}"
setsid nohup "$PY" "$GATEWAY" >>"$LOG" 2>&1 </dev/null &
echo $! >"$PIDFILE"
sleep 1
if kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
  log "起動しました pid=$(cat "$PIDFILE") 待受=$UNO_GATEWAY_LISTEN_ADDR:$UNO_GATEWAY_PORT"
else
  rm -f "$PIDFILE"; log "起動に失敗しました。$LOG の末尾:"; tail -5 "$LOG"; exit 1
fi
