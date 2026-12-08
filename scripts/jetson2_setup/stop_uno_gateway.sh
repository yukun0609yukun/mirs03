#!/usr/bin/env bash
# Jetson #2 のUno中継ゲートウェイを止める(sudo不要)。PIDファイルから止める(pkill -f は使わない)。
PIDFILE="${UNO_GATEWAY_PIDFILE:-$HOME/.uno_gateway.pid}"
if [ -f "$PIDFILE" ] && kill -0 "$(cat "$PIDFILE")" 2>/dev/null; then
  pid="$(cat "$PIDFILE")"; echo "uno_gateway pid=$pid を停止"; kill "$pid"
else
  echo "uno_gateway: 起動していません"
fi
rm -f "$PIDFILE"
