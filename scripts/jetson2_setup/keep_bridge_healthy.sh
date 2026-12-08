#!/bin/bash
# 2台目Jetson用: voice_bridge(声を出す部分)が「消えた」「固まった」ときに、自動で入れ直す見張り(2026-12-07)。
#   bash ~/keep_bridge_healthy.sh        (2台目で実行。常駐。ログ ~/keep_bridge_healthy.log)
#
# なぜ要るか: iPad対話の画面が「再生を止める」(/stop_playback)を続けて送ると、班員版 voice_bridge の発話処理が
#   固まる(speaking=true のまま待ちが減らない)か、プロセスごと消えることがあった(2026-12-07)。そのまま放っておくと声が出ない。
#   ※原因そのものは直していない(班員版の停止処理 sd.stop() の疑い)。これは「気づいて入れ直す」だけの対策。
#
# 判定(5秒おきに /status を見る):
#   A) 消えた    : プロセスが無い、または /status が 3回続けて(約15秒)返らない
#   B) 固まった  : speaking=true で、待ち(queue_length)が1以上、かつ last_speak_success_time が 30秒以上 変わらない
#   C) 長すぎる  : speaking=true が 90秒以上 続く(長い文でも、通常は十数秒で終わる)
# 入れ直し: voice_bridge を PID で止め(pkill -f は使わない)、start_voice_stack.sh で起動、スピーカー音量(PCM)を95%に戻す。
#   入れ直しの間隔は最短90秒。入れ直した直後の60秒は判定しない(起動とウォームアップの時間)。
# 触らないもの: talk_server・Ollama・VOICEVOX・出店紹介の見張り(keep_voice_alive.sh。並べて動かしてよい)。
LOG="$HOME/keep_bridge_healthy.log"
URL="http://127.0.0.1:8100"
POLL=5; DOWN_FAILS=3; STUCK_SEC=30; LONG_SEC=90; COOLDOWN=90; GRACE=60

# 二重起動しない
exec 9>"$HOME/.keep_bridge_healthy.lock"
flock -n 9 || { echo "すでに動いています" >&2; exit 0; }

log() { echo "$(date '+%F %T') $*" >> "$LOG"; }

# /status から「speaking queue_length last_speak_success_time」を1行で出す。取れなければ何も出さない。
read_status() {
  curl -s -m 3 "$URL/status" 2>/dev/null | python3 -c '
import sys, json
try:
    d = json.load(sys.stdin)
    print(int(bool(d.get("speaking"))), int(d.get("queue_length") or 0), d.get("last_speak_success_time") or 0)
except Exception:
    pass
' 2>/dev/null
}

restart_bridge() {
  local why="$1"
  log "voice_bridge を入れ直します: $why"
  local pids; pids=$(pgrep -f "[v]oice_bridge_merged" || true)
  [ -n "$pids" ] && kill $pids 2>/dev/null
  sleep 4
  pids=$(pgrep -f "[v]oice_bridge_merged" || true)
  [ -n "$pids" ] && kill -9 $pids 2>/dev/null && sleep 1
  nohup setsid bash "$HOME/start_voice_stack.sh" >> "$HOME/start_voice_stack.log" 2>&1 < /dev/null &
  sleep 25
  amixer -c Device sset PCM 95% >/dev/null 2>&1
  log "入れ直しました(PCM 95%)"
}

log "見張りを開始しました(pid=$$)"
fails=0; last_ok=""; same_since=0; speaking_since=0; last_restart=0; grace_until=$(( $(date +%s) + GRACE ))
while true; do
  sleep "$POLL"
  now=$(date +%s)
  [ "$now" -lt "$grace_until" ] && continue
  st=$(read_status)
  if [ -z "$st" ]; then
    fails=$((fails + 1)); same_since=0; speaking_since=0
    if [ "$fails" -ge "$DOWN_FAILS" ]; then
      if [ $((now - last_restart)) -ge "$COOLDOWN" ]; then
        last_restart=$(date +%s); restart_bridge "応答がありません(${fails}回連続)"
        grace_until=$(( $(date +%s) + GRACE )); fails=0
      fi
    fi
    continue
  fi
  fails=0
  set -- $st; speaking=$1; qlen=$2; last_ok_now=$3
  if [ "$speaking" = "1" ]; then
    [ "$speaking_since" -eq 0 ] && speaking_since=$now
    if [ "$last_ok_now" != "$last_ok" ]; then same_since=$now; last_ok="$last_ok_now"; fi
    [ "$same_since" -eq 0 ] && same_since=$now
    why=""
    if [ "$qlen" -ge 1 ] && [ $((now - same_since)) -ge "$STUCK_SEC" ]; then
      why="発話が進みません(待ち${qlen}件、$((now - same_since))秒)"
    elif [ $((now - speaking_since)) -ge "$LONG_SEC" ]; then
      why="発話中が長すぎます($((now - speaking_since))秒)"
    fi
    if [ -n "$why" ] && [ $((now - last_restart)) -ge "$COOLDOWN" ]; then
      last_restart=$(date +%s); restart_bridge "$why"
      grace_until=$(( $(date +%s) + GRACE )); speaking_since=0; same_since=0; last_ok=""
    fi
  else
    speaking_since=0; same_since=0; last_ok="$last_ok_now"
  fi
done
