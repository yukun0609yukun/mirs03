#!/usr/bin/env bash
# 1台目Jetsonで実行する「フル起動 ワンコマンド」(2026-12-05追加)。Claude(AI)なしで、ロボット全体をフルモードで起動して確認する。
#
#   bash ~/mirs2603_nokosahen/scripts/full_boot.sh --yes            # 起動して、確認して、結果の表と「次にやること」を出す
#   bash ~/mirs2603_nokosahen/scripts/full_boot.sh --no-restart     # 確認だけ(何も止めない・起動しない。読み取りだけ)
#   bash ~/mirs2603_nokosahen/scripts/full_boot.sh --dry-run        # やることだけ表示する(何もしない)
# PC(Windows)からは、scripts/pc/full_start.ps1 または ダブルクリックの「起動_フル.bat」が、これを呼ぶ。
#
# 手順(1台目の部分):
#   1) USBの確認(読み取りだけ): ESP32・LiDAR・Coral・主Uno(1台目直結か、2台目か)。無い機器は警告(止めない)
#   2) 2台目のUno中継ゲートウェイを起動(主Unoが2台目のとき。1台目から ssh j2 で。鍵が無ければ、2台目での実行コマンドを表示)
#   3) 全停止(stop_everything.sh)。孤立した古い頭・腕ノード(head_serial_node)や中継(tcp_forward)も止まる。残っていたら中止
#   4) Coralの確認(Dockerが Restarting なら docker restart、止まっていれば docker start)
#   5) start_all.sh full を裏で起動(頭・腕あり。~/start_all_single.log)して、完了を待つ
#   6) iPad用の中継(tcp_forward.py)を起動(動いていなければ)。2台目の音声(8100/8200)が応答しなければ start_voice_stack.sh も起動(冪等)
#   7) 確認(読み取りだけ): 管理画面・LiDAR・ESP32・頭腕・behavior_director・OCR・iPad対話・Coral・音声 → 結果の表と「次にやること」
#
# オプション:
#   --yes             確認の質問を省略する(車輪が動くので、周囲を空けて電源を切れる状態で)。無いと、端末なら質問し、端末が無ければ中止(終了コード3)
#   --no-restart      確認だけ(手順1・2・4は状態を見るだけ。手順3・5・6は行わない)
#   --dry-run         やることだけ表示する(ssh・docker・ROSには、つながない)
#   --head <ポート|auto|none>   頭・腕のモーター。auto(既定)=1台目の by-id に主Unoがあればそれ、無くて2台目にあれば socket://2台目:5004、
#                     どこにも無ければ頭・腕なしで起動。ポート(/dev/serial/by-id/... か socket://IP:ポート)を明示もできる。none=付けない
#   --no-gateway      2台目のゲートウェイを触らない(PCの full_start.ps1 が起動済みのとき)
#   --no-voice-check  2台目の音声(8100/8200)の確認・起動をしない
#   --wait <秒>       start_all.sh に渡す、起動後の確認までの待ち時間(既定 60)
#   -h, --help        この説明を表示する
# 終了コード: 0=OK(警告は含む) 1=確認にNGあり 2=中止(全停止の失敗・孤立ノードが残る・起動の中止/時間切れ) 3=確認が必要(--yes なし) 64=引数が不正
#
# 注意: リモートの pkill -f は使わない(自分のsshコマンドを巻き込む)。PID指定、または 'x[y]z' のように割ったパターンだけ。
#       sudo・パスワード・秘密ファイルは扱わない(読まない・表示しない)。
set -u
trap '' HUP   # SSHが切れても、最後まで進める(出力は ~/full_boot.log にも残す)

# ---------------- 設定(IP・ポート・名前は、ここだけ) ----------------
J1_WIFI_IP="${NOKOSAHEN_J1_WIFI_IP:-192.0.2.1}"        # 1台目のWi-Fi側(iPad・PCが見る)
J1_WIRED_IP="${NOKOSAHEN_J1_WIRED_IP:-198.51.100.2}"     # 1台目の有線側(2台目のゲートウェイが許可する相手)
J2_IP="${NOKOSAHEN_J2_IP:-198.51.100.3}"                 # 2台目(有線)
J2_SSH="${NOKOSAHEN_J2_SSH:-j2}"                       # 1台目から2台目へのSSH接続先(~/.ssh/config の別名。start_all.sh と同じ)
GATEWAY_PORT="${NOKOSAHEN_GATEWAY_PORT:-5004}"         # 2台目のUno中継ゲートウェイ
TALK_PORT="${NOKOSAHEN_TALK_PORT:-8200}"               # iPad対話(talk_server)
VOICE_PORT="${NOKOSAHEN_VOICE_PORT:-8100}"             # voice_bridge
DASH_PORT=8090                                         # 管理画面
OCR_PORT=8091                                          # OCR確認画面(1台目の内側だけ)
CORAL_CONTAINER="${NOKOSAHEN_CORAL_CONTAINER:-nokosahen-coral-server}"
CORAL_PORT=5005
MAIN_UNO_SERIAL="${NOKOSAHEN_MAIN_UNO_SERIAL:-3433030343635121C010}"
REPO="${REPO:-$HOME/mirs2603_nokosahen}"
SCRIPTS="$REPO/scripts"
LOG="$HOME/full_boot.log"
START_LOG="$HOME/start_all_single.log"
START_WAIT_MAX=300   # start_all.sh の完了を待つ最大秒数
# --------------------------------------------------------------------

usage() { sed -n '2,32p' "$0" | sed 's/^# \{0,1\}//'; }

YES=0; DRY=0; NORESTART=0; HEAD_OPT=auto; GW=1; VOICECHK=1; WAIT=60
while [ $# -gt 0 ]; do
  case "$1" in
    --yes) YES=1 ;;
    --dry-run) DRY=1 ;;
    --no-restart) NORESTART=1 ;;
    --head) shift; HEAD_OPT="${1:-}"; [ -n "$HEAD_OPT" ] || { echo "--head にポート(auto|none|/dev/...|socket://...)が必要"; exit 64; } ;;
    --no-gateway) GW=0 ;;
    --no-voice-check) VOICECHK=0 ;;
    --wait) shift; WAIT="${1:-60}"; case "$WAIT" in ''|*[!0-9]*) echo "--wait は秒数(整数)"; exit 64 ;; esac ;;
    -h|--help) usage; exit 0 ;;
    *) echo "不明な引数: $1 (-h で説明)"; exit 64 ;;
  esac
  shift
done
case "$HEAD_OPT" in auto|none|/*|socket://*) ;; *) echo "--head は auto | none | /dev/serial/by-id/... | socket://IP:ポート"; exit 64 ;; esac

say() { echo "[$(date +%T)] $*"; }
SSH2() { timeout 40 ssh -o BatchMode=yes -o ConnectTimeout=6 "$J2_SSH" "$@" < /dev/null; }
tcp_open() { timeout 4 bash -c "exec 3<>/dev/tcp/$1/$2" 2>/dev/null; }   # tcp_open <host> <port>
http_code() { curl -s -m5 -o /dev/null -w '%{http_code}' "$1" 2>/dev/null; }
GW_ENV="UNO_GATEWAY_LISTEN_ADDR=$J2_IP UNO_GATEWAY_PORT=$GATEWAY_PORT UNO_GATEWAY_ALLOW=$J1_WIRED_IP GATEWAY=\$HOME/uno_serial_gateway.py"

ROWS=(); HINTS=(); NGS=0
row() { ROWS+=("$1|$2|$3"); [ "$1" = "NG" ] && NGS=1; return 0; }   # row OK|警告|NG 項目 内容
hint() { HINTS+=("$1"); }

# ---------------- ドライラン(何にもつながない) ----------------
if [ "$DRY" = "1" ]; then
  echo "== full_boot (ドライラン: ssh・docker・ROSには、つなぎません) =="
  echo "設定: 1台目Wi-Fi=$J1_WIFI_IP 有線=$J1_WIRED_IP / 2台目=$J2_IP(ssh別名 $J2_SSH) / ゲートウェイ=$J2_IP:$GATEWAY_PORT / 頭・腕=$HEAD_OPT"
  echo "1) USB確認(読み取りだけ): /dev/esp32 /dev/rplidar、lsusb の Coral(18d1:9302 / 1a6e:089a)、by-id の主Uno($MAIN_UNO_SERIAL)、2台目の by-id"
  if [ "$GW" = "1" ]; then echo "2) 2台目のゲートウェイ: ssh $J2_SSH 'env $GW_ENV bash ~/start_uno_gateway.sh' (主Unoが2台目のとき。起動済みなら何もしない)。ログの「Unoに接続しました」を確認"
  else echo "2) 2台目のゲートウェイ: 触らない(--no-gateway)"; fi
  if [ "$NORESTART" = "1" ]; then echo "3)〜6) 行わない(--no-restart: 確認だけ)"
  else
    echo "3) 全停止: bash $SCRIPTS/stop_everything.sh (孤立した head_serial_node・tcp_forward も、PID指定で止める)。残っていたら中止(終了コード2)"
    echo "4) Coral: docker inspect $CORAL_CONTAINER。Restarting なら docker restart、止まっていれば docker start"
    echo "5) 起動: setsid nohup bash $SCRIPTS/start_all.sh full --yes --no-voice --no-clock --no-survey-monitor --no-dds-wired --person-detector --no-rear-cameras --no-stop [--head <決めたポート>] --wait $WAIT > $START_LOG &"
    echo "   完了(「起動しました。ダッシュボード」)か中止を、最大${START_WAIT_MAX}秒待つ"
    echo "6) iPad用の中継: python3 $SCRIPTS/tcp_forward.py --listen 0.0.0.0:$TALK_PORT --to $J2_IP:$TALK_PORT (動いていなければ)。2台目の音声が応答しなければ ssh $J2_SSH 'bash ~/start_voice_stack.sh'"
  fi
  echo "7) 確認(読み取りだけ): 管理画面$DASH_PORT・/scan・/wheel_ticks・頭腕(/nokosahen/head/state)・behavior_director・OCR($OCR_PORT の readings)・iPad対話(http://$J1_WIFI_IP:$TALK_PORT/start)・Coral・音声($VOICE_PORT)"
  echo "   → 結果の表と「次にやること」。ログ: $LOG"
  exit 0
fi

exec > >(tee -a "$LOG") 2>&1
say "== full_boot 開始 (head=$HEAD_OPT yes=$YES no-restart=$NORESTART) =="

# ---------------- 確認(質問) ----------------
if [ "$NORESTART" != "1" ] && [ "$YES" != "1" ]; then
  echo "【確認】フル起動は、ロボットが自分で動き出します(車輪が動く)。周囲を空け、電源を切れる状態にしてください(物理の緊急停止は未配線)。"
  if [ -t 0 ]; then
    printf '続けますか [y/N] '; read -r ANS
    case "$ANS" in y|Y|yes|YES) ;; *) echo "中止しました。"; exit 3 ;; esac
  else
    echo "端末が無いので、続けるには --yes を付けて再実行してください。"; exit 3
  fi
fi

# ---------------- 1) USB確認 ----------------
say "1) USBの確認(読み取りだけ)"
if [ -e /dev/esp32 ]; then row OK "ESP32(USB)" "/dev/esp32 あり"; else row 警告 "ESP32(USB)" "/dev/esp32 が無い"; hint "ESP32が見えない → ESP32のUSBケーブルを挿し直す(電力不足のハブ・細いケーブルは避ける)。それでも駄目なら1台目の電源を入れ直す"; fi
if [ -e /dev/rplidar ]; then row OK "LiDAR(USB)" "/dev/rplidar あり"; else row 警告 "LiDAR(USB)" "/dev/rplidar が無い"; hint "LiDARが見えない → LiDARのUSBを挿し直す(電力不足が多い。別のUSBポート・給電つきハブを試す)。それでも駄目なら1台目の電源を入れ直す"; fi
CORAL_USB=0
if command -v lsusb >/dev/null 2>&1 && lsusb 2>/dev/null | grep -Eqi '18d1:9302|1a6e:089a'; then CORAL_USB=1; row OK "Coral(USB)" "lsusb に見える"; else row 警告 "Coral(USB)" "lsusb に見えない(18d1:9302 / 1a6e:089a)"; hint "Coralが見えない → CoralのUSBを挿し直し、このスクリプトをもう一度実行(コンテナとOCRも再起動される)"; fi

# shellcheck source=head_port_resolve.sh
source "$SCRIPTS/head_port_resolve.sh"
MAIN_LOCAL=""; MAIN_J2=0; J2_OK=0
MAIN_LOCAL="$(NOKOSAHEN_MAIN_UNO_SERIAL="$MAIN_UNO_SERIAL" nokosahen_resolve_head_port 2>/dev/null)" || MAIN_LOCAL=""
if J2OUT="$(SSH2 'ls /dev/serial/by-id 2>/dev/null; echo J2_REACHED' 2>/dev/null | tr -d '\r')" && printf '%s\n' "$J2OUT" | grep -q '^J2_REACHED$'; then
  J2_OK=1
  printf '%s\n' "$J2OUT" | grep -q "$MAIN_UNO_SERIAL" && MAIN_J2=1
fi
if [ -n "$MAIN_LOCAL" ]; then row OK "主Uno(頭・腕)" "1台目に直結: $MAIN_LOCAL"
elif [ "$MAIN_J2" = "1" ]; then row OK "主Uno(頭・腕)" "2台目に接続(by-idに $MAIN_UNO_SERIAL)"
elif [ "$J2_OK" = "1" ]; then row 警告 "主Uno(頭・腕)" "1台目にも2台目にも見えない"; hint "主Uno(…${MAIN_UNO_SERIAL: -7})が見えない → UnoのUSBを挿し直す(2台目につなぐ運用)。見えるまで、頭・腕なしで起動する"
else row 警告 "主Uno(頭・腕)" "1台目に無く、2台目にも届かない(ssh $J2_SSH)"; fi
if [ "$J2_OK" = "1" ]; then row OK "2台目へのSSH" "1台目から ssh $J2_SSH で届く"; else row 警告 "2台目へのSSH" "1台目から ssh $J2_SSH で届かない(鍵・電源・有線LAN)"; hint "2台目に届かない → 2台目の電源、1台目との有線LANケーブル(ハブ)を確認。1台目の鍵(~/.ssh)で ssh $J2_SSH できるか確認"; fi

# 頭・腕のポートを決める
HEAD_PORT=""
case "$HEAD_OPT" in
  none) ;;
  auto)
    if [ -n "$MAIN_LOCAL" ]; then HEAD_PORT="$MAIN_LOCAL"
    elif [ "$MAIN_J2" = "1" ]; then HEAD_PORT="socket://$J2_IP:$GATEWAY_PORT"
    elif [ "$J2_OK" != "1" ] && tcp_open "$J2_IP" "$GATEWAY_PORT"; then HEAD_PORT="socket://$J2_IP:$GATEWAY_PORT"   # sshは通らないが、ゲートウェイは動いている
    fi ;;
  *) HEAD_PORT="$HEAD_OPT" ;;
esac
if [ -n "$HEAD_PORT" ]; then say "  頭・腕のポート: $HEAD_PORT"; else echo "  主Unoがどこにも無い(または none)ので、頭・腕なしで起動します。"; row 警告 "頭・腕" "主Unoが見つからないので、頭・腕なしで起動"; fi

# ---------------- 2) 2台目のゲートウェイ ----------------
say "2) 2台目のUno中継ゲートウェイ"
GW_NEEDED=0; case "$HEAD_PORT" in "socket://$J2_IP:"*) GW_NEEDED=1 ;; esac
GW_MANUAL="2台目で次を実行してください:  $GW_ENV bash ~/start_uno_gateway.sh   (ログ ~/uno_gateway.log に「Unoに接続しました」が出るか確認)"
gw_status() {  # ゲートウェイのログの最新の状態を1行で返す
  SSH2 'tail -n 40 ~/uno_gateway.log 2>/dev/null | grep -a "Unoに接続しました\|Unoを開けません\|接続が切れました\|拒否" | tail -n 1' 2>/dev/null | tr -d '\r'
}
if [ "$GW" != "1" ]; then echo "  触りません(--no-gateway)"
elif [ "$GW_NEEDED" != "1" ]; then echo "  不要(頭・腕は2台目経由ではない)"
elif [ "$J2_OK" != "1" ]; then
  row 警告 "2台目ゲートウェイ" "2台目に届かず、起動も確認もできない"; echo "  $GW_MANUAL"; hint "ゲートウェイ → $GW_MANUAL"
else
  if [ "$NORESTART" = "1" ]; then
    echo "  (確認だけ: 起動はしません)"
  else
    SSH2 "env $GW_ENV bash \$HOME/start_uno_gateway.sh" 2>&1 | tail -n 3 | sed 's/^/  | /'
    sleep 3
  fi
  GS="$(gw_status)"
  case "$GS" in
    *"Unoに接続しました"*) row OK "2台目ゲートウェイ" "Unoに接続済み" ;;
    "") row 警告 "2台目ゲートウェイ" "ログに状態が無い(未起動か、Uno未接続)"; hint "ゲートウェイの状態が不明 → $GW_MANUAL" ;;
    *) row 警告 "2台目ゲートウェイ" "最新のログ: $GS"; hint "ゲートウェイがUnoに接続できていない($GS) → 2台目のUnoのUSBを挿し直し、2台目で bash ~/stop_uno_gateway.sh のあと $GW_MANUAL" ;;
  esac
fi

# ---------------- 3) 全停止(孤立ノードの停止を含む) ----------------
ORPHAN_RE='(^|[ /])head_serial_nod[e]($| )'
if [ "$NORESTART" = "1" ]; then
  say "3) 全停止: しない(--no-restart)"
else
  say "3) 全停止(stop_everything.sh。孤立した古い頭・腕ノード・中継も止める)"
  out=$(bash "$SCRIPTS/stop_everything.sh" 2>&1); rc=$?
  echo "$out" | tail -n 12 | sed 's/^/  | /'
  LEFT=$(pgrep -fc "$ORPHAN_RE")
  if [ "$rc" != "0" ] || [ "${LEFT:-0}" != "0" ]; then
    echo "NG: 全停止に失敗した、または古い頭・腕ノードが残っています(rc=$rc, head_serial_node=${LEFT:-0})。起動を中止します。"
    echo "    手で確認: pgrep -fa 'head_serial_nod[e]' で番号を見て、kill <番号> (名前で一括して止めるコマンドは使わない)。そのあと、もう一度実行してください。"
    exit 2
  fi
  echo "  OK: 全停止しました(古い頭・腕ノードは残っていません)"
  row OK "古いノードの停止" "head_serial_node が残っていない"
fi

# ---------------- 4) Coral ----------------
say "4) Coral(Docker: $CORAL_CONTAINER)"
CST="$(docker inspect -f '{{.State.Status}}' "$CORAL_CONTAINER" 2>/dev/null)"
case "$CST" in
  running) row OK "Coral(コンテナ)" "running" ;;
  restarting)
    if [ "$NORESTART" = "1" ]; then row NG "Coral(コンテナ)" "Restarting(確認だけなので触りません)"; hint "Coralが Restarting → docker restart $CORAL_CONTAINER のあと、OCRを再起動(このスクリプトを --no-restart なしで実行)"
    else
      echo "  Restarting → docker restart"
      if timeout 40 docker restart "$CORAL_CONTAINER" >/dev/null 2>&1; then sleep 8; row OK "Coral(コンテナ)" "Restartingだったので docker restart した"; else row NG "Coral(コンテナ)" "docker restart に失敗"; hint "Coralコンテナを再起動できない → CoralのUSBを挿し直し、docker restart $CORAL_CONTAINER"; fi
    fi ;;
  "") row 警告 "Coral(コンテナ)" "コンテナ $CORAL_CONTAINER が見つからない(dockerの権限か、未作成)"; hint "Coralコンテナが無い → docs/ にあるCoralの手順で作成。OCRはtesseractに落ちて失敗する" ;;
  *)
    if [ "$NORESTART" = "1" ]; then row 警告 "Coral(コンテナ)" "$CST(確認だけなので触りません)"
    else
      echo "  $CST → docker start"
      if timeout 40 docker start "$CORAL_CONTAINER" >/dev/null 2>&1; then sleep 8; row OK "Coral(コンテナ)" "$CST だったので docker start した"; else row NG "Coral(コンテナ)" "docker start に失敗($CST)"; fi
    fi ;;
esac

# ---------------- 5) 起動 ----------------
if [ "$NORESTART" = "1" ]; then
  say "5) 起動: しない(--no-restart)"
else
  say "5) start_all.sh full を起動(裏で。ログ $START_LOG)"
  ARGS=(full --yes --no-voice --no-clock --no-survey-monitor --no-dds-wired --person-detector --no-rear-cameras --no-stop)
  [ -n "$HEAD_PORT" ] && ARGS+=(--head "$HEAD_PORT")
  ARGS+=(--wait "$WAIT")
  : > "$START_LOG"
  setsid nohup bash "$SCRIPTS/start_all.sh" "${ARGS[@]}" > "$START_LOG" 2>&1 < /dev/null &
  echo "  起動しました。完了を待ちます(最大${START_WAIT_MAX}秒)"
  T0=$(date +%s); RES=""
  while :; do
    sleep 5
    if grep -aq "起動を中止します" "$START_LOG"; then RES=ABORT; break; fi
    if grep -aq "起動しました。ダッシュボード" "$START_LOG"; then RES=DONE; break; fi
    [ $(( $(date +%s) - T0 )) -ge "$START_WAIT_MAX" ] && { RES=TIMEOUT; break; }
  done
  tail -n 12 "$START_LOG" | sed 's/^/  | /'
  if [ "$RES" != "DONE" ]; then
    echo "NG: 起動が完了しませんでした($RES)。$START_LOG を確認してください。"
    exit 2
  fi
  row OK "ロボット起動(start_all.sh full)" "完了"
fi

# ---------------- 6) iPad用の中継・音声 ----------------
FWD_RE='(^|[ /])tcp_forwar[d]\.py($| )'
if [ "$NORESTART" = "1" ]; then
  say "6) iPad用の中継・音声の起動: しない(--no-restart)"
else
  say "6) iPad用の中継(tcp_forward)"
  if [ -n "$(pgrep -f "$FWD_RE")" ]; then echo "  起動済み"
  else
    FWD="$SCRIPTS/tcp_forward.py"; [ -f "$FWD" ] || FWD="$HOME/tcp_forward.py"
    setsid nohup python3 "$FWD" --listen "0.0.0.0:$TALK_PORT" --to "$J2_IP:$TALK_PORT" >> "$HOME/tcp_forward.log" 2>&1 < /dev/null &
    sleep 2
    if [ -n "$(pgrep -f "$FWD_RE")" ]; then echo "  起動しました(ログ ~/tcp_forward.log)"; else row NG "iPad用の中継" "tcp_forward.py が起動しない(~/tcp_forward.log を確認)"; fi
  fi
  if [ "$VOICECHK" = "1" ]; then
    if [ "$(http_code "http://$J2_IP:$TALK_PORT/")" = "200" ] && [ -n "$(curl -s -m4 "http://$J2_IP:$VOICE_PORT/status")" ]; then echo "  2台目の音声(voice_bridge・talk_server): 応答あり"
    elif [ "$J2_OK" = "1" ]; then
      echo "  2台目の音声が応答しないので、start_voice_stack.sh を起動(冪等。Ollamaのウォームアップは裏で約2分)"
      SSH2 'bash ~/start_voice_stack.sh' 2>&1 | tail -n 4 | sed 's/^/  | /'
    else echo "  2台目の音声が応答せず、2台目にも届かないので起動できません"; fi
  fi
fi

# ---------------- 7) 確認(読み取りだけ) ----------------
say "7) 確認(読み取りだけ。約20秒)"
set +u
source /opt/ros/jazzy/setup.bash 2>/dev/null
source "$HOME/lidar_src_build/install/setup.bash" 2>/dev/null
source "$HOME/microros_ws/install/setup.bash" 2>/dev/null
source "$REPO/ros2_ws/install/setup.bash" 2>/dev/null
set -u
export ROS_DOMAIN_ID=77
T=$(mktemp -d)
( timeout 14 ros2 topic hz /scan 2>&1 | grep -m1 'average rate' > "$T/scan" ) &
( timeout 14 ros2 topic hz /wheel_ticks 2>&1 | grep -m1 'average rate' > "$T/ticks" ) &
( timeout 12 ros2 node list 2>/dev/null > "$T/nodes" ) &
if [ -n "$HEAD_PORT" ]; then ( timeout 12 ros2 topic echo --once /nokosahen/head/state --field data 2>/dev/null | grep -o 'connected[^a-z]*\(true\|false\)' | head -1 | grep -o 'true\|false' > "$T/head" ) & fi
wait

HTTP=$(http_code "http://127.0.0.1:$DASH_PORT/")
case "$HTTP" in 200|301|302|303|401) row OK "管理画面($DASH_PORT)" "応答 $HTTP  → http://$J1_WIFI_IP:$DASH_PORT/" ;; *) row NG "管理画面($DASH_PORT)" "応答なし(${HTTP:-000})"; hint "管理画面が出ない → 起動して1〜2分待つ。出なければ ~/.nokosahen_persistent_base.log の末尾を見る" ;; esac
SH=$(sed -n 's/.*average rate: *//p' "$T/scan"); TH=$(sed -n 's/.*average rate: *//p' "$T/ticks")
if [ -n "$SH" ]; then row OK "LiDAR(/scan)" "${SH} Hz"; else row NG "LiDAR(/scan)" "届いていない"; hint "LiDARが見えない(/scan が無い) → LiDARのUSBを挿し直す。電力不足が多い。直らなければ1台目の電源を入れ直し、このスクリプトをもう一度"; fi
if [ -n "$TH" ]; then row OK "ESP32(/wheel_ticks)" "${TH} Hz"; else row NG "ESP32(/wheel_ticks)" "届いていない"; hint "ESP32が見えない(/wheel_ticks が無い) → ESP32のUSB・電源を確認して挿し直す。直らなければ1台目の電源を入れ直す"; fi
if [ -n "$HEAD_PORT" ]; then
  case "$(cat "$T/head" 2>/dev/null)" in
    true) row OK "頭・腕(head_serial_node)" "connected=true" ;;
    false) row NG "頭・腕(head_serial_node)" "connected=false"; hint "頭・腕が connected=false → (1)古いノードが残っていないか: pgrep -fa 'head_serial_nod[e]' が1件だけか (2)2台目のゲートウェイ/UnoのUSB (3)直らなければ、もう一度このスクリプト" ;;
    *) row 警告 "頭・腕(head_serial_node)" "/nokosahen/head/state を取得できず"; hint "頭・腕の状態が取れない → ノードが起動直後なら、1分後に --no-restart で確認し直す" ;;
  esac
fi
NB=$(grep -c behavior_director "$T/nodes"); if [ "${NB:-0}" -ge 1 ]; then row OK "behavior_director" "動作中(フル)"; else row NG "behavior_director" "動いていない"; hint "behavior_directorが無い → ~/.nokosahen_persistent_base.log を見る。フルでなく手動で起動していないか確認"; fi
# OCR: 読み取り値が null でないスロット数(認証不要・1台目の内側の確認画面から)
if [ -n "$(pgrep -f 'tablet_ocr_read[e]r.py')" ]; then
  OCRN=$(curl -s -m5 "http://127.0.0.1:$OCR_PORT/api/readings.json" 2>/dev/null | python3 -c '
import json,sys
try:
    r=json.load(sys.stdin).get("readings",{})
    print(sum(1 for v in r.values() if (v.get("value") if isinstance(v,dict) else v) is not None))
except Exception:
    print(-1)' 2>/dev/null)
  if [ "${OCRN:--1}" -gt 0 ] 2>/dev/null; then row OK "OCR(読み取り)" "値のあるスロット ${OCRN} 件"
  elif [ "${OCRN:--1}" = "0" ]; then row 警告 "OCR(読み取り)" "動作中だが、読み取り値が0件"; hint "OCRが読めない → Coralを挿し直し、このスクリプトをもう一度(コンテナとOCRの再起動が要る)。タブレットの位置・画面の明るさも確認(管理画面の設定タブ「タブレットOCR」で映像を見る)"
  else row 警告 "OCR(読み取り)" "確認画面($OCR_PORT)から読み取れない"; hint "OCR確認画面が応答しない → ~/tablet_ocr.log を見る。Coralの再接続後は再起動が要る"; fi
else row NG "OCR" "tablet_ocr_reader が動いていない"; hint "OCRが動いていない → ~/tablet_ocr.log を見て、このスクリプトをもう一度"; fi
# iPad対話
FC=$(http_code "http://127.0.0.1:$TALK_PORT/start")
if [ "$FC" = "200" ]; then row OK "iPad対話の中継" "http://$J1_WIFI_IP:$TALK_PORT/start が 200"; else row NG "iPad対話の中継" "応答 ${FC:-000}"; hint "iPad対話が白い/開けない → (1)中継が動いているか: pgrep -fa 'tcp_forwar[d]' (2)2台目の talk_server($J2_IP:$TALK_PORT)が動いているか: ssh $J2_SSH 'bash ~/start_voice_stack.sh' (3)2台目への有線LAN"; fi
# Coral
CST2="$(docker inspect -f '{{.State.Status}}' "$CORAL_CONTAINER" 2>/dev/null)"
if [ "$CST2" = "running" ] && tcp_open 127.0.0.1 "$CORAL_PORT"; then row OK "Coral(認識サーバー)" "running・$CORAL_PORT 応答"
elif [ "$CST2" = "running" ]; then row 警告 "Coral(認識サーバー)" "running だが $CORAL_PORT が応答しない"; hint "Coralが応答しない → CoralのUSBを挿し直し、docker restart $CORAL_CONTAINER のあと、このスクリプトをもう一度(OCR再起動)"
else row NG "Coral(認識サーバー)" "${CST2:-コンテナ無し}"; fi
# 音声(2台目)
if [ "$VOICECHK" = "1" ]; then
  VS="$(curl -s -m4 "http://$J2_IP:$VOICE_PORT/status" | head -c 60)"
  if [ -n "$VS" ]; then row OK "音声(voice_bridge)" "応答あり"; else row 警告 "音声(voice_bridge)" "応答なし(起動直後は約2分かかる)"; hint "音声が出ない → 2分待って --no-restart で再確認。だめなら ssh $J2_SSH 'bash ~/start_voice_stack.sh'"; fi
fi
rm -rf "$T"

echo
echo "================ 結果 ================"
for r in "${ROWS[@]}"; do IFS='|' read -r st nm ct <<<"$r"; printf '[%-2s] %s : %s\n' "$st" "$nm" "$ct"; done
echo "======================================"
if [ "${#HINTS[@]}" -gt 0 ]; then
  echo "次にやること:"
  for h in "${HINTS[@]}"; do echo "  - $h"; done
fi
if [ "$NGS" = "1" ]; then echo "NGがあります。上の「次にやること」を行ってから、もう一度実行してください(ログ: $LOG)。"; exit 1; fi
echo "完了しました。管理画面 http://$J1_WIFI_IP:$DASH_PORT/  iPad対話 http://$J1_WIFI_IP:$TALK_PORT/   全停止: bash $SCRIPTS/stop_everything.sh"
exit 0
