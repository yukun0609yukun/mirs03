#!/usr/bin/env bash
# 頭・腕の主Uno(シリアル番号 3433030343635121C010)の by-id を探す関数(2026-12-04)。source して使う。
#   source scripts/head_port_resolve.sh; port=$(nokosahen_resolve_head_port) || echo "見つからない/複数"
# /dev/serial/by-id/usb-Arduino_*_3433030343635121C010-if00 に一致する1件だけを標準出力に出す。
# 0件・2件以上は、理由を標準エラーに出して、終了コード1を返す。
# 試験用: NOKOSAHEN_SERIAL_BY_ID_DIR で探す場所を変えられる(既定 /dev/serial/by-id)。
NOKOSAHEN_MAIN_UNO_SERIAL="${NOKOSAHEN_MAIN_UNO_SERIAL:-3433030343635121C010}"
nokosahen_resolve_head_port() {
  local dir="${NOKOSAHEN_SERIAL_BY_ID_DIR:-/dev/serial/by-id}" f
  local -a found=()
  for f in "$dir"/usb-Arduino_*_"$NOKOSAHEN_MAIN_UNO_SERIAL"-if00; do
    if [ -e "$f" ] || [ -L "$f" ]; then found+=("$f"); fi
  done
  if [ "${#found[@]}" -eq 0 ]; then
    echo "主Uno(シリアル $NOKOSAHEN_MAIN_UNO_SERIAL)が $dir に見つかりません。USBの接続を確認するか、ポートを明示してください(例: --head /dev/serial/by-id/... か --head socket://<IP>:5004)。" >&2
    return 1
  fi
  if [ "${#found[@]}" -gt 1 ]; then
    echo "主Uno(シリアル $NOKOSAHEN_MAIN_UNO_SERIAL)に一致するものが ${#found[@]} 件あります。どれか1つを明示してください: ${found[*]}" >&2
    return 1
  fi
  printf '%s\n' "${found[0]}"
}
