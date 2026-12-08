<#
.SYNOPSIS
  PCから、ロボット全体(1台目・2台目・Uno・iPad対話・OCR)を、フルモードで起動して確認する(2026-12-05)。Claude(AI)なしで使える。

.DESCRIPTION
  ダブルクリック: 同じ場所の「起動_フル.bat」。または:
    powershell -ExecutionPolicy Bypass -File scripts\pc\full_start.ps1 [-Deploy] [-NoRestart] [-Yes] [-DryRun] [-Head auto|socket://...|/dev/...|none]
  手順: (a)事前確認(Wi-Fi・1台目・2台目へのSSH) -> [-Deploy: コード配置+ビルド] -> (b)(c)2台目のUno・ゲートウェイ
        -> 1台目の scripts/full_boot.sh を実行(USB確認・全停止(孤立ノード停止)・Coral・起動・iPad中継・確認) -> 最後に一覧表と「次にやること」。
  -Deploy     コードも配置する(WSLの deploy_jetson1.sh --yes --no-restart。既定はしない)
  -NoRestart  確認だけ(何も止めない・起動しない)
  -Yes        「ロボットが動き出します」の確認の質問を省略する
  -DryRun     やることだけ表示する(ssh・WSLには、つながない)
  -Head       頭・腕のポート。auto(既定)=主Unoが2台目にあれば socket://198.51.100.3:5004、1台目直結なら1台目で自動、どこにも無ければ頭・腕なし
  終了コード: 0=OK 1=確認にNGあり 2=届かない/中止 3=確認で中止 64=引数が不正
  パスワード・秘密は扱わない(SSHは鍵だけ。sudoは使わない)。
#>
param(
  [switch]$Deploy,
  [switch]$NoRestart,
  [switch]$Yes,
  [switch]$DryRun,
  [string]$Head = 'auto'
)

# ---------------- 設定(IP・名前・鍵は、ここだけ) ----------------
$SSID_NAME   = 'nokosahen'                                 # 1台目のWi-Fi
$J1_USER     = 'mirs03'
$J1_IP       = '192.0.2.1'                                 # 1台目(Wi-Fi側)
$J1_WIRED_IP = '198.51.100.2'                                # 1台目(有線側)。2台目のゲートウェイが許可する相手
$J2_USER     = 'mirs2603'
$J2_IP       = '198.51.100.3'                                # 2台目(有線)。1台目経由でつなぐ
$GATEWAY_PORT = 5004                                       # 2台目のUno中継ゲートウェイ
$MAIN_UNO_SERIAL = '3433030343635121C010'                  # 主Uno(頭・腕)のシリアル番号
$KEY = Join-Path $env:USERPROFILE '.ssh\nokosahen_jetson'  # SSH鍵(PC)
$REMOTE_REPO = 'mirs2603_nokosahen'                        # 1台目の ~ の下
$FULL_BOOT_ARGS_EXTRA = ''                                 # full_boot.sh へ渡す追加の引数(通常は空)
# --------------------------------------------------------------------

$ErrorActionPreference = 'Continue'
try { [Console]::OutputEncoding = [System.Text.Encoding]::UTF8; $OutputEncoding = [System.Text.Encoding]::UTF8 } catch {}

$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$J1 = "$J1_USER@$J1_IP"
$J2 = "$J2_USER@$J2_IP"
$KEYF = $KEY -replace '\\', '/'
$GW_ENV = "UNO_GATEWAY_LISTEN_ADDR=$J2_IP UNO_GATEWAY_PORT=$GATEWAY_PORT UNO_GATEWAY_ALLOW=$J1_WIRED_IP GATEWAY=`$HOME/uno_serial_gateway.py"

$script:Rows = New-Object System.Collections.ArrayList
$script:Hints = New-Object System.Collections.ArrayList
function Add-Row([string]$State, [string]$Name, [string]$Text) { [void]$script:Rows.Add([pscustomobject]@{ State = $State; Name = $Name; Text = $Text }) }
function Add-Hint([string]$Text) { [void]$script:Hints.Add($Text) }
function Write-Step([string]$Text) { Write-Host ''; Write-Host ("== " + $Text) -ForegroundColor Cyan }
function Write-State([string]$State, [string]$Text) {
  $c = switch ($State) { 'OK' { 'Green' } '警告' { 'Yellow' } 'NG' { 'Red' } default { 'Gray' } }
  Write-Host ("[{0}] {1}" -f $State, $Text) -ForegroundColor $c
}
function Show-Result([int]$Code) {
  Write-Host ''
  Write-Host '================ 結果の一覧 ================' -ForegroundColor Cyan
  foreach ($r in $script:Rows) { Write-State $r.State ("{0} : {1}" -f $r.Name, $r.Text) }
  Write-Host '============================================' -ForegroundColor Cyan
  if ($script:Hints.Count -gt 0) {
    Write-Host '次にやること:' -ForegroundColor Yellow
    foreach ($h in $script:Hints) { Write-Host ("  - " + $h) }
  }
  if ($Code -eq 0 -or $Code -eq 1) {
    if ($Code -eq 0) { Write-Host '完了しました。' -ForegroundColor Green } else { Write-Host '確認にNGがあります(上の一覧を見てください)。起動はしています。' -ForegroundColor Yellow }
    Write-Host ''
    Write-Host '---------------- URL一覧(Wi-Fi nokosahen につないで開く) ----------------' -ForegroundColor Cyan
    Write-Host '  管理画面(PC)        http://192.0.2.1:8090/'
    Write-Host '  管理画面(スマホ)    http://192.0.2.1:8095/'
    Write-Host '  iPad 表示(顔)       http://192.0.2.1:8090/display   (ログイン ADMIN_ACCOUNT)'
    Write-Host '  iPad 対話           http://192.0.2.1:8200/start'
    Write-Host '--------------------------------------------------------------------------' -ForegroundColor Cyan
  }
  exit $Code
}

# 引数の検査
if ($Head -notmatch '^(auto|none|/.*|socket://.+)$') { Write-Host "-Head は auto | none | /dev/serial/by-id/... | socket://IP:ポート"; exit 64 }

# SSH(1台目へ / 2台目へ(1台目経由))。鍵だけ。パスワード待ちで止まらないよう BatchMode
$SshBase = @('-n', '-i', $KEYF, '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', '-o', 'StrictHostKeyChecking=accept-new', '-o', 'ServerAliveInterval=10', '-o', 'ServerAliveCountMax=6')
function Invoke-Ssh1([string]$Cmd) { & ssh @SshBase $J1 $Cmd 2>$null }
function Invoke-Ssh2([string]$Cmd) {
  $proxy = "ProxyCommand=ssh -i $KEYF -o BatchMode=yes -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new -W %h:%p $J1"
  & ssh @SshBase -o $proxy $J2 $Cmd 2>$null
}

# 1台目で動かすコマンド(full_boot.sh)の引数を組み立てる(ドライランでも表示するため、先に作る)
$bootArgs = @('--yes', '--no-gateway')
if ($NoRestart) { $bootArgs += '--no-restart' }
if ($FULL_BOOT_ARGS_EXTRA) { $bootArgs += $FULL_BOOT_ARGS_EXTRA }

# ---------------- ドライラン ----------------
if ($DryRun) {
  Write-Host '== full_start (ドライラン: 実機・WSLには、つなぎません) ==' -ForegroundColor Cyan
  Write-Host "設定: 1台目=$J1 2台目=$J2(1台目経由) 鍵=$KEY Wi-Fi=$SSID_NAME 頭・腕=$Head"
  Write-Host "(a) 事前確認: PCのWi-Fiが $SSID_NAME か(netsh)、ping $J1_IP、ssh $J1 (鍵)、ssh $J2 (1台目経由 ProxyCommand)。届かなければ原因と対処を表示して終了(終了コード2)"
  if ($Deploy) { Write-Host "(配置) wsl bash <wslpath>/scripts/pc/deploy_jetson1.sh --yes --no-restart  (rsync+ビルド。再起動はしない)" } else { Write-Host '(配置) しない(-Deploy で行う)' }
  Write-Host "(b) USB確認: 2台目の /dev/serial/by-id に主Uno($MAIN_UNO_SERIAL)があるか(ssh $J2)。1台目のESP32・LiDAR・Coral・主Unoは、full_boot.sh が確認する"
  if ($NoRestart) { Write-Host '(c) 2台目ゲートウェイ: 状態を見るだけ(-NoRestart)' } else { Write-Host "(c) 2台目ゲートウェイ: ssh $J2 'env $GW_ENV bash `$HOME/start_uno_gateway.sh'  (主Unoが2台目のとき。起動済みなら何もしない)。ログの「Unoに接続しました」を確認" }
  $hd = if ($Head -eq 'auto') { '<主Unoが2台目なら socket://' + $J2_IP + ':' + $GATEWAY_PORT + '、それ以外は auto>' } else { $Head }
  Write-Host ("(d)〜(h) 1台目で実行: ssh $J1 'bash ~/$REMOTE_REPO/scripts/full_boot.sh " + ($bootArgs -join ' ') + " --head $hd'")
  if ($NoRestart) { Write-Host '      = 確認だけ(USB・ゲートウェイ・Coralの状態を見て、管理画面・LiDAR・ESP32・頭腕・behavior_director・OCR・iPad対話・Coralを確認。何も止めない・起動しない)' }
  else {
    Write-Host '      = 孤立した古い head_serial_node の停止(全停止)、Coralの確認(Restartingなら docker restart)、start_all.sh full を裏で起動して待つ、'
    Write-Host '        iPad用の中継(tcp_forward.py)の起動、最後の確認(管理画面・LiDAR・ESP32・頭腕・behavior_director・OCR・iPad対話・Coral)'
  }
  if (-not $NoRestart) { Write-Host "確認の質問: ロボットが動き出すので、-Yes が無ければ、実行前に y/N を聞きます" }
  Write-Host '最後に、結果の一覧表と「次にやること」を表示します。'
  exit 0
}

# ---------------- (a) 事前確認 ----------------
Write-Step '(a) 事前確認(Wi-Fi・1台目・2台目へのSSH)'
if (-not (Get-Command ssh -ErrorAction SilentlyContinue)) {
  Write-State 'NG' 'ssh コマンドがありません(Windowsの「オプション機能」で OpenSSH クライアントを入れてください)'; exit 2
}
if (-not (Test-Path $KEY)) {
  Write-State 'NG' "SSH鍵がありません: $KEY"
  Write-Host '  対処: 鍵(nokosahen_jetson)を、PCの %USERPROFILE%\.ssh\ に置いてください(パスワード式のログインは使いません)。'; exit 2
}
if ($KEY -match '\s') { Write-State '警告' "鍵のパスに空白があります($KEY)。2台目への接続が失敗する場合は、空白の無い場所に置いてください" }

$ssid = $null
try {
  $ni = (netsh wlan show interfaces) 2>$null
  foreach ($l in $ni) { if ($l -match '^\s+SSID\s+:\s*(.+?)\s*$') { $ssid = $Matches[1]; break } }
} catch {}
if ($ssid -eq $SSID_NAME) { Add-Row 'OK' 'PCのWi-Fi' $ssid; Write-State 'OK' "PCのWi-Fi: $ssid" }
elseif ($ssid) { Add-Row '警告' 'PCのWi-Fi' "$ssid($SSID_NAME ではない)"; Write-State '警告' "PCのWi-Fiは「$ssid」です($SSID_NAME につなぐ)"; Add-Hint "Wi-Fiを $SSID_NAME につなぐ(1台目は電源を入れて1〜3分後に出る)" }
else { Add-Row '警告' 'PCのWi-Fi' '取得できず(有線・未接続?)'; Write-State '警告' 'PCのWi-Fiを取得できません(有線でつないでいるなら問題なし)' }

$pingOk = $false
try { $pingOk = Test-Connection -ComputerName $J1_IP -Count 1 -Quiet -ErrorAction SilentlyContinue } catch {}
Write-State ($(if ($pingOk) { 'OK' } else { '警告' })) ("ping ${J1_IP}: " + $(if ($pingOk) { '応答あり' } else { '応答なし(ICMPを通さない設定ならsshが通れば問題なし)' }))

$r1 = (Invoke-Ssh1 'echo J1_OK') -join ''
if ($r1 -notmatch 'J1_OK') {
  Add-Row 'NG' '1台目へのSSH' "$J1 に届かない"
  Write-State 'NG' "1台目($J1)に、SSH(鍵)で届きません"
  Write-Host '  原因と対処:'
  Write-Host "   1. PCのWi-Fiが「$SSID_NAME」か確認する(1台目は電源を入れて、1〜3分後にWi-Fiが出る)"
  Write-Host '   2. 1台目の電源が入っているか(LED)。入れ直して、3分待つ'
  Write-Host '   3. それでもだめなら、1台目の電源を入れ直す(OSを止めてから切るのが望ましい)'
  Write-Host "   4. 鍵($KEY)が1台目に登録されているか(別のPCの鍵では入れない)"
  Show-Result 2
}
Add-Row 'OK' '1台目へのSSH' $J1; Write-State 'OK' "1台目へのSSH: $J1"

$r2 = (Invoke-Ssh2 'echo J2_OK') -join ''
if ($r2 -notmatch 'J2_OK') {
  Add-Row 'NG' '2台目へのSSH' "$J2 に届かない(1台目経由)"
  Write-State 'NG' "2台目($J2)に、1台目経由でSSHできません"
  Write-Host '  原因と対処:'
  Write-Host '   1. 2台目の電源が入っているか(LED)。入れ直して、2分待つ'
  Write-Host '   2. 1台目と2台目をつなぐ有線LANケーブル(ハブ経由)が刺さっているか。抜けていれば挿し直す'
  Write-Host '   3. 1台目から入れない場合: 1台目で ssh j2 を試す(1台目の鍵・~/.ssh/config)'
  Show-Result 2
}
Add-Row 'OK' '2台目へのSSH' "$J2(1台目経由)"; Write-State 'OK' "2台目へのSSH: $J2(1台目経由)"

# ---------------- 確認(質問) ----------------
if (-not $NoRestart -and -not $Yes) {
  Write-Host ''
  Write-Host '【確認】フル起動は、ロボットが自分で動き出します(車輪が動く)。周囲を空け、電源を切れる状態にしてください(物理の緊急停止は未配線)。' -ForegroundColor Yellow
  $ans = Read-Host '続けますか [y/N]'
  if ($ans -notmatch '^(y|yes)$') { Write-Host '中止しました。'; exit 3 }
}

# ---------------- 配置(-Deploy のときだけ) ----------------
if ($Deploy) {
  Write-Step '(配置) コードを1台目へ配置してビルド(WSL: deploy_jetson1.sh --yes --no-restart)'
  $wp = ''
  try { $wp = ((& wsl wslpath -a ($RepoRoot -replace '\\', '/')) -join '').Trim() -replace "[`0`r]", '' } catch {}
  if (-not $wp) { Add-Row 'NG' '配置' 'WSLのパスを求められない(WSLが無い?)'; Write-State 'NG' 'WSLが使えません。配置は行えません'; Add-Hint 'WSL(Ubuntu)を入れる、または -Deploy なしで実行する'; Show-Result 2 }
  & wsl bash "$wp/scripts/pc/deploy_jetson1.sh" --yes --no-restart
  if ($LASTEXITCODE -ne 0) { Add-Row 'NG' '配置・ビルド' "失敗(終了コード $LASTEXITCODE)"; Write-State 'NG' "配置またはビルドに失敗しました(終了コード $LASTEXITCODE)。上の出力を確認してください"; Show-Result 2 }
  Add-Row 'OK' '配置・ビルド' 'deploy_jetson1.sh 成功'
} else {
  Write-Host ''; Write-Host '(配置はしません。コードを更新したときは -Deploy を付ける)' -ForegroundColor DarkGray
}

# 1台目に full_boot.sh があるか
$has = (Invoke-Ssh1 "test -f ~/$REMOTE_REPO/scripts/full_boot.sh && echo HAS_BOOT") -join ''
if ($has -notmatch 'HAS_BOOT') {
  Add-Row 'NG' '1台目の full_boot.sh' '無い(コードが古い)'
  Write-State 'NG' '1台目に scripts/full_boot.sh がありません(コードが古い)'
  Add-Hint '-Deploy を付けて、もう一度実行する(コードを配置する)'
  Show-Result 2
}

# ---------------- (b)(c) 2台目: 主Uno と ゲートウェイ ----------------
Write-Step '(b)(c) 2台目の主Uno と Uno中継ゲートウェイ'
$byid = (Invoke-Ssh2 'ls /dev/serial/by-id 2>/dev/null; echo END') -join "`n"
$mainOnJ2 = $byid -match [regex]::Escape($MAIN_UNO_SERIAL)
if ($mainOnJ2) { Add-Row 'OK' '主Uno(2台目)' "by-id に $MAIN_UNO_SERIAL"; Write-State 'OK' '2台目に主Unoがあります' }
else { Write-State '警告' '2台目に主Uno(…121C010)が見えません(1台目に直結なら、1台目側で確認します)' }

$needGw = $mainOnJ2 -or ($Head -like "socket://${J2_IP}:*")
$headArg = $Head
if ($Head -eq 'auto' -and $mainOnJ2) { $headArg = "socket://${J2_IP}:$GATEWAY_PORT" }
if ($needGw) {
  if (-not $NoRestart) {
    $g = (Invoke-Ssh2 "test -f `$HOME/start_uno_gateway.sh && test -f `$HOME/uno_serial_gateway.py && env $GW_ENV bash `$HOME/start_uno_gateway.sh 2>&1 | tail -n 3; echo GW_END") -join "`n"
    if ($g -notmatch 'GW_END' -or $g -match '^GW_END') { Write-State '警告' '2台目の start_uno_gateway.sh / uno_serial_gateway.py が見つからないか、起動できません' }
    else { Write-Host (($g -split "`n" | Where-Object { $_ -and $_ -ne 'GW_END' } | ForEach-Object { '  | ' + $_ }) -join "`n") }
    Start-Sleep -Seconds 3
  }
  $gs = ((Invoke-Ssh2 'tail -n 40 ~/uno_gateway.log 2>/dev/null | grep -a ''Unoに接続しました\|Unoを開けません\|接続が切れました\|拒否'' | tail -n 1') -join '').Trim()
  if ($gs -match 'Unoに接続しました') { Add-Row 'OK' '2台目ゲートウェイ' 'Unoに接続済み'; Write-State 'OK' '2台目ゲートウェイ: Unoに接続済み' }
  else {
    $why = if ($gs) { $gs } else { 'ログに状態が無い' }
    Add-Row '警告' '2台目ゲートウェイ' "Unoに接続できていない($why)"; Write-State '警告' "2台目ゲートウェイ: $why"
    Add-Hint "ゲートウェイ → 2台目のUnoのUSBを挿し直し、2台目で bash ~/stop_uno_gateway.sh のあと  $GW_ENV bash ~/start_uno_gateway.sh  (ログ ~/uno_gateway.log に「Unoに接続しました」)"
  }
} else { Write-Host '  ゲートウェイは不要(主Unoは2台目に無い、または -Head で指定済み)' }

# ---------------- (d)〜(h) 1台目の full_boot.sh ----------------
Write-Step '(d)〜(h) 1台目で full_boot.sh を実行(孤立ノード停止・Coral・起動・iPad中継・確認)。2〜4分かかります'
$cmd = "bash ~/$REMOTE_REPO/scripts/full_boot.sh " + ($bootArgs -join ' ') + " --head $headArg"
$lines = New-Object System.Collections.ArrayList
& ssh @SshBase -o ServerAliveInterval=15 $J1 $cmd 2>$null | ForEach-Object { [void]$lines.Add($_); Write-Host $_ }
$bootRc = $LASTEXITCODE
if ($bootRc -eq 255) { Add-Row 'NG' '1台目での実行' 'SSHが切れた(1台目の ~/full_boot.log に続きが残る)'; Add-Hint '途中で切れた → 1台目の ~/full_boot.log を見る。1〜2分後に -NoRestart で確認し直す' }

# full_boot.sh の結果の表と「次にやること」を取り込む
$inHints = $false
foreach ($l in $lines) {
  $t = ([string]$l).TrimEnd()
  if ($t -match '^\[(OK|警告|NG)\s*\]\s*(.+?)\s*:\s*(.*)$') { Add-Row $Matches[1] $Matches[2] $Matches[3]; continue }
  if ($t -match '^次にやること') { $inHints = $true; continue }
  if ($inHints -and $t -match '^\s+-\s+(.+)$') { Add-Hint $Matches[1]; continue }
  if ($inHints -and $t -notmatch '^\s') { $inHints = $false }
}
$code = switch ($bootRc) { 0 { 0 } 1 { 1 } 3 { 3 } default { 2 } }
if ($bootRc -eq 2) { Add-Row 'NG' 'full_boot.sh' '中止(全停止の失敗・古いノードが残る・起動の中止/時間切れ)'; Add-Hint '上の出力の「NG:」の行を読んで対応し、もう一度実行する' }
Show-Result $code
