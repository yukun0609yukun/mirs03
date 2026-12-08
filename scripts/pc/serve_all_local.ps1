# PCだけで管理画面・サイトを全部起動する(ロボットには何も送らない)。引数はそのまま serve_all_local.py へ渡す。
#   例: .\scripts\pc\serve_all_local.ps1 --no-auth
$root = Resolve-Path (Join-Path $PSScriptRoot "..\..")
python (Join-Path $root "scripts\pc\serve_all_local.py") @args
