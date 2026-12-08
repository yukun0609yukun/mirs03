#!/usr/bin/env python3
"""管理者(admin)アカウントを、アカウント定義ファイルの `admin_accounts:` に追加する対話式ツール(docs/管理者アカウント追加の手順.md)。

使い方:  python scripts/add_admin_account.py [--file 定義ファイルのパス]
  - 名前は対話入力、パスワードは getpass(画面に出ない)で2回入力。引数・環境変数・ログ・標準出力には出さない。
  - 保存するのは「塩付きハッシュ」だけ(平文は保存しない)。
  - 保存先の既定は、サーバーが読む場所と同じ: 環境変数 NOKOSAHEN_ACCOUNTS_FILE → ~/.nokosahen_accounts.yaml
    (どちらも無ければ ~/.nokosahen_accounts.yaml を新しく作る)。権限は所有者だけ(600)にする。
  - 既にファイルがあるときは、書き換える前に `.bak` を残し、一時ファイル→置き換えで原子的に保存する。
    ※YAMLを読み直して書き出すので、手で書いたコメントは消える(.bak に元の内容が残る)。
  - 同じ名前の管理者が既にあれば、パスワードを更新するか確認する。operatorや既存の名前(guest)とは重複させない。
  - サーバーは定義ファイルの更新を自動検知するので、再起動は不要(念のためログイン確認をすること)。
"""
import argparse
import getpass
import os
import shutil
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_account_hash  # noqa: E402  (ハッシュ生成用の読み込みを共有する)

PASSWORD_MIN = 8
RESERVED = ("guest",)


def default_path() -> Path:
    env = os.environ.get("NOKOSAHEN_ACCOUNTS_FILE", "").strip()
    return Path(env).expanduser() if env else Path("~/.nokosahen_accounts.yaml").expanduser()


def _err(msg: str) -> None:
    print(msg, file=sys.stderr)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="管理者アカウントを admin_accounts に追加する")
    ap.add_argument("--file", default="", help="アカウント定義ファイル(既定は環境変数かホームの.nokosahen_accounts.yaml)")
    args = ap.parse_args(argv)
    path = Path(args.file).expanduser() if args.file else default_path()

    import yaml

    acc = make_account_hash._load_accounts()
    doc = {}
    if path.is_file():
        doc = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        if not isinstance(doc, dict):
            _err("定義ファイルのトップレベルがマッピングではありません。手で直してください。")
            return 1
    admins = doc.get("admin_accounts") or []
    operators = doc.get("accounts") or []
    if not isinstance(admins, list) or not isinstance(operators, list):
        _err("定義ファイルの accounts / admin_accounts がリストではありません。手で直してください。")
        return 1

    _err(f"追加先: {path}")
    name = input("管理者の名前: ").strip()
    if not name or acc.is_placeholder_username(name):
        _err("名前が空、または CHANGE_ME で始まっています(予約枠の名前は使えません)。")
        return 1
    if len(name) > acc.USERNAME_MAX or any(ord(c) < 32 for c in name):
        _err("名前が長すぎる、または制御文字を含みます。")
        return 1
    if name in RESERVED or any(isinstance(d, dict) and d.get("username") == name for d in operators):
        _err("その名前は、既にある別のアカウント(guest/operator)と同じです。別の名前にしてください。")
        return 1
    existing = next((d for d in admins if isinstance(d, dict) and d.get("username") == name), None)
    if existing is not None and input("同じ名前の管理者が既にあります。パスワードを更新しますか? (yes/no): ").strip() != "yes":
        _err("中止しました。")
        return 1

    p1 = getpass.getpass("パスワード(表示されません): ")
    if len(p1) < PASSWORD_MIN:
        _err(f"{PASSWORD_MIN}文字以上にしてください。")
        return 1
    if getpass.getpass("もう一度: ") != p1:
        _err("一致しません。")
        return 1
    entry = {"username": name, "role": "admin", "password_hash": acc.hash_password(p1), "enabled": True}
    del p1

    # 予約枠(CHANGE_ME...)が残っていれば、実名のエントリを足したあとも無効のまま残してよい(消さない)
    if existing is not None:
        admins[admins.index(existing)] = entry
    else:
        admins.append(entry)
    doc["admin_accounts"] = admins

    path.parent.mkdir(parents=True, exist_ok=True)
    if path.is_file():
        shutil.copy2(path, path.with_name(path.name + ".bak"))
    fd, tmp = tempfile.mkstemp(prefix=".nokosahen_accounts_", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as f:
            yaml.safe_dump(doc, f, allow_unicode=True, sort_keys=False)
            f.flush()
            os.fsync(f.fileno())
        try:
            os.chmod(tmp, 0o600)
        except OSError:
            pass
        os.replace(tmp, path)
        tmp = None
    finally:
        if tmp:
            try:
                os.remove(tmp)
            except OSError:
                pass
    _err(f"保存しました: {name}(管理者)。定義ファイル: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
