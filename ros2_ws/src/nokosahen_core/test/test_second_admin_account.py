"""管理者(admin)の追加アカウント(accounts定義ファイルの `admin_accounts:`)のテスト(2026-12-01追加、docs/管理者アカウント追加の手順.md)。

名前・パスワードはテストの中だけの仮のもの(実在しない)。データは一時ディレクトリにだけ作り、実データには触れない。
- 定義: `admin_accounts:` に書いた名前だけが管理者になる。`accounts:` に role: admin と書いても従来どおり昇格しない
- 予約枠(プレースホルダー・enabled:false・ハッシュ空)はログインできず、閲覧のみ(viewer)
- 追加した管理者は、既存の管理者(TL)と同じ全権限(権限の付与を含む)。APIの通り方がTLと同じ
- 既存のルール: ゲスト・緊急停止・失敗回数の制限・同時1端末(同じアカウント名で数える)
実行: python -m unittest discover -s test -p "test_second_admin_account.py"
"""
import json
import sys
import unittest
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import test_account_roles_http as T  # noqa: E402  (偽サーバー・補助関数を再利用。テストクラスは名前で取り込まない)
from nokosahen_core import accounts as acc  # noqa: E402
from nokosahen_core import dashboard_common as dc  # noqa: E402
from nokosahen_core import roles  # noqa: E402

A2_NAME = "test-admin-two"           # テスト専用の仮の名前
A2_PASSWORD = "test-only-pass-xyz-1"  # テスト専用の仮のパスワード(実際には使えない)
A2_HASH = acc.hash_password(A2_PASSWORD, n=2 ** 10)


def accounts_text(admin_blk):
    return (
        f'accounts:\n  - username: "kari-op"\n    role: operator\n    password_hash: "{T.OP_HASH}"\n    enabled: true\n'
        f"{admin_blk}"
    )


def admin_block(name=A2_NAME, h=A2_HASH, enabled="true"):
    return f'admin_accounts:\n  - username: "{name}"\n    password_hash: "{h}"\n    enabled: {enabled}\n'


class StoreTest(unittest.TestCase):
    def store(self, text, tag):
        p = T.TMP / f"sa_{tag}.yaml"
        p.write_text(text, encoding="utf-8")
        return acc.AccountStore(reserved_names=("guest", "TL"), accounts_path=str(p),
                                permissions_path=str(T.TMP / f"sa_perm_{tag}.json"))

    def test_admin_accounts_entry_becomes_admin_with_same_caps_as_tl(self):
        s = self.store(accounts_text(admin_block()), "ok")
        self.assertTrue(s.verify_operator(A2_NAME, A2_PASSWORD))
        self.assertFalse(s.verify_operator(A2_NAME, "wrong"))
        self.assertFalse(s.verify_operator(A2_NAME, ""))
        self.assertEqual(s.role_of(A2_NAME), roles.ROLE_ADMIN)
        self.assertEqual(s.role_of("TL"), roles.ROLE_ADMIN)
        self.assertEqual(s.role_of("kari-op"), roles.ROLE_OPERATOR)  # operatorは変わらない
        self.assertEqual(roles.role_caps(s.role_of(A2_NAME), s.operator_permissions()),
                         roles.role_caps(s.role_of("TL"), s.operator_permissions()))
        self.assertTrue(s.is_admin_name(A2_NAME))
        self.assertFalse(s.is_admin_name("kari-op"))
        self.assertEqual(s.problems, [])

    def test_accounts_section_still_cannot_make_admin(self):
        text = f'accounts:\n  - {{username: "boss", role: admin, password_hash: "{A2_HASH}", enabled: true}}\n'
        s = self.store(text, "oldrule")
        self.assertEqual(s.role_of("boss"), roles.ROLE_VIEWER)
        self.assertFalse(s.verify_operator("boss", A2_PASSWORD))
        self.assertTrue(s.problems)

    def test_reservation_slot_cannot_login_and_is_not_admin(self):
        for tag, blk in (
            ("ph", admin_block(name="CHANGE_ME_ADMIN", h="", enabled="false")),
            ("ph_enabled_hash", admin_block(name="CHANGE_ME_ADMIN", enabled="true")),  # プレースホルダー名は有効+ハッシュ有りでも不可
            ("disabled", admin_block(enabled="false")),
            ("nohash", admin_block(h="", enabled="true")),
            ("badhash", admin_block(h="not-a-hash", enabled="true")),
        ):
            s = self.store(accounts_text(blk), tag)
            for name in ("CHANGE_ME_ADMIN", A2_NAME):
                self.assertFalse(s.verify_operator(name, A2_PASSWORD), tag)
                self.assertFalse(s.verify_operator(name, "CHANGE_ME_ADMIN"), tag)
                self.assertFalse(s.verify_operator(name, ""), tag)
                self.assertEqual(s.role_of(name), roles.ROLE_VIEWER, tag)

    def test_listing_shows_placeholder_as_disabled_admin_without_secrets(self):
        s = self.store(accounts_text(admin_block(name="CHANGE_ME_ADMIN", h="", enabled="false")), "list")
        row = [r for r in s.listing(admin_names=["TL"]) if r["username"] == "CHANGE_ME_ADMIN"][0]
        self.assertEqual((row["role"], row["enabled"]), ("admin", False))
        s2 = self.store(accounts_text(admin_block()), "list2")
        dumped = json.dumps(s2.listing(admin_names=["TL"]), ensure_ascii=False)
        self.assertNotIn(A2_HASH, dumped)
        self.assertNotIn(A2_PASSWORD, dumped)

    def test_reserved_duplicate_and_wrong_role_rejected(self):
        blk = (f'admin_accounts:\n'
               f'  - {{username: "TL", password_hash: "{A2_HASH}", enabled: true}}\n'
               f'  - {{username: "guest", password_hash: "{A2_HASH}", enabled: true}}\n'
               f'  - {{username: "kari-op", password_hash: "{A2_HASH}", enabled: true}}\n'
               f'  - {{username: "x1", role: operator, password_hash: "{A2_HASH}", enabled: true}}\n')
        s = self.store(accounts_text(blk), "bad")
        self.assertEqual(s.role_of("kari-op"), roles.ROLE_OPERATOR)  # operatorを管理者に上書きできない
        self.assertEqual(s.role_of("guest"), roles.ROLE_VIEWER)
        self.assertEqual(s.role_of("x1"), roles.ROLE_VIEWER)
        self.assertGreaterEqual(len(s.problems), 4)

    def test_broken_file_disables_admin_accounts(self):
        s = self.store("admin_accounts: [unclosed\n  - : :", "broken")
        self.assertEqual(s.role_of(A2_NAME), roles.ROLE_VIEWER)
        self.assertFalse(s.verify_operator(A2_NAME, A2_PASSWORD))
        s = self.store("admin_accounts: not-a-list\n", "notlist")
        self.assertEqual(s.role_of(A2_NAME), roles.ROLE_VIEWER)

    def test_removing_entry_demotes_immediately(self):
        p = T.TMP / "sa_demote.yaml"
        p.write_text(accounts_text(admin_block()), encoding="utf-8")
        s = acc.AccountStore(reserved_names=("guest", "TL"), accounts_path=str(p),
                             permissions_path=str(T.TMP / "sa_perm_demote.json"))
        self.assertEqual(s.role_of(A2_NAME), roles.ROLE_ADMIN)
        p.write_text(accounts_text(""), encoding="utf-8")
        s.refresh()
        self.assertEqual(s.role_of(A2_NAME), roles.ROLE_VIEWER)  # 削除すれば管理者に昇格したままにならない

    def test_gate_counts_by_account_name(self):
        g = dc.SingleControllerGate(timeout_sec=60, enforce=True)
        self.assertTrue(g.try_acquire("10.0.0.1", "TL"))
        self.assertTrue(g.try_acquire("10.0.0.2", A2_NAME))   # 別アカウントは同時に入れる(TLと同じ扱い)
        self.assertFalse(g.try_acquire("10.0.0.3", A2_NAME))  # 同じ名前の別端末は入れない
        self.assertFalse(g.try_acquire("10.0.0.3", "TL"))


class HttpTest(T.Base):
    admin_blk = admin_block()

    def make_store(self, enabled=True, perms=None):
        f = T.TMP / f"sa_http_{self.id()}.yaml"
        f.write_text(accounts_text(self.admin_blk) + f"operator_permissions: {json.dumps(perms or [])}\n", encoding="utf-8")
        self.perm_file = T.TMP / f"sa_http_perm_{self.id()}.json"
        if self.perm_file.exists():
            self.perm_file.unlink()
        return acc.AccountStore(accounts_path=str(f), permissions_path=str(self.perm_file))

    def test_login_whoami_and_tl_unaffected(self):
        self.start()
        ck = self.cookie(A2_NAME, A2_PASSWORD)
        self.assertEqual(self.call("GET", "/api/whoami", ck=ck)[1]["role"], "admin")
        self.assertEqual(self.login(A2_NAME, "wrong")[0], 401)
        self.assertEqual(self.call("GET", "/api/whoami", ck=self.cookie("TL", "tl-pass"))[1]["role"], "admin")
        self.assertEqual(self.login("TL", "tl-pass")[0], 200)
        self.assertEqual(self.login("kari-op", T.OP_PASSWORD)[0], 200)
        self.assertEqual(self.login("guest", "")[0], 200)

    def test_same_api_results_as_tl(self):
        self.start()
        tl = self.cookie("TL", "tl-pass")
        a2 = self.cookie(A2_NAME, A2_PASSWORD)
        calls = (("POST", "/api/teleop", {"forward": 0.0, "turn": 0.0}), ("POST", "/api/totally_new_api", {}),
                 ("POST", "/api/voice_levels", {"speech_volume": 2}),
                 ("POST", "/api/voice_master", {"enabled": True}), ("GET", "/api/accounts", None),
                 ("POST", "/api/goal/cancel", {}))
        for method, path, body in calls:
            c_tl = self.call(method, path, body, tl)[0]
            c_a2 = self.call(method, path, body, a2)[0]
            self.assertEqual(c_a2, c_tl, path)
            self.assertNotEqual(c_a2, 403, path)

    def test_can_grant_permissions_and_listing_shows_role(self):
        self.start()
        a2 = self.cookie(A2_NAME, A2_PASSWORD)
        code, d = self.call("POST", "/api/accounts/permissions", {"operator_permissions": ["voice.levels"]}, a2)
        self.assertEqual((code, d["operator_permissions"]), (200, ["voice.levels"]))
        # 管理者専用の権限は、管理者が操作しても付与できない(TLと同じ規則)
        self.assertEqual(self.call("POST", "/api/accounts/permissions", {"operator_permissions": ["robot.speed"]}, a2)[0], 400)
        rows = self.call("GET", "/api/accounts", ck=a2)[1]["accounts"]
        row = [r for r in rows if r["username"] == A2_NAME][0]
        self.assertEqual((row["role"], row["enabled"]), ("admin", True))
        self.assertNotIn(A2_HASH, json.dumps(rows))

    def test_estop_engage_and_release(self):
        self.start()
        a2 = self.cookie(A2_NAME, A2_PASSWORD)
        self.assertEqual(self.call("POST", "/api/soft_estop", {"engaged": True}, a2)[0], 200)
        self.assertTrue(self.teleop.soft_estop_engaged)
        self.assertEqual(self.call("POST", "/api/soft_estop", {"engaged": False}, a2)[0], 200)
        self.assertFalse(self.teleop.soft_estop_engaged)

    def test_guest_still_read_only(self):
        self.start()
        ck = self.cookie("guest", "")
        code, d = self.call("POST", "/api/soft_estop", {"engaged": True}, ck)
        self.assertEqual((code, d["error"]), (403, "guest_read_only"))

    def test_lockout_is_per_account_and_not_shared_with_operators(self):
        self.start()
        for _ in range(5):
            self.assertEqual(self.login(A2_NAME, "bad")[0], 401)
        self.assertEqual(self.login(A2_NAME, A2_PASSWORD)[0], 429)  # 追加の管理者にも失敗回数の制限が掛かる
        self.assertEqual(self.login("TL", "tl-pass")[0], 200)       # TLは巻き込まれない
        self.assertEqual(self.login("kari-op", T.OP_PASSWORD)[0], 200)  # operatorも巻き込まれない

    def test_operator_failures_do_not_lock_the_added_admin(self):
        self.start()
        for _ in range(5):
            self.assertEqual(self.login("kari-op", "bad")[0], 401)
        self.assertEqual(self.login("kari-op", T.OP_PASSWORD)[0], 429)
        self.assertEqual(self.login(A2_NAME, A2_PASSWORD)[0], 200)  # TLと同じく、IP全体の制限に巻き込まれない
        self.assertEqual(self.login("TL", "tl-pass")[0], 200)


class PlaceholderHttpTest(T.Base):
    """予約枠(プレースホルダー・無効)のままのときは、誰も入れない。"""

    def make_store(self, enabled=True, perms=None):
        f = T.TMP / f"sa_ph_{self.id()}.yaml"
        f.write_text(accounts_text(admin_block(name="CHANGE_ME_ADMIN", h="", enabled="false")), encoding="utf-8")
        return acc.AccountStore(accounts_path=str(f), permissions_path=str(T.TMP / f"sa_ph_perm_{self.id()}.json"))

    def test_reservation_slot_cannot_login(self):
        self.start()
        for name, pw in (("CHANGE_ME_ADMIN", ""), ("CHANGE_ME_ADMIN", "CHANGE_ME_ADMIN"), ("CHANGE_ME_ADMIN", A2_PASSWORD)):
            self.assertEqual(self.login(name, pw)[0], 401)
        self.assertEqual(self.login("TL", "tl-pass")[0], 200)


class AddScriptTest(unittest.TestCase):
    """scripts/add_admin_account.py(対話式)。getpass/inputを差し替え、一時ファイルにだけ書く。"""

    def run_script(self, path, name, passwords, extra_inputs=()):
        import contextlib
        import getpass
        import importlib.util
        import io
        from unittest import mock

        spec = importlib.util.spec_from_file_location("add_admin_t", str(PKG.parents[2] / "scripts" / "add_admin_account.py"))
        m = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(m)
        out, err = io.StringIO(), io.StringIO()
        with mock.patch("builtins.input", side_effect=[name, *extra_inputs]), \
                mock.patch.object(getpass, "getpass", side_effect=list(passwords)), \
                contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            rc = m.main(["--file", str(path)])
        return rc, out.getvalue(), err.getvalue()

    def test_adds_admin_that_can_login_and_prints_no_secret(self):
        p = T.TMP / "sa_script_new.yaml"
        if p.exists():
            p.unlink()
        rc, out, err = self.run_script(p, A2_NAME, [A2_PASSWORD, A2_PASSWORD])
        self.assertEqual(rc, 0)
        self.assertNotIn(A2_PASSWORD, out + err)
        self.assertNotIn("scrypt$", out + err)  # ハッシュも画面に出さない
        raw = p.read_text(encoding="utf-8")
        self.assertNotIn(A2_PASSWORD, raw)
        s = acc.AccountStore(reserved_names=("guest", "TL"), accounts_path=str(p), permissions_path=str(T.TMP / "sa_script_perm.json"))
        self.assertTrue(s.verify_operator(A2_NAME, A2_PASSWORD))
        self.assertEqual(s.role_of(A2_NAME), roles.ROLE_ADMIN)
        self.assertEqual(s.problems, [])

    def test_keeps_existing_operator_and_makes_backup(self):
        p = T.TMP / "sa_script_exist.yaml"
        p.write_text(accounts_text(""), encoding="utf-8")
        rc, _, _ = self.run_script(p, A2_NAME, [A2_PASSWORD, A2_PASSWORD])
        self.assertEqual(rc, 0)
        self.assertTrue((T.TMP / "sa_script_exist.yaml.bak").is_file())
        s = acc.AccountStore(reserved_names=("guest", "TL"), accounts_path=str(p), permissions_path=str(T.TMP / "sa_script_perm2.json"))
        self.assertEqual(s.role_of("kari-op"), roles.ROLE_OPERATOR)
        self.assertTrue(s.verify_operator("kari-op", T.OP_PASSWORD))
        self.assertEqual(s.role_of(A2_NAME), roles.ROLE_ADMIN)

    def test_rejects_bad_input_and_writes_nothing(self):
        p = T.TMP / "sa_script_bad.yaml"
        if p.exists():
            p.unlink()
        for name, pws in (("CHANGE_ME_ADMIN", []), ("", []), ("guest", []), (A2_NAME, ["short", "short"]),
                          (A2_NAME, [A2_PASSWORD, A2_PASSWORD + "x"])):
            rc, out, err = self.run_script(p, name, pws)
            self.assertNotEqual(rc, 0, name)
            self.assertEqual(out, "")
        self.assertFalse(p.exists())
        # operatorと同じ名前は不可
        p.write_text(accounts_text(""), encoding="utf-8")
        self.assertNotEqual(self.run_script(p, "kari-op", [])[0], 0)


if __name__ == "__main__":
    unittest.main(verbosity=1)
