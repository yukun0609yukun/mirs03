"""iPad表示: 「iPad対話」モードと、端末(1台目・2台目…)ごとの表示指定(2026-12-01)のテスト。

ROS・ロボット・iPad・Jetsonには触れない(HTTPは127.0.0.1の空きポートの本物のハンドラ)。確認すること:
- 端末の名簿(display_devices.py): 来た順の番号、同じIDは同じ番号、不正IDは登録しない、上限(古いものから整理)、番号の再利用、再起動をまたぐ保持、名前の検証
- talk モード: URLの検証(http/httpsだけ。javascript: 不可)、未設定では選べない、保存されていても未設定なら使わない、CSPの frame-src
- 端末ごとの表示: /display/api/state?dev= の mode が端末ごとに変わる、全体に合わせる、全体のモード(survey_monitor 用)は変わらない
- 端末ごとのアンケート: 回答中の通知が端末のモードで判定され、ロボット停止(active)に効く
- API・権限: GET/POST /api/display/devices(閲覧は全員、変更は display.survey_mode)、/display 側は未ログインでは登録しない
実行: python -m unittest discover -s test -p "test_display_devices_20261201.py"
"""
import json
import os
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_ipad_display as T  # noqa: E402  (スタブの設置・共通の道具)
from test_ipad_display import Clock, jhttp, new_hub  # noqa: E402

from nokosahen_core import display_devices as dd  # noqa: E402
from nokosahen_core import talk_proxy as tp  # noqa: E402

dh, dc, dr, roles, eo, acc = T.dh, T.dc, T.dr, T.roles, T.eo, T.acc

_N = [0]
ID1 = "a" * 24
ID2 = "b" * 24
ID3 = "c" * 24
ID4 = "d" * 24
TALK = "http://192.168.0.108:8200/start"


class DevicesUnitTest(unittest.TestCase):
    def mk(self, start=1000.0, **kw):
        self.clock = Clock(start)
        return dd.DisplayDevices(kw.pop("path", None), dh.MODES, clock=self.clock, wall=self.clock, **kw)

    def test_numbers_in_arrival_order_and_same_id_keeps_number(self):
        d = self.mk()
        self.assertEqual(d.touch(ID1)["label"], "1台目")
        self.assertEqual(d.touch(ID2)["label"], "2台目")
        self.assertEqual(d.touch(ID1)["n"], 1)       # 再接続しても同じ番号
        self.assertEqual(d.touch(ID2)["n"], 2)
        self.assertEqual([x["n"] for x in d.snapshot()], [1, 2])

    def test_invalid_ids_are_not_registered(self):
        d = self.mk()
        for bad in (None, "", "short", "x" * 65, "a" * 16 + "!", "a" * 15 + " ", "日本語" * 8, 123, ["a" * 20], {"a": 1}, "a" * 16 + "\n"):
            self.assertIsNone(d.touch(bad), bad)
        self.assertEqual(d.snapshot(), [])
        self.assertIsNotNone(d.touch("a" * 16))      # 境界(16文字)は可
        self.assertIsNotNone(d.touch("Z_-" * 21 + "Z"))   # 64文字
        self.assertEqual(len(d.snapshot()), 2)

    def test_cap_evicts_the_oldest_seen(self):
        d = self.mk(max_devices=3)
        for i in (ID1, ID2, ID3):
            d.touch(i)
            self.clock.advance(10)
        d.touch(ID1)                  # 1台目を最近見たことにする -> いちばん古いのは2台目
        self.clock.advance(10)
        r = d.touch(ID4)
        self.assertEqual(len(d.snapshot()), 3)
        self.assertEqual(r["n"], 2)   # 外れた2台目の番号が空く
        self.assertIsNone(d.get(ID2))
        self.assertIsNotNone(d.get(ID1))

    def test_default_cap_is_eight(self):
        d = self.mk()
        for i in range(12):
            d.touch(f"{i:02d}" + "x" * 20)
            self.clock.advance(1)
        self.assertEqual(len(d.snapshot()), 8)
        self.assertLessEqual(max(x["n"] for x in d.snapshot()), 8)

    def test_deleted_number_is_reused_by_the_next_device(self):
        d = self.mk()
        d.touch(ID1)
        d.touch(ID2)
        self.assertTrue(d.delete(ID1)[0])
        self.assertEqual(d.touch(ID3)["n"], 1)
        self.assertFalse(d.delete(ID1)[0])
        self.assertFalse(d.delete("bad")[0])

    def test_stale_and_connected_flags(self):
        d = self.mk()
        d.touch(ID1)
        self.assertTrue(d.get(ID1)["connected"])
        self.clock.advance(60)
        self.assertEqual((d.get(ID1)["connected"], d.get(ID1)["stale"]), (False, False))
        self.clock.advance(300)
        self.assertTrue(d.get(ID1)["stale"])

    def test_get_does_not_register_or_refresh(self):
        d = self.mk()
        self.assertIsNone(d.get(ID1))
        d.touch(ID1)
        self.clock.advance(100)
        d.get(ID1)
        self.assertGreaterEqual(d.get(ID1)["last_seen_age_s"], 100)

    def test_name_validation(self):
        d = self.mk()
        d.touch(ID1)
        self.assertEqual(d.set_name(ID1, "  入口 "), (True, ""))
        self.assertEqual(d.get(ID1)["name"], "入口")
        self.assertEqual(d.set_name(ID1, ""), (True, ""))
        self.assertEqual(d.get(ID1)["name"], "")
        for bad in ("あ" * 21, "a\nb", "a\x00b", "a‮b", 5, None, ["x"]):
            self.assertFalse(d.set_name(ID1, bad)[0], bad)
        self.assertFalse(d.set_name(ID2, "x")[0])      # 名簿に無い端末

    def test_mode_validation(self):
        d = self.mk()
        d.touch(ID1)
        self.assertTrue(d.set_mode(ID1, "face")[0])
        self.assertEqual(d.get(ID1)["mode"], "face")
        self.assertTrue(d.set_mode(ID1, None)[0])
        self.assertIsNone(d.get(ID1)["mode"])
        self.assertFalse(d.set_mode(ID1, "kiosk")[0])
        self.assertFalse(d.set_mode(ID2, "face")[0])

    def test_persists_across_restart_numbers_names_and_modes(self):
        path = str(T.TMP / "devs_persist.json")
        if os.path.exists(path):
            os.unlink(path)
        d = self.mk(path=path)
        d.touch(ID1)
        d.touch(ID2)
        d.set_name(ID2, "出口")
        d.set_mode(ID2, "face")
        d2 = self.mk(start=2000.0, path=path)             # 再起動(1000秒後)
        self.assertEqual([(x["n"], x["name"], x["mode"]) for x in d2.snapshot()], [(1, "", None), (2, "出口", "face")])
        self.assertEqual(d2.touch(ID2)["n"], 2)          # 番号が入れ替わらない
        self.assertEqual(d2.touch(ID3)["n"], 3)
        self.assertFalse(d2.get(ID1)["connected"])        # 再起動直後は、来るまで接続中にならない

    def test_corrupt_or_hostile_file_is_ignored(self):
        path = T.TMP / "devs_bad.json"
        path.write_text("{not json", encoding="utf-8")
        self.assertEqual(self.mk(path=str(path)).snapshot(), [])
        path.write_text(json.dumps({"devices": [
            {"id": "bad id", "n": 1}, {"id": ID1, "n": 0}, {"id": ID2, "n": True}, {"id": ID3, "n": 5, "mode": "evil", "name": "x" * 99},
            {"id": ID3, "n": 5}, {"id": ID4, "n": 5}, "junk"]}), encoding="utf-8")
        snap = self.mk(path=str(path)).snapshot()
        self.assertEqual([(x["n"], x["mode"], x["name"]) for x in snap], [(5, None, "")])

    def test_unwritable_file_still_works_in_memory(self):
        d = self.mk(path=str(T.TMP / "devs_persist.json" / "sub" / "x.json"))   # ファイルの下にフォルダは作れない
        self.assertEqual(d.touch(ID1)["n"], 1)


class TalkModeHubTest(unittest.TestCase):
    def hub(self, url=TALK, name="talk_hub", **kw):
        _N[0] += 1
        h, clock, d = new_hub(f"{name}_{_N[0]}", talk_url_provider=lambda: url, **kw)
        return h, clock

    def test_mode_is_registered(self):
        self.assertIn("talk", dh.MODES)
        self.assertEqual(dh.MODE_LABELS["talk"], "iPad対話")
        self.assertEqual(dh.validate_mode_request({"mode": "talk"}), ("talk", ""))
        self.assertEqual(dh.normalize_mode('{"mode":"talk"}'), "talk")

    def test_cannot_select_talk_without_url(self):
        for url in ("", None, "   "):
            h, _ = self.hub(url, "talk_none")
            r = h.request_mode("talk", "api", defer=False)
            self.assertFalse(r["ok"], url)
            self.assertIn("未設定", r["message"])
            self.assertEqual(h.mode, "customer")
        h2, _, _ = new_hub("talk_noprovider")
        self.assertFalse(h2.request_mode("talk")["ok"])

    def test_only_http_and_https_urls(self):
        for bad in ("javascript:alert(1)", "data:text/html,x", "ftp://h/start", "file:///etc/passwd", "//h/start", "http://h/a b", "http://h/\nx", "x" * 600):
            h, _ = self.hub(bad, "talk_bad")
            self.assertEqual(h.talk_url(), "", bad)
            self.assertFalse(h.request_mode("talk", "api", defer=False)["ok"], bad)
        for good in ("http://127.0.0.1:8200/start", "https://x.ts.net/start"):
            h, _ = self.hub(good, "talk_good")
            self.assertEqual(h.talk_url(), good)

    def test_provider_error_is_unset(self):
        def boom():
            raise RuntimeError("x")
        h, _, _ = new_hub("talk_boom", talk_url_provider=boom)
        self.assertEqual(h.talk_url(), "")
        self.assertFalse(h.request_mode("talk")["ok"])

    def test_global_talk_mode_state_carries_url_and_returns_to_customer(self):
        h, _ = self.hub()
        self.assertTrue(h.request_mode("talk", "api", defer=False)["ok"])
        st = h.public_state()
        self.assertEqual((st["mode"], st["talk"]["url"]), ("talk", TALK))
        self.assertNotIn("customer", st)
        h.request_mode("customer", "api", defer=False)
        self.assertNotIn("talk", h.public_state())

    def test_saved_talk_mode_is_not_used_when_url_is_unset(self):
        h, _, d = new_hub("talk_saved", talk_url_provider=lambda: TALK)
        h.request_mode("talk", "api", defer=False)
        h2 = dh.DisplayHub(mode_file=str(d / "mode"), talk_url_provider=lambda: "")
        self.assertEqual(h2.mode, "customer")
        h3 = dh.DisplayHub(mode_file=str(d / "mode"), talk_url_provider=lambda: TALK)
        self.assertEqual(h3.mode, "talk")

    def test_talk_is_deferred_while_answering_like_other_modes(self):
        h, _ = self.hub()
        h.request_mode("survey", "api", defer=False)
        h.session_event("start")
        r = h.request_mode("talk", "ros", defer=True)
        self.assertTrue(r["deferred"])
        self.assertFalse(h.request_mode("talk", "api", defer=False)["ok"])

    def test_admin_state_reports_talk_configured(self):
        self.assertTrue(self.hub()[0].admin_state()["talk_configured"])
        self.assertFalse(self.hub("", "talk_adm")[0].admin_state()["talk_configured"])

    def test_frame_origin_and_csp(self):
        h, _ = self.hub("https://robot.tail1234.ts.net/start")
        self.assertEqual(h.talk_frame_origin(), "https://robot.tail1234.ts.net")
        csp = dr.csp_with_frame(h.talk_frame_origin())
        self.assertIn("frame-src about: https://robot.tail1234.ts.net;", csp)
        self.assertIn("frame-ancestors 'none'", csp)
        self.assertEqual(dr.csp_with_frame(""), dr._CSP)
        self.assertEqual(dr.csp_with_frame("http://a; script-src *"), dr._CSP)     # CSPを壊す文字は足さない
        self.assertEqual(self.hub("http://u:p@h:1/start")[0].talk_frame_origin(), "http://h:1")

    def test_talk_display_url_helper(self):
        self.assertEqual(tp.talk_display_url(tp.TalkProxy("http://127.0.0.1:8200", "")), "http://127.0.0.1:8200/start")
        self.assertEqual(tp.talk_display_url(tp.TalkProxy("http://127.0.0.1:8200", "https://x.ts.net/")), "https://x.ts.net/start")
        self.assertEqual(tp.talk_display_url(tp.TalkProxy("", "")), "")
        self.assertEqual(tp.talk_display_url(tp.TalkProxy("javascript:alert(1)", "")), "")
        self.assertEqual(tp.talk_display_url(tp.TalkProxy("http://u:p@h:8200", "")), "")


class DeviceModesHubTest(unittest.TestCase):
    def hub(self, name="dm_hub", url=TALK):
        _N[0] += 1      # テストごとに別の保存先(モードの保存ファイルを共有しない)
        h, clock, d = new_hub(f"{name}_{_N[0]}", talk_url_provider=lambda: url,
                              customer_provider=lambda: dh.build_customer_payload({"items": []}, {"mode": "POLICY_NO_SCAN"}, 0.0, None))
        return h, clock

    def test_each_device_follows_global_by_default(self):
        h, _ = self.hub()
        a, b = h.public_state(ID1), h.public_state(ID2)
        self.assertEqual((a["mode"], a["device"]["label"], b["device"]["label"]), ("customer", "1台目", "2台目"))
        self.assertEqual(a["global_mode"], "customer")
        h.request_mode("face", "api", defer=False)
        self.assertEqual((h.public_state(ID1)["mode"], h.public_state(ID2)["mode"]), ("face", "face"))

    def test_device_override_changes_only_that_device(self):
        h, _ = self.hub()
        h.public_state(ID1)
        h.public_state(ID2)
        code, body = h.device_command({"op": "set", "id": ID2, "mode": "talk"})
        self.assertEqual(code, 200, body)
        s1, s2 = h.public_state(ID1), h.public_state(ID2)
        self.assertEqual((s1["mode"], s2["mode"]), ("customer", "talk"))
        self.assertEqual(s2["talk"]["url"], TALK)
        self.assertEqual((s2["global_mode"], s2["device"]["mode"]), ("customer", "talk"))
        self.assertIn("customer", s1)
        self.assertNotIn("customer", s2)
        # 全体のモード(survey_monitor が読む、端末IDなしの状態)は変わらない
        g = h.public_state()
        self.assertEqual(g["mode"], "customer")
        self.assertNotIn("device", g)
        # 全体を変えても、指定した端末は動かない。「全体に合わせる」に戻すと従う
        h.request_mode("face", "api", defer=False)
        self.assertEqual((h.public_state(ID1)["mode"], h.public_state(ID2)["mode"]), ("face", "talk"))
        h.device_command({"op": "set", "id": ID2, "mode": None})
        self.assertEqual(h.public_state(ID2)["mode"], "face")

    def test_ocr_and_customer_payload_follow_the_effective_mode(self):
        h, _ = self.hub()
        h.public_state(ID1)
        h.device_command({"op": "set", "id": ID1, "mode": "ocrtest"})
        s = h.public_state(ID1)
        self.assertIn("ocr_mock", s)
        self.assertNotIn("ocr_mock", h.public_state())
        self.assertEqual(h.ocr_command({"action": "reset"})[0], 200)     # 接続中の端末がOCRテストを出していれば、数字を変えられる

    def test_ocr_command_refused_when_nobody_shows_ocrtest(self):
        h, _ = self.hub()
        h.public_state(ID1)
        self.assertEqual(h.ocr_command({"action": "reset"})[0], 409)

    def test_invalid_id_is_not_registered_and_gets_global_mode(self):
        h, _ = self.hub()
        h.request_mode("face", "api", defer=False)
        for bad in ("short", "x" * 100, "bad id bad id bad id!", "", 5):
            st = h.public_state(bad)
            self.assertEqual(st["mode"], "face")
            self.assertNotIn("device", st)
        self.assertEqual(h.devices.snapshot(), [])

    def test_no_device_id_never_registers(self):
        h, _ = self.hub()
        h.public_state()
        h.public_state(None)
        self.assertEqual(h.devices.snapshot(), [])

    def test_devices_state_lists_modes_and_flags(self):
        h, _ = self.hub()
        h.public_state(ID1)
        d = h.devices_state()
        self.assertEqual((d["max"], d["global_mode"], d["talk_configured"]), (8, "customer", True))
        self.assertEqual([m["mode"] for m in d["modes"]], list(dh.MODES))
        self.assertTrue(all(m["enabled"] for m in d["modes"]))
        row = d["devices"][0]
        self.assertEqual((row["label"], row["mode"], row["effective"], row["effective_label"]), ("1台目", None, "customer", "お客さん向け"))
        h2, _ = self.hub("dm_nourl", "")
        self.assertFalse(next(m for m in h2.devices_state()["modes"] if m["mode"] == "talk")["enabled"])

    def test_command_validation(self):
        h, _ = self.hub()
        h.public_state(ID1)
        bad = [None, [], {}, {"op": "x", "id": ID1}, {"op": "set", "id": "bad", "mode": "face"}, {"op": "set", "id": ID1},
               {"op": "set", "id": ID1, "mode": "kiosk"}, {"op": "set", "id": ID1, "mode": 5}, {"op": "set", "id": ID1, "mode": "face", "x": 1},
               {"op": "delete", "id": ID1, "mode": "face"}, {"op": "set", "id": ID1, "name": "x" * 21}, {"op": "set", "id": ID1, "name": "a\nb"},
               {"op": "set", "id": ID1, "name": 5}]
        for b in bad:
            self.assertEqual(h.device_command(b)[0], 400, b)
        self.assertEqual(h.device_command({"op": "set", "id": ID2, "mode": "face"})[0], 404)      # 名簿に無い
        self.assertEqual(h.device_command({"op": "delete", "id": ID2})[0], 404)
        self.assertEqual(h.devices.get(ID1)["mode"], None)

    def test_talk_cannot_be_chosen_per_device_without_url(self):
        h, _ = self.hub("dm_nourl2", "")
        h.public_state(ID1)
        code, body = h.device_command({"op": "set", "id": ID1, "mode": "talk"})
        self.assertEqual(code, 409)
        self.assertIn("未設定", body["message"])
        self.assertIsNone(h.devices.get(ID1)["mode"])

    def test_talk_override_falls_back_if_url_is_removed_later(self):
        url = {"v": TALK}
        h, _, _ = new_hub("dm_urlgone", talk_url_provider=lambda: url["v"])
        h.public_state(ID1)
        h.device_command({"op": "set", "id": ID1, "mode": "talk"})
        url["v"] = ""
        self.assertEqual(h.public_state(ID1)["mode"], "customer")     # 空の画面にならない

    def test_name_and_mode_together_and_delete(self):
        h, _ = self.hub()
        h.public_state(ID1)
        code, body = h.device_command({"op": "set", "id": ID1, "name": "入口", "mode": "face"})
        self.assertEqual(code, 200)
        self.assertEqual((body["devices"][0]["name"], body["devices"][0]["mode"]), ("入口", "face"))
        self.assertEqual(h.public_state(ID1)["device"]["name"], "入口")
        self.assertEqual(h.device_command({"op": "delete", "id": ID1})[0], 200)
        self.assertEqual(h.devices_state()["devices"], [])

    def test_per_device_survey_holds_the_robot_and_blocks_switching_away(self):
        h, clock = self.hub()
        h.public_state(ID1)
        h.public_state(ID2)
        h.device_command({"op": "set", "id": ID2, "mode": "survey"})
        # 全体は customer のまま。2台目だけアンケート。1台目の通知は受け付けない(全体で判定)、2台目の通知は受け付ける
        self.assertEqual(h.session_event("start", None, ID1)["code"], 409)
        self.assertEqual(h.session_event("start")["code"], 409)
        r = h.session_event("start", None, ID2)
        self.assertTrue(r["ok"] and r["active"])
        self.assertTrue(h.public_state()["active"])           # survey_monitor が見る値 -> ロボットが止まる
        # 回答中は、その端末をほかのモードへ切り替えられない(全体の手動切替と同じ)
        code, body = h.device_command({"op": "set", "id": ID2, "mode": "face"})
        self.assertEqual(code, 409)
        self.assertIn("回答中", body["message"])
        self.assertEqual(h.device_command({"op": "set", "id": ID2, "name": "出口"})[0], 200)      # 名前は変えられる
        self.assertEqual(h.session_event("end", None, ID2)["code"], 200)
        # 回答が終わったら切り替えられる
        clock.advance(dh.ABANDONED_SHOW_S + 1)
        self.assertEqual(h.device_command({"op": "set", "id": ID2, "mode": "face"})[0], 200)

    def test_per_device_survey_answers_saved_and_session_saved(self):
        h, _ = self.hub()
        h.public_state(ID1)
        h.device_command({"op": "set", "id": ID1, "mode": "survey"})
        h.session_event("start", None, ID1)
        code, body = h.submit_response(T.good_answer())
        self.assertEqual(code, 200)
        self.assertEqual(h.public_state()["session_state"], "saved")

    def test_global_survey_session_still_works_without_device(self):
        h, _ = self.hub()
        h.request_mode("survey", "api", defer=False)
        self.assertTrue(h.session_event("start")["active"])
        self.assertTrue(h.session_event("beat", None, "unregistered-id-00000")["active"])      # 登録のないIDは全体で判定


class DevicesHttpTest(T.HttpBase):
    def start2(self, perms=None, talk=TALK, **kw):
        self.start(perms=perms, **kw)
        # HttpBase.start のハンドラは talk_url_provider なしで作られるので、同じ hub に URL と名簿を後から足す
        self.hub._talk_url_provider = (lambda: talk)
        self.hub.devices = dd.DisplayDevices(str(T.TMP / ("devs_http_" + self.id().split(".")[-1] + ".json")), dh.MODES,
                                             clock=self.clock, wall=self.clock)

    def state(self, cookie, dev=None):
        q = f"?dev={dev}" if dev else ""
        return jhttp("GET", self.base + "/display/api/state" + q, cookie=cookie)

    def test_devices_are_numbered_per_login_session_request(self):
        self.start2()
        ck = self.dlogin()
        self.assertEqual(self.state(ck, ID1)[1]["device"]["label"], "1台目")
        self.assertEqual(self.state(ck, ID2)[1]["device"]["label"], "2台目")
        self.assertEqual(self.state(ck, ID1)[1]["device"]["label"], "1台目")
        # 同じ端末IDで別のログイン(Cookie)でも同じ番号
        self.assertEqual(self.state(self.dlogin(), ID2)[1]["device"]["n"], 2)

    def test_not_logged_in_cannot_register(self):
        self.start2()
        code, st, _ = jhttp("GET", self.base + "/display/api/state?dev=" + ID1)      # ループバック(survey_monitor)。Cookieなし
        self.assertEqual(code, 200)
        self.assertNotIn("device", st)
        self.assertEqual(self.hub.devices.snapshot(), [])
        # 偽のCookie
        self.assertEqual(self.state("nokosahen_display=forged", ID1)[1].get("device"), None)
        self.assertEqual(self.hub.devices.snapshot(), [])

    def test_invalid_dev_param_gets_global_mode_without_registering(self):
        self.start2()
        ck = self.dlogin()
        for bad in ("x", "a" * 70, "bad%20id%20bad%20id%20bad", "%3Cscript%3E" + "a" * 20, ""):
            code, st, _ = self.state(ck, bad)
            self.assertEqual(code, 200)
            self.assertNotIn("device", st, bad)
        self.assertEqual(self.hub.devices.snapshot(), [])

    def test_admin_list_and_set_mode_changes_only_that_ipad(self):
        self.start2()
        tl = self.login("TL", "tl-pass")
        ck = self.dlogin()
        self.state(ck, ID1)
        self.state(ck, ID2)
        code, lst, _ = jhttp("GET", self.base + "/api/display/devices", cookie=tl)
        self.assertEqual(code, 200)
        self.assertEqual([d["label"] for d in lst["devices"]], ["1台目", "2台目"])
        code, d, _ = jhttp("POST", self.base + "/api/display/devices", {"op": "set", "id": ID2, "mode": "talk", "name": "入口"}, cookie=tl)
        self.assertEqual(code, 200, d)
        s1, s2 = self.state(ck, ID1)[1], self.state(ck, ID2)[1]
        self.assertEqual((s1["mode"], s2["mode"]), ("customer", "talk"))
        self.assertEqual((s2["talk"]["url"], s2["device"]["name"]), (TALK, "入口"))
        # 全体を切り替えても2台目は変わらず、1台目は従う
        jhttp("POST", self.base + "/api/survey/mode", {"mode": "face"}, cookie=tl)
        self.assertEqual((self.state(ck, ID1)[1]["mode"], self.state(ck, ID2)[1]["mode"]), ("face", "talk"))
        # 全体を talk にもできる(管理画面のモード切替)
        code, d, _ = jhttp("POST", self.base + "/api/survey/mode", {"mode": "talk"}, cookie=tl)
        self.assertTrue(d["ok"], d)
        self.assertEqual(self.state(ck, ID1)[1]["talk"]["url"], TALK)

    def test_global_talk_refused_without_url_via_api(self):
        self.start2(talk="")
        tl = self.login("TL", "tl-pass")
        code, d, _ = jhttp("POST", self.base + "/api/survey/mode", {"mode": "talk"}, cookie=tl)
        self.assertFalse(d["ok"])
        self.assertIn("未設定", d["message"])
        self.assertFalse(jhttp("GET", self.base + "/api/survey/state", cookie=tl)[1]["state"]["talk_configured"])
        self.state(self.dlogin(), ID1)
        code, d, _ = jhttp("POST", self.base + "/api/display/devices", {"op": "set", "id": ID1, "mode": "talk"}, cookie=tl)
        self.assertEqual(code, 409)

    def test_permissions(self):
        self.start2()
        self.state(self.dlogin(), ID1)
        # 未ログイン
        self.assertEqual(jhttp("GET", self.base + "/api/display/devices")[0], 401)
        self.assertEqual(jhttp("POST", self.base + "/api/display/devices", {"op": "delete", "id": ID1})[0], 401)
        # guest: 閲覧は可、変更は不可
        g = self.login("guest", "")
        self.assertEqual(jhttp("GET", self.base + "/api/display/devices", cookie=g)[0], 200)
        self.assertEqual(jhttp("POST", self.base + "/api/display/devices", {"op": "set", "id": ID1, "mode": "face"}, cookie=g)[0], 403)
        # operator(権限なし): 変更は403
        op = self.login("kari-op", T.OP_PASSWORD)
        self.assertEqual(jhttp("GET", self.base + "/api/display/devices", cookie=op)[0], 200)
        self.assertEqual(jhttp("POST", self.base + "/api/display/devices", {"op": "set", "id": ID1, "mode": "face"}, cookie=op)[0], 403)
        self.assertIsNone(self.hub.devices.get(ID1)["mode"])

    def test_operator_with_survey_mode_permission_can_set(self):
        self.start2(perms=["display.survey_mode"])
        self.state(self.dlogin(), ID1)
        op = self.login("kari-op", T.OP_PASSWORD)
        code, d, _ = jhttp("POST", self.base + "/api/display/devices", {"op": "set", "id": ID1, "mode": "face"}, cookie=op)
        self.assertEqual(code, 200, d)
        self.assertEqual(self.hub.devices.get(ID1)["mode"], "face")

    def test_role_rule_uses_existing_display_permission(self):
        self.assertEqual(roles.API_RULES[("POST", "/api/display/devices")], "display.survey_mode")
        self.assertIn("display.survey_mode", roles.CAPABILITIES)

    def test_display_page_csp_allows_only_the_talk_origin(self):
        self.start2(talk="http://192.168.0.108:8200/start")
        code, body, h = T.http("GET", self.base + "/display", cookie=self.dlogin())
        self.assertEqual(code, 200)
        self.assertIn("frame-src about: http://192.168.0.108:8200;", h["Content-Security-Policy"])
        self.assertIn("frame-ancestors 'none'", h["Content-Security-Policy"])
        self.assertEqual(h["X-Frame-Options"], "DENY")
        # ログイン画面(未ログイン)には足さない
        code, body, h = T.http("GET", self.base + "/display")
        self.assertNotIn("192.168.0.108", h["Content-Security-Policy"])

    def test_display_page_csp_unchanged_without_talk_url(self):
        self.start2(talk="")
        code, body, h = T.http("GET", self.base + "/display", cookie=self.dlogin())
        self.assertEqual(h["Content-Security-Policy"], dr._CSP)

    def test_survey_session_with_device_over_http(self):
        self.start2()
        tl = self.login("TL", "tl-pass")
        ck = self.dlogin()
        self.state(ck, ID1)
        jhttp("POST", self.base + "/api/display/devices", {"op": "set", "id": ID1, "mode": "survey"}, cookie=tl)
        code, d, _ = jhttp("POST", self.base + "/display/api/survey/session", {"event": "start", "device": ID1}, cookie=ck)
        self.assertEqual((code, d["active"]), (200, True))
        self.assertTrue(self.state(ck)[1]["active"])
        code, d, _ = jhttp("POST", self.base + "/display/api/survey/session", {"event": "start", "device": ID2}, cookie=ck)
        self.assertEqual(code, 409)       # 登録のない端末は、全体(customer)で判定
        code, d, _ = jhttp("POST", self.base + "/display/api/survey/session", {"event": "start", "device": ID1, "x": 1}, cookie=ck)
        self.assertEqual(code, 400)

    def test_ipad_page_sends_device_id_and_embeds_talk(self):
        from nokosahen_core import display_page as dp
        html = dp.build_display_html().decode("utf-8")
        for needle in ('nk_dev_id', '"?dev=" + encodeURIComponent(devId)', 'id="v-talk"', 'allow", "microphone', 'm !== "talk"',
                       'device: devId', 'body[data-mode=talk] #v-talk{display:flex}'):
            self.assertIn(needle, html, needle)
        self.assertIn("/^https?:[/][/]/i.test(d.talk.url)", html)      # URLの形(http/https)を、画面側でも確かめてから iframe に入れる
        self.assertNotIn("window.location", html.split("function talkSync")[1].split("function talkLeave")[0])


if __name__ == "__main__":
    unittest.main()
