"""展示デモ用「加工の途中経過」(build_stage_images / encode_stage_payload / GET /api/stages.json)の単体テスト(2026-12-01追加)。

認識の動作そのものは変えていないこと(二値化は preprocess_for_ocr と同じ画像、枠は segment_digits と同じ)も確かめる。
実行: python scripts/tablet_ocr_reader/tests/test_stage_images.py   (カメラ・Tesseract・Edge TPUは不要)
"""
import base64
import json
import os
import sys
import unittest
import urllib.error
import urllib.request

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import tablet_ocr_reader as t  # noqa: E402

import cv2  # type: ignore  # noqa: E402
import numpy as np  # noqa: E402


def make_frame():
    frame = np.full((360, 640, 3), 220, dtype=np.uint8)
    cv2.putText(frame, "23", (380, 220), cv2.FONT_HERSHEY_SIMPLEX, 3.5, (30, 30, 30), 12)
    return frame


ROI = t.Roi(x1=0.55, y1=0.25, x2=0.95, y2=0.75)


class BuildStageImagesTest(unittest.TestCase):
    def test_keys_and_order_match_constants(self):
        st = t.build_stage_images(cv2, make_frame(), ROI, 2.0)
        self.assertEqual(tuple(k for k, _ in st), t.STAGE_KEYS)

    def test_same_as_real_preprocess_and_segmentation(self):
        frame = make_frame()
        for scale in (1.0, 2.0, 3.0):
            st = dict(t.build_stage_images(cv2, frame, ROI, scale))
            crop = t.crop_roi(cv2, frame, ROI)
            self.assertTrue(np.array_equal(st["crop"], crop))
            real = t.preprocess_for_ocr(cv2, crop, scale)
            self.assertTrue(np.array_equal(st["binary"], real), scale)           # 認識に渡す画像と同じ
            self.assertEqual(st["enlarge"].shape, real.shape)
            self.assertEqual(st["gray"].shape, crop.shape[:2])
            self.assertEqual(st["digits"].shape[:2], real.shape)
            self.assertEqual(len(t.digit_boxes(cv2, real)), len(t.segment_digits(cv2, real)))
            for (x, y, w, h), seg in zip(t.digit_boxes(cv2, real), t.segment_digits(cv2, real)):
                self.assertEqual(seg.shape, (h, w))

    def test_frame_has_roi_box_and_source_untouched(self):
        frame = make_frame()
        before = frame.copy()
        st = dict(t.build_stage_images(cv2, frame, ROI, 2.0))
        self.assertTrue(np.array_equal(frame, before))                          # 元のフレームには描かない
        self.assertFalse(np.array_equal(st["frame"], before))
        self.assertEqual(st["frame"].shape, before.shape)

    def test_enhance_path_matches_preprocess(self):
        if t.cq is None:
            self.skipTest("ocr_camera_quality が無い")
        enh = t.cq.EnhanceSettings(auto_levels=True, clahe=2.0, unsharp_amount=0.5, interpolation="lanczos")
        self.assertTrue(enh.enabled)
        frame = make_frame()
        st = dict(t.build_stage_images(cv2, frame, ROI, 2.0, enh))
        real = t.preprocess_for_ocr(cv2, t.crop_roi(cv2, frame, ROI), 2.0, enh)
        self.assertTrue(np.array_equal(st["binary"], real))


class EncodePayloadTest(unittest.TestCase):
    def test_payload_is_json_with_jpegs_and_width_cap(self):
        imgs = t.build_stage_images(cv2, np.full((1080, 1920, 3), 200, dtype=np.uint8), ROI, 2.0)
        p = t.encode_stage_payload(cv2, imgs, "A", "Aランチ", 23, 2.0)
        json.dumps(p)
        self.assertEqual([s["key"] for s in p["stages"]], list(t.STAGE_KEYS))
        for s in p["stages"]:
            raw = base64.b64decode(s["jpeg"])
            self.assertEqual(raw[:3], b"\xff\xd8\xff")
            self.assertLessEqual(s["w"], t.STAGE_MAX_WIDTH)
            self.assertEqual(cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_UNCHANGED).shape[1], s["w"])
        self.assertEqual((p["slot"], p["label"], p["value"]), ("A", "Aランチ", 23))


class StagesEndpointTest(unittest.TestCase):
    def setUp(self):
        self.state = t.PreviewState()
        handler = t.make_preview_handler(self.state, None, "")
        self.srv = t.ThreadingHTTPServer(("127.0.0.1", 0), handler)
        self.port = self.srv.server_address[1]
        import threading
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.addCleanup(lambda: (self.srv.shutdown(), self.srv.server_close()))

    def get(self, path):
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{self.port}{path}", timeout=5) as r:
                return r.status, r.read()
        except urllib.error.HTTPError as e:
            try:
                return e.code, e.read()
            finally:
                e.close()

    def test_404_until_built_then_served_and_marks_viewed(self):
        self.assertEqual(self.get("/api/stages.json")[0], 404)
        self.assertLess(self.state.seconds_since_viewed(), 5)                    # 取りに来たら「閲覧中」
        imgs = t.build_stage_images(cv2, make_frame(), ROI, 2.0)
        self.state.update_stages(t.encode_stage_payload(cv2, imgs, "A", "A", 23, 2.0))
        code, body = self.get("/api/stages.json?x=1")
        self.assertEqual(code, 200)
        self.assertEqual(len(json.loads(body)["stages"]), 6)

    def test_stale_is_discarded_when_not_viewed(self):
        self.state.update_stages({"stages": []})
        self.state._stages_at -= 100
        self.state._last_viewed_at = 0.0
        self.assertEqual(self.get("/api/stages.json")[0], 404)                  # 放置された古い途中経過は出さない


if __name__ == "__main__":
    unittest.main()
