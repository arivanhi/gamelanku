import io
import json
import os
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
import zipfile
from http.server import ThreadingHTTPServer

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from camera_manager import (
    CameraManager,
    DEFAULT_CAMERA_SETTINGS,
    _unpack_mmap_plane_to_rgb,
    apply_software_adjustments,
    compute_crop_rect,
    generate_test_pattern_rgb,
)


class TestCameraAndTeachAPI(unittest.TestCase):
    def test_mmap_plane_unpack_closes_cleanly_without_buffer_error(self):
        # Verify C1 fix: page-unaligned offset + mmap.close() raises ZERO BufferError
        w, h = 64, 48
        stride = w * 3
        offset = 128  # intentionally non-page-aligned!
        payload = np.full((h, w, 3), [10, 120, 230], dtype=np.uint8)
        with tempfile.TemporaryFile() as tf:
            tf.write(b"\x00" * offset + payload.tobytes())
            tf.flush()
            rgb = _unpack_mmap_plane_to_rgb(tf.fileno(), offset, h * stride, w, h, stride, "BGR888")
        self.assertEqual(rgb.shape, (h, w, 3))
        self.assertEqual(tuple(rgb[0, 0]), (10, 120, 230))
        # Ensure it's an owned copy, not tied to mmap
        rgb[0, 0, 0] = 99
        self.assertEqual(int(rgb[0, 0, 0]), 99)

    def test_image_adjustments_wb_contrast_brightness_gamma_and_zoom(self):
        base = generate_test_pattern_rgb(320, 240, 0)
        self.assertEqual(base.shape, (240, 320, 3))

        # Gamma > 1 brightens midtones, Gamma < 1 darkens midtones
        mid = np.full((64, 64, 3), 128, dtype=np.uint8)
        g_bright = apply_software_adjustments(mid, {**DEFAULT_CAMERA_SETTINGS, "gamma": 2.0})
        g_dark = apply_software_adjustments(mid, {**DEFAULT_CAMERA_SETTINGS, "gamma": 0.5})
        self.assertGreater(int(g_bright.mean()), 170)
        self.assertLess(int(g_dark.mean()), 80)

        # hw_applied prevents double gamma!
        g_skip = apply_software_adjustments(mid, {**DEFAULT_CAMERA_SETTINGS, "gamma": 2.0}, hw_applied={"gamma"})
        self.assertEqual(int(g_skip.mean()), 128)

        # Custom White Balance increases R channel relative to B
        wb = apply_software_adjustments(
            mid,
            {**DEFAULT_CAMERA_SETTINGS, "wb_mode": "custom", "wb_red": 3.0, "wb_blue": 0.9},
        )
        self.assertGreater(int(wb[:, :, 0].mean()), int(wb[:, :, 2].mean()) + 60)

        # Contrast & Brightness
        hi_c = apply_software_adjustments(
            np.array([[[100, 100, 100], [160, 160, 160]]], dtype=np.uint8),
            {**DEFAULT_CAMERA_SETTINGS, "contrast": 2.0, "brightness": 0.0},
        )
        self.assertLess(int(hi_c[0, 0, 0]), 80)
        self.assertGreater(int(hi_c[0, 1, 0]), 185)

        # Zoom crop rect bounds
        x, y, cw, ch = compute_crop_rect(3280, 2464, zoom=2.0, pan_x=1.0, pan_y=-1.0)
        self.assertEqual(cw, 1640)
        self.assertEqual(ch, 1232)
        self.assertEqual(x, 1640)
        self.assertEqual(y, 0)

    def test_camera_and_teach_http_endpoints_end_to_end(self):
        import server as kiosk_server

        with tempfile.TemporaryDirectory() as td:
            old_cam = kiosk_server._camera_mgr
            old_teach_env = os.environ.get("GAMELANKU_TEACH_CONFIG")
            teach_path = os.path.join(td, "teach.json")
            os.environ["GAMELANKU_TEACH_CONFIG"] = teach_path
            # Patch module constant directly since teach_store read env at import time
            import gamelanku_control.teach_store as ts_mod
            old_ts_path = ts_mod.DEFAULT_TEACH_PATH
            ts_mod.DEFAULT_TEACH_PATH = teach_path

            cam_mgr = CameraManager(
                config_path=os.path.join(td, "camera.json"),
                capture_dir=os.path.join(td, "captures"),
            )
            cam_mgr.update_settings({"source": "test_pattern", "resolution": "640x480"})
            kiosk_server._camera_mgr = cam_mgr

            httpd = ThreadingHTTPServer(("127.0.0.1", 0), kiosk_server.KioskHandler)
            port = httpd.server_address[1]
            t = threading.Thread(target=httpd.serve_forever, daemon=True)
            t.start()
            try:
                def get(p):
                    with urllib.request.urlopen(f"http://127.0.0.1:{port}{p}", timeout=5) as r:
                        return r.status, dict(r.headers), r.read()

                def post(p, obj):
                    req = urllib.request.Request(
                        f"http://127.0.0.1:{port}{p}",
                        data=json.dumps(obj).encode("utf-8"),
                        headers={"Content-Type": "application/json"},
                        method="POST",
                    )
                    with urllib.request.urlopen(req, timeout=5) as r:
                        return r.status, json.loads(r.read().decode("utf-8"))

                # 1. Camera settings, snapshot, capture, download JPG, download ZIP, path traversal block, delete
                code, res = post("/api/camera/settings", {"wb_mode": "cloudy", "contrast": 1.3, "brightness": 0.15, "zoom": 1.8, "gamma": 1.25})
                self.assertEqual(code, 200)
                self.assertEqual(res["status"]["settings"]["gamma"], 1.25)

                code, hdrs, snap = get("/api/camera/snapshot.jpg")
                self.assertEqual(code, 200)
                self.assertTrue(snap.startswith(b"\xff\xd8"))  # Valid JPEG header

                code, cap_res = post("/api/camera/capture", {"label": "uji_saron"})
                self.assertEqual(code, 200)
                fname = cap_res["photo"]["filename"]
                self.assertTrue(fname.endswith(".jpg"))

                code, hdrs, dl_bytes = get(f"/api/camera/photos/{fname}?download=1")
                self.assertEqual(code, 200)
                self.assertIn("attachment", hdrs.get("Content-Disposition", ""))
                self.assertTrue(dl_bytes.startswith(b"\xff\xd8"))

                code, hdrs, zip_bytes = get("/api/camera/photos/download_all.zip")
                self.assertEqual(code, 200)
                with zipfile.ZipFile(io.BytesIO(zip_bytes), "r") as zf:
                    self.assertIn(fname, zf.namelist())
                    self.assertIn("metadata.json", zf.namelist())

                # Path traversal must be rejected with 403
                with self.assertRaises(urllib.error.HTTPError) as ctx:
                    get("/api/camera/photos/..%2Fcamera.json")
                self.assertEqual(ctx.exception.code, 403)

                # Delete photo
                code, del_res = post("/api/camera/photos/delete", {"filename": fname})
                self.assertEqual(code, 200)
                self.assertTrue(del_res["ok"])

                # 2. Teaching CRUD + Export + Import API
                code, _, raw_progs = get("/api/teach/programs")
                self.assertEqual(code, 200)
                progs = json.loads(raw_progs)
                self.assertEqual(len(progs["programs"]), 1)

                code, cr = post("/api/teach/programs", {"action": "create", "name": "Uji Dobot"})
                self.assertEqual(code, 200)
                pid = cr["program"]["id"]

                code, sv = post("/api/teach/programs", {
                    "action": "save_points",
                    "program_id": pid,
                    "points": [
                        {"name": "B1 Hover", "joints_rad": {"left_shoulder_swing_joint": -0.3}, "speed": 35, "delay_ms": 300},
                        {"name": "B1 Pukul", "joints_rad": {"left_shoulder_swing_joint": -0.3, "left_elbow_pitch_joint": 0.2}, "speed": 60, "delay_ms": 150},
                    ],
                })
                self.assertEqual(code, 200)
                self.assertEqual(len(sv["program"]["points"]), 2)

                code, hdrs, exp_raw = get(f"/api/teach/export/{pid}")
                self.assertEqual(code, 200)
                self.assertIn("attachment", hdrs.get("Content-Disposition", ""))
                exp_json = json.loads(exp_raw)
                self.assertEqual(exp_json["format"], "gamelanku_teach_v1")

                code, imp_res = post("/api/teach/import", exp_json)
                self.assertEqual(code, 200)
                self.assertEqual(len(imp_res["program"]["points"]), 2)

                # Unknown export ID returns 404 (not 500)
                with self.assertRaises(urllib.error.HTTPError) as ctx_404:
                    get("/api/teach/export/nonexistent_prog_id")
                self.assertEqual(ctx_404.exception.code, 404)

                # CSRF cross-origin POST is rejected with 403
                bad_req = urllib.request.Request(
                    f"http://127.0.0.1:{port}/api/camera/settings",
                    data=json.dumps({"gamma": 1.1}).encode("utf-8"),
                    headers={"Content-Type": "application/json", "Origin": "http://evil.example.com"},
                    method="POST",
                )
                with self.assertRaises(urllib.error.HTTPError) as ctx_csrf:
                    urllib.request.urlopen(bad_req, timeout=5)
                self.assertEqual(ctx_csrf.exception.code, 403)
            finally:
                cam_mgr.shutdown()
                httpd.shutdown()
                httpd.server_close()
                kiosk_server._camera_mgr = old_cam
                ts_mod.DEFAULT_TEACH_PATH = old_ts_path
                if old_teach_env is None:
                    os.environ.pop("GAMELANKU_TEACH_CONFIG", None)
                else:
                    os.environ["GAMELANKU_TEACH_CONFIG"] = old_teach_env


if __name__ == "__main__":
    unittest.main()
