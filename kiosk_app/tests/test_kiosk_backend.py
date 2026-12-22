import os
import sys
import unittest

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from device_discovery import parse_alsa_list, parse_proc_asound_cards
from urdf_parser import parse_urdf_metadata


class TestKioskBackend(unittest.TestCase):
    def test_parse_real_urdf_metadata(self):
        import server as kiosk_server
        desc_dir = kiosk_server._find_description_dir()
        self.assertIsNotNone(desc_dir)
        urdf = os.path.join(desc_dir, "urdf", "gamelanku.urdf")
        meta = parse_urdf_metadata(urdf)
        rev_joints = [j for j in meta["urdf_joints"] if j["type"] == "revolute"]
        self.assertEqual(len(rev_joints), 8)
        stl_links = [lk for lk in meta["links"] if lk.get("stl_file")]
        self.assertEqual(len(stl_links), 11)
        for lk in stl_links:
            self.assertTrue(lk["stl_file"].endswith(".stl"))
            self.assertAlmostEqual(lk["stl_scale"], 0.001)

    def test_parse_alsa_lists_and_usb_detection(self):
        arecord_out = """**** List of CAPTURE Hardware Devices ****
card 2: Q12 [Teyun Q12 Audio], device 0: USB Audio [USB Audio]
  Subdevices: 1/1
  Subdevice #0: subdevice #0
"""
        cards_txt = """ 0 [vc4hdmi0       ]: vc4-hdmi - vc4-hdmi-0
                      vc4-hdmi-0
 2 [Q12            ]: USB-Audio - Teyun Q12 Audio
                      Generic Teyun Q12 Audio at usb-xhci-hcd.0-1, full speed
"""
        cards = parse_proc_asound_cards(cards_txt)
        self.assertIn(2, cards)
        self.assertTrue(cards[2]["is_usb"])

        devs = parse_alsa_list(arecord_out, cards)
        self.assertEqual(len(devs), 1)
        self.assertEqual(devs[0]["device"], "plughw:2,0")
        self.assertTrue(devs[0]["is_usb"])
        self.assertIn("Teyun Q12", devs[0]["label"])

    def test_http_endpoints_degrade_gracefully_without_ros2(self):
        import json
        import threading
        import urllib.error
        import urllib.request
        from http.server import ThreadingHTTPServer
        import server as kiosk_server

        httpd = ThreadingHTTPServer(("127.0.0.1", 0), kiosk_server.KioskHandler)
        port = httpd.server_address[1]
        t = threading.Thread(target=httpd.serve_forever, daemon=True)
        t.start()
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/robot/meta", timeout=3) as r:
                meta = json.loads(r.read().decode("utf-8"))
                self.assertEqual(len(meta["joints"]), 8)
                self.assertEqual(len([j for j in meta["urdf_joints"] if j["type"] == "revolute"]), 8)

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/robot/state", timeout=3) as r:
                st = json.loads(r.read().decode("utf-8"))
                self.assertFalse(st["ros_node_alive"])
                self.assertEqual(st["mode"], "sim")

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/meshes/base_link.stl", timeout=3) as r:
                data = r.read()
                self.assertGreater(len(data), 1000)

            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/meshes/..%2Fserver.py", timeout=3)
            self.assertEqual(ctx.exception.code, 403)

            with self.assertRaises(urllib.error.HTTPError) as ctx2:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/meshes/%2e%2e%2fbase_link.stl", timeout=3)
            self.assertEqual(ctx2.exception.code, 403)
        finally:
            httpd.shutdown()
            httpd.server_close()


if __name__ == "__main__":
    unittest.main()
