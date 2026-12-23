"""Hardware-free tests: a fake camera sits behind fcntl.ioctl.

Run:  python3 -m unittest discover -s tests
"""
import ctypes
import errno
import http.client
import json
import os
import struct
import sys
import tempfile
import threading
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tiny3_web as web                                     # noqa: E402

PAN, TILT, ZOOM = (web.ID_BY_KEY[k] for k in ("pan", "tilt", "zoom"))


class FakeCamera:
    """Emulates the ioctls, including the firmware quirks the app works around."""

    def __init__(self):
        self.values = {cid: 0 for cid in web.ID_BY_KEY.values()}
        self.moves, self.gone, self.latches, self.slow = [], False, True, 0
        self.status = bytearray(60)

    def settle(self, major, minor):
        self.status[0x18], self.status[0x1C] = major, minor

    def ioctl(self, fd, req, arg=0, mutate=True):
        if self.gone:
            raise OSError(errno.ENODEV, "No such device")
        if req == web.VIDIOC_QUERYCTRL:
            cid = struct.unpack_from("=I", arg)[0]
            struct.pack_into(web._QUERY_FMT, arg, 0, cid, 1, b"x", -468000, 468000, 1, 0, 0)
        elif req == web.VIDIOC_G_CTRL:
            cid = struct.unpack_from("=I", arg)[0]
            struct.pack_into("=Ii", arg, 0, cid, self.values[cid])
        elif req == web.VIDIOC_S_CTRL:
            cid, v = struct.unpack("=Ii", arg)
            self.values[cid] = v
        elif req == web.VIDIOC_S_EXT_CTRLS:
            _, n, _, _, _, ptr = struct.unpack(web._EXT_CTRLS_FMT, arg)
            raw = ctypes.string_at(ptr, 20 * n)
            got = {c: v for c, _, _, v in struct.iter_unpack(web._EXT_CTRL_FMT, raw)}
            self.moves.append(got)
            self.values.update(got)
        elif req == 0xC0107521:                             # UVCIOC_CTRL_QUERY
            size = arg.size
            if arg.query == 0x85:
                ctypes.memmove(arg.data, bytes([60, 0]), 2)
            elif arg.query == 0x81:
                ctypes.memmove(arg.data, bytes(self.status), size)
            elif arg.selector == 6 and self.latches:
                p = ctypes.string_at(arg.data, 4)
                if p[0] == 0x16 and self.slow:
                    self.status[0x18], self.status[0x1C] = 6, 0     # "switching"
                    threading.Timer(self.slow, self.settle, p[2:4]).start()
                elif p[0] == 0x16:
                    self.status[0x18], self.status[0x1C] = p[2], p[3]
                elif p[0] == 0x04:
                    self.status[0x04] = {0: 0, 1: 6, 2: 15}[p[2]]
        else:
            raise OSError(errno.ENOTTY, "unexpected ioctl")
        return 0


class Base(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.file = os.path.join(self.dir.name, "presets.json")
        self.hw = FakeCamera()
        for p in (mock.patch.object(web.fcntl, "ioctl", self.hw.ioctl),
                  mock.patch.object(web, "PRESETS_FILE", self.file),
                  mock.patch.object(web.Camera, "RETRY_SECONDS", 0)):
            p.start()
            self.addCleanup(p.stop)
        web.Handler.cam = web.Camera("/dev/null")
        self.addCleanup(web.Handler.cam.close)
        self.srv = web.ThreadingHTTPServer(("127.0.0.1", 0), web.Handler)
        threading.Thread(target=self.srv.serve_forever, args=(.02,), daemon=True).start()
        self.addCleanup(self.srv.server_close)
        self.addCleanup(self.srv.shutdown)

    def call(self, path, body=None, **headers):
        c = http.client.HTTPConnection("127.0.0.1", self.srv.server_address[1], timeout=20)
        raw = None if body is None else body if isinstance(body, bytes) else json.dumps(body)
        c.request("GET" if body is None else "POST", path, raw,
                  {k.replace("_", "-"): v for k, v in headers.items()})
        r = c.getresponse()
        data = r.read()
        c.close()
        return r.status, json.loads(data) if data[:1] == b"{" else data

    def track(self, on=True):
        self.hw.status[0x18], self.hw.status[0x1C] = (2, 1) if on else (0, 0)


class Moves(Base):
    def test_center_sends_both_axes_together_repeatedly(self):
        self.assertEqual(self.call("/api/center", {})[0], 200)
        self.assertGreaterEqual(len(self.hw.moves), 2)
        self.assertEqual({tuple(m.items()) for m in self.hw.moves}, {((PAN, 0), (TILT, 0))})

    def test_zero_axis_is_primed_once_per_hold(self):
        home, at = {PAN: 0, TILT: 0}, lambda p: {PAN: p, TILT: 0}
        for p in (3600, 7200):
            self.call("/api/move", {"pan": p, "tilt": 0})
        self.assertEqual(self.hw.moves, [home, home, at(3600), at(3600), at(7200)])

    def test_single_axis_keeps_the_other(self):
        self.hw.values[TILT] = 7200
        self.assertEqual(self.call("/api/set", {"key": "pan", "value": 3600})[1]["value"], 3600)
        self.assertEqual(self.hw.moves[-1], {PAN: 3600, TILT: 7200})

    def test_recall_moves_both_axes_together(self):
        self.hw.values.update({PAN: 36000, TILT: -7200, ZOOM: 5})
        self.call("/api/preset/save", {"slot": 1})
        self.hw.values.update({PAN: 0, TILT: 0, ZOOM: 0})
        r = self.call("/api/preset/go", {"slot": "1"})[1]
        self.assertEqual((r["errors"], self.hw.values[ZOOM]), ({}, 5))
        self.assertEqual(self.hw.moves, [{PAN: 36000, TILT: -7200}])

    def test_tracking_refuses_moves_and_saves(self):
        self.call("/api/preset/save", {"slot": 1})
        self.track()
        for path, body in (("/api/center", {}), ("/api/move", {"pan": 1}),
                           ("/api/set", {"key": "tilt", "value": 1}),
                           ("/api/preset/go", {"slot": 1}), ("/api/preset/save", {"slot": 1})):
            self.assertEqual(self.call(path, body)[0], 409, path)
        self.assertEqual(self.hw.moves, [])
        self.assertEqual(self.call("/api/set", {"key": "zoom", "value": 3})[0], 200)


class Connection(Base):
    def test_unplug_and_replug(self):
        self.assertTrue(self.call("/api/state")[1]["connected"])
        self.hw.gone = True
        code, s = self.call("/api/state")
        self.assertEqual((code, s["connected"], s["controls"]), (200, False, {}))
        self.assertEqual(self.call("/api/center", {})[0], 503)
        self.assertEqual(self.call("/api/preset/save", {"slot": 1})[0], 503)
        self.assertFalse(os.path.exists(self.file))
        self.hw.gone = False
        self.assertTrue(self.call("/api/state")[1]["connected"])

    def test_starts_without_a_camera(self):
        cam = web.Camera()
        with mock.patch.object(web, "locate_obsbot", return_value=(None, "nothing there")):
            self.assertFalse(cam.connected())
        self.assertEqual(cam.why_gone(), "nothing there")


class Vendor(Base):
    def test_latched_change(self):
        code, r = self.call("/api/xu", {"feature": "fov", "value": "narrow"})
        self.assertEqual((code, r["xu"]["fov"]), (200, "narrow"))

    def test_ignored_change_wakes_the_camera_and_retries(self):
        self.hw.latches = False
        hw = self.hw

        class Stream:
            def __init__(self, node): hw.latches = True
            def close(self): hw.closed = True
        with mock.patch.object(web, "IdleStream", Stream):
            code, r = self.call("/api/xu", {"feature": "fov", "value": "medium"})
        self.assertEqual((code, r["xu"]["fov"], hw.closed), (200, "medium", True))

    def test_slow_switch_off_is_not_an_error(self):
        self.track()
        self.hw.slow = 2
        code, r = self.call("/api/xu", {"feature": "ai", "value": "off"})
        self.assertEqual((code, r["xu"]["ai"]), (200, "off"))

    def test_refusal_is_reported(self):
        self.hw.latches = False
        busy = mock.Mock(side_effect=OSError(errno.EBUSY, "busy"))
        with mock.patch.object(web, "IdleStream", busy):
            code, r = self.call("/api/xu", {"feature": "ai", "value": "normal"})
        self.assertEqual(code, 409)
        self.assertIn("in view", r["error"])


class Origins(Base):
    def test_foreign_requests_refused(self):
        port = self.srv.server_address[1]
        for h in ({"Origin": "https://evil.example"}, {"Origin": "null"},
                  {"Origin": "http://localhost:1"},
                  {"Host": "evil.example", "Origin": "http://evil.example"}):
            self.assertEqual(self.call("/api/center", {}, **h)[0], 403, h)
        self.assertEqual(self.call("/api/state", None, Host="evil.example")[0], 403)
        self.assertEqual(self.hw.moves, [])
        for host in (f"localhost:{port}", f"127.0.0.1:{port}", f"192.168.1.9:{port}", f"[::1]:{port}"):
            self.assertEqual(self.call("/api/center", {}, Host=host, Origin="http://" + host)[0], 200, host)

    def test_curl_style_post_works(self):
        ct = {"Content_Type": "application/x-www-form-urlencoded"}
        self.assertEqual(self.call("/api/center", b"{}", **ct)[0], 200)


class Presets(Base):
    def write(self, text):
        with open(self.file, "w") as f:
            f.write(text)

    def test_damaged_file_is_kept_aside(self):
        for i, text in enumerate(('{"1": {"na', "[]")):
            self.write(text)
            self.assertEqual(self.call("/api/state")[0], 200)
            with mock.patch.object(web.time, "strftime", return_value=str(i)):
                self.assertEqual(self.call("/api/preset/save", {"slot": 2})[0], 200)
            with open(f"{self.file}.damaged-{i}") as f:
                self.assertEqual(f.read(), text)
            with open(self.file) as f:
                self.assertEqual(list(json.load(f)), ["2"])

    def test_bad_slots(self):
        for slot in ("junk", 0, None, "1/../x", 100):
            self.assertEqual(self.call("/api/preset/save", {"slot": slot})[0], 400, slot)

    def test_simultaneous_saves_all_survive(self):
        ts = [threading.Thread(target=self.call, args=("/api/preset/save", {"slot": i}))
              for i in range(1, 9)]
        [t.start() for t in ts]
        [t.join() for t in ts]
        self.assertEqual(len(web.load_presets()), 8)


class BadInput(Base):
    def test_rejected(self):
        for body in (b"{x", b"[1]", {"key": "zoom"}, {"key": "nope", "value": 1},
                     {"key": "zoom", "value": None}, {"key": "zoom", "value": True},
                     b'{"key":"zoom","value":NaN}', b'{"key":"zoom","value":Infinity}'):
            self.assertEqual(self.call("/api/set", body)[0], 400, body)


if __name__ == "__main__":
    unittest.main()
