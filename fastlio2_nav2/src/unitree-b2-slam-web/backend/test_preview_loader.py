import asyncio
import threading
import json
import tempfile
from pathlib import Path
from fastapi.encoders import jsonable_encoder
from starlette.responses import JSONResponse
import unittest
from preview_loader import PreviewLoader


class PreviewLoaderTest(unittest.IsolatedAsyncioTestCase):
    async def test_cancellation_keeps_slot_and_event_loop_responsive(self):
        entered, release = threading.Event(), threading.Event()
        active = 0
        peak = 0
        calls = []
        def load(name, max_points):
            nonlocal active, peak
            active += 1
            peak = max(peak, active)
            calls.append((name, max_points))
            entered.set()
            release.wait(3)
            active -= 1
            return name
        loader = PreviewLoader(load)
        first = asyncio.create_task(loader.load("first", 42))
        try:
            for _ in range(100):
                if entered.is_set(): break
                await asyncio.sleep(.005)
            self.assertTrue(entered.is_set())
            first.cancel()
            with self.assertRaises(asyncio.CancelledError): await first
            second = asyncio.create_task(loader.load("second", 9))
            # Timed async work still runs while the parser is blocked in a thread.
            await asyncio.wait_for(asyncio.sleep(.03), .5)
            self.assertEqual(calls, [("first", 42)])
            release.set()
            self.assertEqual(await asyncio.wait_for(second, 1), "second")
            self.assertEqual(peak, 1)
            self.assertEqual(calls, [("first", 42), ("second", 9)])
        finally:
            release.set()
            await asyncio.gather(*loader._tasks, return_exceptions=True)

    async def test_canceled_queued_request_never_starts_parser(self):
        entered, release = threading.Event(), threading.Event()
        calls = []
        def load(name, max_points):
            calls.append(name)
            entered.set()
            release.wait(3)
            return name
        loader = PreviewLoader(load)
        first = asyncio.create_task(loader.load("first"))
        try:
            for _ in range(100):
                if entered.is_set(): break
                await asyncio.sleep(.005)
            self.assertTrue(entered.is_set())
            queued = asyncio.create_task(loader.load("queued"))
            await asyncio.sleep(.01)
            queued.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await queued
            release.set()
            self.assertEqual(await asyncio.wait_for(first, 1), "first")
            await asyncio.gather(*loader._tasks, return_exceptions=True)
            self.assertEqual(calls, ["first"])
        finally:
            release.set()
            await asyncio.gather(*loader._tasks, return_exceptions=True)

    async def test_actual_pcd_response_matches_original_json_encoding(self):
        from frontend_visualization import load_pcd_file
        with tempfile.TemporaryDirectory() as tmp:
            pcd = Path(tmp) / "small.pcd"
            pcd.write_text("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n1 2 3\n4 5 6\n7 8 9\n")
            for max_points in (0, 2):
                with self.subTest(max_points=max_points):
                    payload = load_pcd_file(str(pcd), max_points=max_points)
                    expected = JSONResponse(jsonable_encoder(payload))
                    loader = PreviewLoader(lambda name, max_points: load_pcd_file(name, max_points), transform=JSONResponse)
                    actual = await loader.load(str(pcd), max_points)
                    self.assertEqual(json.loads(actual.body), json.loads(expected.body))
                    self.assertEqual(actual.status_code, 200)
                    self.assertEqual(actual.media_type, "application/json")
                    self.assertEqual(actual.headers["content-type"], expected.headers["content-type"])
                    self.assertEqual(actual.headers["content-length"], expected.headers["content-length"])

    async def test_failure_releases_slot_and_preserves_exception(self):
        def load(name, max_points):
            if name == "missing": raise FileNotFoundError("missing PCD")
            return {"name": name, "max_points": max_points}
        loader = PreviewLoader(load)
        with self.assertRaisesRegex(FileNotFoundError, "missing PCD"):
            await loader.load("missing")
        self.assertEqual(await loader.load("ok", 7), {"name": "ok", "max_points": 7})


if __name__ == "__main__": unittest.main()
