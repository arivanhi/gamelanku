"""Lightweight ALSA capture level monitor (VU meter) for USB Sound Card."""

from __future__ import annotations

import array
import math
import re
import subprocess
import tempfile
import threading
from typing import Any

_SAFE_ALSA_DEV_RE = re.compile(r"^[a-zA-Z0-9][a-zA-Z0-9_:,.\-=]*$")


class AlsaLevelMonitor:
    """Reads short PCM chunks from `arecord` in a background thread to compute live RMS/peak."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[bytes] | None = None
        self._thread: threading.Thread | None = None
        self._stop_evt: threading.Event | None = None
        self._state: dict[str, Any] = {
            "active": False,
            "device": "",
            "rms_db": -96.0,
            "peak_pct": 0.0,
            "clipping": False,
            "error": "",
        }

    def start(self, device: str, sample_rate: int = 48000) -> dict[str, Any]:
        self.stop()
        dev = (device or "").strip()
        if not dev:
            with self._lock:
                self._state.update({"active": False, "error": "Perangkat input audio belum dipilih."})
                return dict(self._state)
        if not _SAFE_ALSA_DEV_RE.match(dev):
            with self._lock:
                self._state.update({"active": False, "device": "", "error": "Nama perangkat ALSA tidak valid."})
                return dict(self._state)

        rate = max(8000, min(192000, int(sample_rate)))
        stop_evt = threading.Event()
        err_file = tempfile.TemporaryFile()
        cmd = [
            "arecord",
            "-q",
            "-D",
            dev,
            "-f",
            "S16_LE",
            "-c",
            "1",
            "-r",
            str(rate),
            "-t",
            "raw",
        ]
        try:
            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=err_file,
                bufsize=0,
            )
        except OSError as exc:
            try:
                err_file.close()
            except OSError:
                pass
            with self._lock:
                self._state.update({"active": False, "device": dev, "error": f"arecord gagal: {exc}"})
                return dict(self._state)

        with self._lock:
            self._proc = proc
            self._stop_evt = stop_evt
            self._state = {
                "active": True,
                "device": dev,
                "rms_db": -96.0,
                "peak_pct": 0.0,
                "clipping": False,
                "error": "",
            }

        t = threading.Thread(
            target=self._reader_loop,
            args=(proc, rate, stop_evt, err_file),
            daemon=True,
        )
        with self._lock:
            self._thread = t
        t.start()
        return self.get_level()

    def _reader_loop(
        self,
        proc: subprocess.Popen[bytes],
        sample_rate: int,
        stop_evt: threading.Event,
        err_file: Any,
    ) -> None:
        # ~50 ms chunks (2400 samples * 2 bytes = 4800 bytes @ 48 kHz)
        chunk_bytes = max(512, int(sample_rate * 0.05) * 2)
        stdout = proc.stdout
        try:
            if stdout is None:
                return
            while not stop_evt.is_set():
                data = stdout.read(chunk_bytes)
                if not data:
                    err_txt = ""
                    try:
                        err_file.seek(0)
                        err_txt = err_file.read(512).decode("utf-8", errors="replace").strip()
                    except Exception:
                        pass
                    with self._lock:
                        if self._proc is proc:
                            self._state["active"] = False
                            self._state["rms_db"] = -96.0
                            self._state["peak_pct"] = 0.0
                            self._state["clipping"] = False
                            if not stop_evt.is_set():
                                self._state["error"] = err_txt or "Input audio terhenti / perangkat dicabut."
                    break

                # Ensure even byte count for signed 16-bit samples
                usable = len(data) - (len(data) % 2)
                if usable < 2:
                    continue
                samples = array.array("h")
                samples.frombytes(data[:usable])
                n = len(samples)
                sum_sq = 0.0
                peak = 0
                for s in samples:
                    a = -s if s < 0 else s
                    if a > peak:
                        peak = a
                    sum_sq += s * s
                rms = math.sqrt(sum_sq / n) / 32768.0
                rms_db = round(20.0 * math.log10(max(rms, 1e-5)), 1)
                peak_pct = round(min(100.0, (peak / 32767.0) * 100.0), 1)
                clipping = peak >= 32100  # >= 98% full scale

                with self._lock:
                    if self._proc is proc:
                        self._state["rms_db"] = rms_db
                        self._state["peak_pct"] = peak_pct
                        self._state["clipping"] = clipping
                        self._state["error"] = ""
        finally:
            if stdout is not None:
                try:
                    stdout.close()
                except Exception:
                    pass
            try:
                proc.terminate()
            except Exception:
                pass
            try:
                err_file.close()
            except Exception:
                pass

    def stop(self) -> dict[str, Any]:
        with self._lock:
            stop_evt = self._stop_evt
            proc = self._proc
            thread = self._thread
            self._stop_evt = None
            self._proc = None
            self._thread = None
        if stop_evt is not None:
            stop_evt.set()
        if proc is not None:
            try:
                proc.terminate()
                proc.wait(timeout=1.5)
            except Exception:
                try:
                    proc.kill()
                    proc.wait(timeout=1.0)
                except Exception:
                    pass
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        with self._lock:
            self._state.update({
                "active": False,
                "rms_db": -96.0,
                "peak_pct": 0.0,
                "clipping": False,
            })
            return dict(self._state)

    def get_level(self) -> dict[str, Any]:
        with self._lock:
            return dict(self._state)
