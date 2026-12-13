"""A fake HP 7475A on a pseudo-terminal, for tests.

It answers ESC.B with the free space in a simulated 1 KB buffer that drains at a
fixed rate (as if the pen were drawing), ignores the other ESC . device-control
sequences, and records every HP-GL byte it receives. If the sender ever puts
more into the buffer than fits, `overflowed` is set -- on the real plotter that
is the point where output turns to garbage.

POSIX only (uses the pty module).

    with FakePlotter() as fp:
        run_something(port=fp.port)
    assert not fp.overflowed
    print(fp.received)
"""

from __future__ import annotations

import os
import pty
import select
import threading
import time
import tty

BUFFER_BYTES = 1024


class FakePlotter:
    def __init__(self, drain_bytes_per_s: float = 4000.0, answer_esc_b: bool = True):
        self.drain_rate = drain_bytes_per_s
        self.answer_esc_b = answer_esc_b
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.port = os.ttyname(self.slave)
        self.received = bytearray()
        self.esc_b_queries = 0
        self.overflowed = False
        self._used = 0.0
        self._last = time.monotonic()
        self._pending = b""
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    # -- context manager ---------------------------------------------------

    def __enter__(self) -> "FakePlotter":
        self._thread.start()
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=2)
        for fd in (self.master, self.slave):
            try:
                os.close(fd)
            except OSError:
                pass

    # -- emulation ----------------------------------------------------------

    @property
    def hpgl(self) -> str:
        return self.received.decode("ascii", "replace")

    def _drain(self) -> None:
        now = time.monotonic()
        self._used = max(0.0, self._used - (now - self._last) * self.drain_rate)
        self._last = now

    def _run(self) -> None:
        while not self._stop.is_set():
            ready, _, _ = select.select([self.master], [], [], 0.05)
            if not ready:
                continue
            try:
                data = os.read(self.master, 4096)
            except OSError:
                return
            if not data:
                return
            self._feed(data)

    def _feed(self, data: bytes) -> None:
        buf = self._pending + data
        while buf:
            if buf[0:1] == b"\x1b":
                if len(buf) < 3:
                    break                      # wait for the rest of the sequence
                seq, buf = buf[:3], buf[3:]
                if seq == b"\x1b.B":
                    self.esc_b_queries += 1
                    if self.answer_esc_b:
                        self._drain()
                        free = int(BUFFER_BYTES - self._used)
                        os.write(self.master, f"{free}\r".encode())
                continue
            i = buf.find(b"\x1b")
            chunk, buf = (buf, b"") if i < 0 else (buf[:i], buf[i:])
            self._drain()
            self._used += len(chunk)
            if self._used > BUFFER_BYTES:
                self.overflowed = True
            self.received += chunk
        self._pending = buf
