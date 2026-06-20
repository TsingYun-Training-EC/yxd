#!/usr/bin/env python3
"""
RTT Recorder — records MCU RTT output forwarded by OpenOCD via Telnet.

Single-file, zero third-party dependencies, asyncio-based.
Connects to OpenOCD's RTT Telnet port, timestamps every line,
preserves ANSI colours on the console and strips them in log files.

Usage:
    python rtt_recorder.py
    python rtt_recorder.py --port 8888
    python rtt_recorder.py --filter "ERROR" --filter "WARN"
"""

from __future__ import annotations

import argparse
import asyncio
import os
import re
import signal
import sys
from datetime import datetime
from typing import List, Optional

# ── constants ──────────────────────────────────────────────────────────────

_ANSI_RE = re.compile(r'\x1b\[[\d;]*[a-zA-Z]')   # ANSI escape sequences
_IAC = b'\xff'                                     # Telnet IAC byte

_WHITE = '\033[37m'       # white foreground
_GREEN = '\033[32m'
_YELLOW = '\033[33m'
_CYAN = '\033[36m'
_RED = '\033[31m'
_RESET = '\033[0m'


# ── helpers ────────────────────────────────────────────────────────────────

def strip_ansi(text: str) -> str:
    """Remove ANSI escape sequences from *text*."""
    return _ANSI_RE.sub('', text)


def ts(dt: Optional[datetime] = None) -> str:
    """Return a formatted timestamp ``[HH:MM:SS]``."""
    if dt is None:
        dt = datetime.now()
    return f'[{dt.strftime("%H:%M:%S")}]'


def build_header(
    start: datetime,
    end: datetime,
    line_count: int,
    tag: Optional[str],
    filters: List[str],
) -> str:
    """Build the metadata header prepended to every log file."""
    lines: List[str] = [
        f"Start Time: {start.strftime('%Y-%m-%d %H:%M:%S')}",
        f"End Time:   {end.strftime('%Y-%m-%d %H:%M:%S')}",
        f"Lines:      {line_count}",
    ]
    if tag:
        lines.append(f"Tag:        {tag}")
    if filters:
        lines.append(f"Filter:     {' | '.join(filters)}")
    lines.append("─" * 60)
    lines.append("")  # blank line before content
    return '\n'.join(lines)


def eprint(*args, **kwargs) -> None:
    """Print to stderr (status messages, never mix with data on stdout)."""
    print(*args, file=sys.stderr, **kwargs)


# ── Telnet IAC stripping ───────────────────────────────────────────────────

def _iac_len(data: bytes, i: int) -> int:
    """Return the length of a Telnet IAC sequence starting at *i*, or 0."""
    n = len(data)
    if i + 1 >= n or data[i] != 0xFF:
        return 0
    cmd = data[i + 1]
    if cmd == 0xFF:           # escaped literal 0xFF
        return 2
    if cmd in (0xFB, 0xFC, 0xFD, 0xFE):   # WILL / WONT / DO / DONT (3 bytes)
        return 3
    if cmd == 0xFA:           # SB subnegotiation — find IAC SE
        se = data.find(b'\xFF\xF0', i + 2)
        return (se - i + 2) if se != -1 else (n - i)
    # NOP (0xF1), DM (0xF2), BRK (0xF3), IP/AO/AYT/EC/EL/GA (0xF4-0xF9) etc.
    return 2


def strip_iac(data: bytes) -> bytes:
    """Remove all Telnet IAC negotiation sequences from *data*."""
    if _IAC not in data:
        return data
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        seq = _iac_len(data, i)
        if seq:
            i += seq
        else:
            out.append(data[i])
            i += 1
    return bytes(out)


class TelnetReader:
    """Async line-reader that strips Telnet IAC bytes on the fly."""

    def __init__(self, reader: asyncio.StreamReader) -> None:
        self._reader = reader
        self._buf = b''

    async def readline(self) -> bytes:
        while b'\n' not in self._buf:
            chunk = await self._reader.read(1024)
            if not chunk:                       # EOF
                rest = self._buf
                self._buf = b''
                return rest
            self._buf += chunk
            if _IAC in self._buf:
                self._buf = strip_iac(self._buf)
        idx = self._buf.index(b'\n')
        line = self._buf[: idx + 1]
        self._buf = self._buf[idx + 1:]
        return line


# ── session (one connect-disconnect cycle) ─────────────────────────────────

class Session:
    """A single recording session — from TCP connect to disconnect."""

    def __init__(
        self,
        port: int,
        filters: List[str],
        log_dir: str,
    ) -> None:
        self.port = port
        self.filters = filters
        self.log_dir = log_dir

        self.tag: Optional[str] = None
        self.start: Optional[datetime] = None
        self.end: Optional[datetime] = None
        self.total = 0          # all lines received
        self.matched = 0        # lines that passed the filter

        self._patterns = [re.compile(f) for f in filters] if filters else None

    # ── filtering ──────────────────────────────────────────────────────

    def _check(self, plain: str) -> bool:
        """Return True when the (stripped) line matches any filter (OR)."""
        if not self._patterns:
            return True
        return any(p.search(plain) for p in self._patterns)

    _TAG_RE = re.compile(r'#LOG\[([^\]]+)\]')

    def _maybe_extract_tag(self, plain: str) -> None:
        """Record the first ``#LOG[TAG]`` seen — it renames the file."""
        m = self._TAG_RE.search(plain)
        if m and self.tag is None:
            self.tag = m.group(1)

    # ── file paths ─────────────────────────────────────────────────────

    def _filename(self, suffix: str = '') -> str:
        """Build the log file name (tag prefix only when one was found)."""
        assert self.start is not None  # set before _flush is called
        ts_str = self.start.strftime('%Y-%m-%d_%H-%M-%S')
        tag = f'{self.tag}_' if self.tag else ''
        return f'{tag}rtt_{ts_str}{suffix}'

    def _path(self, suffix: str = '') -> str:
        return os.path.join(self.log_dir, self._filename(suffix))

    # ── record loop ────────────────────────────────────────────────────

    async def record(self, reader: asyncio.StreamReader) -> None:
        self.start = datetime.now()
        self.end = None
        self.tag = None
        self.total = 0
        self.matched = 0

        tr = TelnetReader(reader)
        matched_lines: List[str] = []
        all_lines: List[str] = []

        eprint(f'{_GREEN}[REC] Recording ...{_RESET}')

        try:
            while True:
                raw = await tr.readline()
                if not raw:
                    break
                self.total += 1
                line = raw.decode('utf-8', errors='replace')
                plain = strip_ansi(line).rstrip('\r\n')

                self._maybe_extract_tag(plain)
                ok = self._check(plain)

                stamp = ts()
                if ok:
                    self.matched += 1
                    # Console: white timestamp + original coloured line
                    print(f'{_WHITE}{stamp}{_RESET} {line.rstrip()}', flush=True)

                # File: stripped ANSI, timestamped
                fl = f'{stamp} {plain}'
                if ok:
                    matched_lines.append(fl)
                all_lines.append(fl)
        finally:
            self.end = datetime.now()
            self._flush(matched_lines, all_lines)

    # ── write files ────────────────────────────────────────────────────

    def _flush(
        self,
        matched: List[str],
        raw: List[str],
    ) -> None:
        assert self.start is not None and self.end is not None
        os.makedirs(self.log_dir, exist_ok=True)
        log_path = self._path('.log')
        unfiltered_path = self._path('.unfiltered.log')
        eprint(f'{_GREEN}[REC] Recording → {log_path}{_RESET}')

        # filtered (or full, when no filter given) log
        header = build_header(self.start, self.end, self.matched,
                              self.tag, self.filters)
        with open(log_path, 'w', encoding='utf-8') as f:
            f.write(header + '\n')
            for l in matched:
                f.write(l + '\n')

        eprint(f'{_YELLOW}[REC] Done — {self.total} lines received, '
               f'{self.matched} logged → {log_path}{_RESET}')

        # unfiltered log — only when a filter was active
        if self._patterns:
            uheader = build_header(self.start, self.end, self.total,
                                   self.tag, self.filters)
            with open(unfiltered_path, 'w', encoding='utf-8') as f:
                f.write(uheader + '\n')
                for l in raw:
                    f.write(l + '\n')
            eprint(f'{_YELLOW}[REC] Unfiltered copy → {unfiltered_path}{_RESET}')


# ── recorder lifecycle ────────────────────────────────────────────────────

class Recorder:
    """Manages the outer loop: connect → record → reconnect forever."""

    def __init__(
        self,
        port: int,
        filters: List[str],
        log_dir: str = '.rtt_logs',
    ) -> None:
        self.port = port
        self.filters = filters
        self.log_dir = log_dir
        self._running = True

    def stop(self) -> None:
        self._running = False

    async def run(self) -> None:
        loop = asyncio.get_running_loop()
        try:
            loop.add_signal_handler(signal.SIGINT, self.stop)
            loop.add_signal_handler(signal.SIGTERM, self.stop)
        except NotImplementedError:
            pass  # Windows: KeyboardInterrupt via asyncio.run() suffices

        eprint(f'{_CYAN}[REC] Waiting for OpenOCD RTT on '
               f'127.0.0.1:{self.port} …{_RESET}')

        while self._running:
            try:
                reader, writer = await asyncio.wait_for(
                    asyncio.open_connection('127.0.0.1', self.port),
                    timeout=1.0,
                )
                eprint(f'{_GREEN}[REC] Connected{_RESET}')
                sess = Session(self.port, self.filters, self.log_dir)
                await sess.record(reader)
                writer.close()
                await writer.wait_closed()
                if self._running:
                    eprint(f'{_YELLOW}[REC] Disconnected — '
                           f'waiting for next connection …{_RESET}')
            except asyncio.TimeoutError:
                continue
            except (ConnectionRefusedError, OSError):
                if self._running:
                    await asyncio.sleep(0.5)
                continue
            except asyncio.CancelledError:
                self._running = False
                break
            except Exception as exc:
                if self._running:
                    eprint(f'{_RED}[REC] Error: {exc}{_RESET}')
                    await asyncio.sleep(1)
                continue


# ── CLI ───────────────────────────────────────────────────────────────────

def main() -> None:
    ap = argparse.ArgumentParser(
        description='RTT Recorder — record MCU RTT output from OpenOCD')
    ap.add_argument('--port', type=int, default=8888,
                    help='OpenOCD Telnet RTT port  (default: 8888)')
    ap.add_argument('--filter', action='append', dest='filters',
                    help='Regex filter — repeatable, OR logic  '
                         '(e.g. --filter "ERROR" --filter "DATA")')
    args = ap.parse_args()

    rec = Recorder(args.port, args.filters or [])
    try:
        asyncio.run(rec.run())
    except KeyboardInterrupt:
        rec.stop()


if __name__ == '__main__':
    main()
