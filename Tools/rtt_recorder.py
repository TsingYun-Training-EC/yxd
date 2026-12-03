#!/usr/bin/env python3
"""
RTT Recorder — records MCU RTT output forwarded by OpenOCD via Telnet.

Single-file, zero third-party dependencies, asyncio-based.
Connects to OpenOCD's RTT Telnet port, timestamps every line,
preserves ANSI colours on the console and strips them in log files.

Console input is forwarded to the target as commands: OpenOCD's RTT telnet
server is bidirectional, so whatever is written to the socket lands in the
target's RTT down-channel of the same index.  The target firmware has to
read that down-channel — without a reader the bytes are simply dropped once
the down-buffer is full.

Usage:
    python rtt_recorder.py
    python rtt_recorder.py --port 8888
    python rtt_recorder.py --filter "ERROR" --filter "WARN"

Input:
    Type a line and press Enter; it is sent as ``line + \r\n`` and recorded
    in the log files as ``[HH:MM:SS] [TX] line``.  On a Windows console the
    recorder draws the input line itself, so incoming RTT output is printed
    above it and never truncates what you are typing.  No extra echo of the
    sent command is printed; the log file is the record of it.

PlotJuggler (``--plotjuggler`` / ``--pj``):
    Polls ``plot __info`` every 2 s.  The response,
    ``##PLOT_INFO_BEGIN{RTT}{name,...}PLOT_INFO_END##`` or
    ``{UART,115200}{name,...}``, names the transport and the channels; the
    frames are then read from OpenOCD's RTT plot port (8889) or from the USB
    virtual COM port that carries matching frames, and forwarded to
    PlotJuggler's UDP server (127.0.0.1:9870).  Each datagram is a flat
    object, ``{"<channel>": value, ...}`` plus a ``timestamp`` field.
    Frames whose size does not match the channel count are dropped.  The
    poll, the echo the target prints for it, the response and the plot data
    itself never reach the console or the logs — only rate-limited warnings
    do.  Frames arriving before the first response are dropped, since there
    are no channel names to label them yet.
"""

from __future__ import annotations

import argparse
import asyncio
import atexit
import json
import math
import os
import re
import signal
import socket
import struct
import sys
import threading
import time
from datetime import datetime
from typing import List, Optional, Tuple

# ── constants ──────────────────────────────────────────────────────────────

_ANSI_RE = re.compile(r'\x1b\[[\d;]*[a-zA-Z]')   # ANSI escape sequences
_IAC = b'\xff'                                     # Telnet IAC byte

_WHITE = '\033[37m'       # white foreground
_GREEN = '\033[32m'
_YELLOW = '\033[33m'
_CYAN = '\033[36m'
_RED = '\033[31m'
_RESET = '\033[0m'

# PlotJuggler forwarding (--plotjuggler)
_PLOT_INFO_CMD = 'plot __info'
_PLOT_INFO_BEGIN = '##PLOT_INFO_BEGIN{'
_PLOT_INFO_END = '}PLOT_INFO_END##'
_PLOT_FRAME_TAIL = b'\x00\x00\x80\x7f'
_PLOT_POLL_INTERVAL = 2.0       # seconds between __info polls
_PLOT_MAX_BUFFER = 64 * 1024    # resync when no frame delimiter shows up
_PJ_DEST = ('127.0.0.1', 9870)  # PlotJuggler UDP server
_WARN_INTERVAL = 5.0            # rate limit for plot warnings
_DEFAULT_PLOT_BAUD = 115200     # used when the target omits the rate
_PLOT_PROBE_SECONDS = 1.0       # per-port window while looking for data
_PLOT_RESCAN_INTERVAL = 2.0     # pause before scanning COM ports again
_SERIAL_READ_TIMEOUT_MS = 20    # ReadFile total timeout when idle
_SERIAL_BATCH_BYTES = 2048      # serial bytes accumulated per handoff
_SERIAL_BATCH_SECONDS = 0.004   # …or held this long before a handoff
_COM_PORT_RE = re.compile(r'\((COM\d+)\)')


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
    tx_count: int = 0,
) -> str:
    """Build the metadata header prepended to every log file."""
    lines: List[str] = [
        f"Start Time: {start.strftime('%Y-%m-%d %H:%M:%S')}",
        f"End Time:   {end.strftime('%Y-%m-%d %H:%M:%S')}",
        f"Lines:      {line_count}",
    ]
    if tx_count:
        lines.append(f"Tx:         {tx_count}")
    if tag:
        lines.append(f"Tag:        {tag}")
    if filters:
        lines.append(f"Filter:     {' | '.join(filters)}")
    lines.append("─" * 60)
    lines.append("")  # blank line before content
    return '\n'.join(lines)


def eprint(*args, **kwargs) -> None:
    """Print to stderr (status messages, never mix with data on stdout)."""
    if _console is not None:
        _console.write_line(' '.join(str(a) for a in args), sys.stderr)
        return
    print(_RESET + ' '.join(str(a) for a in args), file=sys.stderr,
          **kwargs)


# ── console with a self-drawn input line ───────────────────────────────────

# Windows console mode bits (see wincon.h)
_ENABLE_LINE_INPUT = 0x0002
_ENABLE_ECHO_INPUT = 0x0004
_STD_INPUT_HANDLE = -10


def _kernel32():
    """Return kernel32 with the prototypes used below (Windows only)."""
    import ctypes
    from ctypes import wintypes

    k32 = ctypes.WinDLL('kernel32', use_last_error=True)
    k32.GetStdHandle.argtypes = [wintypes.DWORD]
    k32.GetStdHandle.restype = wintypes.HANDLE
    k32.GetConsoleMode.argtypes = [wintypes.HANDLE,
                                   ctypes.POINTER(wintypes.DWORD)]
    k32.GetConsoleMode.restype = wintypes.BOOL
    k32.SetConsoleMode.argtypes = [wintypes.HANDLE, wintypes.DWORD]
    k32.SetConsoleMode.restype = wintypes.BOOL
    return k32


def enable_raw_input() -> Optional[int]:
    """Take the console input line over from the console host.

    Disables line buffering and echo so keystrokes arrive one at a time and
    nothing is echoed behind our back.  ENABLE_PROCESSED_INPUT is left as it
    is, so Ctrl-C still raises KeyboardInterrupt instead of arriving as a
    plain byte.

    Returns the previous console mode for :func:`restore_console_mode`, or
    None when stdin is not a real Windows console (pipe, /dev/null, POSIX).
    """
    if sys.platform != 'win32':
        return None

    import ctypes
    from ctypes import wintypes

    kernel32 = _kernel32()
    handle = kernel32.GetStdHandle(_STD_INPUT_HANDLE & 0xFFFFFFFF)
    mode = wintypes.DWORD()
    if not kernel32.GetConsoleMode(handle, ctypes.byref(mode)):
        return None
    new_mode = mode.value & ~(_ENABLE_LINE_INPUT | _ENABLE_ECHO_INPUT)
    if not kernel32.SetConsoleMode(handle, new_mode):
        return None
    return mode.value


def restore_console_mode(mode: int) -> None:
    """Undo :func:`enable_raw_input` (registered with atexit)."""
    if sys.platform != 'win32':
        return
    try:
        kernel32 = _kernel32()
        handle = kernel32.GetStdHandle(_STD_INPUT_HANDLE & 0xFFFFFFFF)
        kernel32.SetConsoleMode(handle, mode)
    except (AttributeError, OSError):
        pass


class Console:
    """Console output that never destroys a half-typed command.

    The input line (``>>> <pending>``) is drawn by us, so incoming RTT lines
    are printed above it and the prompt is redrawn afterwards.  When raw
    input is unavailable (pipes, POSIX) nothing is ever drawn and this
    degrades to plain line-at-a-time printing.

    Erasing covers exactly one screen line: a command long enough to wrap
    will leave artifacts behind (commands are expected to be short).
    """

    _PROMPT = '\033[36m>>> \033[0m'
    _PROMPT_WIDTH = 4          # visible width of '>>> '

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._pending = ''
        self._editing = False   # prompt + pending currently on screen

    # ── output ─────────────────────────────────────────────────────────

    def write_line(self, text: str, stream) -> None:
        """Print one complete line, redrawing the input line around it."""
        with self._lock:
            try:
                redraw = self._editing and stream.isatty()
            except (AttributeError, ValueError):
                redraw = False
            if redraw:
                stream.write('\r' + ' ' * (self._PROMPT_WIDTH +
                                           len(self._pending)) + '\r')
            stream.write(_RESET + text + '\n')
            if redraw:
                stream.write(self._PROMPT + self._pending)
            stream.flush()

    # ── line editing (only driven while raw input is active) ───────────

    @staticmethod
    def _echo_stream():
        """Return stdout when it is a console, else None (nothing to draw)."""
        try:
            return sys.stdout if sys.stdout.isatty() else None
        except (AttributeError, ValueError):
            return None

    def type_char(self, ch: str) -> None:
        """Append a typed character and echo it."""
        with self._lock:
            out = self._echo_stream()
            if not self._editing:
                self._editing = True
                if out is not None:
                    out.write(self._PROMPT)
            self._pending += ch
            if out is not None:
                out.write(ch)
                out.flush()

    def backspace(self) -> None:
        """Drop the last typed character."""
        with self._lock:
            if not self._pending:
                return
            self._pending = self._pending[:-1]
            out = self._echo_stream()
            if out is not None:
                out.write('\b \b')
                out.flush()

    def cancel_line(self) -> None:
        """Abandon whatever is typed (console Ctrl-C was pressed)."""
        with self._lock:
            self._pending = ''
            out = self._echo_stream()
            if self._editing and out is not None:
                out.write('^C\n')
                out.flush()
            self._editing = False

    def take_line(self) -> str:
        """Finish the current input line and return what was typed."""
        with self._lock:
            line = self._pending
            self._pending = ''
            out = self._echo_stream()
            if self._editing and out is not None:
                out.write('\n')
                out.flush()
            self._editing = False
            return line


# Set by Recorder.run() so the output helpers below can reach the console.
_console: Optional[Console] = None


def out_line(text: str) -> None:
    """Write one data line without colliding with a typed-in command."""
    if _console is not None:
        _console.write_line(text, sys.stdout)
    else:
        print(_RESET + text, flush=True)


def _raise_interrupt() -> None:
    """Raise KeyboardInterrupt inside the event loop thread.

    Used for console Ctrl-C: asyncio's Handle._run re-raises it, so it
    unwinds run_until_complete, still runs every ``finally`` (log flush) and
    reaches main()'s KeyboardInterrupt handling — the same path a SIGINT
    would take.
    """
    raise KeyboardInterrupt


# ── Windows USB virtual COM ports ─────────────────────────────────────────

# SetupAPI class GUID for "Ports" devices and the properties read from them.
_PORT_CLASS_GUID = (0x4D36E978, 0xE325, 0x11CE,
                    (0xBF, 0xC1, 0x08, 0x00, 0x2B, 0xE1, 0x03, 0x18))
_DIGCF_PRESENT = 0x00000002
_SPDRP_HARDWAREID = 0x00000001
_SPDRP_FRIENDLYNAME = 0x0000000C

# kernel32 constants for serial I/O
_GENERIC_READ = 0x80000000
_GENERIC_WRITE = 0x40000000
_OPEN_EXISTING = 3
_MAXDWORD = 0xFFFFFFFF
_NOPARITY = 0
_ONESTOPBIT = 0
_DTR_CONTROL_ENABLE = 1
_RTS_CONTROL_ENABLE = 1


class _Win32SerialApi:
    """Lazily bound Win32 pieces used to find and read USB serial ports."""

    def __init__(self) -> None:
        import ctypes
        from ctypes import wintypes

        self.ctypes = ctypes
        self.wintypes = wintypes
        self.invalid_handle = ctypes.c_void_p(-1).value

        class GUID(ctypes.Structure):
            _fields_ = [('Data1', wintypes.DWORD), ('Data2', wintypes.WORD),
                        ('Data3', wintypes.WORD),
                        ('Data4', ctypes.c_ubyte * 8)]

        class SP_DEVINFO_DATA(ctypes.Structure):
            _fields_ = [('cbSize', wintypes.DWORD), ('ClassGuid', GUID),
                        ('DevInst', wintypes.DWORD),
                        ('Reserved', ctypes.c_void_p)]

        class DCB(ctypes.Structure):
            _fields_ = [
                ('DCBlength', wintypes.DWORD),
                ('BaudRate', wintypes.DWORD),
                ('fBinary', wintypes.DWORD, 1),
                ('fParity', wintypes.DWORD, 1),
                ('fOutxCtsFlow', wintypes.DWORD, 1),
                ('fOutxDsrFlow', wintypes.DWORD, 1),
                ('fDtrControl', wintypes.DWORD, 2),
                ('fDsrSensitivity', wintypes.DWORD, 1),
                ('fTXContinueOnXoff', wintypes.DWORD, 1),
                ('fOutX', wintypes.DWORD, 1),
                ('fInX', wintypes.DWORD, 1),
                ('fErrorChar', wintypes.DWORD, 1),
                ('fNull', wintypes.DWORD, 1),
                ('fRtsControl', wintypes.DWORD, 2),
                ('fAbortOnError', wintypes.DWORD, 1),
                ('fDummy2', wintypes.DWORD, 17),
                ('wReserved', wintypes.WORD),
                ('XonLim', wintypes.WORD),
                ('XoffLim', wintypes.WORD),
                ('ByteSize', wintypes.BYTE),
                ('Parity', wintypes.BYTE),
                ('StopBits', wintypes.BYTE),
                ('XonChar', ctypes.c_char),
                ('XoffChar', ctypes.c_char),
                ('ErrorChar', ctypes.c_char),
                ('EofChar', ctypes.c_char),
                ('EvtChar', ctypes.c_char),
                ('wReserved1', wintypes.WORD),
            ]

        class COMMTIMEOUTS(ctypes.Structure):
            _fields_ = [('ReadIntervalTimeout', wintypes.DWORD),
                        ('ReadTotalTimeoutMultiplier', wintypes.DWORD),
                        ('ReadTotalTimeoutConstant', wintypes.DWORD),
                        ('WriteTotalTimeoutMultiplier', wintypes.DWORD),
                        ('WriteTotalTimeoutConstant', wintypes.DWORD)]

        self.GUID = GUID
        self.SP_DEVINFO_DATA = SP_DEVINFO_DATA
        self.DCB = DCB
        self.COMMTIMEOUTS = COMMTIMEOUTS

        kernel32 = ctypes.WinDLL('kernel32', use_last_error=True)
        kernel32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD,
                                         wintypes.DWORD, wintypes.LPVOID,
                                         wintypes.DWORD, wintypes.DWORD,
                                         wintypes.HANDLE]
        kernel32.CreateFileW.restype = wintypes.HANDLE
        kernel32.GetCommState.argtypes = [wintypes.HANDLE,
                                          ctypes.POINTER(DCB)]
        kernel32.GetCommState.restype = wintypes.BOOL
        kernel32.SetCommState.argtypes = [wintypes.HANDLE,
                                          ctypes.POINTER(DCB)]
        kernel32.SetCommState.restype = wintypes.BOOL
        kernel32.SetCommTimeouts.argtypes = [wintypes.HANDLE,
                                             ctypes.POINTER(COMMTIMEOUTS)]
        kernel32.SetCommTimeouts.restype = wintypes.BOOL
        kernel32.ReadFile.argtypes = [wintypes.HANDLE, wintypes.LPVOID,
                                      wintypes.DWORD,
                                      ctypes.POINTER(wintypes.DWORD),
                                      wintypes.LPVOID]
        kernel32.ReadFile.restype = wintypes.BOOL
        kernel32.CloseHandle.argtypes = [wintypes.HANDLE]
        kernel32.CloseHandle.restype = wintypes.BOOL
        self.kernel32 = kernel32

        setupapi = ctypes.WinDLL('setupapi', use_last_error=True)
        setupapi.SetupDiGetClassDevsW.argtypes = [ctypes.POINTER(GUID),
                                                  wintypes.LPCWSTR,
                                                  wintypes.HANDLE,
                                                  wintypes.DWORD]
        setupapi.SetupDiGetClassDevsW.restype = wintypes.HANDLE
        setupapi.SetupDiEnumDeviceInfo.argtypes = [
            wintypes.HANDLE, wintypes.DWORD,
            ctypes.POINTER(SP_DEVINFO_DATA)]
        setupapi.SetupDiEnumDeviceInfo.restype = wintypes.BOOL
        setupapi.SetupDiGetDeviceRegistryPropertyW.argtypes = [
            wintypes.HANDLE, ctypes.POINTER(SP_DEVINFO_DATA),
            wintypes.DWORD, ctypes.POINTER(wintypes.DWORD),
            wintypes.LPVOID, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD)]
        setupapi.SetupDiGetDeviceRegistryPropertyW.restype = wintypes.BOOL
        setupapi.SetupDiDestroyDeviceInfoList.argtypes = [wintypes.HANDLE]
        setupapi.SetupDiDestroyDeviceInfoList.restype = wintypes.BOOL
        self.setupapi = setupapi


_win32_serial_api: Optional[_Win32SerialApi] = None


def _win32_serial() -> Optional[_Win32SerialApi]:
    """Return the cached Win32 serial bindings, or None off Windows."""
    global _win32_serial_api
    if sys.platform != 'win32':
        return None
    if _win32_serial_api is None:
        _win32_serial_api = _Win32SerialApi()
    return _win32_serial_api


def usb_serial_ports() -> List[str]:
    """Names (``COM5`` …) of the present USB virtual COM ports.

    Only devices whose hardware id starts with ``USB`` are returned, which
    keeps onboard UARTs and Bluetooth ports out of the candidate set.
    """
    api = _win32_serial()
    if api is None:
        return []
    ctypes = api.ctypes
    guid = api.GUID()
    guid.Data1, guid.Data2, guid.Data3 = _PORT_CLASS_GUID[:3]
    for index, byte in enumerate(_PORT_CLASS_GUID[3]):
        guid.Data4[index] = byte

    handle = api.setupapi.SetupDiGetClassDevsW(ctypes.byref(guid), None,
                                               None, _DIGCF_PRESENT)
    if not handle or handle == api.invalid_handle:
        return []
    buffer = ctypes.create_unicode_buffer(512)
    ports: List[str] = []
    try:
        index = 0
        while True:
            info = api.SP_DEVINFO_DATA()
            info.cbSize = ctypes.sizeof(api.SP_DEVINFO_DATA)
            if not api.setupapi.SetupDiEnumDeviceInfo(handle, index,
                                                      ctypes.byref(info)):
                break
            index += 1
            if not api.setupapi.SetupDiGetDeviceRegistryPropertyW(
                    handle, ctypes.byref(info), _SPDRP_HARDWAREID, None,
                    buffer, ctypes.sizeof(buffer), None):
                continue
            if not buffer.value.upper().startswith('USB'):
                continue
            if not api.setupapi.SetupDiGetDeviceRegistryPropertyW(
                    handle, ctypes.byref(info), _SPDRP_FRIENDLYNAME, None,
                    buffer, ctypes.sizeof(buffer), None):
                continue
            match = _COM_PORT_RE.search(buffer.value)
            if match:
                ports.append(match.group(1))
    finally:
        api.setupapi.SetupDiDestroyDeviceInfoList(handle)
    return ports


class SerialPort:
    """Minimal blocking serial port (Windows only, no third-party package)."""

    def __init__(self, name: str, baud: int) -> None:
        self.name = name
        self.baud = baud
        self._api = _win32_serial()
        self._handle: Optional[int] = None
        self._rbuf = (self._api.ctypes.create_string_buffer(16384)
                      if self._api is not None else None)

    def open(self) -> bool:
        """Open at *baud*, 8N1, with a bounded ReadFile timeout."""
        api = self._api
        if api is None:
            return False
        ctypes = api.ctypes
        handle = api.kernel32.CreateFileW(
            '\\\\.\\' + self.name,
            _GENERIC_READ | _GENERIC_WRITE, 0, None, _OPEN_EXISTING, 0, None)
        if not handle or handle == api.invalid_handle:
            return False

        dcb = api.DCB()
        dcb.DCBlength = ctypes.sizeof(api.DCB)
        if not api.kernel32.GetCommState(handle, ctypes.byref(dcb)):
            api.kernel32.CloseHandle(handle)
            return False
        dcb.BaudRate = self.baud
        dcb.ByteSize = 8
        dcb.Parity = _NOPARITY
        dcb.StopBits = _ONESTOPBIT
        dcb.fBinary = 1
        dcb.fParity = 0
        dcb.fOutxCtsFlow = 0
        dcb.fOutxDsrFlow = 0
        dcb.fDtrControl = _DTR_CONTROL_ENABLE
        dcb.fRtsControl = _RTS_CONTROL_ENABLE
        dcb.fOutX = 0
        dcb.fInX = 0
        timeouts = api.COMMTIMEOUTS(_MAXDWORD, 0, _SERIAL_READ_TIMEOUT_MS,
                                    0, 0)
        ok = (api.kernel32.SetCommState(handle, ctypes.byref(dcb))
              and api.kernel32.SetCommTimeouts(handle, ctypes.byref(timeouts)))
        if not ok:
            api.kernel32.CloseHandle(handle)
            return False
        self._handle = handle
        return True

    def read(self) -> Optional[bytes]:
        """Return the bytes read (possibly none); None means the port died."""
        api = self._api
        if self._handle is None or api is None:
            return None
        ctypes = api.ctypes
        count = api.wintypes.DWORD()
        if not api.kernel32.ReadFile(self._handle, self._rbuf,
                                     ctypes.sizeof(self._rbuf),
                                     ctypes.byref(count), None):
            return None
        return self._rbuf.raw[:count.value]

    def close(self) -> None:
        if self._handle is not None and self._api is not None:
            self._api.kernel32.CloseHandle(self._handle)
        self._handle = None


def parse_plot_info(plain: str) -> Optional[Tuple[str, int, List[str]]]:
    """Parse a ``plot __info`` response line.

    Current format::

        ##PLOT_INFO_BEGIN{UART,115200}{Gimbal/yaw,Gimbal/rate,}PLOT_INFO_END##

    The first brace names the transport (``RTT`` or ``UART,<baud>``), the
    second one the channel list (a trailing comma is tolerated).  Responses
    without the transport brace — the older ``{name,...}`` form — mean RTT.

    Returns ``(mode, baud, names)``, or None when the line is no response.
    """
    start = plain.find(_PLOT_INFO_BEGIN)
    if start < 0:
        return None
    start += len(_PLOT_INFO_BEGIN)
    end = plain.find(_PLOT_INFO_END, start)
    if end < 0:
        return None

    body = plain[start:end]          # the opening brace is in the marker
    mode, baud, names_text = 'rtt', 0, body
    close = body.find('}')
    if close >= 0:
        head, rest = body[:close].strip(), body[close + 1:]
        if rest.startswith('{'):
            names_text = rest[1:]
            if '}' in names_text:
                names_text = names_text[:names_text.find('}')]
            if head.upper().startswith('UART'):
                mode = 'uart'
                _, _, rate = head.partition(',')
                try:
                    baud = int(rate.strip())
                except ValueError:
                    baud = _DEFAULT_PLOT_BAUD
            elif head.upper() != 'RTT':
                return None
        elif rest.strip():
            return None                 # malformed: junk after the brace
        else:
            names_text = head           # older firmware, no transport field
    # No closing brace at all means the old form: names only (names_text=body).

    names = [name.strip() for name in names_text.split(',')]
    return mode, baud, [name for name in names if name]


class PlotForwarder:
    """Turn MCU plot frames into JSON datagrams for PlotJuggler.

    Channel names come from the target's ``plot __info`` response; a frame is
    forwarded only when it carries exactly one float per channel.  Nothing
    here writes to the console except rate-limited warnings — poll traffic,
    the response and the plot data itself are meant to stay invisible.
    """

    def __init__(self) -> None:
        self._names: List[str] = []
        self._sock: Optional[socket.socket] = None
        self._last_warn = 0.0
        self.mode = 'rtt'       # transport reported by the target
        self.baud = 0           # only meaningful for the UART transport
        self.info_ready = False

    def set_info(self, mode: str, baud: int, names: List[str]) -> None:
        """Adopt the transport and channel list reported by the target."""
        self.info_ready = True
        if (mode, baud, names) == (self.mode, self.baud, self._names):
            return
        self.mode, self.baud, self._names = mode, baud, names
        where = 'RTT' if mode == 'rtt' else f'UART @ {baud}'
        eprint(f'{_CYAN}[PLOT] {len(names)} channels over {where}{_RESET}')

    def feed_frame(self, frame: bytes) -> bool:
        """Validate one plot frame and forward it; True when it was accepted.

        The return value is what tells a candidate serial port apart from
        unrelated traffic: only the real plot port produces sized frames.
        """
        n = len(self._names)
        if n == 0:
            return False            # nothing to validate against yet
        if len(frame) != 4 * n:
            self.warn(f'dropped a {len(frame)} B frame, expected {4 * n} B '
                      f'for {n} channels')
            return False
        values = struct.unpack(f'<{n}f', frame)
        # Flat payload: PlotJuggler's JSON parser prefixes nested objects with
        # their parent key, so {'data': {...}} would show up as data/<name>.
        # JSON has no NaN/Infinity either: emit null so PlotJuggler skips
        # that sample instead of aborting the whole stream.
        sample = {name: value if math.isfinite(value) else None
                  for name, value in zip(self._names, values)}
        sample['timestamp'] = time.time()
        payload = json.dumps(sample)
        self._send(payload.encode('utf-8'))
        return True

    def warn(self, message: str) -> None:
        """Report a problem at most once per _WARN_INTERVAL seconds."""
        now = time.monotonic()
        if now - self._last_warn < _WARN_INTERVAL:
            return
        self._last_warn = now
        eprint(f'{_YELLOW}[PLOT] {message}{_RESET}')

    def close(self) -> None:
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def _send(self, payload: bytes) -> None:
        if self._sock is None:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            # Non-blocking: a blocking sendto would stall the whole event
            # loop (RTT log display included) once PlotJuggler falls behind
            # and the kernel send buffer fills.
            self._sock.setblocking(False)
        try:
            self._sock.sendto(payload, _PJ_DEST)
        except BlockingIOError:
            self.warn('PlotJuggler is not keeping up, dropping samples')
        except OSError as exc:
            # An earlier datagram sent to a closed port can wedge the socket
            # on Windows (ICMP port unreachable -> WSAECONNRESET): start over.
            self.close()
            self.warn(f'UDP send to {_PJ_DEST[0]}:{_PJ_DEST[1]} '
                      f'failed: {exc}')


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
        writer: asyncio.StreamWriter,
        plot: Optional[PlotForwarder] = None,
    ) -> None:
        self.port = port
        self.filters = filters
        self.log_dir = log_dir
        self._writer = writer     # the same socket carries the down-channel
        self._plot = plot

        self.tag: Optional[str] = None
        self.start: Optional[datetime] = None
        self.end: Optional[datetime] = None
        self.total = 0          # all lines received
        self.matched = 0        # lines that passed the filter
        self.tx_count = 0       # lines written to the target

        self._log_lines: List[str] = []
        self._all_lines: List[str] = []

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
        self.tx_count = 0

        tr = TelnetReader(reader)
        self._log_lines = []
        self._all_lines = []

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

                if self._plot is not None:
                    info = parse_plot_info(plain)
                    if info is not None:
                        # Answer to our own poll: stays out of the console
                        # and out of both log files.
                        self._plot.set_info(*info)
                        continue
                    if _PLOT_INFO_CMD in plain:
                        # The target echoes every command it receives, so
                        # the poll itself would show up every 2 seconds.
                        continue

                ok = self._check(plain)

                stamp = ts()
                if ok:
                    self.matched += 1
                    # Console: white timestamp + original coloured line
                    out_line(f'{_WHITE}{stamp}{_RESET} {line.rstrip()}')

                # File: stripped ANSI, timestamped
                fl = f'{stamp} {plain}'
                if ok:
                    self._log_lines.append(fl)
                self._all_lines.append(fl)
        finally:
            self.end = datetime.now()
            self._flush()

    # ── send to the target ─────────────────────────────────────────────

    async def send(self, text: str, *, log: bool = True) -> None:
        """Write one command line to the target's RTT down-channel.

        OpenOCD forwards everything written to this socket into the
        down-channel matching the up-channel it streams.  The line is
        terminated with CR LF and recorded in the logs only — it is
        deliberately never echoed to the console.  ``log=False`` keeps
        periodic traffic (the ``plot __info`` poll) out of the logs.
        """
        try:
            self._writer.write((text + '\r\n').encode('utf-8'))
            await self._writer.drain()
        except (OSError, RuntimeError) as exc:
            eprint(f'{_YELLOW}[TX] Send failed: {exc}{_RESET}')
            return
        if not log:
            return
        entry = f'{ts()} [TX] {text}'
        self._log_lines.append(entry)
        self._all_lines.append(entry)
        self.tx_count += 1

    # ── write files ────────────────────────────────────────────────────

    def _flush(self) -> None:
        assert self.start is not None and self.end is not None
        os.makedirs(self.log_dir, exist_ok=True)
        log_path = self._path('.log')
        unfiltered_path = self._path('.unfiltered.log')
        eprint(f'{_GREEN}[REC] Recording → {log_path}{_RESET}')

        # filtered (or full, when no filter given) log
        header = build_header(self.start, self.end, self.matched,
                              self.tag, self.filters, self.tx_count)
        with open(log_path, 'w', encoding='utf-8') as f:
            f.write(header + '\n')
            for l in self._log_lines:
                f.write(l + '\n')

        eprint(f'{_YELLOW}[REC] Done — {self.total} lines received, '
               f'{self.matched} logged → {log_path}{_RESET}')

        # unfiltered log — only when a filter was active
        if self._patterns:
            uheader = build_header(self.start, self.end, self.total,
                                   self.tag, self.filters, self.tx_count)
            with open(unfiltered_path, 'w', encoding='utf-8') as f:
                f.write(uheader + '\n')
                for l in self._all_lines:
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
        plot: Optional[PlotForwarder] = None,
        plot_port: int = 8889,
    ) -> None:
        self.port = port
        self.filters = filters
        self.log_dir = log_dir
        self.plot = plot
        self.plot_port = plot_port
        self._running = True
        self._active: Optional[Session] = None   # accepts console input
        self._plot_seen = False
        self._uart_port: Optional[str] = None    # last port that worked

    def stop(self) -> None:
        self._running = False

    async def _input_loop(self) -> None:
        """Forward console lines to whatever session is currently connected.

        On a Windows console the input line is taken over (raw mode), so
        incoming RTT output can never truncate a half-typed command; the
        console mode is restored at exit.  Otherwise — and whenever stdin is
        not a console (``nohup``, a pipe) — a blocking ``readline()`` thread
        is used instead, and it simply stops at EOF.
        """
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue = asyncio.Queue()
        console = _console

        mode = enable_raw_input() if console is not None else None
        if mode is not None:
            atexit.register(restore_console_mode, mode)
            threading.Thread(target=self._read_keys,
                             args=(console, queue, loop),
                             name='rtt-stdin', daemon=True).start()
        elif sys.stdin is not None:
            threading.Thread(target=self._read_lines, args=(queue, loop),
                             name='rtt-stdin', daemon=True).start()

        while True:
            line = await queue.get()
            text = line.strip('\r\n')
            if not text:
                continue                         # bare Enter sends nothing
            sess = self._active
            if sess is None:
                eprint(f'{_YELLOW}[TX] Not connected — '
                       f'dropped: {text}{_RESET}')
                continue
            await sess.send(text)

    @staticmethod
    def _read_keys(console: 'Console', queue: asyncio.Queue, loop) -> None:
        """Read single keystrokes from a raw-mode Windows console."""
        import msvcrt
        try:
            while True:
                ch = msvcrt.getwch()
                if ch in ('\x00', '\xe0'):          # arrow / function key
                    msvcrt.getwch()                  # drop the scan code
                elif ch == '\r':
                    loop.call_soon_threadsafe(queue.put_nowait,
                                              console.take_line())
                elif ch == '\x08':
                    console.backspace()
                elif ch == '\x03':
                    console.cancel_line()
                    loop.call_soon_threadsafe(_raise_interrupt)
                    return                           # Ctrl-C: shut down
                elif ch >= ' ' and ch != '\x7f':
                    console.type_char(ch)
        except (OSError, ValueError, RuntimeError):
            pass                                     # shutting down

    @staticmethod
    def _read_lines(queue: asyncio.Queue, loop) -> None:
        """Blocking line reader used when the console is not ours."""
        try:
            while True:
                line = sys.stdin.readline()
                if not line:                         # EOF
                    break
                loop.call_soon_threadsafe(queue.put_nowait, line)
        except (OSError, ValueError, RuntimeError):
            pass                                     # shutting down

    async def _plot_loop(self) -> None:
        """Read plot frames from whichever transport the target reports."""
        assert self.plot is not None
        while self._running:
            if not self.plot.info_ready:
                await asyncio.sleep(0.2)     # wait for the first __info
                continue
            try:
                if self.plot.mode == 'uart':
                    await self._uart_source()
                else:
                    await self._rtt_source()
            except asyncio.CancelledError:
                raise
            except Exception as exc:         # never take the recorder down
                self.plot.warn(f'plot source error: {exc}')
                await asyncio.sleep(1.0)

    async def _rtt_source(self) -> None:
        """Stream frames from OpenOCD's RTT plot port (TCP)."""
        assert self.plot is not None
        while self._running and self.plot.mode == 'rtt':
            try:
                reader, writer = await asyncio.wait_for(
                    asyncio.open_connection('127.0.0.1', self.plot_port),
                    timeout=1.0,
                )
            except (asyncio.TimeoutError, OSError):
                await asyncio.sleep(0.5)
                continue
            if not self._plot_seen:
                self._plot_seen = True
                eprint(f'{_GREEN}[PLOT] Plot channel connected on '
                       f'{self.plot_port}{_RESET}')
            try:
                await self._read_plot_stream(reader)
            except OSError as exc:
                self.plot.warn(f'plot stream error: {exc}')
            finally:
                writer.close()
            if self._running:
                await asyncio.sleep(0.5)

    async def _read_plot_stream(self, reader: asyncio.StreamReader) -> None:
        """Split the TCP stream on the VOFA frame delimiter."""
        buf = bytearray()
        while self._running and self.plot.mode == 'rtt':
            try:
                chunk = await asyncio.wait_for(reader.read(16384),
                                               timeout=1.0)
            except asyncio.TimeoutError:
                continue                     # re-check the transport
            if not chunk:
                return
            buf, _ = self._feed(buf, chunk)

    def _feed(self, buf: bytearray, chunk: bytes) -> Tuple[bytearray, int]:
        """Forward every complete frame in *chunk*; return the remainder.

        *buf* is a bytearray so that appending and consuming is done in
        place — at thousands of frames per second, rebuilding an immutable
        bytes object per step shows up as measurable copy cost.  The count
        of forwarded frames is what a serial probe uses to tell the plot
        port apart from unrelated traffic.
        """
        assert self.plot is not None
        forwarded = 0
        buf.extend(chunk)
        while True:
            idx = buf.find(_PLOT_FRAME_TAIL)
            if idx < 0:
                break
            if self.plot.feed_frame(bytes(buf[:idx])):
                forwarded += 1
            del buf[:idx + len(_PLOT_FRAME_TAIL)]
        if len(buf) > _PLOT_MAX_BUFFER:
            # A whole buffer without a delimiter: not the stream we expect
            # (wrong port / wrong plot profile). Start over.
            self.plot.warn(f'no frame delimiter in {len(buf)} B, '
                           f'resynchronising')
            buf.clear()
        return buf, forwarded

    # ── UART transport ─────────────────────────────────────────────────

    async def _uart_source(self) -> None:
        """Find the USB COM port carrying the plot frames and read it."""
        assert self.plot is not None
        if sys.platform != 'win32':
            self.plot.warn('UART plot source requires Windows')
            await asyncio.sleep(_PLOT_RESCAN_INTERVAL)
            return
        baud = self.plot.baud or _DEFAULT_PLOT_BAUD
        ports = usb_serial_ports()
        if not ports:
            self.plot.warn('no USB virtual COM port found, rescanning')
            await asyncio.sleep(_PLOT_RESCAN_INTERVAL)
            return
        # Try the previous winner first so a rescan is cheap.
        order = ([self._uart_port] if self._uart_port in ports else [])
        order += [name for name in ports if name != self._uart_port]
        for name in order:
            if not self._running or self.plot.mode != 'uart':
                return
            port = SerialPort(name, baud)
            if not port.open():
                continue
            verdict = await self._serial_stream(port, _PLOT_PROBE_SECONDS)
            if verdict != 'timeout':
                return              # it was the plot port and has now ended

        listed = ', '.join(ports)
        # self.plot.warn(f'no plot frames on USB serial port(s) {listed}, '
        #                f'rescanning')
        await asyncio.sleep(_PLOT_RESCAN_INTERVAL)

    async def _serial_stream(self, port: SerialPort,
                             probe_seconds: float) -> str:
        """Stream frames from *port*, probing it first and then keeping it.

        The first frame of the right size claims the port: it is reported
        once and remembered, and reading simply continues — the handle stays
        open, so there is no gap between probing and streaming.  Returns
        'timeout' when the probe window closed on a port that never produced
        a valid frame, 'ended' once a claimed port stops delivering.
        """
        assert self.plot is not None
        loop = asyncio.get_running_loop()
        queue: asyncio.Queue = asyncio.Queue()
        stop = threading.Event()
        thread = threading.Thread(target=self._serial_reader,
                                  args=(port, queue, loop, stop,
                                        self.plot.warn),
                                  name='rtt-serial', daemon=True)
        thread.start()
        deadline = time.monotonic() + probe_seconds
        claimed = False
        buf = bytearray()
        try:
            while self._running and self.plot.mode == 'uart':
                if claimed:
                    chunk = await queue.get()   # no wait_for: it would
                else:                           # build a Task per item
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        return 'timeout'
                    try:
                        chunk = await asyncio.wait_for(queue.get(),
                                                       remaining)
                    except asyncio.TimeoutError:
                        return 'timeout'
                if chunk is None:
                    return 'ended'
                buf, forwarded = self._feed(buf, chunk)
                if forwarded and not claimed:
                    claimed = True
                    self._uart_port = port.name
                    eprint(f'{_GREEN}[PLOT] Plot data on {port.name} @ '
                           f'{port.baud}{_RESET}')
            return 'ended'
        finally:
            stop.set()
            try:
                # Shielded: a cancellation in flight would otherwise abort the
                # join before the reader thread has let go of the port.
                await asyncio.shield(asyncio.to_thread(thread.join, 1.0))
            except asyncio.CancelledError:
                pass

    @staticmethod
    def _serial_reader(port: SerialPort, queue: asyncio.Queue, loop,
                       stop: threading.Event, warn) -> None:
        """Pump bytes from a serial port into the event loop, batched.

        ReadFile returns as soon as any bytes are available, so handing the
        loop every result would mean tens of thousands of wake-ups per
        second at high baud rates.  Bytes are accumulated here instead
        until _SERIAL_BATCH_BYTES or _SERIAL_BATCH_SECONDS elapse: the
        wake-up rate stays two orders of magnitude below the byte rate and
        the added latency stays in the low milliseconds.
        """
        pending = bytearray()
        last_flush = time.monotonic()

        def flush() -> None:
            nonlocal last_flush
            if pending:
                if queue.qsize() > 64:
                    # The event loop is not draining; dropping here bounds
                    # memory instead of queueing an unbounded backlog.
                    warn(f'plot pipeline stalled, dropped {len(pending)} B')
                    pending.clear()
                else:
                    loop.call_soon_threadsafe(queue.put_nowait,
                                              bytes(pending))
                    pending.clear()
            last_flush = time.monotonic()

        try:
            while not stop.is_set():
                chunk = port.read()
                if chunk is None:
                    flush()
                    loop.call_soon_threadsafe(queue.put_nowait, None)
                    return
                if chunk:
                    pending += chunk
                now = time.monotonic()
                if (len(pending) >= _SERIAL_BATCH_BYTES
                        or now - last_flush >= _SERIAL_BATCH_SECONDS):
                    flush()
        except (OSError, ValueError, RuntimeError):
            pass                             # shutting down
        finally:
            if pending:
                try:
                    loop.call_soon_threadsafe(queue.put_nowait,
                                              bytes(pending))
                except RuntimeError:
                    pass                     # event loop already closed
            # The reader owns the handle: closing it here keeps a CloseHandle
            # from racing a ReadFile that is still blocked.
            port.close()

    async def _plot_poll_loop(self) -> None:
        """Ask the target for its channel list every couple of seconds.

        A fresh session is polled immediately: until the first response
        arrives the frames carry no names and are dropped, so waiting a full
        period would throw away the first seconds of plot data.
        """
        last_session: Optional[Session] = None
        last_poll = 0.0
        while True:
            sess = self._active
            if sess is not last_session:
                last_session = sess
                last_poll = 0.0
            if (sess is not None
                    and time.monotonic() - last_poll >= _PLOT_POLL_INTERVAL):
                await sess.send(_PLOT_INFO_CMD, log=False)
                last_poll = time.monotonic()
            await asyncio.sleep(0.1)

    async def run(self) -> None:
        global _console
        _console = Console()
        loop = asyncio.get_running_loop()
        try:
            loop.add_signal_handler(signal.SIGINT, self.stop)
            loop.add_signal_handler(signal.SIGTERM, self.stop)
        except NotImplementedError:
            pass  # Windows: KeyboardInterrupt via asyncio.run() suffices

        eprint(f'{_CYAN}[REC] Waiting for OpenOCD RTT on '
               f'127.0.0.1:{self.port} …{_RESET}')
        eprint(f'{_CYAN}[REC] Type a line + Enter to send it to the '
               f'target.{_RESET}')

        background = [asyncio.ensure_future(self._input_loop())]
        if self.plot is not None:
            eprint(f'{_CYAN}[REC] Forwarding plot data to '
                   f'{_PJ_DEST[0]}:{_PJ_DEST[1]}{_RESET}')
            background.append(asyncio.ensure_future(self._plot_loop()))
            background.append(asyncio.ensure_future(self._plot_poll_loop()))
        try:
            while self._running:
                try:
                    reader, writer = await asyncio.wait_for(
                        asyncio.open_connection('127.0.0.1', self.port),
                        timeout=1.0,
                    )
                    eprint(f'{_GREEN}[REC] Connected{_RESET}')
                    sess = Session(self.port, self.filters, self.log_dir,
                                   writer, self.plot)
                    self._active = sess
                    try:
                        await sess.record(reader)
                    finally:
                        # close even when recording is cancelled, otherwise
                        # the socket transport leaks on Ctrl-C
                        self._active = None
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
                    raise
                except Exception as exc:
                    if self._running:
                        eprint(f'{_RED}[REC] Error: {exc}{_RESET}')
                        await asyncio.sleep(1)
                    continue
        finally:
            for task in background:
                task.cancel()
            await asyncio.gather(*background, return_exceptions=True)
            if self.plot is not None:
                self.plot.close()


# ── OpenOCD server ────────────────────────────────────────────────────────

class OpenOCDServer:
    """Manage an OpenOCD child process: start, monitor for errors, auto-restart.

    Behaviour
      - Launches ``openocd -f <cfg>`` as a child process.
      - Drains stdout/stderr asynchronously; error-prefixed lines are counted.
        When more than 10 such lines accumulate the process is killed and
        restarted (guards against a wedged / flaky debugger session).
      - When the child exits for any other reason it is also restarted.
      - Call ``.stop()`` to break the loop; the current child is killed.
    """

    def __init__(self, cfg_dir: str) -> None:
        self._cfg_path = os.path.join(cfg_dir, 'rtt_only.cfg')
        self._process: Optional[asyncio.subprocess.Process] = None
        self._running = True
        self._error_count = 0

    # ── public API ──────────────────────────────────────────────────────

    def stop(self) -> None:
        """Signal the run-loop to exit and kill the current child."""
        self._running = False
        self._kill_process()

    async def run(self) -> None:
        """Main loop — start OpenOCD, monitor, and restart on exit."""
        while self._running:
            if not os.path.isfile(self._cfg_path):
                await asyncio.sleep(2)
                continue

            try:
                await self._run_one()
            except asyncio.CancelledError:
                raise       # cancelling must unwind: swallowing it restarts
            except Exception:
                if not self._running:
                    break
                await asyncio.sleep(1)
                continue

            if self._running:
                await asyncio.sleep(1)

    # ── internals ───────────────────────────────────────────────────────

    def _kill_process(self) -> None:
        proc, self._process = self._process, None
        if proc is not None:
            self._close_process(proc)

    async def _run_one(self) -> None:
        """Start *one* OpenOCD instance and monitor until exit or error burst."""
        self._error_count = 0

        self._process = await asyncio.create_subprocess_exec(
            'openocd', '-f', self._cfg_path,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE,
        )

        proc = self._process
        stderr_task = asyncio.ensure_future(
            self._drain(proc.stderr, is_error=True))
        stdout_task = asyncio.ensure_future(
            self._drain(proc.stdout, is_error=False))

        try:
            while self._running:
                # Process already gone?
                if proc.returncode is not None:
                    return

                # Too many error lines → kill and let the outer loop restart us.
                if self._error_count > 10:
                    try:
                        proc.kill()
                    except OSError:
                        pass
                    try:
                        await asyncio.wait_for(proc.wait(), timeout=5.0)
                    except asyncio.TimeoutError:
                        pass
                    return

                # Periodic check: sleep briefly so the drain tasks can run.
                try:
                    await asyncio.wait_for(proc.wait(), timeout=0.5)
                    # If we get here the process exited during the wait.
                    return
                except asyncio.TimeoutError:
                    continue  # still alive, loop back and re-check
        finally:
            stderr_task.cancel()
            stdout_task.cancel()
            await asyncio.gather(stderr_task, stdout_task,
                                return_exceptions=True)
            self._close_process(proc)

    @staticmethod
    def _close_process(proc: asyncio.subprocess.Process) -> None:
        """Kill the child (if still alive) and release its pipe transports.

        Deliberately synchronous: this runs from a ``finally`` that may be
        unwinding a cancellation, and an ``await`` there is interrupted again
        before the cleanup happens.  Without it the transports outlive the
        process object and asyncio warns about unclosed transports and
        "I/O operation on closed pipe" while shutting down.
        """
        if proc.returncode is None:
            try:
                proc.kill()
            except OSError:
                pass
        transport = getattr(proc, '_transport', None)
        if transport is not None:
            transport.close()

    async def _drain(
        self,
        stream: Optional[asyncio.StreamReader],
        is_error: bool,
    ) -> None:
        """Drain *stream* line by line; count error-prefixed lines when *is_error*.

        Designed to run as a background task.  Silently handles cancellation.
        """
        if stream is None:
            return
        try:
            while self._running:
                raw = await stream.readline()
                if not raw:
                    break
                text = raw.decode('utf-8', errors='replace').rstrip()
                if not text:
                    continue
                if is_error and text.lower().startswith('error'):
                    self._error_count += 1
                # One-shot on-site hint: OpenOCD failing to read an RTT
                # up-channel almost always means the target was NOT running
                # when this server started (or an old control block from a
                # previously flashed firmware is still sitting in RAM).
                # The error-burst auto-restart below cannot fix that, so say
                # so explicitly instead of silently restarting forever.
                if (('Failed to read from up-channel' in text
                     or 'Failed to read memory at 0x' in text)
                        and not getattr(self, '_rtt_hint_shown', False)):
                    self._rtt_hint_shown = True
                    eprint(
                        f'{_YELLOW}[REC] 提示：OpenOCD 读 RTT 缓冲区失败。'
                        f'通常是「启动本服务时板子没上电/没跑起来」或'
                        f'「改宏重烧后 RAM 残留旧版控制块」。{_RESET}')
                    eprint(
                        f'{_YELLOW}[REC] 处理：板子完整断电 ≥5 秒 → 上电确认'
                        f'电源灯亮/电机在动 → 再重启本服务；单纯重启服务无效。'
                        f'{_RESET}')
                # Surface OpenOCD's own diagnostics.  They used to be
                # swallowed entirely, which made "port is listening but no
                # RTT data arrives" impossible to diagnose from this window:
                # the control-block search result and target errors are the
                # only reliable way to tell a dead target from a dead server.
                eprint(f'{_CYAN}[OCD]{_RESET} {text}')
        except Exception:
            pass            # cancellation propagates (CancelledError is not
                            # an Exception subclass since Python 3.8)


# ── combined server + recorder ──────────────────────────────────────────

async def _run_with_server(
    cfg_dir: str,
    port: int,
    filters: List[str],
    plot: Optional[PlotForwarder] = None,
    plot_port: int = 8889,
) -> None:
    """Run the OpenOCD server and the RTT recorder side-by-side.

    Both loops handle their own lifecycle internally.  When either exits
    (or the user hits Ctrl-C) everything is torn down.
    """
    server = OpenOCDServer(cfg_dir)
    rec = Recorder(port, filters, plot=plot, plot_port=plot_port)

    loop = asyncio.get_running_loop()

    def _stop_all() -> None:
        server.stop()
        rec.stop()

    try:
        loop.add_signal_handler(signal.SIGINT, _stop_all)
        loop.add_signal_handler(signal.SIGTERM, _stop_all)
    except NotImplementedError:
        pass  # Windows — KeyboardInterrupt via asyncio.run() suffices

    tasks = [
        asyncio.ensure_future(server.run()),
        asyncio.ensure_future(rec.run()),
    ]

    try:
        await asyncio.gather(*tasks)
    except KeyboardInterrupt:
        pass
    finally:
        _stop_all()
        for t in tasks:
            if not t.done():
                t.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)


# ── CLI ───────────────────────────────────────────────────────────────────

def main() -> None:
    ap = argparse.ArgumentParser(
        description='RTT Recorder — record MCU RTT output from OpenOCD')
    ap.add_argument('--port', type=int, default=None,
                    help='OpenOCD Telnet RTT port (default: 8888 for ch0, 8889 for ch1)')
    ap.add_argument('--channel', type=int, default=0, choices=[0, 1],
                    help='RTT channel to record (0=log text, 1=plot binary, default: 0)')
    ap.add_argument('--filter', action='append', dest='filters',
                    help='Regex filter — repeatable, OR logic  '
                         '(e.g. --filter "ERROR" --filter "DATA")')
    ap.add_argument('--server', action='store_true',
                    help='Start OpenOCD with the bundled rtt_only.cfg '
                         '(same directory as this script)')
    ap.add_argument('--plotjuggler', '--pj', action='store_true',
                    dest='plotjuggler',
                    help='Poll "plot __info" every 2 s and forward plot '
                         'data (RTT, or the USB serial port it names) to '
                         'PlotJuggler (UDP 127.0.0.1:9870)')
    ap.add_argument('--plot-port', type=int, default=8889,
                    help='RTT Telnet port of the binary plot channel '
                         '(default: 8889)')
    args = ap.parse_args()

    port = args.port or (8888 if args.channel == 0 else 8889)
    plot = PlotForwarder() if args.plotjuggler else None
    if plot is not None and args.plot_port == port:
        ap.error(f'--plot-port ({args.plot_port}) must differ from the '
                 f'RTT log port ({port})')

    if args.server:
        eprint(f'{_CYAN}[NOTE] Working in SERVER mode, may conflict with IDE download/debug. {_RESET}')
        cfg_dir = os.path.dirname(os.path.abspath(__file__))
        try:
            asyncio.run(_run_with_server(cfg_dir, port,
                                         args.filters or [],
                                         plot, args.plot_port))
        except KeyboardInterrupt:
            pass
    else:
        eprint(f'{_CYAN}[NOTE] Working in NORMAL mode, listening to debug sessions in IDE.{_RESET}')
        eprint(f'{_CYAN}[NOTE] If you want to use this script independently, start with --server.{_RESET}')
        rec = Recorder(port, args.filters or [], plot=plot,
                       plot_port=args.plot_port)
        try:
            asyncio.run(rec.run())
        except KeyboardInterrupt:
            rec.stop()


if __name__ == '__main__':
    main()
