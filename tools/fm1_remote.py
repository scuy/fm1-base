#!/usr/bin/env python3
# SPDX-License-Identifier: MPL-2.0
# Copyright (C) 2026 Charles Vestal
"""Drive an FM-1 running an fm1-base firmware over USB-MIDI, as a player would, and read it back: for testing by hand
or by a program (an agent). Needs mido with python-rtmidi.

  tools/fm1_remote.py [--port NAME] COMMAND ...
  one or more commands, run in order. --port: the FM-1's MIDI port (part of its name); else it is found by its name
  or by its answer to the screen reader's HELLO (tools/fm1ports.py), whatever its port is called:
    press BTN | release BTN | tap BTN       a button (FX SEL ENV LFO EDIT GLO HOME SAVE ARP SEQ PLAY REC OCT- OCT+)
    key K down | key K up | tapkey K        a key, 0..26 (0 = F3), as pressed (no velocity reading)
    turn ENC N                              an encoder, N detents (SELECT ALGO PRESET K1 K2 K3 K4)
    encdir ENC [+|-]                        an encoder's direction: read it, or set it and read it back (+ = the
                                            app's clockwise; kept in the unit's panel calibration, which a flash
                                            leaves alone — production batches wire SELECT's phase differently)
    master N | master pot                   MASTER at 0..4096, or the pot's own again
    wait MS                                 let it run (with listen: print what it says meanwhile)
    listen                                  a screen reader starts listening: every message it says is printed
    screen                                  what is on the screen, in words (the screen reader's channel)
    log                                     the last crash, the registers at the last four, the crash history kept
                                            in flash, the supplies, the clock as the boot loader left it, and the
                                            radio's log (all survive a restart; the history a power-off too)
    crashes [--clear]                       the crash history kept in flash (the newest 8, oldest first: it
                                            survives a power-off; an install starts it again), each crash's pc
                                            and rets as function+offset with --elf; --clear erases it
    stats [--clear]                         the debug stats kept in flash (a snapshot every 5 minutes while the
                                            app has them on, one with every crash: the last 60, oldest first; an
                                            install starts them again); --clear erases them
  options (anywhere): --elf FILE            the firmware's ELF (build/NAME.elf) for crashes' symbols
    release-all                             every button and key up, MASTER the pot's own
    wifi on | wifi off | wifi scan          WiFi (a firmware with wifi = true): on, off, look for networks
    wifi status | wifi found | wifi saved   its state, network, address and signal; the networks the scan found;
                                            the networks kept
    wifi join SSID [PASSWORD]               join a network (kept once joined); no password: a kept one's, or none
    wifi forget N                           forget the network kept at N (0 = the most recent)
    bta on | bta off | bta scan             Bluetooth audio (ble_stack = "own" with bt_audio = true): on, off, look
    bta status | bta found | bta known      for headphones and speakers; its state; the devices found; remembered
    bta pick N | bta connect N              connect found device N / remembered device N (0 = the last one)
    bta hangup | bta forget N               end the link; forget remembered device N
    dev scan | dev stop | dev found         Bluetooth MIDI devices (ble_stack = "own", ble_central = true): look for
    dev connect N | dev disconnect          them, list them, connect to found device N, let go
    dev status                              its state, the last failure and its code
  --deadline S (anywhere)                  the whole run's limit (default: deadline_for, 30 s and more for each
                                            command and wait); past it the run is stopped, every button and key let go
                                            on a fresh connection, and the tool exits 3 instead of hanging
  e.g.  tools/fm1_remote.py tap REC wait 800 screen

The commands run in a worker process the tool waits for up to the deadline (FM1_REMOTE_WORKER set in its
environment); a stalled worker prints its Python stack (faulthandler, SIGUSR1) before it is killed. The worker leaves
with os._exit, never through the interpreter's exit: there the garbage collector closes the mido input port, and
python-rtmidi's close_port, holding the GIL, waits for CoreMIDI's thread to leave mido's callback, which waits for the
GIL: a hang after every command had landed, about 1 run in 10 while the FM-1 talks (the screen reader's words, another
program's traffic; measured on macOS, moden-a2ft). Every LC op is acked before the next, so nothing is in flight then.

The firmware's side: device/main_fm1.c remote_frame (F0 7D 4C 43 ...), log_frame (F0 7D 4C 47), wifi_frame
(F0 7D 4C 57), the crash history (device/crashlog.c, F0 7D 4C 48: its frames documented above log_frame), and the
screen reader's protocol (fm1-reader PROTOCOL.md: F0 7D 53 52).

Every LC op is acked (F0 7D 4C 43 op F7), so each one is sent and its ack waited for, resent up to ACK_TRIES
times at ACK_TIMEOUT each: a frame the receiver drops costs a retry instead of a button left held. sysex() still
sends a raw frame, for experiments.

The crash history's frames, for a program (parse_crash_frames reads them):
  F0 7D 4C 48 F7                  asks; the answer, one frame a record, the oldest first, F0 7D 4C 48 <ASCII> F7:
    crash I/N n COUNT vec HEX pc HEX rets HEX sp HEX ms DEC emu HEX dbg HEX psr HEX build HEX seq DEC
    regs I/N r0 HEX .. r15 HEX usp HEX ssp HEX        (when the record has the registers)
    stk I/N main DEC irq DEC c1 DEC guard 0|1         (when it has the stacks' room at the crash: bytes left, a
                                                      multiple of 32, -1 not known; guard 1: a stack ran into its
                                                      guard, EMU_MSG bit 3 or DBG_MSG bit 13)
  then "end N" (N records: none is "end 0", no end is an answer lost)
  F0 7D 4C 48 43 4C 52 F7         ("LHCLR") erases it; the answer "cleared" or "clear failed".

The debug stats' frames (device/dbgstats.c, the record's layout there; parse_stats_frames reads them):
  F0 7D 4C 53 F7                  asks; the answer, three frames a record, the oldest first, F0 7D 4C 53 <ASCII> F7:
    stat I/N seq DEC up DEC build HEX flags HEX boots DEC crashes DEC halves DEC nested DEC late DEC maxus DEC
      gap DEC t5late DEC lock DEC pass DEC pstage DEC prog DEC stage DEC wdt DEC cpu2 HEX bt HEX wifi DEC
    stk I/N main DEC irq DEC ever main DEC irq DEC c1 DEC   (bytes left: since the start, then the least ever, across
                                                      restarts, power-offs and crashes; -1 not known)
    app I/N NAME DEC ...          (the app's fields, by its APP_STATS_LAYOUT) or app I/N raw HEX (14 digits)
  then "end N"; up in seconds, the times in us; flags 1 periodic, 2 a crash's, 4 written while playing, 8 the
  switch on
  F0 7D 4C 53 43 4C 52 F7         ("LSCLR") erases them; the answer "cleared" or "clear failed" (an update staged)."""
import faulthandler
import os
import signal
import struct
import subprocess
import sys
import time

import fm1ports

BTN = ["FX", "SEL", "ENV", "LFO", "EDIT", "GLO", "HOME", "SAVE", "ARP", "SEQ", "PLAY", "REC", "OCT-", "OCT+"]
ENC = ["SELECT", "ALGO", "PRESET", "K1", "K2", "K3", "K4"]
LC, LG, LW, SR = [0x7D, 0x4C, 0x43], [0x7D, 0x4C, 0x47], [0x7D, 0x4C, 0x57], [0x7D, 0x53, 0x52]
LCQ = [0x7D, 0x4C, 0x44]        # an encoder's direction: F0 7D 4C 44 role dir F7 (dir 1 = +, 0 = -)
WIFI_OP = {"on": 1, "off": 2, "scan": 3, "status": 4, "saved": 5, "forget": 6, "join": 7, "found": 8}
ACK_TIMEOUT = 0.25      # s: the device acks from its main loop, a few ms behind the frame; 250 ms is ~250 passes
ACK_TRIES = 4           # sends an op before giving up: a dead link fails in 1 s an op instead of hanging
LA = [0x7D, 0x4C, 0x41]                    # Bluetooth audio (device/bt_own_audio.c bta_frame)
BTA_OP = {"on": 1, "off": 2, "scan": 3, "status": 4, "found": 5, "pick": 6, "connect": 7, "known": 8, "hangup": 9,
          "forget": 10}
LD = [0x7D, 0x4C, 0x44]                    # Bluetooth MIDI devices, own stack (device/bt_own_central.c dev_frame)
DEV_OP = {"scan": 1, "stop": 2, "found": 3, "connect": 4, "disconnect": 5, "status": 6}


LH = [0x7D, 0x4C, 0x48]                    # the crash history in flash (device/crashlog.c cl_request)
LH_CLEAR = LH + [0x43, 0x4C, 0x52]         # "CLR": erase it
CRASH_HEX = ("vec", "pc", "rets", "sp", "emu", "dbg", "psr", "build")
LS = [0x7D, 0x4C, 0x53]                    # the debug stats in flash (device/dbgstats.c ds_request)
LS_CLEAR = LS + [0x43, 0x4C, 0x52]         # "CLR": erase them
STAT_HEX = ("build", "flags", "cpu2", "bt")
STAT_FLAGS = ((1, "periodic"), (2, "crash"), (4, "playing"), (8, "on"))


def nibbles(text):
    return [v for byte in text.encode() for v in (byte >> 4, byte & 15)]


def parse_crash_frames(texts):
    """the history's answer (each frame's text after F0 7D 4C 48) into (records, end): records a list of dicts, the
    oldest first (i, n, count, vec, pc, rets, sp, ms, emu, dbg, psr, build, seq; regs: r0..r15, usp, ssp when sent),
    end the "end N" count, None when the end frame never came (an answer lost: not the same as none)"""
    recs, end = {}, None
    for t in texts:
        t = t.decode("latin1") if isinstance(t, (bytes, bytearray)) else t
        w = t.split()
        if not w:
            continue
        if w[0] == "end" and len(w) == 2:
            end = int(w[1])
        elif w[0] in ("crash", "regs") and len(w) % 2 == 0:
            i, n = (int(x) for x in w[1].split("/"))
            kv = dict(zip(w[2::2], w[3::2]))
            r = recs.setdefault(i, {"i": i, "n": n})
            if w[0] == "crash":
                for k, v in kv.items():
                    r[k] = int(v, 16) if k in CRASH_HEX else int(v)
                r["count"] = r.pop("n", r.get("count"))
                r["n"] = n
            else:
                r["regs"] = {k: int(v, 16) for k, v in kv.items()}
        elif w[0] == "stk" and len(w) == 10:              # stk I/N main N irq N c1 N guard G
            i, n = (int(x) for x in w[1].split("/"))
            kv = dict(zip(w[2::2], w[3::2]))
            recs.setdefault(i, {"i": i, "n": n})["stk"] = {k: int(v) for k, v in kv.items()}
    return [recs[i] for i in sorted(recs)], end


def parse_stats_frames(texts):
    """the stats' answer (each frame's text after F0 7D 4C 53) into (records, end): records a list of dicts, the oldest
    first (i, n, seq, up, build, flags, boots, crashes, halves, nested, late, maxus, gap, t5late, lock, pass, pstage,
    prog, stage, wdt, cpu2, bt, wifi; stk: {main, irq} since the start and ever: {main, irq, c1}, bytes, -1 not known;
    app: the app's fields by name, or {"raw": bytes}), end the "end N" count, None when the end frame never came (an
    answer lost: not the same as none)"""
    recs, end = {}, None
    for t in texts:
        t = t.decode("latin1") if isinstance(t, (bytes, bytearray)) else t
        w = t.split()
        if not w:
            continue
        if w[0] == "end" and len(w) == 2:
            end = int(w[1])
        elif w[0] == "stk" and len(w) == 13 and w[6] == "ever":   # stk I/N main N irq N ever main N irq N c1 N
            i, n = (int(x) for x in w[1].split("/"))
            r = recs.setdefault(i, {"i": i, "n": n})
            r["stk"] = {w[2]: int(w[3]), w[4]: int(w[5])}
            r["ever"] = {w[7]: int(w[8]), w[9]: int(w[10]), w[11]: int(w[12])}
        elif w[0] in ("stat", "app") and len(w) >= 2 and len(w) % 2 == 0:
            i, n = (int(x) for x in w[1].split("/"))
            r = recs.setdefault(i, {"i": i, "n": n})
            kv = dict(zip(w[2::2], w[3::2]))
            if w[0] == "stat":
                for k, v in kv.items():
                    r[k] = int(v, 16) if k in STAT_HEX else int(v)
            elif set(kv) == {"raw"}:
                r["app"] = {"raw": bytes.fromhex(kv["raw"])}
            else:
                r["app"] = {k: int(v) for k, v in kv.items()}
    return [recs[i] for i in sorted(recs)], end


def format_stats(r):
    """one record as a line for a reader"""
    fl = ",".join(name for bit, name in STAT_FLAGS if r.get("flags", 0) & bit) or "-"
    h, m = divmod(r.get("up", 0) // 60, 60)
    app = r.get("app", {})
    app_s = app["raw"].hex() if "raw" in app else " ".join(f"{k} {v}" for k, v in app.items())
    stk, ever = r.get("stk", {}), r.get("ever", {})
    stk_s = (f"stk main {stk.get('main', -1)} irq {stk.get('irq', -1)} ever main {ever.get('main', -1)} irq "
             f"{ever.get('irq', -1)} c1 {ever.get('c1', -1)}")
    return (f"stat {r['i']}/{r['n']} seq {r.get('seq')} up {h}:{m:02d} [{fl}] boots {r.get('boots')} crashes "
            f"{r.get('crashes')} late {r.get('late')} maxus {r.get('maxus')} gap {r.get('gap')} lock {r.get('lock')} "
            f"pass {r.get('pass')} prog {r.get('prog')} cpu2 {r.get('cpu2', 0):02X} bt {r.get('bt', 0):02X} wifi "
            f"{r.get('wifi')} | {stk_s} | {app_s}")


class ElfSymbols:
    """an ELF's function and object symbols (32- or 64-bit, little-endian: the FM-1's is ELF32), for an address as
    function+offset, addr2line's way without the toolchain"""

    def __init__(self, path):
        d = open(path, "rb").read()
        if d[:4] != b"\x7fELF" or d[5] != 1:
            raise SystemExit(f"{path}: not a little-endian ELF")
        is64 = d[4] == 2
        if is64:
            shoff, = struct.unpack_from("<Q", d, 0x28)
            shentsize, shnum = struct.unpack_from("<HH", d, 0x3A)
        else:
            shoff, = struct.unpack_from("<I", d, 0x20)
            shentsize, shnum = struct.unpack_from("<HH", d, 0x2E)
        secs = []
        for k in range(shnum):
            o = shoff + k * shentsize
            if is64:
                _, typ, _, _, off, size, link, _, _, entsize = struct.unpack_from("<IIQQQQIIQQ", d, o)
            else:
                _, typ, _, _, off, size, link, _, _, entsize = struct.unpack_from("<IIIIIIIIII", d, o)
            secs.append((typ, off, size, link, entsize))
        syms = []
        for typ, off, size, link, entsize in secs:
            if typ != 2 or not entsize:                 # SHT_SYMTAB
                continue
            stroff = secs[link][1]
            for j in range(size // entsize):
                o = off + j * entsize
                if is64:
                    name, info, _, _, value, sz = struct.unpack_from("<IBBHQQ", d, o)
                else:
                    name, value, sz, info, _, _ = struct.unpack_from("<IIIBBH", d, o)
                if info & 15 not in (1, 2) or not value:      # STT_OBJECT, STT_FUNC
                    continue
                end = d.index(b"\0", stroff + name)
                syms.append((value, sz, d[stroff + name:end].decode("latin1")))
        self.syms = sorted(syms)

    def name(self, addr):
        """addr as "function+0xOFF" (the symbol at or below it: inside its size, or the nearest when sizes are 0);
        "?" none"""
        best = None
        for value, sz, nm in self.syms:
            if value > addr:
                break
            if not sz or addr < value + sz:
                best = (value, nm)
        if best is None:
            return "?"
        return f"{best[1]}+{addr - best[0]:#x}"


def format_crash(r, elf=None):
    """one record as lines for a reader"""
    where = (lambda a: f" ({elf.name(a)})") if elf else (lambda a: "")
    lines = [f"crash {r['i']}/{r['n']}: n {r['count']} vec {r['vec']:#x} pc {r['pc']:08X}{where(r['pc'])} "
             f"rets {r['rets']:08X}{where(r['rets'])}",
             f"  sp {r['sp']:08X} at {r['ms']} ms, emu {r['emu']:08X} dbg {r['dbg']:08X} psr {r['psr']:08X}, "
             f"build {r['build']:08X}, seq {r['seq']}"]
    regs = r.get("regs")
    if regs:
        rs = [f"r{k} {regs[f'r{k}']:08X}" for k in range(16)]
        lines += ["  " + " ".join(rs[k:k + 8]) for k in (0, 8)]
        lines.append(f"  usp {regs['usp']:08X} ssp {regs['ssp']:08X}")
    stk = r.get("stk")
    if stk:
        lines.append(f"  stk main {stk['main']} irq {stk['irq']} c1 {stk['c1']} bytes left"
                     + (", a stack ran into its guard" if stk.get("guard") else ""))
    return lines


class FM1:
    def __init__(self, port=None, elf=None):
        import importlib
        self.mido = importlib.import_module("mido")   # (here: the parser above needs no MIDI)
        try:
            self.inp, self.out, self.name = fm1ports.connect(port, mido=self.mido)
        except LookupError as e:
            raise SystemExit(f"fm1_remote: {e}")
        self.btn = self.keys = 0
        self.listening = False
        self.said = []                       # the screen reader's words, not yet printed
        self.elf = ElfSymbols(elf) if elf else None

    def sysex(self, data):
        self.out.send(self.mido.Message("sysex", data=data))

    def frames(self, head, secs, until=None):
        """Read the input for up to secs: the screen reader's words go to self.said (so an ack wait does not eat
        them), and the frames whose head matches are returned, until() ending the wait early."""
        got, t = [], time.time()
        while True:
            for m in self.inp.iter_pending():
                if m.type != "sysex":
                    continue
                d = list(m.data)
                if d[:3] == SR and len(d) > 4 and d[3] == 16:
                    self.said.append(bytes(d[5:]))       # 16 SAY flags, text
                    continue
                if d[:3] == head:
                    got.append(bytes(d[3:]))
                    if until and until(got[-1]):
                        return got
            if time.time() - t >= secs:
                return got
            time.sleep(0.01)

    def lc(self, data):
        """Send one LC op and wait for its ack (F0 7D 4C 43 op F7), resending up to ACK_TRIES times: a frame the
        receiver drops costs one resend instead of a stuck button bit, and a dead link fails in 1 s an op."""
        op = data[0]
        self.frames(LC, 0)                   # a late ack of an earlier send of this op is not this one's
        for n in range(ACK_TRIES):
            self.sysex(LC + data)
            if self.frames(LC, ACK_TIMEOUT, until=lambda f: f[:1] == bytes([op])):
                return n
        raise SystemExit(f"no ack for LC op {op} after {ACK_TRIES} sends")

    def buttons(self):
        self.lc([1, self.btn & 0x7F, (self.btn >> 7) & 0x7F])

    def keys_send(self):
        k = self.keys
        self.lc([2, k & 0x7F, (k >> 7) & 0x7F, (k >> 14) & 0x7F, (k >> 21) & 0x7F])

    def run(self, args):
        i = 0
        while i < len(args):
            c = args[i]
            a = args[i + 1] if i + 1 < len(args) else ""
            b = args[i + 2] if i + 2 < len(args) else ""
            if c in ("press", "release", "tap"):
                bit = 1 << BTN.index(a.upper())
                if c != "release":
                    self.btn |= bit
                    self.buttons()
                if c == "tap":
                    time.sleep(0.08)
                if c != "press":
                    self.btn &= ~bit
                    self.buttons()
                i += 2
            elif c == "key":
                bit = 1 << int(a)
                self.keys = self.keys | bit if b == "down" else self.keys & ~bit
                self.keys_send()
                i += 3
            elif c == "tapkey":
                self.keys |= 1 << int(a)
                self.keys_send()
                time.sleep(0.1)
                self.keys &= ~(1 << int(a))
                self.keys_send()
                i += 2
            elif c == "turn":
                n = int(b)
                while n:
                    step = max(-63, min(63, n))
                    self.lc([3, ENC.index(a.upper()), 64 + step])
                    n -= step
                i += 3
            elif c == "encdir":
                role = ENC.index(a.upper())
                d = {"+": 1, "+1": 1, "right": 1, "-": -1, "-1": -1, "left": -1}.get(b.lower())
                if d is not None:
                    self.lc([5, role, 1 if d > 0 else 0])
                    i += 3
                else:
                    i += 2
                self.frames(LCQ, 0)
                self.sysex(LC + [6, role])
                got = self.frames(LCQ, ACK_TIMEOUT, until=lambda f: f[:1] == bytes([role]))
                if not got:
                    raise SystemExit(f"no answer for encdir {a.upper()} (an older firmware?)")
                print(f"encdir: {a.upper()} {'+' if got[-1][1] else '-'}")
            elif c == "master":
                v = 4097 if a == "pot" else max(0, min(4096, int(a)))
                self.lc([4, v & 0x7F, v >> 7])
                i += 2
            elif c == "wait":
                if self.listening:
                    self.frames(SR, int(a) / 1000)
                    for s in self.said:
                        print("said:", s.decode("latin1", "replace"))
                    self.said.clear()
                else:
                    time.sleep(int(a) / 1000)
                i += 2
            elif c == "listen":
                self.sysex(SR + [1, 1])                  # HELLO: from now on it says each change
                self.listening = True
                i += 1
            elif c == "screen":
                self.sysex(SR + [1, 1])                  # HELLO, then where am I
                time.sleep(0.2)
                self.frames(SR, 0)                       # drop what was pending
                self.said.clear()
                self.sysex(SR + [3])
                self.frames(SR, 1.0)
                for s in self.said:
                    print("screen:", s.decode("latin1", "replace"))
                i += 1
            elif c == "log":
                self.sysex(LG)
                for f in self.frames(LG, 2.0, until=lambda f: f == b"end"):
                    if f != b"end":
                        print("log:", f.decode("latin1", "replace"))
                i += 1
            elif c == "crashes":
                clear = a == "--clear"
                if clear:
                    self.sysex(LH_CLEAR)
                    got = self.frames(LH, 3.0, until=lambda f: f in (b"cleared", b"clear failed"))
                    print("crashes:", got[-1].decode("latin1") if got else "no answer (an older firmware?)")
                else:
                    self.sysex(LH)
                    recs, end = parse_crash_frames(self.frames(LH, 3.0, until=lambda f: f.startswith(b"end ")))
                    if end is None:
                        print("crashes: no answer (an older firmware, or the answer lost)")
                    elif not recs:
                        print("crashes: none saved")
                    for r in recs:
                        for line in format_crash(r, self.elf):
                            print(line)
                    if end is not None and end != len(recs):
                        print(f"crashes: {end} sent, {len(recs)} read: some frames lost")
                i += 2 if clear else 1
            elif c == "stats":
                clear = a == "--clear"
                if clear:
                    self.sysex(LS_CLEAR)
                    got = self.frames(LS, 3.0, until=lambda f: f in (b"cleared", b"clear failed"))
                    print("stats:", got[-1].decode("latin1") if got else "no answer (an older firmware?)")
                else:
                    self.sysex(LS)
                    recs, end = parse_stats_frames(self.frames(LS, 10.0, until=lambda f: f.startswith(b"end ")))
                    if end is None:
                        print("stats: no answer (an older firmware, or the answer lost)")
                    elif not recs:
                        print("stats: none saved")
                    for r in recs:
                        print(format_stats(r))
                    if end is not None and end != len(recs):
                        print(f"stats: {end} sent, {len(recs)} read: some frames lost")
                i += 2 if clear else 1
            elif c == "wifi":
                op = WIFI_OP.get(a)
                if op is None:
                    raise SystemExit(f"wifi {a!r}: on, off, scan, status, found, saved, join, forget")
                data, used = [], 2
                if a == "forget":
                    data, used = [int(b)], 3
                elif a == "join":
                    pw = args[i + 3] if i + 3 < len(args) and args[i + 3] not in ("wait", "wifi", "log", "screen") else None
                    data = nibbles(b) + ([0, 0] + nibbles(pw) if pw is not None else [])
                    used = 4 if pw is not None else 3
                self.sysex(LW + [op] + data)
                for f in self.frames(LW, 3.0, until=lambda f: f[:1] == b"\x11"):
                    if f[:1] == b"\x10":
                        print("wifi:", f[1:].decode("latin1", "replace"))
                i += used
            elif c == "bta":
                op = BTA_OP.get(a)
                if op is None:
                    raise SystemExit(f"bta {a!r}: " + ", ".join(BTA_OP))
                data, used = ([int(b)], 3) if a in ("pick", "connect", "forget") else ([], 2)
                self.sysex(LA + [op] + data)
                for f in self.frames(LA, 3.0, until=lambda f: f[:1] == b"\x11"):
                    if f[:1] == b"\x10":
                        print("bta:", f[1:].decode("latin1", "replace"))
                i += used
            elif c == "dev":
                op = DEV_OP.get(a)
                if op is None:
                    raise SystemExit(f"dev {a!r}: " + ", ".join(DEV_OP))
                data, used = ([int(b)], 3) if a == "connect" else ([], 2)
                self.sysex(LD + [op] + data)
                for f in self.frames(LD, 3.0, until=lambda f: f[:1] == b"\x11"):
                    if f[:1] == b"\x10":
                        print("dev:", f[1:].decode("latin1", "replace"))
                i += used
            elif c == "release-all":
                self.btn = self.keys = 0           # each op waits for its ack, so none is lost to a burst
                self.buttons()
                self.keys_send()
                self.lc([4, 4097 & 0x7F, 4097 >> 7])
                i += 1
            else:
                raise SystemExit(f"unknown command {c!r}\n\n{__doc__}")


WORKER_ENV = "FM1_REMOTE_WORKER"     # set in the worker's environment: it runs the commands, main() waits for it
DEADLINE_BASE = 30.0                # s: Python's start, the port's search (three HELLOs at 0.5 s), slack
DEADLINE_ARG = 2.0                  # s more per argument: an LC op's bound is ACK_TRIES x ACK_TIMEOUT = 1 s
DEADLINE_SLOW = {"stats": 10.0, "crashes": 3.0, "log": 2.0, "wifi": 3.0, "bta": 3.0, "dev": 3.0}   # answers' waits
RESCUE_SECS = 15                    # the release-all after a stall: past this it is ended too (SIGALRM)
STALL_EXIT = 3


def deadline_for(argv):
    """the whole run's limit in s for these arguments: DEADLINE_BASE, DEADLINE_ARG per argument, the slow commands'
    answer waits and every wait's own time (a run asked to wait 10 s is not a stall at 9)"""
    s = DEADLINE_BASE + DEADLINE_ARG * len(argv) + sum(DEADLINE_SLOW.get(a, 0.0) for a in argv)
    for k in range(len(argv) - 1):
        if argv[k] == "wait" and argv[k + 1].isdigit():
            s += int(argv[k + 1]) / 1000
    return s


def finish(code):
    """leave without the interpreter's exit, whose port close can hang (the module's docstring): flush, os._exit"""
    for f in (sys.stdout, sys.stderr):
        try:
            f.flush()
        except Exception:
            pass
    os._exit(code)


def work(argv):
    """the worker: the commands, then finish(); a SIGUSR1 (main() at the deadline) prints its stack first. No
    garbage collection: mido's input sits in a reference cycle, and the collector's close of it is the hang"""
    import gc
    gc.disable()
    faulthandler.enable()
    if hasattr(signal, "SIGUSR1"):
        faulthandler.register(signal.SIGUSR1)
    code = 0
    try:
        run_args(argv)
    except SystemExit as e:
        if e.code is None or isinstance(e.code, int):
            code = e.code or 0
        else:
            print(e.code, file=sys.stderr)
            code = 1
    except BaseException:                       # a bug, or ^C: its traceback, as Python's exit would print it
        import traceback
        traceback.print_exc()
        code = 1
    finish(code)


def stop(proc):
    """a stalled worker: its stack printed (SIGUSR1, faulthandler), then killed"""
    if hasattr(signal, "SIGUSR1"):
        try:
            proc.send_signal(signal.SIGUSR1)
            proc.wait(1.0)
        except (OSError, subprocess.TimeoutExpired):
            pass
    if proc.poll() is None:
        proc.kill()
        proc.wait()


def rescue(port):
    """after a stall: a fresh connection lets every button and key go and gives MASTER back; True when acked. A
    rescue that stalls too is ended after RESCUE_SECS by SIGALRM's default action, not waited for"""
    if hasattr(signal, "alarm"):
        signal.alarm(RESCUE_SECS)
    try:
        FM1(port).run(["release-all"])
        return True
    except SystemExit as e:
        print(f"fm1_remote: release-all failed: {e}", file=sys.stderr)
    except Exception as e:
        print(f"fm1_remote: release-all failed: {e!r}", file=sys.stderr)
    return False


def main(argv):
    """the commands in a worker process, waited for up to the deadline; past it, or on ^C, the worker is stopped,
    release-all sent on a fresh connection and the exit is STALL_EXIT; else the worker's own exit code"""
    if os.environ.get(WORKER_ENV):
        work(argv)
    deadline = None
    if "--deadline" in argv:                     # (anywhere)
        k = argv.index("--deadline")
        try:
            deadline = float(argv[k + 1])
        except (IndexError, ValueError):
            sys.exit("--deadline SECONDS")
        argv = argv[:k] + argv[k + 2:]
    if deadline is None:
        deadline = deadline_for(argv)
    port = argv[1] if argv[:1] == ["--port"] and len(argv) > 1 else None
    proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), *argv],
                            env=dict(os.environ, **{WORKER_ENV: "1"}))
    try:
        code = proc.wait(timeout=deadline)
        sys.exit(code if code >= 0 else 128 - code)
    except subprocess.TimeoutExpired:
        why = f"no end after {deadline:g} s (a stall)"
    except KeyboardInterrupt:
        why = "interrupted"
    stop(proc)
    print(f"fm1_remote: {why}: the run stopped; release-all on a fresh connection", file=sys.stderr)
    print("fm1_remote: release-all " + ("done" if rescue(port) else "NOT done: a button or key may be held"),
          file=sys.stderr)
    finish(STALL_EXIT)


def run_args(argv):
    port = None
    elf_path = None
    if "--elf" in argv:                          # (anywhere: the firmware's ELF for crashes' symbols)
        k = argv.index("--elf")
        if k + 1 >= len(argv):
            sys.exit("--elf FILE")
        elf_path = argv[k + 1]
        argv = argv[:k] + argv[k + 2:]
    if argv[:1] == ["--port"] and len(argv) > 1:
        port, argv = argv[1], argv[2:]
    if not argv:
        sys.exit(__doc__)
    FM1(port, elf_path).run(argv)


if __name__ == "__main__":
    main(sys.argv[1:])
