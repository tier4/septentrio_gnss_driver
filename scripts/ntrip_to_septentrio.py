#!/usr/bin/env python3
"""Forward RTCM3 corrections from an NTRIP caster to a Septentrio receiver over TCP.

Default: TamTam (Yokohama) on geortk.jp:2101 -> AsteRx at 192.168.70.100:28788 (IPS3).

Use the IP server port configured for correction input (IPS3 = 28788 here).
The command port 28784 does NOT consume RTCM on this receiver: data piles up unsent.

Usage:
    python3 ntrip_to_septentrio.py
    python3 ntrip_to_septentrio.py --rx-host 192.168.70.100 --rx-port 28788 -v
    NTRIP_USER=u NTRIP_PASS=p python3 ntrip_to_septentrio.py --mountpoint OTHER

Optional receiver login (only needed if the receiver refuses input without it):
    RX_USER=... RX_PASS=... python3 ntrip_to_septentrio.py
"""

import argparse
import base64
import logging
import os
import socket
import time

log = logging.getLogger("ntrip2sbf")

# ---------------------------------------------------------------- RTCM3 parsing

def _crc24q_table():
    table = []
    for i in range(256):
        crc = i << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
        table.append(crc & 0xFFFFFF)
    return table


_CRC_TABLE = _crc24q_table()


def crc24q(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = ((crc << 8) & 0xFFFFFF) ^ _CRC_TABLE[(crc >> 16) ^ b]
    return crc


class RtcmParser:
    """Splits a byte stream into CRC-valid RTCM3 frames."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(b"\xd3")
            if i < 0:
                self.buf.clear()
                break
            if i:
                del self.buf[:i]
            if len(self.buf) < 3:
                break
            length = ((self.buf[1] & 0x03) << 8) | self.buf[2]
            total = 3 + length + 3
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if crc24q(frame[:-3]) == int.from_bytes(frame[-3:], "big"):
                msg_type = (frame[3] << 4) | (frame[4] >> 4) if length >= 2 else 0
                frames.append((msg_type, frame))
                del self.buf[:total]
            else:
                del self.buf[:1]  # false sync byte, resync
        return frames

# ---------------------------------------------------------------- NTRIP client

def open_ntrip(host, port, mountpoint, user, password, timeout):
    sock = socket.create_connection((host, port), timeout=timeout)
    headers = [
        f"GET /{mountpoint} HTTP/1.1",
        f"Host: {host}:{port}",
        "Ntrip-Version: Ntrip/2.0",
        "User-Agent: NTRIP ntrip_to_septentrio/1.0",
        "Connection: close",
    ]
    if user or password:
        token = base64.b64encode(f"{user}:{password}".encode()).decode()
        headers.append(f"Authorization: Basic {token}")
    sock.sendall(("\r\n".join(headers) + "\r\n\r\n").encode())

    # Read the response header. NTRIP 1 answers "ICY 200 OK\r\n" (data may follow
    # right away); NTRIP 2 answers a full HTTP header ending in a blank line.
    resp = b""
    while True:
        chunk = sock.recv(4096)
        if not chunk:
            raise ConnectionError("caster closed connection during handshake")
        resp += chunk
        if resp.startswith(b"ICY") and b"\r\n" in resp:
            head, _, rest = resp.partition(b"\r\n")
            if rest.startswith(b"\r\n"):
                rest = rest[2:]
            break
        if b"\r\n\r\n" in resp:
            head, _, rest = resp.partition(b"\r\n\r\n")
            break
        if len(resp) > 16384:
            raise ConnectionError("caster response header too long")
    status = head.split(b"\r\n", 1)[0].decode(errors="replace")
    if " 200" not in status:
        raise ConnectionError(f"caster refused: {status}")

    # NTRIP 2 (HTTP/1.1) may use chunked transfer encoding
    chunked = b"transfer-encoding: chunked" in head.lower()
    log.info("caster: %s (chunked=%s)", status, chunked)
    return sock, rest, chunked


class Dechunker:
    """Decodes HTTP chunked transfer encoding incrementally."""

    def __init__(self):
        self.buf = bytearray()
        self.remaining = 0

    def feed(self, data: bytes) -> bytes:
        self.buf += data
        out = bytearray()
        while True:
            if self.remaining > 0:
                n = min(self.remaining, len(self.buf))
                if not n:
                    break
                out += self.buf[:n]
                del self.buf[:n]
                self.remaining -= n
                if self.remaining == 0:
                    self.remaining = -2  # trailing CRLF
                continue
            if self.remaining < 0:
                if len(self.buf) < 2:
                    break
                del self.buf[:2]
                self.remaining = 0
                continue
            j = self.buf.find(b"\r\n")
            if j < 0:
                break
            size_txt = self.buf[:j].split(b";")[0].strip() or b"0"
            del self.buf[:j + 2]
            self.remaining = int(size_txt, 16)
            if self.remaining == 0:
                self.remaining = -2
        return bytes(out)

# ---------------------------------------------------------------- receiver side

def open_receiver(host, port, user, password, timeout):
    sock = socket.create_connection((host, port), timeout=timeout)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.settimeout(1.0)
    try:
        prompt = sock.recv(256).decode(errors="replace").strip()
        log.info("receiver connected on %s:%d (prompt %r)", host, port, prompt)
    except socket.timeout:
        log.info("receiver connected on %s:%d", host, port)
    if user:
        sock.sendall(f"login, {user}, {password}\r\n".encode())
        time.sleep(0.5)
        try:
            reply = sock.recv(1024).decode(errors="replace").strip()
            log.info("receiver login reply: %s", reply.splitlines()[0] if reply else "(none)")
        except socket.timeout:
            pass
    sock.setblocking(False)  # we never wait on receiver output
    return sock


def drain(sock):
    """Discard anything the receiver sends back so its buffer never fills."""
    try:
        while sock.recv(65536):
            pass
    except (BlockingIOError, socket.timeout):
        pass

# ---------------------------------------------------------------- main loop

def run(args):
    backoff = 2
    while True:
        caster = rx = None
        try:
            rx = open_receiver(args.rx_host, args.rx_port,
                               os.environ.get("RX_USER", ""), os.environ.get("RX_PASS", ""),
                               args.timeout)
            caster, first, chunked = open_ntrip(
                args.caster, args.port, args.mountpoint,
                os.environ.get("NTRIP_USER", ""), os.environ.get("NTRIP_PASS", ""),
                args.timeout)
            caster.settimeout(args.timeout)
            parser, dechunk = RtcmParser(), (Dechunker() if chunked else None)
            counts, sent, last_report = {}, 0, time.monotonic()
            backoff = 2
            data = first
            while True:
                if data:
                    payload = dechunk.feed(data) if dechunk else data
                    for msg_type, frame in parser.feed(payload):
                        rx.settimeout(5.0)  # receiver not reading -> timeout -> reconnect
                        rx.sendall(frame)
                        rx.setblocking(False)
                        counts[msg_type] = counts.get(msg_type, 0) + 1
                        sent += len(frame)
                        log.debug("RTCM %d (%d bytes)", msg_type, len(frame))
                    drain(rx)
                now = time.monotonic()
                if now - last_report >= args.report:
                    summary = " ".join(f"{k}:{v}" for k, v in sorted(counts.items()))
                    log.info("forwarded %d bytes in %.0fs | %s", sent, now - last_report,
                             summary or "NO RTCM")
                    counts, sent, last_report = {}, 0, now
                data = caster.recv(4096)
                if not data:
                    raise ConnectionError("caster closed the stream")
        except KeyboardInterrupt:
            log.info("stopped")
            return
        except (OSError, ConnectionError) as e:
            log.warning("%s; reconnecting in %ds", e, backoff)
        finally:
            for s in (caster, rx):
                if s:
                    try:
                        s.close()
                    except OSError:
                        pass
        try:
            time.sleep(backoff)
        except KeyboardInterrupt:
            return
        backoff = min(backoff * 2, 60)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--caster", default="geortk.jp")
    ap.add_argument("--port", type=int, default=2101)
    ap.add_argument("--mountpoint", default="tamtam")
    ap.add_argument("--rx-host", default="192.168.70.100")
    ap.add_argument("--rx-port", type=int, default=28788)
    ap.add_argument("--timeout", type=float, default=15.0, help="socket timeout in seconds")
    ap.add_argument("--report", type=float, default=10.0, help="stats interval in seconds")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    run(args)


if __name__ == "__main__":
    main()
