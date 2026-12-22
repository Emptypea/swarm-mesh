#!/usr/bin/env python3
"""Ground-station console for a SwarmMesh ground node (or the simulator in sim/live.cpp).

  ground.py /dev/ttyUSB0                    interactive: type "<node|all> <command text>"
  ground.py PORT --exec "3 hover"           send one command, exit 0 only if delivered
  ground.py PORT --http 8080                live video, routes and telemetry in a browser
  ground.py PORT --save frames/             store every received image

Needs pyserial:  pip install pyserial
"""
import argparse
import json
import random
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

RESULTS = {0: "delivered", 1: "NOT SENT (not executed)", 2: "UNCONFIRMED (may have executed)"}


# CRC-16/CCITT-FALSE, table-driven: video makes a bitwise loop too slow in Python.
_TABLE = []
for _i in range(256):
    _c = _i << 8
    for _ in range(8):
        _c = ((_c << 1) ^ 0x1021 if _c & 0x8000 else _c << 1) & 0xFFFF
    _TABLE.append(_c)


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc = ((crc << 8) & 0xFFFF) ^ _TABLE[(crc >> 8) ^ byte]
    return crc


def encode(kind, node, body):
    raw = bytes([ord(kind), node]) + body
    raw += struct.pack("<H", crc16(raw))
    out, block = bytearray(b"\0"), bytearray()
    for byte in raw:
        if byte:
            block.append(byte)
        if not byte or len(block) == 254:
            out += bytes([len(block) + 1]) + block
            block.clear()
    return bytes(out + bytes([len(block) + 1]) + block + b"\0")


def decode(frame):
    """Returns (kind, node, body), or None if damaged."""
    out, i = bytearray(), 0
    while i < len(frame):
        code = frame[i]
        if i + code > len(frame):
            return None
        out += frame[i + 1 : i + code]
        i += code
        if code != 0xFF and i < len(frame):
            out.append(0)
    if len(out) < 4 or crc16(out[:-2]) != struct.unpack("<H", out[-2:])[0]:
        return None
    return chr(out[0]), out[1], bytes(out[2:-2])


class Ground:
    def __init__(self, port, baud, save=None, quiet=False):
        import serial

        self.port = serial.Serial(port, baud, timeout=0.05)
        self.save, self.quiet = save, quiet
        self.changed = threading.Condition()
        self.routes, self.telemetry, self.images, self.counts = {}, {}, {}, {}
        self.results = {}
        self.pending = {}
        self.tag = random.getrandbits(31)
        self.alive = True
        threading.Thread(target=self._read, daemon=True).start()

    def say(self, text):
        if not self.quiet:
            print(f"{time.strftime('%H:%M:%S')} {text}", flush=True)

    def send(self, node, text, timeout_ms=2000):
        with self.changed:
            self.tag = (self.tag + 1) & 0xFFFFFFFF
            tag = self.tag
            self.pending[tag] = (node, text)
        self.port.write(encode("S", node, struct.pack("<IH", tag, timeout_ms) + text.encode()))
        return tag

    def wait(self, tag, seconds):
        with self.changed:
            self.changed.wait_for(lambda: tag in self.results or not self.alive, seconds)
            return self.results.get(tag)

    def _read(self):
        buf = bytearray()
        try:
            while True:
                buf += self.port.read(self.port.in_waiting or 1)
                *frames, rest = buf.split(b"\0")
                buf = bytearray(rest[-40000:])
                for f in frames:
                    msg = decode(f) if f else None
                    if msg:
                        self._handle(*msg)
        except Exception as e:  # unplugged
            print(f"serial link lost: {e}", file=sys.stderr, flush=True)
        with self.changed:
            self.alive = False
            self.changed.notify_all()

    def _handle(self, kind, node, body):
        with self.changed:
            if kind == "V":
                self.counts[node] = self.counts.get(node, 0) + 1
                self.images[node] = (self.counts[node], body)
                if self.save:
                    ext = "jpg" if body[:2] == b"\xff\xd8" else "bmp"
                    (self.save / f"node{node}_{time.time_ns() // 1000000}.{ext}").write_bytes(body)
            elif kind == "T":
                text = body.decode("utf-8", "backslashreplace")
                self.telemetry[node] = (time.time(), text)
                if not text.startswith("#"):  # '#' = periodic node status, see --http
                    self.say(f"node {node}: {text!r}")
            elif kind == "R" and len(body) == 5:
                tag, result = struct.unpack("<IB", body)
                self.results[tag] = result
                dest, text = self.pending.pop(tag, (node, "?"))
                self.say(f"command to {dest} {text!r}: {RESULTS.get(result, result)}")
            elif kind == "N" and len(body) % 5 == 0:
                new = {}
                for i in range(0, len(body), 5):
                    dest, via, hops, metric = struct.unpack_from("<BBBH", body, i)
                    new[dest] = {"via": via, "hops": hops, "metric": metric}
                for d in sorted(new.keys() | self.routes.keys()):
                    old_via = self.routes.get(d, {}).get("via")
                    via = new.get(d, {}).get("via")
                    if via != old_via:
                        self.say(f"route to {d}: " + (f"via {via}, {new[d]['hops']} hop(s)" if via else "LOST"))
                self.routes = new
            self.changed.notify_all()


PAGE = b"""<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width">
<title>Swarm ground station</title>
<style>body{font:15px system-ui;margin:1.5rem;background:#14171a;color:#e6e8ea}
#v{display:flex;flex-wrap:wrap;gap:1rem}figure{margin:0}img{width:320px;max-width:100%;image-rendering:pixelated}
td,th{padding:.25rem 1rem .25rem 0;text-align:left}</style>
<h1>Swarm</h1><div id=v></div><table><thead><tr><th>Node<th>Via<th>Hops<th>Cost<th>Frames<th>Last telemetry</thead><tbody id=t></tbody></table>
<script>
const seen=new Set();
async function poll(){
 try{const s=await(await fetch('/state')).json();
  t.replaceChildren(...s.map(n=>{const r=document.createElement('tr');
   for(const x of [n.node,n.via??'no route',n.hops??'',n.metric??'',n.frames,n.telemetry]){const d=document.createElement('td');d.textContent=x;r.append(d)}return r}));
  for(const n of s)if(n.frames&&!seen.has(n.node)){seen.add(n.node);const f=document.createElement('figure'),i=new Image(),c=document.createElement('figcaption');
   i.src='/video/'+n.node;c.textContent='Node '+n.node;f.append(i,c);v.append(f)}
 }catch(e){}
 setTimeout(poll,500)}
poll()</script>"""


def handler(ground):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def reply(self, body, kind):
            self.send_response(200)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self.reply(PAGE, "text/html")
            if self.path == "/state":
                with ground.changed:
                    nodes = sorted(ground.routes.keys() | ground.telemetry.keys() | ground.images.keys())
                    state = [
                        {"node": n, **ground.routes.get(n, {}), "frames": ground.counts.get(n, 0),
                         "telemetry": ground.telemetry.get(n, (0, ""))[1]}
                        for n in nodes
                    ]
                return self.reply(json.dumps(state).encode(), "application/json")
            if self.path.startswith("/video/") and self.path[7:].isdigit():
                return self.stream(int(self.path[7:]))
            self.send_error(404)

        def stream(self, node):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            last = 0
            try:
                while ground.alive:
                    with ground.changed:
                        ground.changed.wait_for(lambda: ground.counts.get(node, 0) > last or not ground.alive, 5)
                        count, image = ground.images.get(node, (0, b""))
                    if count <= last:
                        continue
                    last = count
                    kind = "image/jpeg" if image[:2] == b"\xff\xd8" else "image/bmp"
                    self.wfile.write(f"--frame\r\nContent-Type: {kind}\r\nContent-Length: {len(image)}\r\n\r\n".encode())
                    self.wfile.write(image + b"\r\n")
            except OSError:
                pass  # browser closed the tab

    return Handler


def parse(line, ground):
    """'<node|all> <text>' -> ([nodes], text)"""
    target, _, text = line.strip().partition(" ")
    text = text.strip()
    if not text or len(text.encode()) > 200:
        raise ValueError('expected "<node|all> <command>", at most 200 bytes')
    if target == "all":
        with ground.changed:
            nodes = sorted(ground.routes)
        if not nodes:
            raise ValueError("no nodes reachable")
        return nodes, text
    if not target.isdigit() or not 1 <= int(target) <= 16:
        raise ValueError("node must be 1..16 or 'all'")
    return [int(target)], text


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--http", type=int, metavar="PORT")
    ap.add_argument("--save", type=Path, metavar="DIR")
    ap.add_argument("--exec", metavar="CMD")
    ap.add_argument("--timeout", type=int, default=2000, metavar="MS", help="command deadline")
    args = ap.parse_args()
    if not 1 <= args.timeout <= 65535:
        ap.error("--timeout must be 1..65535")
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)

    ground = Ground(args.port, args.baud, args.save)
    if args.http:
        server = ThreadingHTTPServer(("127.0.0.1", args.http), handler(ground))
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        print(f"http://127.0.0.1:{args.http}", flush=True)

    if args.exec:
        with ground.changed:  # "all" needs one route report first
            ground.changed.wait_for(lambda: ground.routes, 2)
        try:
            nodes, text = parse(args.exec, ground)
        except ValueError as e:
            sys.exit(str(e))
        tags = [ground.send(n, text, args.timeout) for n in nodes]
        results = [ground.wait(t, args.timeout / 1000 + 2) for t in tags]
        if None in results:
            print("no answer from the ground node", file=sys.stderr)
        sys.exit(0 if all(r == 0 for r in results) else 1)

    try:
        for line in sys.stdin:
            if not line.strip():
                continue
            try:
                nodes, text = parse(line, ground)
                for n in nodes:
                    ground.send(n, text, args.timeout)
            except ValueError as e:
                print(e)
        while ground.alive:  # stdin closed: keep serving
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
