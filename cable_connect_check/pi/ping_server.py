#!/usr/bin/env python3
"""Cable connection check: tiny web server for the Raspberry Pi.

Serves /ping.txt (a new line of text on every request) and the check page
itself (/). Standard library only.

    python3 ping_server.py [--port 8000] [--bind 0.0.0.0]

The page may be opened as a local file on another computer, which makes its
requests cross-origin, so every reply carries Access-Control-Allow-Origin: *.
"""
import argparse
import itertools
import socket
import threading
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

PAGE = Path(__file__).resolve().parent.parent / 'index.html'
MARKER = 'cablebot-ping'

_sequence = itertools.count(1)
_lock = threading.Lock()


def ping_text():
    with _lock:
        seq = next(_sequence)
    now = datetime.now().astimezone().isoformat(timespec='seconds')
    return f'{MARKER} seq={seq} time={now} host={socket.gethostname()}\n'


class Handler(BaseHTTPRequestHandler):
    server_version = 'CableConnectCheck/1.0'

    def _reply(self, status, body=b'', content_type='text/plain; charset=utf-8'):
        self.send_response(status)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, OPTIONS')
        self.send_header('Access-Control-Allow-Private-Network', 'true')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        if self.command != 'HEAD':
            self.wfile.write(body)

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path == '/ping.txt':
            self._reply(200, ping_text().encode())
        elif path in ('/', '/index.html'):
            try:
                self._reply(200, PAGE.read_bytes(), 'text/html; charset=utf-8')
            except OSError:
                self._reply(404, b'index.html not found next to the pi folder\n')
        else:
            self._reply(404, b'not found\n')

    do_HEAD = do_GET

    def do_OPTIONS(self):
        self._reply(204)

    def log_message(self, fmt, *args):
        # One request per second per open page: keep the journal quiet.
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--bind', default='0.0.0.0')
    args = parser.parse_args()
    server = ThreadingHTTPServer((args.bind, args.port), Handler)
    print(f'Serving /ping.txt and the check page on {args.bind}:{args.port}', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
