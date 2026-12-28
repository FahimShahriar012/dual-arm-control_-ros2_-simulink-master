#!/usr/bin/env python3
"""Persistent line-based TCP echo test. No robot control interfaces."""
import argparse
from socketserver import StreamRequestHandler, TCPServer


class Receiver(StreamRequestHandler):
    def handle(self):
        while True:
            line = self.rfile.readline(257)
            if not line:
                return
            if len(line) > 256 or not line.endswith(b'\n'):
                self.wfile.write(b'ERR invalid frame\n')
                return
            reply = b'ACK 1\n' if line.rstrip(b'\r\n') == b'1' else b'ERR unsupported command\n'
            self.wfile.write(reply)
            if reply == b'ACK 1\n':
                print(f'{self.client_address[0]}:{self.client_address[1]} RX 1 TX ACK 1', flush=True)


class Server(TCPServer):
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bind', default='192.168.1.99')
    parser.add_argument('--port', type=int, default=26102)
    args = parser.parse_args()
    with Server((args.bind, args.port), Receiver) as server:
        print(f'Listening on {args.bind}:{server.server_address[1]}', flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
