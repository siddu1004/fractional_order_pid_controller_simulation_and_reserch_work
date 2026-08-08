"""
==========================================================================
FRACTIONAL-ORDER FLIGHT REVIEW - ULTRA-FAST PYTHON HTTP SERVER
Features: Multithreading, In-Memory RAM Cache, Gzip Compression, 
ETag / 304 Not Modified, Byte-Range Requests, and API Endpoints.
==========================================================================
"""

import os
import sys
import time
import gzip
import json
import subprocess
import mimetypes
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn

PORT = int(os.environ.get('PORT', 3000))
DIRECTORY = os.path.dirname(os.path.abspath(__file__))

MIME_MAP = {
    '.html': 'text/html; charset=utf-8',
    '.css': 'text/css; charset=utf-8',
    '.js': 'text/javascript; charset=utf-8',
    '.ts': 'text/typescript; charset=utf-8',
    '.json': 'application/json; charset=utf-8',
    '.png': 'image/png',
    '.jpg': 'image/jpeg',
    '.svg': 'image/svg+xml',
    '.pdf': 'application/pdf',
    '.ico': 'image/x-icon',
    '.woff2': 'font/woff2',
}

RAM_CACHE = {}  # filepath -> dict(mtime, raw, gz)

class FastHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, format, *args):
        pass  # Quiet logging for maximum performance

    def do_GET(self):
        url_path = self.path.split('?')[0]

        # API Endpoint: /api/results
        if url_path == '/api/results':
            res_file = os.path.join(DIRECTORY, 'simulation_results.json')
            if os.path.isfile(res_file):
                with open(res_file, 'rb') as f:
                    data = f.read()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Access-Control-Allow-Origin', '*')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            else:
                self.send_error(500, "simulation_results.json not found")
            return

        # API Endpoint: /api/simulate
        if url_path == '/api/simulate':
            try:
                subprocess.run([sys.executable, 'run_simulation.py'], cwd=DIRECTORY, check=True)
                res_file = os.path.join(DIRECTORY, 'simulation_results.json')
                with open(res_file, 'rb') as f:
                    data = f.read()
                self.send_response(200)
                self.send_header('Content-Type', 'application/json; charset=utf-8')
                self.send_header('Access-Control-Allow-Origin', '*')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            except Exception as e:
                self.send_error(500, str(e))
            return

        if url_path == '/':
            url_path = '/index.html'

        rel_path = url_path.lstrip('/')
        full_path = os.path.normpath(os.path.join(DIRECTORY, rel_path))

        if not full_path.startswith(DIRECTORY) or not os.path.isfile(full_path):
            self.send_error(404, "File Not Found")
            return

        stat = os.stat(full_path)
        mtime = stat.st_mtime
        file_size = stat.st_size
        etag = f'W/"{hex(int(mtime))}-{hex(file_size)}"'

        # 304 Not Modified
        if self.headers.get('If-None-Match') == etag:
            self.send_response(304)
            self.send_header('ETag', etag)
            self.send_header('Cache-Control', 'public, max-age=3600, must-revalidate')
            self.end_headers()
            return

        ext = os.path.splitext(full_path)[1].lower()
        content_type = MIME_MAP.get(ext, mimetypes.guess_type(full_path)[0] or 'application/octet-stream')
        is_text = any(t in content_type for t in ['html', 'css', 'javascript', 'json', 'xml', 'svg'])
        accept_gzip = 'gzip' in self.headers.get('Accept-Encoding', '')

        # Handle RAM Cache
        cached = RAM_CACHE.get(full_path)
        if cached and cached['mtime'] == mtime:
            raw_data = cached['raw']
            gz_data = cached['gz']
        else:
            with open(full_path, 'rb') as f:
                raw_data = f.read()
            gz_data = gzip.compress(raw_data, compresslevel=6) if (is_text and len(raw_data) > 100) else None
            if file_size < 5 * 1024 * 1024:
                RAM_CACHE[full_path] = {'mtime': mtime, 'raw': raw_data, 'gz': gz_data}

        # Check Byte Range
        range_hdr = self.headers.get('Range')
        if range_hdr and range_hdr.startswith('bytes='):
            try:
                r_spec = range_hdr[6:].split('-')
                start = int(r_spec[0])
                end = int(r_spec[1]) if r_spec[1] else file_size - 1
                if start < file_size and end < file_size:
                    chunk = raw_data[start:end+1]
                    self.send_response(206)
                    self.send_header('Content-Type', content_type)
                    self.send_header('Content-Range', f'bytes {start}-{end}/{file_size}')
                    self.send_header('Content-Length', str(len(chunk)))
                    self.send_header('ETag', etag)
                    self.send_header('Accept-Ranges', 'bytes')
                    self.end_headers()
                    self.wfile.write(chunk)
                    return
            except Exception:
                pass

        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('ETag', etag)
        self.send_header('Accept-Ranges', 'bytes')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Cache-Control', 'public, max-age=3600, must-revalidate')

        if is_text and accept_gzip and gz_data:
            self.send_header('Content-Encoding', 'gzip')
            self.send_header('Content-Length', str(len(gz_data)))
            self.end_headers()
            self.wfile.write(gz_data)
        else:
            self.send_header('Content-Length', str(len(raw_data)))
            self.end_headers()
            self.wfile.write(raw_data)

class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True

if __name__ == '__main__':
    server = ThreadedHTTPServer(('0.0.0.0', PORT), FastHandler)
    print("=======================================================")
    print(f"ULTRA-FAST Python Flight Review Server Active")
    print(f"URL: http://localhost:{PORT}")
    print(f"API: http://localhost:{PORT}/api/results")
    print("=======================================================")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nServer stopped.")
