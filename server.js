/**
 * ==========================================================================
 * FRACTIONAL-ORDER FLIGHT REVIEW - ULTRA-FAST HIGH-PERFORMANCE NODE.JS SERVER
 * Features: In-Memory RAM Caching, On-the-Fly Gzip Compression, ETag / 304 
 * Not Modified Support, Range Requests, Zero-Copy Stream Delivery, and 
 * Live Simulation API Endpoints (/api/simulate, /api/results).
 * ==========================================================================
 */

const http = require('http');
const fs = require('fs');
const path = require('path');
const zlib = require('zlib');
const { exec } = require('child_process');

const PORT = process.env.PORT || 3000;
const MAX_CACHE_SIZE_BYTES = 5 * 1024 * 1024; // 5MB max file size for RAM caching

const MIME_TYPES = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.ts': 'text/typescript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.png': 'image/png',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.svg': 'image/svg+xml',
  '.pdf': 'application/pdf',
  '.ico': 'image/x-icon',
  '.woff2': 'font/woff2',
  '.woff': 'font/woff',
  '.ttf': 'font/ttf'
};

const ramCache = new Map();

function getETag(stats) {
  return `W/"${stats.size.toString(16)}-${stats.mtimeMs.toString(16)}"`;
}

const server = http.createServer((req, res) => {
  let safeUrl = req.url.split('?')[0];

  // API Endpoint: /api/results
  if (safeUrl === '/api/results') {
    const resultsPath = path.join(__dirname, 'simulation_results.json');
    fs.readFile(resultsPath, 'utf-8', (err, data) => {
      if (err) {
        res.writeHead(500, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ error: 'Results not found. Run simulation first.' }));
      } else {
        res.writeHead(200, { 'Content-Type': 'application/json', 'Access-Control-Allow-Origin': '*' });
        res.end(data);
      }
    });
    return;
  }

  // API Endpoint: /api/simulate
  if (safeUrl === '/api/simulate') {
    const pythonBin = `C:\\Users\\saisi\\AppData\\Local\\Python\\bin\\python.exe`;
    exec(`"${pythonBin}" run_simulation.py`, { cwd: __dirname }, (error, stdout, stderr) => {
      if (error) {
        res.writeHead(500, { 'Content-Type': 'application/json' });
        res.end(JSON.stringify({ error: error.message, stderr }));
      } else {
        const resultsPath = path.join(__dirname, 'simulation_results.json');
        fs.readFile(resultsPath, 'utf-8', (err, data) => {
          res.writeHead(200, { 'Content-Type': 'application/json', 'Access-Control-Allow-Origin': '*' });
          res.end(data || JSON.stringify({ status: 'Simulation completed' }));
        });
      }
    });
    return;
  }

  if (safeUrl === '/') safeUrl = '/index.html';
  
  const filePath = path.join(__dirname, path.normalize(safeUrl).replace(/^(\.\.[\/\\])+/, ''));
  const extname = String(path.extname(filePath)).toLowerCase();
  const contentType = MIME_TYPES[extname] || 'application/octet-stream';
  const isCompressible = /text|javascript|json|svg|typescript/.test(contentType);

  fs.stat(filePath, (err, stats) => {
    if (err || !stats.isFile()) {
      res.writeHead(404, { 'Content-Type': 'text/html; charset=utf-8' });
      res.end('<h1>404 Not Found</h1>');
      return;
    }

    const etag = getETag(stats);

    if (req.headers['if-none-match'] === etag) {
      res.writeHead(304, {
        'ETag': etag,
        'Cache-Control': 'public, max-age=3600, must-revalidate'
      });
      res.end();
      return;
    }

    const rangeHeader = req.headers['range'];
    if (rangeHeader && stats.size > 0) {
      const parts = rangeHeader.replace(/bytes=/, "").split("-");
      const start = parseInt(parts[0], 10);
      const end = parts[1] ? parseInt(parts[1], 10) : stats.size - 1;

      if (start >= stats.size || end >= stats.size) {
        res.writeHead(416, { 'Content-Range': `bytes */${stats.size}` });
        res.end();
        return;
      }

      const chunksize = (end - start) + 1;
      res.writeHead(206, {
        'Content-Range': `bytes ${start}-${end}/${stats.size}`,
        'Accept-Ranges': 'bytes',
        'Content-Length': chunksize,
        'Content-Type': contentType,
        'ETag': etag,
        'Cache-Control': 'public, max-age=3600'
      });

      fs.createReadStream(filePath, { start, end }).pipe(res);
      return;
    }

    const headers = {
      'Content-Type': contentType,
      'ETag': etag,
      'Accept-Ranges': 'bytes',
      'X-Content-Type-Options': 'nosniff',
      'Cache-Control': 'public, max-age=3600, must-revalidate'
    };

    const acceptEncoding = req.headers['accept-encoding'] || '';

    if (ramCache.has(filePath)) {
      const cached = ramCache.get(filePath);
      if (cached.mtimeMs === stats.mtimeMs) {
        if (isCompressible && acceptEncoding.includes('gzip') && cached.gzip) {
          headers['Content-Encoding'] = 'gzip';
          headers['Content-Length'] = cached.gzip.length;
          res.writeHead(200, headers);
          res.end(cached.gzip);
          return;
        } else {
          headers['Content-Length'] = cached.raw.length;
          res.writeHead(200, headers);
          res.end(cached.raw);
          return;
        }
      } else {
        ramCache.delete(filePath);
      }
    }

    if (stats.size <= MAX_CACHE_SIZE_BYTES) {
      fs.readFile(filePath, (readErr, data) => {
        if (readErr) {
          res.writeHead(500);
          res.end('Server Error');
          return;
        }

        if (isCompressible && acceptEncoding.includes('gzip')) {
          zlib.gzip(data, { level: 6 }, (gzErr, gzData) => {
            if (!gzErr) {
              ramCache.set(filePath, { mtimeMs: stats.mtimeMs, raw: data, gzip: gzData });
              headers['Content-Encoding'] = 'gzip';
              headers['Content-Length'] = gzData.length;
              res.writeHead(200, headers);
              res.end(gzData);
            } else {
              headers['Content-Length'] = data.length;
              res.writeHead(200, headers);
              res.end(data);
            }
          });
        } else {
          if (isCompressible) {
            zlib.gzip(data, (gzErr, gzData) => {
              if (!gzErr) ramCache.set(filePath, { mtimeMs: stats.mtimeMs, raw: data, gzip: gzData });
            });
          }
          headers['Content-Length'] = data.length;
          res.writeHead(200, headers);
          res.end(data);
        }
      });
    } else {
      headers['Content-Length'] = stats.size;
      res.writeHead(200, headers);
      fs.createReadStream(filePath).pipe(res);
    }
  });
});

server.keepAliveTimeout = 65000;
server.headersTimeout = 66000;

server.listen(PORT, () => {
  console.log(`=======================================================`);
  console.log(`🚀 ULTRA-FAST Node.js Flight Review Server Active`);
  console.log(`📍 URL: http://localhost:${PORT}`);
  console.log(`⚡ API: http://localhost:${PORT}/api/results`);
  console.log(`=======================================================`);
});
