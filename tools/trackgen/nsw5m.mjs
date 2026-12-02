// NSW Spatial Services 5 m elevation (state-wide DEM from stereo imagery), fetched from the public
// ArcGIS ImageServer as uncompressed float32 GeoTIFF tiles in Web Mercator (EPSG:3857) at the service's
// native 5 m (mercator) pixel, so the server never resamples. Tiles are cached in cache/nsw5m_*.tif.
//   Licence: CC BY 4.0, (c) Spatial Services, NSW Department of Customer Service (service: "DFSI 2019").
// Heights are AHD metres (orthometric). Returns a sampler over lat/lon (bicubic).
import fs from 'node:fs';
import path from 'node:path';
import { cacheDir, sleep } from './lib.mjs';
import { readTiff } from './dem_local.mjs';

const SERVICE = 'https://maps1.six.nsw.gov.au/arcgis/rest/services/public/NSW_5M_Elevation/ImageServer/exportImage';
const RM = 6378137, PX = 5, TILE = 500;
export const merc = (lat, lon) => [lon * Math.PI / 180 * RM, Math.log(Math.tan(Math.PI / 4 + lat * Math.PI / 360)) * RM];

async function fetchTile(x0, y0, w, h) {
  const f = path.join(cacheDir, `nsw5m_${Math.round(x0)}_${Math.round(y0)}_${w}x${h}.tif`);
  if (fs.existsSync(f)) return fs.readFileSync(f);
  const bbox = [x0, y0, x0 + w * PX, y0 + h * PX].join(',');
  const url = `${SERVICE}?bbox=${bbox}&bboxSR=3857&imageSR=3857&size=${w},${h}&format=tiff&pixelType=F32&compression=None` +
              `&noData=-9999&interpolation=RSP_NearestNeighbor&f=image`;
  for (let tries = 0; ; tries++) {
    try {
      const r = await fetch(url, { signal: AbortSignal.timeout(180000) });
      const b = Buffer.from(await r.arrayBuffer());
      if (r.ok && b.length > w * h * 4 && b.readUInt16LE(0) === 0x4949) { fs.writeFileSync(f, b); return b; }
      console.log(`  nsw5m tile: HTTP ${r.status}, ${b.length} bytes; retrying`);
    } catch (e) { console.log('  nsw5m tile: ' + e.message); }
    if (tries > 4) throw new Error('NSW 5 m DEM fetch failed (network?)');
    await sleep(4000 * (tries + 1));
  }
}

// bounds: {latMin, latMax, lonMin, lonMax}. -> { sample(lat, lon) -> AHD m (NaN outside / nodata), cell (ground m) }
export async function loadNsw5m(bounds) {
  const [ax, ay] = merc(bounds.latMin, bounds.lonMin), [bx, by] = merc(bounds.latMax, bounds.lonMax);
  // snap to the service's pixel grid (origin of the full extent) so every request is pixel-aligned
  const X0 = 15696048.2030000002, Y1 = -3248629.9388000015;
  const gx0 = X0 + Math.floor((Math.min(ax, bx) - X0) / PX) * PX, gy1 = Y1 - Math.floor((Y1 - Math.max(ay, by)) / PX) * PX;
  const W = Math.ceil((Math.max(ax, bx) - gx0) / PX) + 1, H = Math.ceil((gy1 - Math.min(ay, by)) / PX) + 1;
  const grid = new Float32Array(W * H).fill(NaN);
  let n = 0; const nt = Math.ceil(W / TILE) * Math.ceil(H / TILE);
  for (let ty = 0; ty < H; ty += TILE) for (let tx = 0; tx < W; tx += TILE) {
    const w = Math.min(TILE, W - tx), h = Math.min(TILE, H - ty);
    const buf = await fetchTile(gx0 + tx * PX, gy1 - (ty + h) * PX, w, h);
    const t = readTiff(buf);
    if (t.width !== w || t.height !== h) throw new Error(`nsw5m tile size ${t.width}x${t.height} != ${w}x${h}`);
    for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) {
      const v = t.data[j * w + i];
      grid[(ty + j) * W + tx + i] = (v < -1000 || v > 5000 || (t.nodata !== null && v === t.nodata)) ? NaN : v;
    }
    n++; process.stdout.write(`  NSW 5 m DEM tile ${n}/${nt}\r`);
  }
  process.stdout.write('\n');
  // pixel (i, j) covers [gx0 + i PX, +PX] x [gy1 - (j+1) PX, gy1 - j PX]; centre at +0.5
  const at = (i, j) => grid[Math.min(H - 1, Math.max(0, j)) * W + Math.min(W - 1, Math.max(0, i))];
  const cub = (p0, p1, p2, p3, t) => p1 + 0.5 * t * (p2 - p0 + t * (2 * p0 - 5 * p1 + 4 * p2 - p3 + t * (3 * (p1 - p2) + p3 - p0)));
  return {
    cell: PX * Math.cos(((bounds.latMin + bounds.latMax) / 2) * Math.PI / 180),
    size: [W, H],
    sample(lat, lon) {
      const [x, y] = merc(lat, lon);
      const fx = (x - gx0) / PX - 0.5, fy = (gy1 - y) / PX - 0.5;
      const i = Math.floor(fx), j = Math.floor(fy), u = fx - i, v = fy - j;
      if (i < 1 || j < 1 || i > W - 3 || j > H - 3) return NaN;
      const r = [];
      for (let k = -1; k <= 2; k++) r.push(cub(at(i - 1, j + k), at(i, j + k), at(i + 1, j + k), at(i + 2, j + k), u));
      return cub(r[0], r[1], r[2], r[3], v); // NaN propagates from any nodata neighbour
    },
  };
}
