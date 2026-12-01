// Step 1: download the Mount Panorama raceway ways from OpenStreetMap (Overpass API) into cache/osm.json.
// Data (c) OpenStreetMap contributors, ODbL 1.0.  Usage: node tools/trackgen/fetch_osm.mjs
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const here = path.dirname(fileURLToPath(import.meta.url));
const cache = path.join(here, 'cache');
fs.mkdirSync(cache, { recursive: true });

const bbox = '-33.465,149.535,-33.42,149.575';
const q = `[out:json][timeout:90];
(
  way["highway"="raceway"](${bbox});
  relation["name"~"Mount Panorama"];
  way["name"~"Mount Panorama|Conrod|Pit Straight|Mountain Straight"](${bbox});
  way["barrier"~"wall|fence|guard_rail|jersey_barrier"](${bbox});
);
out body; >; out skel qt;`;

const urls = ['https://overpass-api.de/api/interpreter', 'https://overpass.private.coffee/api/interpreter',
              'https://maps.mail.ru/osm/tools/overpass/api/interpreter', 'https://overpass.kumi.systems/api/interpreter'];
for (let attempt = 0; attempt < 2; attempt++) for (const u of urls) {
  try {
    const r = await fetch(u, { method: 'POST', headers: { 'Content-Type': 'application/x-www-form-urlencoded', 'User-Agent': 'trackgen/0.1' },
                               body: 'data=' + encodeURIComponent(q), signal: AbortSignal.timeout(60000) });
    if (!r.ok) { console.log(u, r.status); continue; }
    const txt = await r.text();
    fs.writeFileSync(path.join(cache, 'osm.json'), txt);
    const j = JSON.parse(txt);
    console.log('ok', u, j.elements.length, 'elements');
    process.exit(0);
  } catch (e) { console.log(u, e.message); }
}
process.exit(1);
