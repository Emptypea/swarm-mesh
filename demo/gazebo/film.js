// Draws the network over the Gazebo footage, frame by frame.
// Usage: node film.js <recording> <world dir> <trace.js> <output frames>
const {chromium} = require('playwright');
const fs = require('fs'), http = require('http'), path = require('path');
const [rec, world, trace, out] = process.argv.slice(2).map(p => path.resolve(p));

const poses = {1: [[0, 0, -70, 3]]}, frames = {};
for (const line of fs.readFileSync(path.join(rec, 'poses.csv'), 'utf8').trim().split('\n')) {
  const [t, id, ...p] = line.split(',').map(Number);
  (poses[id] ??= []).push([t * 1000, ...p]);
}
for (const cam of ['wide', 'launch', 'relay']) frames[cam] = fs.readdirSync(path.join(rec, cam)).sort().map(f => [parseInt(f, 10), f]);
const data = `const POSES=${JSON.stringify(poses)},FRAMES=${JSON.stringify(frames)},CAMERA=${fs.readFileSync(path.join(world, 'camera.json'))};`;

const server = http.createServer((q, r) => {
  if (q.url === '/') { r.setHeader('Content-Type', 'text/html'); return r.end(fs.readFileSync(path.join(__dirname, 'film.html'))); }
  if (q.url === '/data.js') return r.end(data);
  if (q.url === '/trace.js') return r.end(fs.readFileSync(trace));
  const m = q.url.match(/^\/rec\/(\w+)\/(\d+\.jpg)$/);
  if (!m) { r.statusCode = 404; return r.end(); }
  fs.createReadStream(path.join(rec, m[1], m[2])).on('error', () => r.destroy()).pipe(r);
}).listen(0, '127.0.0.1', async () => {
  fs.mkdirSync(out, {recursive: true});
  const browser = await chromium.launch(), fps = 30, only = process.env.ONLY?.split(',').map(Number);
  await Promise.all([0, 1, 2].map(async w => {
    const page = await browser.newPage();
    page.on('pageerror', e => { console.error(e); process.exit(1); });
    await page.goto(`http://127.0.0.1:${server.address().port}/`);
    const n = Math.floor(await page.evaluate(() => DURATION) * fps / 1000);
    if (!w) console.log(n, 'frames');
    for (let i = w; i < n; i += 3) {
      if (only && !only.includes(i)) continue;
      const url = await page.evaluate(async s => { await draw(s); return c.toDataURL('image/jpeg', .96); }, i * 1000 / fps);
      fs.writeFileSync(path.join(out, String(i).padStart(5, '0') + '.jpg'), Buffer.from(url.split(',')[1], 'base64'));
    }
  }));
  await browser.close();
  server.close();
});
