// Renders replay.html frame by frame, so the video never drops frames on a slow machine.
// Usage: node record.js <directory with replay.html and trace.js> <output frame directory>
const {chromium} = require('playwright');
const fs = require('fs'), path = require('path');
(async () => {
  const [dir, out] = process.argv.slice(2).map(p => path.resolve(p));
  fs.mkdirSync(out, {recursive: true});
  const browser = await chromium.launch(), fps = 30, workers = 3;
  await Promise.all(Array.from({length: workers}, async (_, w) => {
    const page = await browser.newPage();
    page.on('pageerror', e => { console.error(e); process.exit(1); });
    await page.goto('file://' + dir + '/replay.html#record');
    const n = Math.floor(await page.evaluate(() => DURATION) * fps / 1000);
    for (let i = w; i < n; i += workers) {
      const url = await page.evaluate(s => { draw(s); return c.toDataURL('image/png'); }, i * 1000 / fps);
      fs.writeFileSync(path.join(out, String(i).padStart(5, '0') + '.png'), Buffer.from(url.split(',')[1], 'base64'));
    }
  }));
  await browser.close();
})();
