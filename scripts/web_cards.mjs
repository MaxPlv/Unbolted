// Pictures of the cars for the home page, taken in the car's own page on a transparent floor:
//   node scripts/web_cards.mjs fj40        -> web/unbolted/card_fj40.webp (whole) and card_fj40_bare.webp (body off)
// Needs a fresh public/ (python3 scripts/web_site.py) and Google Chrome. Every car is seen by the same camera from the same distance,
// so the home page shows their real relative size. Run it again after the car's model changes; several cars can run side by side.
import {spawn} from 'node:child_process'; import fs from 'node:fs'; import os from 'node:os'; import path from 'node:path'; import {fileURLToPath} from 'node:url';
const WEB = path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'web', 'unbolted'), OUT = process.env.OUT || WEB, PUB = process.env.PUB || path.join(WEB, 'public');
const W = 1600, H = 1200, BOX = {w:1320, h:720}, AWAY = 9.2, TURN = 137, UP = 15;      // the picture is BOX, cut from the middle of a W x H window, 60 px above its centre
const sleep = t => new Promise(r => setTimeout(r, t)), car = process.argv[2]; if (!fs.existsSync(path.join(PUB, car || '-', 'index.html'))) { console.log('which car?'); process.exit(1); }

async function take() {
  const port = 9300 + Math.floor(Math.random() * 500), web = port + 600, prof = fs.mkdtempSync(path.join(os.tmpdir(), 'cards-'));
  const srv = spawn('python3', ['-m', 'http.server', web, '--bind', '127.0.0.1'], {cwd:PUB, stdio:'ignore'});
  const ch = spawn('/Applications/Google Chrome.app/Contents/MacOS/Google Chrome', ['--headless=new', `--remote-debugging-port=${port}`, `--user-data-dir=${prof}`, '--no-first-run', '--use-angle=metal', '--enable-gpu', 'about:blank'], {stdio:'ignore'});
  try {
    let list; for (let i = 0; i < 60 && !list; i++) { try { list = (await (await fetch(`http://127.0.0.1:${port}/json`)).json()).find(t => t.type === 'page'); } catch {} await sleep(200); }
    const ws = new WebSocket(list.webSocketDebuggerUrl); await new Promise(r => ws.onopen = r);
    let id = 0; const wait = {}; ws.onmessage = e => { const m = JSON.parse(e.data); if (m.id) wait[m.id]?.(m); };
    const send = (method, params = {}) => Promise.race([new Promise(r => { wait[++id] = r; ws.send(JSON.stringify({id, method, params})); }), sleep(20000).then(() => { throw Error(method + ' got no answer'); })]);
    const js = async x => { const r = (await send('Runtime.evaluate', {expression:x, awaitPromise:true, returnByValue:true})).result; if (!r || r.exceptionDetails) throw Error(r?.exceptionDetails.exception?.description || 'the tab is gone'); return r.result.value; };
    await send('Page.enable'); await send('Emulation.setFocusEmulationEnabled', {enabled:true});
    await send('Emulation.setDeviceMetricsOverride', {width:W, height:H, deviceScaleFactor:1, mobile:false}); await send('Emulation.setEmulatedMedia', {features:[{name:'prefers-color-scheme', value:'light'}]});
    await send('Emulation.setDefaultBackgroundColorOverride', {color:{r:0, g:0, b:0, a:0}});
    const data = JSON.parse(fs.readFileSync(path.join(PUB, 'assets', fs.readdirSync(path.join(PUB, 'assets')).find(f => f.startsWith(car + '.') && f.endsWith('.json')))));
    const {parts, base = 'chassis'} = data, cut = parts.find(p => p.k === (base === 'chassis' ? 'trn_propshaft_F' : 'wheel_FL')).s;
    const body = parts.filter(p => p.p === -1 && p.s < cut && !(base === 'chassis' && p.k.startsWith('bumper_'))).map(p => p.k);      // what stands on the frame; the bumpers are bolted to it. A car without a frame: all that leaves before the wheels
    await send('Page.navigate', {url:`http://127.0.0.1:${web}/${car}/`}); await sleep(500);
    for (let i = 0; !(await js(`!!window[${JSON.stringify(car)}]`)); i++) { if (i === 100) throw Error('the page did not open'); await sleep(200); }
    await js(`document.head.insertAdjacentHTML('beforeend', '<style>html,body{background:none!important}body>*:not(#view){visibility:hidden!important}</style>')`);
    const look = far => js(`${car}.look('${base}', ${TURN}, ${UP}, ${far}); new Promise(r => setTimeout(r, 1200)).then(() => ${car}.state().d)`);
    const far = AWAY / await look(1), d = await look(far);
    const shoot = async name => {
      for (let i = 0; i < 60 && (await js(`${car}.state().shots`)) < 24; i++) await sleep(200);
      const r = await send('Page.captureScreenshot', {format:'webp', quality:86, clip:{x:(W - BOX.w) / 2, y:(H - BOX.h) / 2 - 60, width:BOX.w, height:BOX.h, scale:1}}), b = Buffer.from(r.result.data, 'base64');
      if (b.length < 25000 || b.toString('latin1', 12, 16) !== 'VP8X') throw Error(`empty picture, ${b.length} bytes`);      // a busy graphics card can drop the page's 3D
      fs.writeFileSync(path.join(OUT, `card_${car}${name}.webp`), b); console.log(`card_${car}${name}.webp`, b.length, 'bytes, seen from', d.toFixed(2), 'm');
    };
    await shoot('');
    await js(`${JSON.stringify(body)}.forEach(k => { ${car}.pick(k); document.getElementById('hide').click(); }); new Promise(r => setTimeout(r, 1500))`); await look(far);
    await shoot('_bare');
  } finally { ch.kill(); srv.kill(); await sleep(500); fs.rmSync(prof, {recursive:true, force:true, maxRetries:5, retryDelay:200}); }
}
for (let i = 1; i <= 4; i++) try { await take(); process.exit(0); } catch (e) { console.log(car, 'try', i, String(e.message).split('\n')[0]); }      // a new browser every time: Chrome refuses 3D to a page that lost it once
process.exit(1);
