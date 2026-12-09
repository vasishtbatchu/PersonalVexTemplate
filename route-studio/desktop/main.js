// 4610J Route Studio desktop app: serves the bundled page from a private local server and opens it.
const { app, BrowserWindow, shell } = require('electron');
const http = require('http'), fs = require('fs'), path = require('path');
const ROOT = path.join(__dirname, 'app');
const TYPES = { '.html': 'text/html', '.js': 'application/javascript', '.json': 'application/json', '.txt': 'text/plain', '.wasm': 'application/wasm' };
function serve() {
  return new Promise(ok => {
    const srv = http.createServer((req, res) => {
      const rel = decodeURIComponent(req.url.split('?')[0]).replace(/^\/+/, '') || 'index.html';
      const file = path.normalize(path.join(ROOT, rel));
      if (!file.startsWith(ROOT)) { res.writeHead(403); return res.end(); }
      fs.readFile(file, (err, data) => {
        if (err) { res.writeHead(404); return res.end('not found'); }
        res.writeHead(200, { 'Content-Type': TYPES[path.extname(file)] || 'application/octet-stream', 'Content-Length': data.length });
        res.end(data);
      });
    });
    srv.listen(47610, '127.0.0.1', () => ok(47610));   // fixed port: saved routines live in storage tied to this address
  });
}
if (!app.requestSingleInstanceLock()) app.quit();
app.on('second-instance', () => { const w = BrowserWindow.getAllWindows()[0]; if (w) { if (w.isMinimized()) w.restore(); w.focus(); } });
app.whenReady().then(async () => {
  const port = await serve();
  const win = new BrowserWindow({ width: 1440, height: 900, title: '4610J Route Studio', backgroundColor: '#16181b', autoHideMenuBar: true, icon: path.join(__dirname, 'app', 'icon.png') });
  win.webContents.setWindowOpenHandler(({ url }) => { shell.openExternal(url); return { action: 'deny' }; });
  win.loadURL(`http://127.0.0.1:${port}/index.html`);
});
app.on('window-all-closed', () => app.quit());
