const path = require('node:path');
const { pathToFileURL } = require('node:url');
const { app, BrowserWindow, dialog, shell } = require('electron');

let serverInfo = null;
let mainWindow = null;
let isShuttingDown = false;

function parseCliOptions(argv) {
  let host = process.env.A2UI_HOST || undefined;
  let port = process.env.A2UI_PORT ? Number(process.env.A2UI_PORT) : undefined;
  for (const arg of argv) {
    if (arg.startsWith('--host=')) {
      host = arg.slice(7).trim() || undefined;
    } else if (arg === '--lan') {
      host = '0.0.0.0';
    } else if (arg.startsWith('--port=')) {
      const parsed = Number(arg.slice(7).trim());
      if (Number.isFinite(parsed) && parsed >= 0) port = parsed;
    }
  }
  return { host, port };
}

function attachWindowShortcuts(win) {
  win.webContents.on('before-input-event', (event, input) => {
    if (input.type !== 'keyDown') return;
    const isDevTools =
      input.key === 'F12' ||
      ((input.control || input.meta) && input.shift && input.key.toLowerCase() === 'i');
    if (isDevTools) {
      event.preventDefault();
      if (win.webContents.isDevToolsOpened()) {
        win.webContents.closeDevTools();
      } else {
        win.webContents.openDevTools({ mode: 'detach' });
      }
      return;
    }
    const isReload =
      input.key === 'F5' ||
      ((input.control || input.meta) && !input.shift && input.key.toLowerCase() === 'r');
    if (isReload) {
      event.preventDefault();
      win.webContents.reload();
    }
  });
}

function attachWindowOpenHandler(win, originUrl) {
  const baseOrigin = new URL(originUrl).origin;
  win.webContents.setWindowOpenHandler(({ url }) => {
    try {
      const target = new URL(url);
      if (target.origin === baseOrigin) {
        return {
          action: 'allow',
          overrideBrowserWindowOptions: {
            width: 1280,
            height: 840,
            minWidth: 800,
            minHeight: 560,
            backgroundColor: '#0b0f17',
            autoHideMenuBar: true,
          },
        };
      }
      if (target.protocol === 'http:' || target.protocol === 'https:') {
        void shell.openExternal(url);
      }
    } catch {
      // Ignore malformed URLs
    }
    return { action: 'deny' };
  });
}

function createMainWindow(url) {
  const win = new BrowserWindow({
    width: 1440,
    height: 920,
    minWidth: 1024,
    minHeight: 680,
    backgroundColor: '#0b0f17',
    autoHideMenuBar: true,
    title: 'WildIsaac × TRON1B · A2UI v2',
    show: false,
    webPreferences: {
      contextIsolation: true,
      nodeIntegration: false,
    },
  });

  attachWindowOpenHandler(win, url);
  attachWindowShortcuts(win);

  win.once('ready-to-show', () => {
    win.show();
  });

  win.on('closed', () => {
    if (mainWindow === win) {
      mainWindow = null;
    }
  });

  void win.loadURL(url);
  return win;
}

async function stopServer() {
  if (!serverInfo) return;
  const current = serverInfo;
  serverInfo = null;
  try {
    await current.close();
  } catch {
    // Ignore close errors during shutdown
  }
}

const gotSingleInstanceLock = app.requestSingleInstanceLock();
if (!gotSingleInstanceLock) {
  app.quit();
} else {
  app.on('second-instance', () => {
    if (mainWindow) {
      if (mainWindow.isMinimized()) mainWindow.restore();
      mainWindow.focus();
    }
  });

  app.whenReady().then(async () => {
    try {
      const { host, port } = parseCliOptions(process.argv);
      const serverModuleUrl = pathToFileURL(path.join(__dirname, 'server.mjs')).href;
      const { startServer } = await import(serverModuleUrl);

      serverInfo = await startServer({
        distDir: path.join(__dirname, 'dist'),
        host,
        port,
      });

      mainWindow = createMainWindow(serverInfo.url);

      app.on('browser-window-created', (_event, childWin) => {
        if (childWin !== mainWindow && serverInfo) {
          attachWindowOpenHandler(childWin, serverInfo.url);
          attachWindowShortcuts(childWin);
        }
      });

      app.on('activate', () => {
        if (BrowserWindow.getAllWindows().length === 0 && serverInfo) {
          mainWindow = createMainWindow(serverInfo.url);
        }
      });
    } catch (err) {
      const msg = err instanceof Error ? err.stack || err.message : String(err);
      dialog.showErrorBox('A2UI Terminal v2 启动失败', msg);
      await stopServer();
      app.exit(1);
    }
  });

  app.on('before-quit', (event) => {
    if (serverInfo && !isShuttingDown) {
      isShuttingDown = true;
      event.preventDefault();
      void stopServer().finally(() => {
        app.quit();
      });
    }
  });

  app.on('window-all-closed', () => {
    if (process.platform !== 'darwin') {
      app.quit();
    }
  });
}
