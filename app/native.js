/* Braccio desktop adapter.
 *
 * In the Tauri desktop app this gives the page real files: native open and
 * save dialogs, .braccio project files at real paths, a recent-files list,
 * a Documents/Braccio default folder, direct .nc export, a close guard and
 * update checks. In a plain browser `BraccioNative.isDesktop` is false and the
 * page keeps using downloads and file inputs, so the web version is unchanged.
 */
(function (root) {
  'use strict';
  const T = root.__TAURI__;
  const isDesktop = !!(T && T.core && T.core.invoke && T.dialog);
  const RECENT_KEY = 'braccio-recent-files';
  const CURRENT_KEY = 'braccio-current-file';
  const EXPORT_DIR_KEY = 'braccio-export-dir';
  const RECENT_MAX = 10;
  const PROJECT_EXT = 'braccio';
  // Auto-updates are off while the repo is private (GitHub won't serve private
  // release files to the app). See README, "Turning on auto-updates".
  const UPDATES_ENABLED = false;

  const store = {
    get(k, d) { try { const v = localStorage.getItem(k); return v == null ? d : JSON.parse(v); } catch (e) { return d; } },
    set(k, v) { try { if (v == null) localStorage.removeItem(k); else localStorage.setItem(k, JSON.stringify(v)); } catch (e) { } }
  };

  const baseName = p => String(p || '').split(/[\\/]/).pop();
  const dirName = p => { const s = String(p || ''); const i = Math.max(s.lastIndexOf('/'), s.lastIndexOf('\\')); return i > 0 ? s.slice(0, i) : ''; };
  const sep = p => (String(p).includes('\\') ? '\\' : '/');
  const join = (dir, name) => (dir ? dir.replace(/[\\/]+$/, '') + sep(dir) + name : name);
  const withExt = (name, ext) => (new RegExp('\\.' + ext + '$', 'i').test(name) ? name : name.replace(/\.[a-z0-9]+$/i, '') + '.' + ext);

  if (!isDesktop) {
    root.BraccioNative = { isDesktop: false, baseName };
    return;
  }

  const invoke = (cmd, args) => T.core.invoke(cmd, args);
  const dialog = T.dialog;
  let currentPath = store.get(CURRENT_KEY, null);
  let defaultDirP = null;
  const defaultDir = () => (defaultDirP = defaultDirP || invoke('default_dir').catch(() => ''));

  /* ---------- recent files ---------- */
  function recent() { const r = store.get(RECENT_KEY, []); return Array.isArray(r) ? r.filter(x => typeof x === 'string') : []; }
  function addRecent(path) {
    const r = recent().filter(p => p.toLowerCase() !== path.toLowerCase());
    r.unshift(path); store.set(RECENT_KEY, r.slice(0, RECENT_MAX));
  }
  function forgetRecent(path) { store.set(RECENT_KEY, recent().filter(p => p !== path)); }
  function clearRecent() { store.set(RECENT_KEY, []); }

  function setCurrent(path) { currentPath = path || null; store.set(CURRENT_KEY, currentPath); if (path) addRecent(path); }

  /* ---------- open ---------- */
  // Returns { path, name, text } or null when the user cancels.
  async function openProject() {
    const start = currentPath ? dirName(currentPath) : await defaultDir();
    const path = await dialog.open({
      title: 'Open a Braccio project',
      defaultPath: start || undefined,
      multiple: false, directory: false,
      filters: [{ name: 'Braccio project', extensions: [PROJECT_EXT, 'json'] }]
    });
    if (!path) return null;
    return readPath(typeof path === 'string' ? path : path.path);
  }
  async function readPath(path) {
    const text = await invoke('read_text', { path });
    return { path, name: baseName(path), text };
  }
  async function exists(path) { try { return await invoke('file_exists', { path }); } catch (e) { return false; } }

  /* ---------- save ---------- */
  // Saves to the current file, or asks where when there is none (or saveAs).
  // Returns { path, name } or null when the user cancels.
  async function saveProject(text, suggestedName, opts) {
    let path = (opts && opts.saveAs) ? null : currentPath;
    if (!path) {
      const dir = currentPath ? dirName(currentPath) : await defaultDir();
      path = await dialog.save({
        title: 'Save Braccio project',
        defaultPath: join(dir, withExt(suggestedName || 'untitled', PROJECT_EXT)),
        filters: [{ name: 'Braccio project', extensions: [PROJECT_EXT] }]
      });
      if (!path) return null;
      if (!/\.(braccio|json)$/i.test(path)) path = withExt(path, PROJECT_EXT);
    }
    await invoke('write_text', { path, contents: text });
    setCurrent(path);
    return { path, name: baseName(path) };
  }

  // G-code straight to a .nc file. Remembers the folder you last exported to.
  async function exportGcode(text, suggestedName) {
    const dir = store.get(EXPORT_DIR_KEY, null) || (currentPath ? dirName(currentPath) : await defaultDir());
    let path = await dialog.save({
      title: 'Export G-code',
      defaultPath: join(dir, withExt(suggestedName || 'job', 'nc')),
      filters: [{ name: 'G-code', extensions: ['nc', 'gcode', 'ngc', 'tap'] }]
    });
    if (!path) return null;
    if (!/\.(nc|gcode|ngc|tap|txt)$/i.test(path)) path = withExt(path, 'nc');
    await invoke('write_text', { path, contents: text });
    store.set(EXPORT_DIR_KEY, dirName(path));
    return { path, name: baseName(path) };
  }

  /* ---------- window ---------- */
  const win = () => (T.window && T.window.getCurrentWindow ? T.window.getCurrentWindow() : null);
  function setTitle(projectName, dirty) {
    const w = win(); if (!w) return;
    const file = currentPath ? baseName(currentPath) : (projectName || 'Untitled');
    w.setTitle(`${dirty ? '• ' : ''}${file} — Braccio`).catch(() => { });
  }
  // isDirty() is asked when the user closes the window.
  function guardClose(isDirty) {
    const w = win(); if (!w || !w.onCloseRequested) return;
    w.onCloseRequested(async e => {
      if (!isDirty()) return;
      e.preventDefault();
      const ok = await dialog.ask('Your latest changes are not saved to a file. Close Braccio anyway?\n\n(Braccio keeps a working copy, so it will still be here next time.)',
        { title: 'Unsaved changes', kind: 'warning', okLabel: 'Close', cancelLabel: 'Keep working' });
      if (ok) w.destroy();
    }).catch(() => { });
  }

  // Files double-clicked in Explorer/Finder, at launch or while running.
  function onOpenRequest(handler) {
    const drain = async () => {
      let files = [];
      try { files = await invoke('take_opened_files'); } catch (e) { }
      for (const f of files) handler(f);
    };
    if (T.event && T.event.listen) T.event.listen('braccio://open-files', drain).catch(() => { });
    drain();
  }

  /* ---------- updates ---------- */
  function updateBar(text, actionLabel, action) {
    let bar = document.getElementById('braccio-update');
    if (!bar) {
      bar = document.createElement('div'); bar.id = 'braccio-update'; bar.setAttribute('role', 'status');
      bar.style.cssText = 'position:fixed;right:16px;bottom:16px;z-index:50;display:flex;gap:10px;align-items:center;padding:10px 12px;border-radius:10px;font:500 13px Inter,system-ui,sans-serif;background:var(--raised,#fbf7f0);color:var(--fg,#2A211B);border:1px solid var(--line,#dccbb0);box-shadow:0 6px 24px rgba(0,0,0,.18)';
      document.body.appendChild(bar);
    }
    bar.textContent = '';
    const span = document.createElement('span'); span.textContent = text; bar.appendChild(span);
    if (actionLabel) {
      const b = document.createElement('button'); b.className = 'btn primary'; b.textContent = actionLabel; b.onclick = action; bar.appendChild(b);
    }
    const x = document.createElement('button'); x.className = 'btn'; x.textContent = 'Later'; x.onclick = () => bar.remove(); bar.appendChild(x);
  }
  async function checkForUpdates(opts) {
    const quiet = !opts || opts.quiet !== false;
    if (!UPDATES_ENABLED || !T.updater || !T.updater.check) return null;
    let update = null;
    try { update = await T.updater.check(); }
    catch (e) { if (!quiet) updateBar('Could not check for updates right now.'); return null; }
    if (!update) { if (!quiet) updateBar('Braccio is up to date.'); return null; }
    updateBar(`Braccio ${update.version} is ready.`, 'Install and restart', async () => {
      updateBar('Downloading the update…');
      try {
        await update.downloadAndInstall();
        if (T.process && T.process.relaunch) await T.process.relaunch();
      } catch (e) { updateBar('The update did not install. Try again later.'); }
    });
    return update;
  }

  root.BraccioNative = {
    isDesktop: true, baseName,
    get currentPath() { return currentPath; }, setCurrent,
    openProject, readPath, exists, saveProject, exportGcode,
    recent, forgetRecent, clearRecent,
    setTitle, guardClose, onOpenRequest, checkForUpdates
  };
})(window);
