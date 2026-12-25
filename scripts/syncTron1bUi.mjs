import { copyFileSync, mkdirSync, readdirSync, readFileSync, rmSync, statSync, writeFileSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const PROJECT_ROOT = path.resolve(__dirname, '..');
const TRON_WEB_DIR = '/Users/macbook/.local/share/tron1b-viewer/web';
const TRON_MISSION = '/Users/macbook/.local/share/tron1b-viewer/mission.json';
const CORRIDOR_HTML = '/Users/macbook/.local/share/corridor-a2ui-live/index.html';
const OUT_DIR = path.join(PROJECT_ROOT, 'public', 'tron1b');

rmSync(OUT_DIR, { recursive: true, force: true });
mkdirSync(OUT_DIR, { recursive: true });

const webEntries = readdirSync(TRON_WEB_DIR);
for (const name of webEntries) {
  if (name === '.DS_Store') continue;
  const srcPath = path.join(TRON_WEB_DIR, name);
  if (statSync(srcPath).isFile()) {
    copyFileSync(srcPath, path.join(OUT_DIR, name));
  }
}

copyFileSync(TRON_MISSION, path.join(OUT_DIR, 'mission.json'));
copyFileSync(CORRIDOR_HTML, path.join(OUT_DIR, 'corridor_a2ui.html'));

const stagedFiles = readdirSync(OUT_DIR);
const bundledHtml = new Set(stagedFiles.filter((f) => f.endsWith('.html')));
const bundledJs = new Set(stagedFiles.filter((f) => f.endsWith('.js')));

function escapeRegex(s) {
  return s.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
}

function rewriteHtml(content) {
  let out = content;
  // Rewrite root href="/" and href="/index.html" to "/tron1b/index.html"
  out = out.replace(/href=(["'])\/(?:index\.html)?\1/g, 'href=$1/tron1b/index.html$1');

  // Rewrite bundled html links href="/<name>.html"
  for (const htmlFile of bundledHtml) {
    const re = new RegExp(`href=(["'])\\/${escapeRegex(htmlFile)}([?#][^"']*)?\\1`, 'g');
    out = out.replace(re, (_, q, suffix = '') => `href=${q}/tron1b/${htmlFile}${suffix}${q}`);
  }

  // Rewrite bundled js script tags src="/<name>.js"
  for (const jsFile of bundledJs) {
    const re = new RegExp(`src=(["'])\\/${escapeRegex(jsFile)}([?#][^"']*)?\\1`, 'g');
    out = out.replace(re, (_, q, suffix = '') => `src=${q}/tron1b/${jsFile}${suffix}${q}`);
  }

  // Keep internal /tron1b/ links inside the embedded iframe instead of popping new tabs
  out = out.replace(
    /(<a\b[^>]*\bhref=(["'])\/tron1b\/[^"']+\2[^>]*?)\s+target=(["'])_blank\3([^>]*>)/gi,
    '$1$4'
  );
  out = out.replace(
    /(<a\b[^>]*?)\s+target=(["'])_blank\2([^>]*\bhref=(["'])\/tron1b\/[^"']+\4[^>]*>)/gi,
    '$1$3'
  );
  return out;
}

function rewriteJs(content) {
  let out = content;
  for (const htmlFile of bundledHtml) {
    const re = new RegExp(`(["'])\\/${escapeRegex(htmlFile)}\\1`, 'g');
    out = out.replace(re, (_, q) => `${q}/tron1b/${htmlFile}${q}`);
  }
  return out;
}

let rewrittenCount = 0;
for (const name of stagedFiles) {
  const filePath = path.join(OUT_DIR, name);
  if (name.endsWith('.html')) {
    const orig = readFileSync(filePath, 'utf8');
    const next = rewriteHtml(orig);
    if (next !== orig) {
      writeFileSync(filePath, next, 'utf8');
      rewrittenCount++;
    }
  } else if (name.endsWith('.js')) {
    const orig = readFileSync(filePath, 'utf8');
    const next = rewriteJs(orig);
    if (next !== orig) {
      writeFileSync(filePath, next, 'utf8');
      rewrittenCount++;
    }
  }
}

console.log(
  `Staged ${stagedFiles.length} TRON1B + Corridor A2UI files into ${OUT_DIR} (${rewrittenCount} files rewritten for /tron1b/ routing).`
);
