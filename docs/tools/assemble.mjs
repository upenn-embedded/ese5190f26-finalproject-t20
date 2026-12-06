#!/usr/bin/env node
// Assembles docs/index.html from section fragments. Safe to run any number of times.
//
//   node docs/tools/assemble.mjs           inline partials, update section CSS links and modules, then lint copy
//   node docs/tools/assemble.mjs --check   only lint, exit 1 when a rule is broken
//   node docs/tools/assemble.mjs --quiet   assemble without printing the lint report
//
// For each section id it
//   1. replaces everything between <!-- partial:<id>:start --> and <!-- partial:<id>:end --> with docs/partials/<id>.html
//   2. lists a <link> for docs/css/sections/<id>.css between <!-- section-css:start --> and <!-- section-css:end -->
//   3. sets data-module="js/sections/<id>.js?v=<hash>" on <section id="<id>"> when that file exists, and removes it when not
//   4. rewrites the importmap so three, the planner bundle, js/site.config.js and every js/lib module carry ?v=<hash>
// A short content hash on every CSS and module URL makes browsers fetch fresh copies after each change.

import { createHash } from 'node:crypto';
import { existsSync, readFileSync, readdirSync, statSync, writeFileSync } from 'node:fs';
import { dirname, join, relative } from 'node:path';
import { fileURLToPath } from 'node:url';

export const SECTIONS = ['hero', 'build', 'how', 'planner', 'hardware', 'system', 'firmware', 'renders', 'journey', 'specs', 'team'];

const DOCS = join(dirname(fileURLToPath(import.meta.url)), '..');
const INDEX = join(DOCS, 'index.html');
const args = new Set(process.argv.slice(2));
const checkOnly = args.has('--check');
const quiet = args.has('--quiet');

const hash = (file) => createHash('sha1').update(readFileSync(file)).digest('hex').slice(0, 8);
const read = (file) => readFileSync(file, 'utf8');
const escapeRe = (s) => s.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');

function indentBlock(text, indent) {
  return text
    .replace(/\s+$/, '')
    .split('\n')
    .map((line) => (line.trim() ? indent + line : ''))
    .join('\n');
}

function assemble(html) {
  const notes = [];
  for (const id of SECTIONS) {
    const partial = join(DOCS, 'partials', `${id}.html`);
    const re = new RegExp(`([ \\t]*)<!-- partial:${id}:start -->[\\s\\S]*?<!-- partial:${id}:end -->`);
    const m = html.match(re);
    if (!m) {
      notes.push(`index.html has no partial markers for "${id}"`);
      continue;
    }
    if (existsSync(partial)) {
      const indent = m[1];
      const body = read(partial);
      if (/<section[\s>]/i.test(body)) notes.push(`partials/${id}.html should hold the inner HTML only, without a <section> wrapper`);
      if (!body.includes(`id="${id}-title"`)) notes.push(`partials/${id}.html has no element with id="${id}-title" (the section's aria-labelledby target)`);
      const block = `${indent}<!-- partial:${id}:start -->\n${indentBlock(body, indent + '  ')}\n${indent}<!-- partial:${id}:end -->`;
      html = html.replace(re, () => block);
    } else {
      notes.push(`partials/${id}.html is missing, kept the current content`);
    }

    const js = join(DOCS, 'js', 'sections', `${id}.js`);
    const openRe = new RegExp(`<section\\b([^>]*?)\\bid="${escapeRe(id)}"([^>]*)>`);
    html = html.replace(openRe, (tag) => {
      let t = tag.replace(/\s+data-module="[^"]*"/, '');
      if (existsSync(js)) t = t.replace(/>$/, ` data-module="js/sections/${id}.js?v=${hash(js)}">`);
      return t;
    });
  }

  const links = SECTIONS.filter((id) => existsSync(join(DOCS, 'css', 'sections', `${id}.css`))).map(
    (id) => `<link rel="stylesheet" href="css/sections/${id}.css?v=${hash(join(DOCS, 'css', 'sections', `${id}.css`))}" />`,
  );
  const cssRe = /([ \t]*)<!-- section-css:start -->[\s\S]*?<!-- section-css:end -->/;
  const cm = html.match(cssRe);
  if (cm) {
    const indent = cm[1];
    const inner = links.map((l) => `${indent}${l}\n`).join('');
    html = html.replace(cssRe, () => `${indent}<!-- section-css:start -->\n${inner}${indent}<!-- section-css:end -->`);
  } else {
    notes.push('index.html has no section-css markers')
  }

  html = html.replace(/(<link rel="stylesheet" href="css\/base\.css)(\?v=[0-9a-f]+)?(")/, `$1?v=${hash(join(DOCS, 'css', 'base.css'))}$3`);
  html = html.replace(/(<script type="module" src="js\/main\.js)(\?v=[0-9a-f]+)?(")/, `$1?v=${hash(join(DOCS, 'js', 'main.js'))}$3`);

  const mapRe = /([ \t]*)<script type="importmap">[\s\S]*?<\/script>/;
  const mm = html.match(mapRe);
  if (mm) {
    const indent = mm[1];
    const json = JSON.stringify({ imports: importMap() }, null, 2)
      .split('\n')
      .map((l) => `${indent}  ${l}`)
      .join('\n');
    html = html.replace(mapRe, () => `${indent}<script type="importmap">\n${json}\n${indent}</script>`);
  } else {
    notes.push('index.html has no importmap script');
  }
  return { html, notes };
}

// Import map with a content hash on every shared module.
// Section modules and CSS already carry ?v=<hash>, but the modules they import did not, so after a deploy a fresh
// section could pair with a cached old lib module (GitHub Pages caches for 10 minutes) and fail on a missing export.
// Import maps also match URL like keys after relative resolution, so "../lib/robot.js" inside a section and
// "./three-kit.js" inside robot.js both resolve to the same hashed URL, and every module still loads exactly once.
// The addons folder keeps a plain prefix mapping: three is pinned to r187 and never changes in place.
function importMap() {
  const versioned = (rel) => `./${rel}?v=${hash(join(DOCS, rel))}`;
  const imports = {
    three: versioned('vendor/three/build/three.module.min.js'),
    'three/addons/': './vendor/three/examples/jsm/',
    planner: versioned('js/vendor/planner.js'),
  };
  const libs = readdirSync(join(DOCS, 'js', 'lib'))
    .filter((f) => f.endsWith('.js'))
    .sort()
    .map((f) => `js/lib/${f}`);
  for (const rel of ['js/site.config.js', ...libs]) {
    if (existsSync(join(DOCS, rel))) imports[`./${rel}`] = versioned(rel);
  }
  return imports;
}

// == copy lint ==
// Team style: no em dash, no en dash, no spaced hyphen used as a dash, and no semicolons in visible copy or in comments.
const RULES = [
  { re: /\u2014/, why: 'em dash' },
  { re: /\u2013/, why: 'en dash' },
  { re: / - /, why: 'spaced hyphen used as a dash' },
  { re: /;/, why: 'semicolon' },
];
const FORBIDDEN = [
  { re: /[\w.+-]+@[\w-]+\.[\w.]+/, why: 'email address' },
  { re: /\bAI\b|artificial intelligence|ChatGPT|Claude|\bLLM\b/i, why: 'mention of AI' },
  { re: /fonts\.googleapis|fonts\.gstatic|cdn\.jsdelivr|unpkg\.com|cdnjs|googletagmanager|google-analytics/i, why: 'third party request' },
];

function decodeEntities(s) {
  return s
    .replace(/&nbsp;/g, ' ')
    .replace(/&amp;/g, '&')
    .replace(/&lt;/g, '<')
    .replace(/&gt;/g, '>')
    .replace(/&quot;/g, '"')
    .replace(/&#39;|&apos;/g, "'")
    .replace(/&#(\d+);/g, (_, n) => String.fromCodePoint(+n))
    .replace(/&#x([0-9a-f]+);/gi, (_, n) => String.fromCodePoint(parseInt(n, 16)))
    .replace(/&\w+;/g, ' ');
}

// Visible text and readable attributes of an HTML string, with line numbers.
function htmlCopy(html) {
  const out = [];
  const lines = html.split('\n');
  let inRaw = null;
  lines.forEach((line, i) => {
    let text = line;
    if (inRaw) {
      const end = text.search(new RegExp(`</${inRaw}>`, 'i'));
      if (end < 0) return;
      text = text.slice(end);
      inRaw = null;
    }
    text = text.replace(/<(script|style)\b[^>]*>[\s\S]*?<\/\1>/gi, ' ');
    const open = text.match(/<(script|style)\b[^>]*>(?![\s\S]*<\/\1>)/i);
    if (open) {
      inRaw = open[1];
      text = text.slice(0, open.index);
    }
    const attrs = [...text.matchAll(/\b(alt|title|aria-label|aria-description|placeholder|content)="([^"]*)"/g)].map((m) => m[2]);
    const visible = text.replace(/<!--[\s\S]*?-->/g, ' ').replace(/<[^>]*>/g, ' ');
    for (const piece of [visible, ...attrs]) out.push({ line: i + 1, text: decodeEntities(piece) });
  });
  for (const m of html.matchAll(/<!--([\s\S]*?)-->/g)) {
    const line = html.slice(0, m.index).split('\n').length;
    out.push({ line, text: m[1], comment: true });
  }
  return out;
}

// Comments in JS or CSS, with line numbers. Skips string and template literal contents.
function codeComments(src, { css = false } = {}) {
  const out = [];
  let i = 0;
  let line = 1;
  while (i < src.length) {
    const c = src[i];
    const n = src[i + 1];
    if (c === '\n') {
      line++;
      i++;
    } else if (c === '"' || c === "'" || c === '`') {
      const q = c;
      i++;
      while (i < src.length && src[i] !== q) {
        if (src[i] === '\\') i++;
        else if (src[i] === '\n') line++;
        i++;
      }
      i++;
    } else if (c === '/' && n === '*') {
      const end = src.indexOf('*/', i + 2);
      const body = src.slice(i + 2, end < 0 ? src.length : end);
      out.push({ line, text: body });
      line += (body.match(/\n/g) || []).length;
      i = end < 0 ? src.length : end + 2;
    } else if (!css && c === '/' && n === '/' && src[i - 1] !== ':' && src[i - 1] !== '\\') {
      const end = src.indexOf('\n', i);
      out.push({ line, text: src.slice(i + 2, end < 0 ? src.length : end) });
      i = end < 0 ? src.length : end;
    } else {
      i++;
    }
  }
  return out;
}

function walk(dir, ext, skip = []) {
  if (!existsSync(dir)) return [];
  const files = [];
  for (const name of readdirSync(dir)) {
    const p = join(dir, name);
    if (skip.some((s) => p.includes(s))) continue;
    if (statSync(p).isDirectory()) files.push(...walk(p, ext, skip));
    else if (p.endsWith(ext)) files.push(p);
  }
  return files;
}

function lint(indexHtml) {
  const problems = [];
  const report = (file, line, text, why) => problems.push(`${relative(DOCS, file)}:${line}  ${why}: ${text.trim().slice(0, 110)}`);
  // In code comments a spaced hyphen counts only between two words, so math like (x - 2) and bullet lists pass.
  const COMMENT_RULES = RULES.map((r) => (r.why.startsWith('spaced') ? { ...r, re: /[A-Za-z]{2,} - [A-Za-z]{2,}/ } : r));
  const checkPieces = (file, pieces, { code = false } = {}) => {
    for (const { line, text, comment } of pieces) {
      const rules = code || comment ? COMMENT_RULES : RULES;
      for (const r of [...rules, ...FORBIDDEN]) {
        if (!r.re.test(text)) continue;
        // Report the exact line inside a multi line comment.
        const lines = text.split('\n');
        const at = lines.findIndex((l) => r.re.test(l));
        report(file, line + Math.max(0, at), at >= 0 ? lines[at] : text, r.why);
      }
    }
  };
  checkPieces(INDEX, htmlCopy(indexHtml));
  // Other pages at the site root, such as 404.html.
  for (const name of readdirSync(DOCS)) {
    const f = join(DOCS, name);
    if (name.endsWith('.html') && f !== INDEX) checkPieces(f, htmlCopy(read(f)))
  }
  const skip = [join(DOCS, 'vendor'), join(DOCS, 'js', 'vendor'), join(DOCS, 'tools')];
  for (const f of walk(join(DOCS, 'partials'), '.html')) checkPieces(f, htmlCopy(read(f)));
  for (const f of walk(join(DOCS, 'js'), '.js', skip)) {
    checkPieces(f, codeComments(read(f)), { code: true });
    const src = read(f);
    for (const r of FORBIDDEN) {
      const m = src.match(r.re);
      if (m) report(f, src.slice(0, m.index).split('\n').length, m[0], r.why);
    }
  }
  for (const f of walk(join(DOCS, 'css'), '.css')) checkPieces(f, codeComments(read(f), { css: true }), { code: true });
  return problems;
}

const original = read(INDEX);
const { html, notes } = assemble(original);
if (!checkOnly && html !== original) writeFileSync(INDEX, html);
const problems = lint(checkOnly ? original : html);

if (!quiet || checkOnly) {
  if (!checkOnly) console.log(html !== original ? 'index.html updated' : 'index.html already up to date');
  for (const n of notes) console.log(`note: ${n}`);
  if (problems.length) {
    console.log(`\ncopy lint, ${problems.length} problem(s):`);
    for (const p of problems) console.log(`  ${p}`);
  } else {
    console.log('copy lint: clean');
  }
}
if (checkOnly && problems.length) process.exit(1);
