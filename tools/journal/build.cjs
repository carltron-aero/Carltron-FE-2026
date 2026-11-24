// Build the print edition from the GitHub journal and its annotated code.
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const { spawnSync } = require('node:child_process');
const { pathToFileURL } = require('node:url');

const root = path.resolve(__dirname, '../..');
const { compose, mapProse, uniqueSlug } = require('./compose.cjs');
const pdfPath = 'docs/Carltron-Engineering-Journal-2026.pdf';
const manifest = path.join(__dirname, 'edition.json');
const github = 'https://github.com/carltron-aero/Carltron-FE-2026';
const digest = bytes => crypto.createHash('sha256').update(bytes).digest('hex');
const read = file => fs.readFileSync(path.join(root, file));
const readText = file => read(file).toString('utf8').replace(/\r\n/g, '\n');

function sourceAtRevision(revision, file) {
  // An exported checkout can use its included source. In Git, prefer the linked revision
  // so later edits to the robot do not invalidate a historical listing.
  if (fs.existsSync(path.join(root, '.git'))) {
    const result = spawnSync('git', ['cat-file', 'blob', revision + ':' + file], {
      cwd: root, encoding: 'utf8', windowsHide: true, maxBuffer: 16 * 1024 * 1024
    });
    if (result.status === 0) return result.stdout.replace(/\r\n/g, '\n');
  }
  return readText(file.replace(/^src\//, 'src/previous-version/src/'));
}

function loadEdition() {
  const { markdown, readme, chapters } = compose();
  const inputs = new Map([['README.md', digest(markdown)]]);
  const images = {};
  mapProse(markdown, line => {
    for (const match of line.matchAll(/!\[[^\]]*\]\(([^)]+)\)/g)) {
      const name = match[1];
      if (images[name]) continue;
      const mime = { '.png': 'image/png', '.svg': 'image/svg+xml', '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg' }[path.extname(name)];
      if (!mime) throw new Error('Unsupported journal figure: ' + name);
      const bytes = mime === 'image/svg+xml' ? Buffer.from(readText(name)) : read(name);
      inputs.set(name, digest(bytes));
      images[name] = 'data:' + mime + ';base64,' + bytes.toString('base64');
    }
    return line;
  });
  // Appendix extracts preserve every source line and may insert standalone comments.
  const appendix = readText(chapters.at(-1).file);
  const fences = [...appendix.matchAll(/^\x60{3}python$/gm)];
  const extracts = [...appendix.matchAll(/\]\(https:\/\/github\.com\/carltron-aero\/Carltron-FE-2026\/blob\/([a-f0-9]{40})\/(src\/[^#]+)#L(\d+)-L(\d+)\)\n\n\x60{3}python\n([\s\S]*?)\n\x60{3}/g)];
  if (!extracts.length || extracts.length !== fences.length) throw new Error('Unlinked source listing');
  const checkedFiles = new Map();
  for (const [, revision, file, first, last, listing] of extracts) {
    const key = revision + ':' + file;
    if (!checkedFiles.has(key)) checkedFiles.set(key, sourceAtRevision(revision, file).split('\n'));
    const lines = checkedFiles.get(key).slice(Number(first) - 1, Number(last));
    let nextSourceLine = 0;
    for (const line of listing.split('\n')) {
      if (line === lines[nextSourceLine]) nextSourceLine++;
      else if (!/^\s*# \S/.test(line)) throw new Error('Source excerpt differs: ' + file + ':' + first);
    }
    if (nextSourceLine !== lines.length) throw new Error('Source excerpt differs: ' + file + ':' + first);
  }
  // The in-chapter cards quote the archived release with explanatory comments.
  const cardPattern = /^\*\*Code · [^\n]*\*\* \[Release source\]\(([^#)]+)#L(\d+)-L(\d+)\)\n\n\x60{3}python\n([\s\S]*?)\n\x60{3}$/gm;
  const codeLines = lines => lines.filter(line => line.trim() && !line.trimStart().startsWith('#'));
  for (const { file: chapter } of chapters) {
    const content = readText(chapter);
    const cards = [...content.matchAll(cardPattern)];
    if (cards.length !== [...content.matchAll(/^\*\*Code · /gm)].length)
      throw new Error('Unlinked release source card: ' + chapter);
    for (const [, relative, first, last, listing] of cards) {
      const source = path.posix.normalize(path.posix.join(path.posix.dirname(chapter), relative));
      if (!source.startsWith('src/competition/')) throw new Error('Expected release source: ' + source);
      const lines = codeLines(readText(source).split('\n').slice(Number(first) - 1, Number(last)));
      const indent = Math.min(...lines.map(line => line.length - line.trimStart().length));
      const expected = lines.map(line => line.slice(indent)).join('\n');
      if (!expected || expected !== codeLines(listing.split('\n')).join('\n'))
        throw new Error('Release source card differs: ' + source + ':' + first);
      inputs.set(source, digest(readText(source)));
    }
  }
  for (const name of ['print.css', 'build.cjs', 'compose.cjs', 'chapters.json', 'package.json']) {
    const file = 'tools/journal/' + name;
    inputs.set(file, digest(readText(file)));
  }
  const sourceHash = digest(JSON.stringify([...inputs].sort(([a], [b]) => a < b ? -1 : a > b ? 1 : 0)));
  return { markdown, readme, sourceHash, images };
}

async function chapterPages(bytes, ids) {
  const { PDFDocument, PDFName } = require('pdf-lib');
  const doc = await PDFDocument.load(bytes);
  const pages = new Map(doc.getPages().map((page, i) => [page.ref.toString(), i + 1]));
  const destinations = doc.catalog.lookup(PDFName.of('Dests'));
  return ids.map(id => {
    const dest = destinations && destinations.lookup(PDFName.of(id));
    const number = dest && pages.get(dest.get(0).toString());
    if (!number) throw new Error('No printed destination for ' + id);
    return number;
  });
}

async function build(edition) {
  const { marked } = await import(pathToFileURL(require.resolve('marked')).href);
  const { chromium } = require('playwright');
  const html = marked.parse(edition.markdown);
  const options = process.argv.includes('--edge') ? { channel: 'msedge' } : {};
  const browser = await chromium.launch(options);
  try {
    const page = await browser.newPage();
    const url = 'http://journal.localhost/';
    await page.route('**/*', route => route.request().url() === url
      ? route.fulfill({ contentType: 'text/html', body: '<!doctype html><html lang="en"><head><title>Carltron Engineering Journal 2026</title></head><body></body></html>' })
      : route.abort());
    await page.goto(url);
    await page.addStyleTag({ content: readText('tools/journal/print.css') });
    await page.locator('body').evaluate((body, html) => { body.innerHTML = html; }, html);
    const headings = page.locator('h1,h2,h3,h4,h5,h6');
    const titles = await headings.allTextContents();
    const used = new Set();
    await headings.evaluateAll((elements, ids) => elements.forEach((h,i) => { h.id = ids[i]; }), titles.map(t => uniqueSlug(t, used)));
    await page.evaluate(({ images, github, pdfPath }) => {
      const contents = document.getElementById('journal-contents').nextElementSibling;
      if (contents.tagName !== 'TABLE') throw new Error('Cannot find the chapter contents.');
      contents.className = 'contents';
      contents.querySelector('thead tr').append(document.createElement('th'));
      contents.querySelector('th:last-child').textContent = 'Page';
      for (const row of contents.tBodies[0].rows) {
        const number = row.insertCell();
        number.className = 'contents-page';
        number.textContent = '00';
      }
      const last = contents.tBodies[0].rows[contents.tBodies[0].rows.length - 1];
      const appendix = document.getElementById(last.querySelector('a').hash.slice(1));
      appendix.className = 'appendix-title';
      for (let el = appendix.nextElementSibling; el; el = el.nextElementSibling) el.classList.add('appendix');
      for (const img of document.querySelectorAll('img')) {
        const name = img.getAttribute('src');
        if (!images[name]) throw new Error('Missing print figure: ' + name);
        img.src = images[name];
        if (['integrated-bay-departures.png', 'field-2225a.png', 'otos-height-speed.png',
             'obstacle-decision-june.svg', 'corner-waypoint-editor.png', 'run-replay.jpg'].includes(name.split('/').pop())) img.className = 'wide-figure';
        if (name === 'docs/figures/corner-rehearsal-sign-e.png') img.classList.add('corner-rehearsal-figure');
        if (img.closest('table')) img.closest('table').className = 'gallery';
        if (name === 'v-photos/international-front.jpg') img.className = 'cover';
        const block = img.closest('table') || img.parentElement;
        const caption = block.nextElementSibling;
        if (block.parentElement.tagName !== 'FIGURE' && caption?.tagName === 'P' && caption.firstElementChild?.tagName === 'EM' && caption.childNodes.length === 1) {
          const fig = document.createElement('figure');
          block.before(fig);
          fig.append(block, caption);
          caption.className = 'caption';
        }
      }
      for (const table of document.querySelectorAll('table:not(.contents)')) {
        if (table.rows.length <= 6) table.classList.add('short-table');
      }
      for (const title of document.querySelectorAll('p:has(+ pre)')) {
        if (!title.querySelector('strong')?.textContent.startsWith('Code · ')) continue;
        const card = document.createElement('div');
        const listing = title.nextElementSibling;
        card.className = 'code-card';
        title.before(card);
        card.append(title, listing);
      }
      // Retain each chapter as a print section, including its original tables and listings.
      for (const heading of document.querySelectorAll('body > h2')) {
        const section = document.createElement('section');
        heading.before(section);
        let node = heading;
        do {
          const next = node.nextSibling;
          section.append(node);
          node = next;
        } while (node && node.nodeName !== 'H2');
      }
      for (const link of document.querySelectorAll('a[href]')) {
        const value = link.getAttribute('href');
        if (value === pdfPath) {
          const repo = document.createElement('a');
          repo.href = github;
          repo.textContent = github.replace('https://', '');
          link.replaceWith(repo);
        } else if (value.startsWith('#')) {
          if (!document.getElementById(decodeURIComponent(value.slice(1)))) throw new Error('Unknown chapter destination: ' + value);
        } else if (!/^[a-z][\w+.-]*:/i.test(value)) {
          const dest = new URL(value, location.href);
          link.href = github + (dest.pathname.endsWith('/') ? '/tree/main' : '/blob/main') + dest.pathname + dest.hash;
        }
      }
    }, { images: edition.images, github, pdfPath });
    await page.evaluate(async () => {
      await Promise.all([...document.images].map(async img => { await img.decode(); if (!img.naturalWidth) throw new Error(img.alt); }));
      await document.fonts.ready;
    });
    const print = () => page.pdf({
      format: 'A4', preferCSSPageSize: true, printBackground: true, tagged: true, outline: true,
      displayHeaderFooter: true, headerTemplate: '<span></span>',
      footerTemplate: '<div style="width:100%;margin:0 19mm;font:8pt Arial;color:#526b72;display:flex;justify-content:space-between;border-top:1px solid #c2ced0;padding-top:2mm"><span>TEAM CARLTRON &nbsp; / &nbsp; FUTURE ENGINEERS 2026</span><span class="pageNumber"></span></div>'
    });
    const ids = await page.locator('.contents tbody a').evaluateAll(links => links.map(a => a.hash.slice(1)));
    const numbers = await chapterPages(await print(), ids);
    await page.locator('.contents-page').evaluateAll((spans, pages) => {
      spans.forEach((span, i) => { span.textContent = String(pages[i]); });
    }, numbers);
    const bytes = await print();
    const finalPages = await chapterPages(bytes, ids);
    if (numbers.some((n, i) => n !== finalPages[i])) throw new Error('Pagination changed while indexing the contents.');
    const out = path.join(root, pdfPath);
    fs.writeFileSync(out + '.tmp', bytes);
    fs.renameSync(out + '.tmp', out);
    if (edition.readme !== edition.markdown) {
      const front = path.join(root, 'README.md');
      fs.writeFileSync(front + '.tmp', edition.markdown);
      fs.renameSync(front + '.tmp', front);
    }
    const record = { sources_sha256: edition.sourceHash, pdf_sha256: digest(bytes) };
    fs.writeFileSync(manifest + '.tmp', JSON.stringify(record, null, 2) + '\n');
    fs.renameSync(manifest + '.tmp', manifest);
    console.log('Created ' + pdfPath);
  } finally {
    await browser.close();
  }
}

async function main() {
  const edition = loadEdition();
  if (process.argv.includes('--check')) {
    if (edition.markdown !== edition.readme) throw new Error('The continuous README is out of date. Rebuild the journal from its chapter files.');
    const saved = JSON.parse(fs.readFileSync(manifest, 'utf8'));
    if (edition.sourceHash !== saved.sources_sha256 || digest(read(pdfPath)) !== saved.pdf_sha256)
      throw new Error('The print edition is out of date. Rebuild it from the repository root using node tools/journal/build.cjs.');
    console.log('Print edition matches the journal, source appendix and figures.');
  } else {
    await build(edition);
  }
}
main().catch(error => { console.error(error.message); process.exitCode = 1; });
