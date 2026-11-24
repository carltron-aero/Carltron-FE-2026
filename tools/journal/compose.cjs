// Assemble the GitHub edition from the same chapter files people can read separately.
const fs = require('node:fs');
const path = require('node:path');
const posix = path.posix;
const root = path.resolve(__dirname, '../..');
const readText = file => fs.readFileSync(path.join(root, file), 'utf8').replace(/\r\n/g, '\n');
const catalogue = require('./chapters.json');
const divider = '<!-- journal -->';

function slug(title) {
  return title.toLowerCase().replace(/[^\p{L}\p{N} _-]/gu, '').replace(/ /g, '-');
}

function uniqueSlug(title, used) {
  const base = slug(title);
  let result = base;
  for (let n = 1; used.has(result); n++) result = base + '-' + n;
  used.add(result);
  return result;
}

// Fenced listings are literal source, including shell comments that begin with a hash.
function mapProse(markdown, visit) {
  let fence = '';
  return markdown.split('\n').map(line => {
    const match = line.match(/^\s*([\x60]{3,}|~{3,})/);
    if (match && (!fence || (match[1][0] === fence[0] && match[1].length >= fence.length))) {
      fence = fence ? '' : match[1];
      return line;
    }
    return fence ? line : visit(line);
  }).join('\n');
}

function compose() {
  const readme = readText('README.md');
  if (readme.split(divider).length !== 2) throw new Error('Missing or repeated journal boundary in README.md');
  const intro = readme.slice(0, readme.indexOf(divider)).trimEnd();
  const used = new Set([slug(intro.split('\n')[0].slice(2)), 'journal-contents', 'challenge-videos']);
  let chapterNumber = 0;
  const chapters = catalogue.map(({ file, description, unnumbered }, index) => {
    const source = readText(file).trimEnd();
    const lines = source.split('\n');
    const title = lines[0].replace(/^# /, '');
    if (lines[0] === title || !title) throw new Error('Missing chapter title in ' + file);
    if (!unnumbered) {
      const number = index === catalogue.length - 1 ? 'Appendix A' : String(++chapterNumber);
      if (!title.startsWith(number + '. ')) throw new Error('Chapter order disagrees with ' + file);
    }
    if (!/^\[Engineering journal · Contents\]\([.\/]*README\.md#journal-contents\)$/.test(lines[2]))
      throw new Error('Chapter is missing its contents link: ' + file);
    const id = uniqueSlug(title, used);
    const local = new Set([slug(title)]);
    const targets = new Map([['', id], [slug(title), id]]);
    const nav = lines.at(-1);
    if (!/^\[(?:Continue in the journal|Return to contents)/.test(nav)) throw new Error('Missing chapter navigation: ' + file);
    const body = mapProse(lines.slice(3, -1).join('\n').trim(), line => {
      const heading = line.match(/^(#{2,5}) (.+)$/);
      if (!heading) return line;
      targets.set(uniqueSlug(heading[2], local), uniqueSlug(heading[2], used));
      return '#' + line;
    });
    return { file, title, id, description, body, targets, nav };
  });
  for (const [i, chapter] of chapters.entries()) {
    const next = chapters[i + 1];
    const front = posix.relative(posix.dirname(chapter.file), 'README.md');
    const expected = next
      ? '[Continue in the journal · ' + next.title + '](' + front + '#' + next.id + ')'
      : '[Return to contents](' + front + '#journal-contents)';
    if (chapter.nav !== expected) throw new Error('Chapter continuation disagrees with the contents: ' + chapter.file);
  }
  const byFile = new Map(chapters.map(item => [item.file, item]));
  function rebase(value, from, isImage) {
    if (/^(?:[a-z][\w+.-]*:|\/\/)/i.test(value)) return value;
    const [pathname, fragment] = value.split('#', 2);
    const target = pathname ? posix.normalize(posix.join(posix.dirname(from.file), pathname)) : from.file;
    const local = byFile.get(target) || byFile.get(posix.join(target, 'README.md'));
    if (local && !isImage) {
      const anchor = local.targets.get(fragment ? decodeURIComponent(fragment) : '');
      if (!anchor) throw new Error('Broken chapter link in ' + from.file + ': ' + value);
      return '#' + anchor;
    }
    if (target === 'README.md') return '#' + (fragment || 'journal-contents');
    return target + (fragment ? '#' + fragment : '');
  }
  const rows = chapters.map(c => '| [' + c.title + '](#' + c.id + ') | ' + c.description + ' |');
  const contents = ['## Journal contents', '', '| Chapter | Inside the chapter |', '| --- | --- |', ...rows,
    '', 'For the five engineering criteria, follow [mobility and mechanical design](#1-chassis-drivetrain-and-steering), [power and sensor architecture](#2-power-distribution-and-sensor-installation), [software and obstacle strategy](#4-route-planning-and-steering), [systems decisions on the field](#three-passes-and-a-first-attempt-park) and [reproducing the build and measurements](#12-software-installation-and-startup).',
    '', '**Build and test files** · [Vehicle bill of materials](#vehicle-bill-of-materials) · [Competition source and build](competition/) · [Mechanical models](models/) · [Mainboard files](schemes/) · [Experimental records](docs/testing/README.md)',
    '', '**Photographs** · [Vehicle photographs](v-photos/) · [Team photograph](t-photos/)'].join('\n');
  const videoPage = 'video/README.md';
  const video = mapProse(readText(videoPage).split(/^## /m, 1)[0].trimEnd()
    .replace(/^# Challenge videos\n/, '### Challenge videos\n'),
    line => line.replace(/(!\[[^\]\n]+\]\()([^)\s]+)\)/g,
      (_, opening, image) => opening + rebase(image, { file: videoPage }, true) + ')'));
  const blocks = chapters.map(c => {
    const body = mapProse(c.body, line => line.replace(/(!?)\[([^\]\n]*)\]\(([^)\s]+)\)/g,
      (_, image, label, href) => image + '[' + label + '](' + rebase(href, c, Boolean(image)) + ')'));
    return '## ' + c.title + '\n\n' + body;
  });
  const videoEvidence = '[Open film walkthrough](video/#open-film-and-wall-evidence) · [Obstacle film walkthrough](video/#obstacle-film-and-sensor-evidence) · [Filmed layouts and run settings](docs/testing/field-recipes/)';
  const markdown = [intro, divider, contents, video, videoEvidence, ...blocks].join('\n\n') + '\n';
  return { markdown, readme, chapters };
}

module.exports = { compose, slug, uniqueSlug, mapProse };
