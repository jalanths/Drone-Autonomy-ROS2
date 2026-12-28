/* Exercise the offline page's scripts with a minimal DOM. No network or browser. */
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const read = path => fs.readFileSync('docs/' + path, 'utf8');
const html = read('index.html');
const ids = new Map();
function element() {
  return {
    value: '', children: [], style: {setProperty() {}},
    setAttribute(key, val) { this[key] = val; },
    replaceChildren() { this.children = []; },
    append(...nodes) { this.children.push(...nodes); },
    add(node) { this.append(node); },
    insertRow() { const row = element(); this.append(row); return row; },
    insertCell() { const cell = element(); this.append(cell); return cell; }
  };
}
for (const [,id] of html.matchAll(/\sid="([^"]+)"/g)) {
  assert(!ids.has(id), 'Duplicate id ' + id);
  ids.set(id, element());
}
const get = id => { assert(ids.has(id), 'Missing id ' + id); return ids.get(id); };
const shortcuts = {};
for (const [,key,value] of html.matchAll(/<button data-(trial|id)="([^"]+)"/g)) {
  (shortcuts['[data-' + key + ']'] ??= []).push({dataset: {[key]: value}});
}
let tick, time = 0;
const context = vm.createContext({
  document: {getElementById: get, createElement: element, querySelectorAll: q => shortcuts[q]},
  Option: function (label, value) { this.label = label; this.value = value; },
  performance: {now: () => time},
  setInterval(fn) { tick = fn; return 1; }, clearInterval() { tick = null; }
});
for (const [,path] of html.matchAll(/<script src="([^"]+)"/g)) {
  assert(/^phase8\/[a-z]+\.js$/.test(path), 'Unexpected script ' + path);
  vm.runInContext(read(path), context, {filename: path, timeout: 3000});
}
assert.equal(get('cases').children.length, 100);
assert.match(get('which').textContent, /054/);
for (const choice of get('cases').children) {
  choice.onclick();
  assert(get('which').textContent.includes(choice.textContent));
  get('seek').value = get('seek').max;
  get('seek').oninput();
  assert(!/NaN|undefined/.test(get('map').innerHTML));
}
get('kind').value = 'corridor';
get('kind').onchange();
assert.equal(get('cases').children.length, 20);
get('kind').value = '';
get('rank').checked = true;
get('rank').onchange();
assert.equal(get('cases').children[0].textContent, '031');
for (const b of shortcuts['[data-id]']) {
  b.onclick();
  assert(get('which').textContent.includes(b.dataset.id.padStart(3, '0')));
}
get('play').onclick();
assert.equal(get('play').textContent, 'Pause');
time = 1500;
tick();
assert(get('seek').value > 0);
time = 60000;
tick();
assert.equal(get('play').textContent, 'Play');
assert.equal(get('trial').children.length, 11);
for (const choice of get('trial').children) {
  get('trial').value = choice.value;
  get('trial').onchange();
  assert(get('trialTitle').textContent.startsWith('Trial ' + choice.value + ' '));
  assert.equal(get('metrics').children.length, 4);
}
for (const b of shortcuts['[data-trial]']) {
  b.onclick();
  const id = b.dataset.trial;
  assert.equal(get('trial').value, id);
  if (id === '1.2') assert.match(get('trialTitle').textContent, /Failed/);
  if (id === '2.4') assert.match(get('exception').textContent, /preceded LOITER/);
  if (id === '2.9') assert.equal(get('metrics').children[0].children[1].textContent, '1.754 s');
}
console.log('Offline script checks passed for 100 recordings, filter, ordering, playback, 11 handovers and shortcuts.');
