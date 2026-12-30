import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { renderLibrary } from '../src/features/tools/model_library.js';
class Element {
  constructor(tag) { this.tag = tag; this.children = []; this.dataset = {}; this.events = {}; }
  append(...children) { this.children.push(...children); }
  replaceChildren(...children) { this.children = children; }
  setAttribute(key, value) { (this.attributes ||= {})[key] = value; }
  querySelectorAll(selector) {
    const tags = selector.split(', ');
    return this.children.flatMap(child => [...(tags.includes(child.tag) ? [child] : []), ...child.querySelectorAll(selector)]);
  }
  showModal() { this.open = true; }
  close() { this.open = false; }
  addEventListener(name, callback) { this.events[name] = callback; }
  querySelector(tag) { return this.children.find(e => e.tag === tag) || this.children.map(e => e.querySelector?.(tag)).find(Boolean); }
}
function setupDocument() {
  const elements = new Map();
  for (const id of ['externalModelLibrary', 'modelLibraryDialog', 'modelLibraryEditor',
    'modelLibraryTitle', 'btnCloseModelLibrary', 'egpuModelCard', 'egpuModelState', 'egpuModelAmount']) {
    elements.set(id, new Element('div'));
  }
  elements.get('egpuModelCard').hidden = true;
  globalThis.document = { getElementById: id => elements.get(id), createElement: tag => new Element(tag) };
  return { root: elements.get('externalModelLibrary'), editor: elements.get('modelLibraryEditor'), elements };
}
const data = { effective: 'n16', selected: 'flip-flop', reboot_required: true, models: [
  { id: 'n16', name: 'N16 Nav', noo: true, hidden: false, protected: true, egpu_bytes: 100, jetson_bytes: null },
  { id: 'flip-flop', name: 'Flip Flop', noo: false, hidden: false, protected: true, egpu_bytes: 200, jetson_bytes: 300 },
] };
test('model choice distinguishes current/pending/NOO and preserves in-flight choice across polls', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { root, editor, elements } = setupDocument();
  renderLibrary(data);
  const select = editor.querySelector('select');
  assert.equal(select.value, 'flip-flop');
  assert.deepEqual(select.children.map(x => x.value), ['n16', 'flip-flop']);
  assert.match(select.children[0].textContent, /NOO supported/);
  assert.match(select.children[1].textContent, /NOO not supported/);
  assert.match(root.querySelector('p').textContent, /This boot N16/);
  assert.equal(root.querySelector('strong').textContent, 'Flip Flop');
  assert.equal(root.querySelector('select'), undefined);
  assert.equal(root.querySelector('button').textContent, 'Change model');
  assert.equal(root.children.length, 2);
  root.querySelector('button').events.click();
  assert.equal(elements.get('modelLibraryDialog').open, true);
  elements.get('btnCloseModelLibrary').events.click();
  assert.equal(elements.get('modelLibraryDialog').open, false);
  assert.equal(root.children.some(x => x.className === 'model-library__row'), false);
  select.value = 'n16';
  select.disabled = true;
  renderLibrary({ ...data, jetson_inventory_fresh: true });
  assert.equal(editor.querySelector('select').value, 'n16');
  renderLibrary(data, true);
  assert.equal(editor.querySelector('select').value, 'flip-flop');
});

test('selection alone saves next boot and exposes no deletion action', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor, elements } = setupDocument();
  const calls = [];
  globalThis.postJson = async (url, body) => { calls.push({url, body}); return {library: {...data, selected: body.model}}; };
  renderLibrary(data, true);
  const select = editor.querySelector('select');
  select.value = 'n16';
  await select.events.change();
  assert.deepEqual(calls, [{url: '/api/egpu/model/library', body: {action:'select',model:'n16'}}]);
  assert.equal(root.querySelector('button').textContent, 'Change model');
  assert.equal(editor.querySelector('select').value, 'n16');
});

test('failed selection restores the saved choice', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor, elements } = setupDocument();
  globalThis.postJson = async () => { throw new Error('offline'); };
  renderLibrary(data, true);
  const select = editor.querySelector('select');
  select.value = 'n16';
  await select.events.change();
  assert.equal(editor.querySelector('select').value, 'flip-flop');
  assert.ok(!editor.querySelector('select').disabled);
});


test('status updates preserve the open dialog and focused selection across inventory polls', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { root, editor, elements } = setupDocument();
  const card = elements.get('egpuModelCard');
  card.hidden = false;
  card.dataset.state = 'downloading';
  elements.get('egpuModelState').textContent = 'Downloading';
  elements.get('egpuModelAmount').textContent = '25%';
  renderLibrary({ ...data, selected: 'n16', reboot_required: false });
  root.querySelector('button').events.click();
  const button = root.querySelector('button');
  const select = editor.querySelector('select');
  assert.equal(root.querySelector('p').textContent, 'Downloading · 25%');
  card.dataset.state = 'error';
  elements.get('egpuModelState').textContent = 'eGPU unavailable';
  elements.get('egpuModelAmount').textContent = '';
  renderLibrary({ ...data, selected: 'n16', reboot_required: false, jetson_inventory_fresh: true });
  assert.equal(editor.querySelector('select'), select);
  assert.equal(root.querySelector('button'), button);
  assert.equal(elements.get('modelLibraryDialog').open, true);
  assert.equal(root.dataset.state, 'error');
  assert.equal(root.querySelector('p').textContent, 'eGPU unavailable');
});


test('internal choices are independent, show pending state and survive polling while saving', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor, root } = setupDocument();
  const payload = { ...data, internal: 'Cheddar', internal_selection: {
    models: [{ id: 'cd210', name: 'CD210' }, { id: 'cheddar', name: 'Cheddar' },
             { id: 'scarab', name: 'Scarab (1.0)' }, { id: 'dtr6', name: 'DTR6' }],
    effective: 'cheddar', selected: 'cheddar', reboot_required: false,
  }};
  renderLibrary(payload);
  function checkPendingInternal(name) {
    const card = editor.querySelectorAll('section')[1];
    assert.equal(card.querySelector('strong').textContent, name);
    assert.ok(card.querySelectorAll('span').some(e => e.textContent === 'Next boot'));
    assert.ok(card.querySelectorAll('p').some(e => e.textContent === 'This boot: Cheddar'));
  }
  const selects = editor.querySelectorAll('select');
  assert.equal(selects.length, 2);
  assert.equal(selects[0].value, 'flip-flop');
  assert.deepEqual(selects[1].children.map(x => x.value), ['cd210', 'cheddar', 'scarab', 'dtr6']);
  assert.equal(selects[1].children[2].textContent, 'Scarab (1.0)');
  assert.equal(selects[1].value, 'cheddar');
  let finish;
  const response = new Promise(resolve => { finish = resolve; });
  globalThis.postJson = async (url, body) => {
    assert.equal(url, '/api/egpu/model/library');
    assert.deepEqual(body, { action: 'select_internal', model: 'cd210' });
    return response;
  };
  selects[1].value = 'cd210';
  const saving = selects[1].events.change();
  assert.ok(selects.every(e => e.disabled));
  renderLibrary(payload);
  assert.equal(editor.querySelectorAll('select')[1].value, 'cd210');
  finish({ library: { ...payload, reboot_required: true,
    internal_selection: { ...payload.internal_selection, selected: 'cd210', reboot_required: true } } });
  await saving;
  checkPendingInternal("CD210");
  assert.equal(root.querySelector('strong').textContent, 'Flip Flop');
  const internal = editor.querySelectorAll('select')[1];
  globalThis.postJson = async (url, body) => {
    assert.deepEqual(body, { action: 'select_internal', model: 'dtr6' });
    return { library: { ...payload, reboot_required: true,
      internal_selection: { ...payload.internal_selection, selected: 'dtr6', reboot_required: true } } };
  };
  internal.value = 'dtr6';
  await internal.events.change();
  checkPendingInternal("DTR6");
  assert.equal(root.querySelector('strong').textContent, 'Flip Flop');
  // A prepared or preparing model needs no reboot.
  for (const [change, message] of [['ready', /No reboot needed/], ['preparing', /while the ignition is off/]]) {
    renderLibrary({ ...payload, internal_selection: { ...payload.internal_selection, selected: 'cd210', change, reboot_required: false } });
    const card = editor.querySelectorAll('section')[1];
    assert.ok(card.querySelectorAll('span').some(e => e.textContent === 'Waiting'));
    assert.ok(!card.querySelectorAll('span').some(e => e.textContent === 'Next boot'));
    assert.ok(card.querySelectorAll('p').some(e => message.test(e.textContent)));
  }
  renderLibrary({ ...payload, internal_selection: { ...payload.internal_selection, change: '' } });
  assert.ok(!editor.querySelectorAll('section')[1].querySelectorAll('span').some(e => /Waiting|Next boot/.test(e.textContent)));
});

test('Jetson options, next drive and running host use their own navigation capabilities', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { editor } = setupDocument();
  const standard = 'a'.repeat(64), nav = 'b'.repeat(64);
  const host = { state: 'ready', severity: 'ok', sha256: standard };
  const payload = { ...data, orin_enabled: true, orin_can_schedule: true, orin_editable: false,
    orin_models: [[standard, 'Light Speed 2', standard], [nav, 'Example', nav]],
    orin_model: standard, orin_next_model: nav, orin_noo: [nav] };
  const card = () => editor.querySelector('section');
  const badge = () => card().querySelectorAll('span').find(e => e.className === 'model-choice__badge').textContent;
  renderLibrary(payload, false, host);
  const jetson = card().querySelector('select');
  assert.deepEqual(jetson.children.map(e => [e.value, e.textContent]), [
    [standard, 'Light Speed 2 · NOO not supported'], [nav, 'Example · NOO supported'],
  ]);
  assert.equal(card().querySelector('strong').textContent, 'Example');
  assert.equal(badge(), 'NOO supported');
  assert.ok(card().querySelectorAll('p').some(e => e.textContent === 'Jetlink host running: Light Speed 2 · NOO not supported'));
  renderLibrary({ ...payload, orin_noo: [] }, false, host);
  assert.equal(badge(), 'NOO not supported');
  renderLibrary({ ...payload, orin_next_model: null }, false, { ...host, sha256: nav });
  assert.equal(badge(), 'NOO not supported');
  assert.ok(card().querySelectorAll('p').some(e => e.textContent === 'Jetlink host running: Example · NOO supported'));
});

test('legacy Jetson picker labels the two known navigation engines without classifying the default connection', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { editor } = setupDocument();
  renderLibrary({ ...data, orin_model: 'n16-kr-v8' });
  assert.deepEqual(editor.querySelector('select').children.map(e => e.textContent), [
    'Existing connection', 'N16 Nav · NOO supported', 'N16 KR v8 (trial) · NOO supported',
  ]);
});

test('Jetson choices appear first and unlock when offroad with USB enabled', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor } = setupDocument();
  const models = [...data.models, { id: 'light-speed', name: 'Light speed' }, { id: 'light-speed-2', name: 'Light speed 2' }];
  const orin_models = Array.from({ length: 39 }, (_, i) => {
    const sha = (i + 1).toString(16).padStart(64, '0');
    return [sha, `Model ${i + 1}`, sha];
  });
  const payload = { ...data, models, orin_models, orin_noo: [orin_models[5][0]],
    orin_model: orin_models[5][0], orin_enabled: true, orin_editable: false };
  renderLibrary(payload);
  const [jetson, egpu] = editor.querySelectorAll('select');
  assert.equal(jetson.attributes['aria-label'], 'Jetson models (39)');
  assert.deepEqual(jetson.children.map(e => [e.value, e.textContent]), orin_models.map(([id, name]) =>
    [id, name + (id === payload.orin_model ? ' · NOO supported' : ' · NOO not supported')]));
  assert.equal(jetson.value, payload.orin_model);
  assert.equal(root.querySelector('strong').textContent, 'Jetson · Model 6');
  assert.equal(egpu.attributes['aria-label'], 'eGPU models · next boot (4)');
  assert.deepEqual(egpu.children.map(e => e.value), models.map(m => m.id));
  assert.ok(jetson.disabled);
  renderLibrary({ ...payload, orin_enabled: false, orin_editable: true });
  assert.ok(editor.querySelector('select').disabled);
  const editable = { ...payload, orin_editable: true };
  renderLibrary({ ...editable, orin_can_schedule: true, orin_next_model: orin_models[0][0], orin_progress: "build 65%" });
  assert.equal(editor.querySelector('select').disabled, false);
  assert.ok(editor.querySelectorAll('p').some(e => e.textContent === 'build 65%'));
  assert.ok(!editor.querySelectorAll('p').some(e => e.textContent.startsWith('Next drive:')));
  renderLibrary(editable);
  const calls = [];
  globalThis.postJson = async (url, body) => {
    calls.push({ url, body });
    return { library: { ...editable, orin_model: body.model } };
  };
  for (const [id] of orin_models) {
    const select = editor.querySelector('select');
    assert.ok(!select.disabled);
    select.value = id;
    await select.events.change();
    assert.equal(editor.querySelector('select').value, id);
    assert.equal(editor.querySelectorAll('select')[1].value, data.selected);
  }
  assert.deepEqual(calls, orin_models.map(([id]) => ({ url: '/api/egpu/model/library', body: { action: 'orin', model: id } })));
  const firstOnly = { ...editable, orin_model: orin_models[0][0], orin_models: orin_models.slice(0, 1) };
  renderLibrary(firstOnly);
  renderLibrary({ ...firstOnly, orin_models });
  assert.equal(editor.querySelector('select').children.length, 39);
});

test('onroad requests show the next drive separately and keep the current model without offering a USB toggle', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor, root } = setupDocument();
  const [current, next] = ['a'.repeat(64), 'b'.repeat(64)];
  const library = { ...data, orin_models: [[current, 'Current', current], [next, 'Other', next]], orin_model: current,
    orin_next_model: null, orin_can_schedule: true, orin_editable: false, orin_enabled: true };
  globalThis.postJson = async (url, body) => {
    assert.equal(url, '/api/egpu/model/library');
    assert.equal(body.action, 'orin');
    return { library: { ...library, orin_next_model: body.model === current ? null : body.model } };
  };
  renderLibrary(library);
  for (const id of [next, current]) {
    const picker = editor.querySelector('select');
    assert.equal(picker.disabled, false);
    assert.equal(editor.querySelector('button'), undefined);
    picker.value = id;
    await picker.events.change();
    assert.equal(editor.querySelector('select').value, id);
    assert.equal(root.querySelector('strong').textContent, 'Jetson · Current');
    assert.equal(editor.querySelectorAll('p').some(e => e.textContent === 'Next drive: Other'), id === next);
  }
  renderLibrary({ ...library, orin_enabled: false });
  assert.ok(editor.querySelector('select').disabled);
});

test('the model picker follows USB changes from the Jetson settings without a local switch', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { editor } = setupDocument();
  const sha = 'b'.repeat(64);
  const payload = { ...data, orin_models: [[sha, 'N16', sha]], orin_model: sha, orin_editable: true, orin_enabled: true };
  renderLibrary(payload);
  assert.equal(editor.querySelectorAll('jetlink-wifi').length, 0);
  const reconnect = () => editor.querySelectorAll('p').some(p => p.textContent === 'waiting for reconnect');
  assert.ok(reconnect());
  assert.equal(editor.querySelector('button'), undefined);
  editor.querySelector('details').open = true;
  renderLibrary(payload, false, { state: 'ready', severity: 'ok', sha256: sha });
  assert.ok(!reconnect());
  assert.equal(editor.querySelector('details').open, true);
  renderLibrary({ ...payload, orin_enabled: false });
  assert.equal(editor.querySelector('button'), undefined);
  assert.ok(editor.querySelectorAll('p').some(p => p.textContent.includes('Device → Jetson')));
  assert.ok(editor.querySelector('select').disabled);
  assert.ok(!editor.querySelectorAll('select')[1].disabled);
  assert.ok(!reconnect());
  assert.equal(editor.querySelector('details').open, true);
  renderLibrary(payload);
  assert.equal(editor.querySelector('select').disabled, false);
  assert.equal(editor.querySelector('select').value, sha);
  assert.ok(reconnect());
});


test('internal models missing from this version are marked and cannot be chosen', () => {
  const old = { document: globalThis.document };
  const { editor } = setupDocument();
  try {
    renderLibrary({ ...data, internal: 'CD210', internal_selection: {
      models: [{ id: 'cd210', name: 'CD210', available: true }, { id: 'scarab', name: 'Scarab (1.0)', available: false },
               { id: 'dtr6', name: 'DTR6', available: true }],
      effective: 'cd210', selected: 'cd210', reboot_required: false,
    }});
    const options = editor.querySelectorAll('select')[1].children;
    assert.deepEqual(options.map(x => x.disabled), [false, true, false]);
    assert.equal(options[1].textContent, 'Scarab (1.0) (not in this version)');

    // A saved choice this package lacks stays selected and says so on the card.
    renderLibrary({ ...data, internal: 'CD210', internal_selection: {
      models: [{ id: 'cd210', name: 'CD210', available: true }, { id: 'scarab', name: 'Scarab (1.0)', available: false }],
      effective: 'cd210', selected: 'scarab', reboot_required: true,
    }});
    const strong = editor.querySelectorAll('strong').map(x => x.textContent);
    assert.ok(strong.includes('Scarab (1.0) (not in this version)'), strong.join(', '));
    assert.equal(editor.querySelectorAll('select')[1].children[1].disabled, false);
  } finally {
    Object.assign(globalThis, old);
  }
});

test('Chestnut-only choices submit eGPU ids with no Jetson metadata', async t => {
  const old = { document: globalThis.document, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { editor } = setupDocument();
  const ids = ['cinque-v3', 'mdm-retrained', 'md-v3-egpu'];
  const models = [...data.models, ...ids.map(id => ({id, name: id, egpu_only: true, jetson_sha256: null, noo: false}))];
  const calls = [];
  globalThis.postJson = async (url, body) => {
    calls.push([url, body.action, body.model]);
    return {library: {...data, models, selected: body.model}};
  };
  renderLibrary({...data, models}, true);
  for (const id of ids) {
    const select = editor.querySelector('select');
    assert.ok(select.children.some(option => option.value === id));
    select.value = id;
    await select.events.change();
    assert.equal(editor.querySelector('select').value, id);
  }
  assert.deepEqual(calls, ids.map(id => ['/api/egpu/model/library', 'select', id]));
});

test('K-model Nav supports NOO independently of the external choice and displays fallback', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { editor } = setupDocument();
  const library = { ...data, internal: 'CD210', internal_selection: {
    models: [{ id: 'cd210', name: 'CD210' }, { id: 'k-model', name: 'K-model Nav' }],
    effective: 'cd210', selected: 'k-model', reboot_required: true,
  }};
  renderLibrary(library);
  renderLibrary({ ...library, internal_noo: ['k-model'], internal_failed: true });
  const [external, internal] = editor.querySelectorAll('select');
  assert.equal(external.value, 'flip-flop');
  assert.equal(internal.value, 'k-model');
  assert.equal(internal.children[1].textContent, 'K-model Nav · NOO supported');
  assert.ok(editor.querySelectorAll('p').some(p => p.textContent.includes('Using CD210 for this boot')));
});

test('warn before switching to v8, restore on cancel and mark the saved model', async t => {
  const old = { document: globalThis.document, window: globalThis.window, postJson: globalThis.postJson };
  t.after(() => Object.assign(globalThis, old));
  const { root, editor } = setupDocument();
  const model = { id: 'springbock-noo-v8', name: 'Springbok NOO v8', noo: true };
  const library = { ...data, models: [...data.models, model] };
  const calls = [];
  let accept = false;
  globalThis.window = { confirm(message) {
    assert.match(message, /Caution.*Experimental Jetson.*parked/s);
    return accept;
  } };
  globalThis.postJson = async (_, body) => {
    calls.push(body);
    return { library: { ...library, selected: model.id } };
  };
  renderLibrary(library);
  const select = editor.querySelector('select');
  assert.match(select.children.at(-1).textContent, /⚠ Caution/);
  select.value = model.id;
  await select.events.change();
  assert.equal(select.value, data.selected);
  assert.deepEqual(calls, []);
  accept = true;
  select.value = model.id;
  await select.events.change();
  assert.deepEqual(calls, [{ action: 'select', model: model.id }]);
  assert.match(root.querySelector('strong').textContent, /⚠ Caution/);
  assert.ok(editor.querySelectorAll('p').some(e => e.textContent?.includes('Experimental Jetson')));
  assertModelCard(editor);
});

function assertModelCard(editor) {
  const metadata = JSON.parse(readFileSync(new URL('../../../modeld/parallax/heads/model_card.json', import.meta.url), 'utf8'));
  const card = editor.querySelectorAll('details').find(e => e.className === 'model-parallax');
  assert.ok(card.querySelector('summary').textContent.includes(metadata.name + ' · ' + metadata.id));
  assert.deepEqual(metadata.sections.map(section => section.title), ['watch for']);
  assert.deepEqual(metadata.sections[0].items, [
    'May start early at red lights',
    'Blinker on: may not change lanes',
    'Exits and U turns still fail',
    'Does not stop for walkers',
  ]);
  assert.equal(card.children.length, 2);
  const summary = card.children[1].textContent;
  assert.match(summary, /without using driver camera images/);
  assert.ok(editor.children.some(e => e.textContent?.includes("start early at red lights")));
  assert.match(summary, /Parallax without a map/);
  assert.match(summary, /Steering and speed predictions may change/);
  assert.ok(editor.children.some(e => e.textContent?.includes('run wide in fast bends')));
  assert.ok(editor.children.some(e => e.textContent?.includes('pedestrians')));
}

test('show the card for standard Springbock only inside the model editor and clear it after switching', () => {
  const { root, editor } = setupDocument();
  const models = [...data.models, { id: 'springbock', name: 'Springbock', noo: false }];
  renderLibrary({ ...data, models, selected: 'springbock' });
  assertModelCard(editor);
  assert.equal(root.querySelector('details'), undefined);
  renderLibrary({ ...data, models });
  assert.equal(editor.querySelectorAll('details').length, 1);
});

test('show Parallax cautions for an Orin V3 model independently of eGPU selection', () => {
  const { editor } = setupDocument();
  const models = [['a', 'N16', 'a'], ['b', 'Springbok + Parallax V4.4.6', 'b']];
  const library = { ...data, orin_models: models, orin_enabled: true, orin_model: 'b' };
  renderLibrary(library);
  assertModelCard(editor);
  editor.querySelectorAll('details')[1].open = true;
  renderLibrary({ ...library, orin_progress: 'loading' });
  assert.equal(editor.querySelectorAll('details')[1].open, true);
  renderLibrary({ ...library, orin_model: 'a' });
  assert.equal(editor.querySelectorAll('details').length, 1);
  renderLibrary({ ...library, orin_model: 'a', orin_next_model: 'b' });
  assertModelCard(editor);
});

test('V3 Springbok v8 is opt-in and the saved request never labels a running host', t => {
  const old = globalThis.document;
  t.after(() => { globalThis.document = old; });
  const { root, editor } = setupDocument();
  const base = '833d8f965c5db6dcfdf4ef6a5ac29e1470283b3e10bb6c0fd9094c3cca5b6432';
  const graph = '74830595ed4276e9b897b3a38bb214f93fa58e684e1d1ccd3ee47241813e8be9';
  const models = [[base, 'Springbok', base], [graph, 'Springbok + Parallax', graph], ['n16', 'N16', 'n16']];
  const library = { ...data, orin_models: models, orin_enabled: true, orin_editable: true,
    orin_model: graph, orin_noo: ['n16'] };
  const host = { sha256: graph, state: 'ready' };
  const badge = () => editor.children[0].querySelectorAll('span').find(el => el.className === 'model-choice__badge')?.textContent;
  renderLibrary(library, false, host);
  assert.equal(badge(), 'NOO not supported');
  renderLibrary({ ...library, orin_noo_v8: false }, false, host);
  assert.equal(badge(), 'NOO v8 off');
  renderLibrary({ ...library, orin_noo_v8: true }, false, host);
  assert.equal(badge(), 'NOO v8 requested');
  for (const [live, expected] of [
    [{ noo_v8: true }, 'running'], [{ noo_v8: false }, 'requested'],
    [{ noo_v8: true, state: 'connecting' }, 'requested'],
    [{ noo_v8: true, severity: 'error' }, 'requested'],
    [{ noo_v8: true, sha256: base }, 'requested'],
  ]) {
    renderLibrary({ ...library, orin_noo_v8: true }, false, { ...host, ...live });
    assert.equal(badge(), `NOO v8 ${expected}`);
  }
  renderLibrary({ ...library, orin_noo_v8: false }, false, { ...host, noo_v8: true });
  assert.equal(badge(), 'NOO v8 off');
  renderLibrary({ ...library, orin_noo_v8: true }, false, host);
  const caution = () => editor.children[0].querySelector('details');
  assert.equal(caution().open, false);
  assert.equal(caution().querySelector('summary').textContent, 'Precautions');
  assert.match(caution().querySelector('p').textContent, /ignition off.*ordinary V3 is restored.*server update alone.*Park/s);
  assert.ok(editor.children[0].children.every(el => el.tag !== 'p' || !/ignition off/.test(el.textContent)));
  const guide = () => editor.children.find(el => el.className === 'model-guide');
  caution().open = true;
  renderLibrary({ ...library, orin_noo_v8: true }, false, host);
  assert.deepEqual([caution().open, guide().open], [true, false]);
  caution().open = false;
  guide().open = true;
  renderLibrary({ ...library, orin_noo_v8: true }, false, host);
  assert.deepEqual([caution().open, guide().open], [false, true]);
  assert.match(root.querySelector('p').textContent, /host running.*Springbok/);
  assert.doesNotMatch(root.querySelector('p').textContent, /NOO/);
  renderLibrary({ ...library, orin_noo_v8: true, orin_model: 'n16', orin_next_model: base });
  assert.equal(badge(), 'NOO v8 requested');
  renderLibrary({ ...library, orin_noo_v8: true, orin_model: 'n16' });
  assert.equal(badge(), 'NOO supported');
  assert.ok(editor.querySelector('select').children.every(el => !el.textContent.includes('v8 requested')));
  renderLibrary({ ...library, orin_noo_v8: true, orin_enabled: false });
  assert.equal(badge(), undefined);
});

test('JetLink V3 uses a dedicated disabled-by-default Springbok toggle', () => {
  const { menu, params } = JSON.parse(readFileSync(new URL('../../../ssikssik_settings.json', import.meta.url)));
  const cruise = menu.flatMap(category => category.groups).find(group => group.id === 'CRUISE');
  const keys = cruise.groups.find(group => group.id === 'CRUISE_CARROT').params;
  const entry = params.find(param => param.name === 'JetlinkOrinNooV8');
  assert.ok(keys.includes(entry.name));
  assert.deepEqual([entry.min, entry.max, entry.default, entry.control, entry.risk], [0, 1, 0, 'toggle', 'high']);
  for (const language of ['', 'e', 'c']) {
    assert.match(entry[language + 'descr'], /JetLink V3.*NOO v8 r2.*120/);
  }
});
