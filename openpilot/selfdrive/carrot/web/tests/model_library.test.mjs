import assert from 'node:assert/strict';
import test from 'node:test';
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
             { id: 'springbock', name: 'Springbock (0.11.3)' }, { id: 'dtr6', name: 'DTR6' }],
    effective: 'cheddar', selected: 'cheddar', reboot_required: false,
  }};
  renderLibrary(payload);
  const selects = editor.children.filter(e => e.tag === 'label').map(e => e.querySelector('select'));
  assert.equal(selects.length, 2);
  assert.equal(selects[0].value, 'flip-flop');
  assert.deepEqual(selects[1].children.map(x => x.value), ['cd210', 'cheddar', 'springbock', 'dtr6']);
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
  assert.equal(editor.children.filter(e => e.tag === 'label')[1].querySelector('select').value, 'cd210');
  finish({ library: { ...payload, reboot_required: true,
    internal_selection: { ...payload.internal_selection, selected: 'cd210', reboot_required: true } } });
  await saving;
  assert.ok(editor.children.some(e => /Cheddar → CD210/.test(e.textContent || '')));
  assert.equal(root.querySelector('strong').textContent, 'Flip Flop');
  const internal = editor.children.filter(e => e.tag === 'label')[1].querySelector('select');
  globalThis.postJson = async (url, body) => {
    assert.deepEqual(body, { action: 'select_internal', model: 'dtr6' });
    return { library: { ...payload, reboot_required: true,
      internal_selection: { ...payload.internal_selection, selected: 'dtr6', reboot_required: true } } };
  };
  internal.value = 'dtr6';
  await internal.events.change();
  assert.ok(editor.children.some(e => /Cheddar → DTR6/.test(e.textContent || '')));
  assert.equal(root.querySelector('strong').textContent, 'Flip Flop');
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
  const payload = { ...data, models, orin_models, orin_model: orin_models[5][0], orin_enabled: true, orin_editable: false };
  renderLibrary(payload);
  const [jetson, egpu] = editor.querySelectorAll('select');
  assert.equal(jetson.attributes['aria-label'], 'Jetson models (39)');
  assert.deepEqual(jetson.children.map(e => [e.value, e.textContent]), orin_models.map(([id, name]) => [id, name]));
  assert.equal(jetson.value, payload.orin_model);
  assert.equal(root.querySelector('strong').textContent, 'Jetson · Model 6');
  assert.equal(egpu.attributes['aria-label'], 'eGPU models · next boot (4)');
  assert.deepEqual(egpu.children.map(e => e.value), models.map(m => m.id));
  assert.ok(jetson.disabled);
  renderLibrary({ ...payload, orin_enabled: false, orin_editable: true });
  assert.ok(editor.querySelector('select').disabled);
  const editable = { ...payload, orin_editable: true };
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

test('onroad requests show the next drive separately and leave the live model and USB toggle alone', async t => {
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
    assert.equal(editor.querySelector('button').disabled, true);
    picker.value = id;
    await picker.events.change();
    assert.equal(editor.querySelector('select').value, id);
    assert.equal(root.querySelector('strong').textContent, 'Jetson · Current');
    assert.equal(editor.children.some(e => e.textContent === 'Next drive: Other'), id === next);
  }
  renderLibrary({ ...library, orin_enabled: false });
  assert.ok(editor.querySelector('select').disabled);
});
