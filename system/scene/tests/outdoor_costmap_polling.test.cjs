// SPDX-License-Identifier: MulanPSL-2.0
const {test} = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {runInNewContext} = require('node:vm');
const source = readFileSync(require.resolve('../scene_service/web_assets/outdoor_costmaps.js'), 'utf8');

function panel(three) {
  let now = 0, nextId = 0;
  const timers = new Map(), pending = new Map(), requests = [], listeners = {};
  const nodes = [], attributes = new Set();
  const element = tag => {
    const node = {tag, append() {}, insertBefore() {}, remove() {}, setAttribute() {},
      addEventListener() {}, classList: {add() {}, toggle() {}}};
    nodes.push(node);
    return node;
  };
  const document = {hidden:false, createElement:element, createElementNS:element, createTextNode:element,
    addEventListener:(event, callback) => { listeners[event] = callback; }};
  const window = {THREE:three};
  runInNewContext(source, {window, THREE:three, document, AbortController, atob,
    requestAnimationFrame:()=>1, cancelAnimationFrame() {},
    ResizeObserver:class { observe() {} }, Image:class { async decode() {} },
    setInterval() {}, clearInterval() {}, performance:{now:() => now},
    setTimeout(fn, delay) { timers.set(++nextId, {fn, at:now+delay}); return nextId; },
    clearTimeout(id) { timers.delete(id); },
    fetch(url, {signal}) {
      const key = url.split('/').pop();
      assert.ok(!pending.has(key), 'concurrent fetch: '+key);
      requests.push([key, now]);
      return new Promise((resolve, reject) => {
        pending.set(key, ok => {
          pending.delete(key);
          if(ok && key==='clouds') resolve({ok:true,json:async()=>({count:1,
            points_b64:Buffer.from(new Float32Array([1,2,0]).buffer).toString('base64')})});
          else if(ok) resolve({ok:true, json:async () => ({origin:{x:0,y:0,yaw:0},width:10,height:10,resolution:.1,age_s:0,image:'data:image/png;base64,AAAA'})});
          else reject(new Error('offline'));
        });
        signal.addEventListener('abort', () => pending.get(key)?.(false), {once:true});
      });
    }});
  const svgNode = (tag, attrs) => ({tag, attrs, classList:{add() {}, toggle() {}}, setAttribute() {},
    addEventListener() {}, append() {}, replaceChildren() {}, clientWidth:640, clientHeight:400,
    toggleAttribute(name, flag) { if(flag) attributes.add(name); else attributes.delete(name); }});
  const ui = window.createOutdoorCostmaps(element(), key => key, svgNode);
  ui.setActive(true);
  const flush = () => new Promise(resolve => setImmediate(resolve));
  return {ui, requests, pending, attributes,
    toggle:nodes.find(n=>n.textContent==='view3dCloud'), status:nodes.find(n=>n.className==='od-cost-status'),
    async frame(key, ok=true) { pending.get(key)(ok); await flush(); },
    async visibility(hidden) { document.hidden=hidden; listeners.visibilitychange(); await flush(); },
    async to(end) {
      assert.ok(now<=end);
      for(;;) {
        const job = [...timers].sort((a,b) => a[1].at-b[1].at)[0];
        if(!job || job[1].at>end) break;
        timers.delete(job[0]); now=job[1].at; job[1].fn(); await flush();
      }
      now=end;
    }};
}

test('pace request starts to each grid; slow requests never queue and need no extra sleep', async () => {
  const p = panel();
  await p.to(80); await p.frame('global'); await p.frame('local');
  await p.to(750);
  assert.deepEqual(p.requests, [['global',0], ['local',0], ['local',200], ['global',500]]);
  await p.frame('local'); await p.to(750);
  assert.deepEqual(p.requests.at(-1), ['local',750]);
});

test('failed layer backs off independently, then recovers its normal cadence', async () => {
  const p = panel();
  await p.frame('local',false); await p.frame('global'); await p.to(1000);
  assert.deepEqual(p.requests, [['global',0], ['local',0], ['global',500], ['local',1000]]);
  await p.frame('local',false); await p.to(2999);
  assert.equal(p.requests.filter(([k])=>k==='local').length, 2);
  await p.to(3000); await p.frame('local'); await p.to(3200);
  assert.deepEqual(p.requests.slice(-2), [['local',3000], ['local',3200]]);
});

test('hidden or inactive panel cancels polling and resumes once per layer', async () => {
  const p = panel();
  await p.visibility(true); assert.equal(p.pending.size,0);
  await p.to(5000); assert.equal(p.requests.length,2);
  await p.visibility(false); assert.deepEqual(p.requests.slice(-2), [['global',5000],['local',5000]]);
  p.ui.setActive(false); await p.to(10000); assert.equal(p.requests.length,4);
});

function threeMock() {
  class Object3D {
    rotation={}; position={set() {}}; target={set() {}};
    setPixelRatio() {} setSize() {} updateProjectionMatrix() {} add() {}
    setAttribute() {} computeBoundingSphere() {}
  }
  const three={WebGLRenderer:Object3D, Scene:Object3D, Color:Object3D, PerspectiveCamera:Object3D,
    OrbitControls:Object3D, GridHelper:Object3D, AxesHelper:Object3D, BufferGeometry:Object3D,
    PointsMaterial:Object3D, BufferAttribute:Object3D,
    Points:class extends Object3D { constructor() { super(); three.points=this; } }};
  return three;
}

test('failed Three.js or WebGL initialization leaves an active 2D map and retryable toggle', async () => {
  for (const three of [undefined, {...threeMock(), WebGLRenderer:class {constructor(){throw Error('WebGL');}}}]) {
    const p=panel(three);
    p.toggle.onclick();
    assert.ok(!p.attributes.has('hidden'));
    assert.ok(!p.toggle.disabled);
    await p.frame('local'); await p.to(200);
    assert.match(p.status.textContent,/cloudUnavailable/);
    assert.deepEqual(p.requests.at(-1),['local',200]);
  }
});

test('cloud aligns with the grid, hides the SVG, resumes once after hiding and switches back', async () => {
  const three=threeMock(),p=panel(three);
  p.toggle.onclick();
  assert.ok(p.attributes.has('hidden'));
  assert.equal(three.points.rotation.x,-Math.PI/2);
  await p.frame('clouds');
  assert.match(p.status.textContent,/view3dCloud/);
  await p.visibility(true); await p.to(3000);
  assert.deepEqual(p.requests.slice(2),[['clouds',0]]);
  await p.visibility(false); await p.visibility(false);
  assert.deepEqual(p.requests.slice(3),[['clouds',3000]]);
  await p.visibility(true); assert.equal(p.pending.size,0);
  await p.visibility(false); await p.frame('clouds',false);
  assert.match(p.status.textContent,/cloudUnavailable/);
  await p.to(4000); await p.frame('clouds');
  assert.doesNotMatch(p.status.textContent,/cloudUnavailable/);
  p.toggle.onclick();
  assert.ok(!p.attributes.has('hidden'));
  assert.deepEqual(p.requests.slice(-2),[['global',4000],['local',4000]]);
});
