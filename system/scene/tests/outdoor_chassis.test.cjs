// SPDX-License-Identifier: MulanPSL-2.0
const test = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {runInNewContext} = require('node:vm');
const page = readFileSync(require.resolve('../scene_service/web_assets/outdoor.html'),'utf8');
const script = page.split('<script>').at(-1).split('</script>')[0];
const flush = () => new Promise(resolve=>setImmediate(resolve));

async function outdoor(initial) {
  const elements = new Map(), images = [], commands = [];
  let next=initial, poll;
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      attrs:{}, children:[], classList:{toggle(){}}, clientWidth:600, clientHeight:400,
      append(item){this.children.push(item)}, replaceChildren(fragment){this.children=fragment.children},
      setAttribute(key,value){this.attrs[key]=value}, addEventListener(key,fn){this[key]=fn},
    });
    return elements.get(id);
  }
  const root=element('outdoor-app'), tabs=element('outdoor-tabs'), window=element('window');
  const heading={...element('heading'),dataset:{mode:'heading'}};
  const legend=['flat','stairs','unknown'].map(gait=>({dataset:{gait}}));
  root.querySelector=element;
  root.querySelectorAll=()=>legend;
  tabs.querySelectorAll=()=>[heading];
  window.createOutdoorCostmaps=()=>({setActive(){}});
  const document={...element('document'),getElementById:id=>id==='sbar'?null:element(id),
    createElementNS:()=>element(Symbol()),createDocumentFragment:()=>element(Symbol())};
  runInNewContext(script,{document,window,t:String,ResizeObserver:class {observe(){}},
    setTimeout(fn){poll=fn},confirm:()=>true,
    async fetch(path,options){
      if(path==='/api/outdoor/satellite')return new Promise(resolve=>images.push(image=>
        resolve({ok:true,json:()=>({image,x:0,y_top:0,width:2,height:1})})));
      if(options.body)commands.push(JSON.parse(options.body));
      const body=path==='/api/outdoor/state'?structuredClone(next):
        path==='/api/outdoor/capture'?{ok:false,detail:'action failed'}:{};
      return {ok:true,json:()=>body};
    }});
  document.DOMContentLoaded();
  await flush();
  return {element,heading,legend,images,commands,svg:element('#od-svg'),window,
    html:()=>element('#od-panel').innerHTML,
    async update(state){next=state;await poll();await flush()},
    async command(command){root.click({target:{closest:()=>({dataset:{command}})}});await flush()},
    async select(id,value){root.change({target:{id,value,blur(){}}});await flush()},
    tab(mode){tabs.click({target:{closest:()=>({dataset:{mode}})},stopPropagation(){}})},
  };
}

test('only fresh, advertised controls appear; mode and gait are semantic strings',async()=>{
  const chassis={fresh:true,control_mode:'navigation',gait:'flat',
    manual_controls:{mode:['navigation'],gait:['flat'],posture:['stand']}};
  const state={status:{},navigation:{chassis}};
  const p=await outdoor(state);
  assert.match(p.html(),/chassis-stand/);
  assert.match(p.html(),/value="navigation" selected/);
  assert.match(p.html(),/value="flat" selected/);
  assert.doesNotMatch(p.html(),/chassis-crouch|value="stairs"|value="regular"/);
  await p.select('od-chassis-mode','navigation');
  await p.select('od-chassis-gait','flat');
  assert.deepEqual(p.commands,[{action:'mode',value:'navigation'},{action:'gait',value:'flat'}]);
  for(const c of [undefined,{}, {...chassis,fresh:false},{fresh:true,manual_controls:{}}]){
    await p.update({...state,navigation:{chassis:c}});
    assert.doesNotMatch(p.html(),/od-chassis-|chassis-stand|chassis-crouch/);
  }
});

test('wheeled maps omit gait fields; heading and individual gait labels follow capabilities',async()=>{
  const map={ok:true,locomotion_mode:'wheeled'};
  const p=await outdoor({map,status:{},navigation:{}});
  p.tab('capture');
  assert.doesNotMatch(p.html(),/gait/i);
  assert.ok(p.heading.hidden&&p.legend.every(item=>item.hidden));
  const navigation={heading_calibration_available:true,heading_calibration:{phase:'idle'},
    gait_switching_enabled:true,chassis:{supported_gaits:['flat']}};
  await p.update({map:{...map,locomotion_mode:'legged'},status:{},navigation});
  assert.deepEqual(p.legend.map(item=>item.hidden),[false,true,false]);
  assert.equal(p.heading.hidden,false);
  p.tab('heading'); assert.match(p.html(),/heading-prepare/);
  await p.update({map,status:{},navigation:{...navigation,heading_calibration_available:false}});
  assert.ok(p.heading.hidden&&p.legend.every(item=>item.hidden));
  assert.doesNotMatch(p.html(),/heading-prepare/);
});

test('satellite responses cannot cross map IDs or versions, including manual requests',async()=>{
  const state=(map_id,version)=>({status:{},map:{ok:true,map_id,version}});
  const p=await outdoor(state('a',1));
  const image=()=>p.element('#od-satellite').children[0]?.attrs.href;
  await p.update(state('b',1));
  p.images[0]('data:image/jpeg;base64,AAAA');await flush();
  assert.equal(image(),undefined);assert.equal(p.images.length,2);
  p.images[1]('data:image/jpeg;base64,BBBB');await flush();
  assert.equal(image(),'data:image/jpeg;base64,BBBB');
  await p.command('satellite');await p.command('satellite');
  await p.update(state('b',2));
  p.images[2]('data:image/jpeg;base64,CCCC');await flush();
  assert.equal(image(),undefined);assert.equal(p.images.length,4);
  p.images[3]('data:image/jpeg;base64,DDDD');await flush();
  assert.equal(image(),'data:image/jpeg;base64,DDDD');
});

test('successful polling clears only the poll error',async()=>{
  const failure={ok:false,detail:'map unavailable'};
  const p=await outdoor(failure),banner=p.element('#od-error');
  assert.equal(banner.textContent,'map unavailable');
  await p.update({status:{}});assert.equal(banner.hidden,true);
  await p.command('discard');await p.update(failure);
  assert.match(banner.textContent,/map unavailable/);
  await p.update({status:{}});assert.equal(banner.textContent,'action failed');
});

test('recording follows the robot until pan or zoom and resets for the next session',async()=>{
  const state=(x,session_id='a',state='recording')=>({capture_pose:{x,y:5},
    status:{session:{state,session_id},live_track:[{x,y:5}]}});
  const p=await outdoor(state(1));
  const view=()=>p.svg.attrs.viewBox.split(' ').map(Number);
  const center=()=>{const [x,y,w,h]=view();return [x+w/2,y+h/2]};
  await p.update(state(75));assert.deepEqual(center(),[75,-5]);
  p.svg.wheel({deltaY:1,preventDefault(){}});
  const zoomed=view();await p.update(state(120));assert.deepEqual(view(),zoomed);
  await p.update(state(121,'a','paused'));await p.update(state(122));assert.deepEqual(view(),zoomed);
  await p.update(state(150,'b'));assert.deepEqual(center(),[150,-5]);
  p.svg.pointerdown({button:0,clientX:5,clientY:10});
  p.window.pointermove({clientX:105,clientY:10});p.window.pointerup();
  const panned=view();assert.notEqual(center()[0],150);
  await p.update(state(200,'b'));assert.deepEqual(view(),panned);
});
