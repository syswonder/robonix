// SPDX-License-Identifier: MulanPSL-2.0
const test = require('node:test');
const assert = require('node:assert/strict');
const {readFileSync} = require('node:fs');
const {runInNewContext} = require('node:vm');
const page=readFileSync(require.resolve('../scene_service/web_assets/outdoor.html'),'utf8');
const render=page.slice(page.indexOf('function renderDetails()'),page.indexOf('function renderPlan('));
function details(chassis) {
  return runInNewContext(render+';renderDetails()', {state:{navigation:{chassis}},
    esc:String,tr:String,$:()=>null,field:()=>'',chassisBusy:false,chassisMode:'',chassisGait:'',chassisMessage:''});
}
test('only fresh, advertised controls appear',()=>{
  const c={fresh:true,manual_controls:{mode:['navigation'],gait:['flat'],posture:['stand']}};
  const html=details(c);
  assert.match(html,/chassis-stand/);
  assert.match(html,/value="navigation"/);
  assert.match(html,/value="flat"/);
  assert.doesNotMatch(html,/chassis-crouch|value="stairs"|value="regular"/);
  for(const noControls of [undefined,{}, {...c,fresh:false},{fresh:true,manual_controls:{}}])
    assert.doesNotMatch(details(noControls),/od-chassis-|chassis-stand|chassis-crouch/);
});
