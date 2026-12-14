'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const vm = require('node:vm');
const fs = require('node:fs');
const path = require('node:path');
const app = fs.readFileSync(path.resolve(__dirname,'../web/app.js'),'utf8');
const start = app.indexOf('function labelFromIndex(n){');
const end = app.indexOf('function refreshPosePresets(',start);
assert.ok(start>0 && end>start, 'Pose helpers not found');
const context = vm.createContext({structuredClone});
vm.runInContext(app.slice(start,end),context);
const merge = (yaml,browser)=>JSON.parse(JSON.stringify(context.mergeSavedPoses(yaml,browser)));
const pose = (x,y,yaw)=>({x,y,yaw_deg:yaw});

test('imports browser-only named presets without dropping YAML poses',()=>{
  assert.deepEqual(merge({A:pose(1,0,0)},{B:pose(2,0,0)}),
    {A:pose(1,0,0),B:pose(2,0,0)});
});
test('retains identical saved poses instead of duplicating',()=>{
  assert.deepEqual(merge({A:pose(1,0,0)},{A:pose(1,0,0)}),
    {A:pose(1,0,0)});
});
test('preserves both changed browser and YAML values using a new label',()=>{
  assert.deepEqual(merge({A:pose(1,0,0)},{A:pose(3,0,0)}),
    {A:pose(1,0,0),B:pose(3,0,0)});
});
test('ignores invalid/corrupt browser cache entries',()=>{
  const found=merge({A:pose(1,0,0)},
    {bad:pose(2,0,0),C:{x:8,y:0,yaw_deg:0},D:{x:0,y:0},E:pose(2,0,0)});
  assert.deepEqual(found,{A:pose(1,0,0),E:pose(2,0,0)});
});
