'use strict';
const assert=require('node:assert/strict');
const map=require('../court_map.js');
for(const venue of [{x:21,y:12},{x:18,y:10}]){
 assert.deepEqual(map.toPixel(0,0,venue),[380,215]);
 assert.deepEqual(map.toPixel(-venue.x/2,venue.y/2,venue),[40,45]);
 assert.deepEqual(map.toWorld(...map.toPixel(2.35,-1.27,venue),venue),[2.35,-1.27]);
 const nodes=[];
 const g={replaceChildren(){nodes.length=0;},append(node){nodes.push(node);}};
 const tag=(name,attrs,text)=>({name,attrs,text});
 map.drawSurface(g,venue,tag,()=>{});
 assert.equal(nodes.filter(n=>n.name==='rect').length,2);
 assert.equal(nodes.filter(n=>n.name==='line').length,10);
}
console.log('Court map checks passed');
