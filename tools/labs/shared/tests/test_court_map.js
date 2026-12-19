'use strict';
const assert=require('node:assert/strict');
const map=require('../court_map.js');
for(const venue of [{x:21,y:12},{x:18,y:10}]){
 assert.deepEqual(map.toPixel(0,0,venue),[380,215]);
 assert.deepEqual(map.toPixel(-venue.x/2,venue.y/2,venue),[40,45]);
 assert.deepEqual(map.toWorld(...map.toPixel(2.35,-1.27,venue),venue),[2.35,-1.27]);
 const nodes=[],poleMarkers=[];
 const g={replaceChildren(){nodes.length=0;},append(node){nodes.push(node);}};
 const tag=(name,attrs,text)=>({name,attrs,text});
 map.drawSurface(g,venue,tag,(...args)=>poleMarkers.push(args));
 assert.equal(poleMarkers.length,2);
 for(const marker of poleMarkers){
   assert.equal(marker[3],0.025); // 25 mm radius = 50 mm diameter.
   assert.equal(marker[4],'#f2ca36');
   assert.equal(marker[5],null); // No outline / line width.
 }
 assert.equal(nodes.filter(n=>n.name==='rect').length,2);
 const lines=nodes.filter(n=>n.name==='line');
 assert.equal(lines.length,15); // 11 court lines and four AprilTag markers
 const tags=lines.filter(n=>n.attrs.stroke==='#318fe8');
 assert.equal(tags.length,4);
 const expectedTagLineWidth=.03*Math.min(680/venue.x,340/venue.y);
 for(const marker of tags){
   assert.ok(Math.abs(marker.attrs['stroke-width']-expectedTagLineWidth)<1e-9);
 }
 for(const marker of tags){
   const a=map.toWorld(marker.attrs.x1,marker.attrs.y1,venue);
   const b=map.toWorld(marker.attrs.x2,marker.attrs.y2,venue);
   assert.ok(Math.abs(Math.hypot(b[0]-a[0],b[1]-a[1])-.2)<.02);
 }
}
console.log('Court map checks passed');
