'use strict';
// Preserve existing selector geometry; this is not the navigation map.
(function(root){
function toPixel(x,y,venue){return [380+680*x/venue.x,215-340*y/venue.y];}
function toWorld(x,y,venue){return [+(venue.x*(x-380)/680).toFixed(2),+(venue.y*(215-y)/340).toFixed(2)];}
function drawSurface(g,venue,tag,plotCircle){
  const worldToPixel=(x,y)=>toPixel(x,y,venue);
  g.replaceChildren();
  g.ownerSVGElement?.setAttribute('viewBox','40 45 680 340');
  g.append(tag('rect',{x:40,y:45,width:680,height:340,rx:7,fill:'#152b36',
                       stroke:'#456477','stroke-width':2}));
  const [left,top]=worldToPixel(-7.7,3.6);
  const width=15.4*680/venue.x,height=7.2*340/venue.y;
  g.append(tag('rect',{x:left,y:top,width,height,fill:'#203e46',stroke:'#9bb7c7',
                       'stroke-width':2}));
  // Existing court and service-line depiction, selector only (not Nav2 map).
  for(const y of [-3.05,-2.59,2.59,3.05]){
    const a=worldToPixel(-6.7,y),b=worldToPixel(6.7,y);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#9bb7c7','stroke-opacity':.65,'stroke-width':1}));
  }
  for(const x of [-6.7,-5.94,-1.98,0,1.98,5.94,6.7]){
    const a=worldToPixel(x,-3.05),b=worldToPixel(x,3.05);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#91a6b5','stroke-opacity':.42,'stroke-width':1}));
  }
  for(const y of [-3.05,3.05])plotCircle(g,0,y,4,'#f1b77b','#815730');
  for(const [x1,y1,x2,y2] of [[.007071,2.901508,.148492,3.042929],[.148492,-3.042929,.007071,-2.901508],[-.148492,3.042929,-.007071,2.901508],[-.007071,-2.901508,-.148492,-3.042929]]){
    const a=worldToPixel(x1,y1),b=worldToPixel(x2,y2);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:'#ffffff','stroke-width':.006*Math.min(680/venue.x,340/venue.y)}));
  }

}

function drawPoseMarker(g,x,y,yawDeg,venue,tag,color){
  const [px,py]=toPixel(x,y,venue);
  const yaw=yawDeg*Math.PI/180;
  g.append(tag('circle',{cx:px,cy:py,r:4,fill:color,stroke:'#f7f7f7',
                         'stroke-width':1.3}));
  g.append(tag('line',{x1:px,y1:py,x2:px+12*Math.cos(yaw),
                       y2:py-12*Math.sin(yaw),stroke:color,
                       'stroke-width':2.5,'stroke-linecap':'round'}));
  return [px,py];
}

const api={toPixel,toWorld,drawSurface,drawPoseMarker};
if(typeof module!=='undefined'&&module.exports)module.exports=api;
if(root)root.SCCourtMap=api;
})(typeof window!=='undefined'?window:null);
