'use strict';
// Preserve existing selector geometry; this is not the navigation map.
(function(root){
function toPixel(x,y,venue){return [380+680*x/venue.x,215-340*y/venue.y];}
function toWorld(x,y,venue){return [+(venue.x*(x-380)/680).toFixed(2),+(venue.y*(215-y)/340).toFixed(2)];}
const VIEW_BOX='40 45 680 340';
function drawSurface(g,venue,tag,plotCircle){
  const worldToPixel=(x,y)=>toPixel(x,y,venue);
  g.replaceChildren();
  g.ownerSVGElement?.setAttribute('viewBox',VIEW_BOX);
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
  // Net posts are 50 mm diameter in the production Gazebo world.
  for(const y of [-3.05,3.05])plotCircle(g,0,y,0.025,'#f2ca36',null);
  for(const [x1,y1,x2,y2] of [[.007071,2.901508,.148492,3.042929],[.148492,-3.042929,.007071,-2.901508],[-.148492,3.042929,-.007071,2.901508],[-.007071,-2.901508,-.148492,-3.042929]]){
    const a=worldToPixel(x1,y1),b=worldToPixel(x2,y2);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:'#318fe8','stroke-width':.03*Math.min(680/venue.x,340/venue.y)}));
  }

}

function drawPoseMarker(group,x,y,yawDeg,venue,tag,options={}){
  if(!group||typeof tag!=='function')return null;
  const values=[x,y,yawDeg,venue?.x,venue?.y];
  if(!values.every(Number.isFinite)||venue.x<=0||venue.y<=0)return null;
  const [cx,cy]=toPixel(x,y,venue);
  const yaw=yawDeg*Math.PI/180;
  const color=options.color||'#4ae0b0';
  const radius=Number.isFinite(options.radius)?options.radius:4;
  const length=Number.isFinite(options.length)?options.length:12;
  const strokeWidth=Number.isFinite(options.strokeWidth)?options.strokeWidth:2.5;
  const outline=options.outline||'#f7f7f7';
  const outlineWidth=Number.isFinite(options.outlineWidth)?options.outlineWidth:1.3;
  group.append(tag('circle',{cx,cy,r:radius,fill:color,stroke:outline,
                           'stroke-width':outlineWidth}));
  group.append(tag('line',{x1:cx,y1:cy,x2:cx+length*Math.cos(yaw),
                           y2:cy-length*Math.sin(yaw),stroke:color,
                           'stroke-width':strokeWidth,'stroke-linecap':'round'}));
  return [cx,cy];
}

const api={VIEW_BOX,toPixel,toWorld,drawSurface,drawPoseMarker};
if(typeof module!=='undefined'&&module.exports)module.exports=api;
if(root)root.SCCourtMap=api;
})(typeof window!=='undefined'?window:null);
