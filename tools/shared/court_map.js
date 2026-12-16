'use strict';
// Preserve existing selector geometry; this is not the navigation map.
(function(root){
function toPixel(x,y,venue){return [380+680*x/venue.x,215-340*y/venue.y];}
function toWorld(x,y,venue){return [+(venue.x*(x-380)/680).toFixed(2),+(venue.y*(215-y)/340).toFixed(2)];}
function drawSurface(g,venue,tag,plotCircle){
  const worldToPixel=(x,y)=>toPixel(x,y,venue);
  g.replaceChildren();
  g.append(tag('rect',{x:40,y:45,width:680,height:340,rx:7,fill:'#152b36',
                       stroke:'#456477','stroke-width':2}));
  const [left,top]=worldToPixel(-7.7,3.6);
  const width=15.4*680/venue.x,height=7.2*340/venue.y;
  g.append(tag('rect',{x:left,y:top,width,height,fill:'#203e46',stroke:'#9bb7c7',
                       'stroke-width':2}));
  // Existing court and service-line depiction, selector only (not Nav2 map).
  for(const y of [-3.05,0,3.05]){
    const a=worldToPixel(-7.7,y),b=worldToPixel(7.7,y);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#9bb7c7','stroke-opacity':.65,'stroke-width':1}));
  }
  for(const x of [-7.7,-5.94,-1.98,0,1.98,5.94,7.7]){
    const a=worldToPixel(x,-3.6),b=worldToPixel(x,3.6);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],
                         stroke:'#91a6b5','stroke-opacity':.42,'stroke-width':1}));
  }
  for(const y of [-3.05,3.05])plotCircle(g,0,y,4,'#f1b77b','#815730');
  for(const [x1,y1,x2,y2] of [[.007071,2.901508,.148492,3.042929],[.148492,-3.042929,.007071,-2.901508],[-.148492,3.042929,-.007071,2.901508],[-.007071,-2.901508,-.148492,-3.042929]]){
    const a=worldToPixel(x1,y1),b=worldToPixel(x2,y2);
    g.append(tag('line',{x1:a[0],y1:a[1],x2:b[0],y2:b[1],stroke:'#ffffff','stroke-width':.006*Math.min(680/venue.x,340/venue.y)}));
  }
  g.append(tag('text',{x:47,y:38,fill:'#a6b6c4','font-size':10},
               'Court-fixed map coordinates (+Y up)'));
}

const api={toPixel,toWorld,drawSurface};
if(typeof module!=='undefined'&&module.exports)module.exports=api;
if(root)root.SCCourtMap=api;
})(typeof window!=='undefined'?window:null);
