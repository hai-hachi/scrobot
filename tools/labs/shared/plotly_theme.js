'use strict';
/* Presentation-only Plotly defaults. Each call returns independent objects. */
(function(root){
  function axis(title, overrides={}){
    return {title:{text:title,font:{size:10}},tickfont:{size:9},
      gridcolor:'#344457',zeroline:true,zerolinecolor:'#91a6b5',
      showline:true,linecolor:'#516b7b',automargin:true,showspikes:true,
      spikecolor:'#849daa',spikemode:'across',spikesnap:'cursor',...overrides};
  }
  function layout(x,y,xy=false,{margin={l:48,r:12,t:42,b:36},axisOptions={},extra={}}={}){
    return {autosize:true,margin:{...margin},
      paper_bgcolor:'rgba(0,0,0,0)',plot_bgcolor:'#101d2a',
      font:{family:'Inter, system-ui, sans-serif',size:10,color:'#edf5fa'},
      xaxis:axis(x,axisOptions),yaxis:axis(y,axisOptions),
      hovermode:xy?'closest':'x unified',dragmode:'zoom',
      hoverlabel:{bgcolor:'#1f2d3c',bordercolor:'#344457',font:{color:'#edf5fa',size:11}},
      legend:{orientation:'h',x:0,y:1.02,yanchor:'bottom',font:{size:10}},showlegend:true,...extra};
  }
  const api={axis,layout};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;
  if(root)root.SCPlotlyTheme=api;
})(typeof window!=='undefined'?window:null);
