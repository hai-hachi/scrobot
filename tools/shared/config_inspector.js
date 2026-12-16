'use strict';
/* Read-only parameter preview. JSON is a YAML 1.2-compatible representation;
   this displays resolved API values, not the original YAML file. */
(function(root){
  function format(value){return JSON.stringify(value,null,2) ?? 'Unavailable';}
  function render(target,value){
    if(!target)return;
    target.textContent=format(value);
  }
  const api={format,render};
  if(typeof module!=='undefined'&&module.exports)module.exports=api;
  if(root)root.SCConfigInspector=api;
})(typeof window!=='undefined'?window:null);
