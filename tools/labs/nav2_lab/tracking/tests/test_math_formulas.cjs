'use strict';
const {test}=require('node:test');
const assert=require('node:assert/strict');
const {definitions}=require('../web/math_formulas.js');

test('complete source-faithful one- and two-surface full laws are displayed',()=>{
  const required=[
    'smc1-s','smc1-omega','smc1-v','smc1-reaching',
    'smc2-s','smc2-omega','smc2-v','smc2-reaching',
    'gx','q','sat-definition','denominator','switch-enable',
    'body-x','body-y','body-heading','carrot-radius','carrot-window',
    'carrot-curvature','reference-speed','reference-omega',
    'limit-angular','limit-accel','limit-wheel'
  ];
  for(const id of required){
    assert.ok(definitions[id],id);
    assert.ok(definitions[id].tex.length>10,id);
    assert.ok(definitions[id].mml.length>15,id);
  }
  assert.match(definitions['smc1-s'].tex,/\\lambda_x e_x/);
  assert.match(definitions['smc1-omega'].tex,/-\\lambda_x R_1\(e_x\)\+R_2\(s\)/);
  assert.match(definitions['smc2-s'].tex,/s_1=e_x/);
  assert.match(definitions['smc2-omega'].tex,/\\omega_R/);
  assert.doesNotMatch(definitions['smc2-omega'].tex,/\\lambda_x/);
  assert.match(definitions['smc1-v'].tex,/\\cos/);
  assert.match(definitions['smc2-v'].tex,/\\cos/);
});

test('tunable reaching, guard, saturation and actuator symbols all appear',()=>{
  const all=Object.values(definitions).map(x=>x.tex).join('\n');
  for(const term of [
    '\\lambda_y','\\lambda_x','k_s','k_x','\\eta_x','\\eta',
    '\\phi_x','\\phi','\\delta_D','\\chi_{\\mathrm{sat}}',
    '\\omega_{\\max}','a_{\\max}','\\alpha_{\\max}',
    '\\operatorname{sat}','\\kappa_R','v_R','\\omega_R'
  ])assert.ok(all.includes(term),term);
  assert.match(definitions['sat-definition'].mml,/<mtable>/);
  assert.match(definitions['smc1-omega'].mml,/<mfrac>/);
  assert.match(definitions['smc2-omega'].mml,/<mfrac>/);
  assert.match(definitions['smc1-s'].mml,/<msub>/);
});

test('static MathML fallback is local and every formula is validly wrapped',()=>{
  for(const [key,x] of Object.entries(definitions)){
    assert.ok(x.mml.startsWith('<mrow>'),key);
    assert.ok(x.mml.endsWith('</mrow>'),key);
    const opens=(x.mml.match(/<mrow>/g)||[]).length;
    const closes=(x.mml.match(/<\/mrow>/g)||[]).length;
    assert.equal(opens,closes,key+' mrow balance');
  }
});


test('SMC-y1 display uses actual tuning symbols and consistent requested velocities',()=>{
  const d=definitions;
  assert.match(d['smc1-single'].tex,/R_1\(e_x\)=k_xe_x/);
  assert.match(d['smc1-coupled'].tex,/R_2\(s\)=k_ss/);
  assert.match(d['smc1-r'].tex,/\\eta_x/);
  assert.match(d['smc1-r'].tex,/\\phi_x/);
  assert.match(d['smc1-omega'].tex,/\\omega_d=/);
  assert.match(d['smc1-v'].tex,/v_d=.*e_y\\omega_d\+R_1/);
  assert.match(d['smc1-ex-reaching'].tex,/\\dot e_x=-R_1/);
  assert.match(d['smc1-s-reaching'].tex,/\\dot s=-R_2/);
  for(const k of ['smc1-ex-reaching','smc1-s-reaching','smc1-reaching'])
    assert.match(d[k].mml,/ideal/);
});


test('Python II.3 display uses e_y and e_theta+lambda e_x',()=>{
  const d=definitions;
  assert.match(d['ey1-single'].tex,/s_1=e_y/);
  assert.match(d['ey1-coupled'].tex,/s_2=e_\\theta\+\\lambda e_x/);
  assert.match(d['ey1-omega'].tex,/\{e_x\}/);
  assert.match(d['ey1-v'].tex,/e_y-\\frac1\\lambda/);
  assert.match(d['ey1-guard'].tex,/D=e_x/);
});


test('Python I.4 second-order lateral math uses integrated omega and correct reference terms',()=>{
  const d=definitions;
  for(const key of ['ey2-single','ey2-dey','ey2-fy','ey2-wdot',
    'ey2-coupled','ey2-s2-rate','ey2-v','ey2-guard']){
    assert.ok(d[key],key);
    assert.ok(d[key].mml.startsWith('<mrow>'),key);
  }
  assert.match(d['ey2-single'].tex,/s_1=\\dot e_y\+c_ye_y/);
  assert.match(d['ey2-coupled'].tex,/s_2=e_\\theta\+\\lambda e_x/);
  assert.match(d['ey2-fy'].tex,/v_R\\omega_R\\cos\(e_\\theta\)-2v_R\\omega\\cos\(e_\\theta\)/);
  assert.match(d['ey2-fy'].tex,/\\omega v-\\omega\^2e_y/);
  assert.match(d['ey2-wdot'].tex,/\\dot\\omega_d=\\frac\{F_y\+c_y\\dot e_y\+R_1\(s_1\)\}\{e_x\}/);
  assert.match(d['ey2-wdot'].tex,/\\int_0\^t\\dot\\omega_d/);
  assert.match(d['ey2-v'].tex,/\\frac\{\\omega_R\}\{\\lambda\}/);
  assert.match(d['ey2-v'].tex,/\\frac\{R_2\(s_2\)\}\{\\lambda\}/);
  assert.match(d['ey2-guard'].tex,/D=e_x/);
});
