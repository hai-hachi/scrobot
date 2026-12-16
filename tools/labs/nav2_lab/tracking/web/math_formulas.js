'use strict';
// Tracker full-SMC equations. Every expression has original LaTeX source
// and an offline-native MathML fallback (no CDN required for legible math).
// A non-blocking optional KaTeX enhancement provides typeset LaTeX when online.
(function(root){
  const tag=(name,body)=>'<'+name+'>'+body+'</'+name+'>';
  const mi=t=>tag('mi',t);
  const mo=t=>tag('mo',t.replaceAll('&','&amp;').replaceAll('<','&lt;'));
  const mn=t=>tag('mn',t);
  const row=(...values)=>tag('mrow',values.join(''));
  const sub=(base,suffix)=>'<msub>'+mi(base)+(isNaN(Number(suffix))?mi(suffix):mn(suffix))+'</msub>';
  const sup=(base,power)=>'<msup>'+base+mn(power)+'</msup>';
  const frac=(numerator,denominator)=>'<mfrac>'+row(numerator)+row(denominator)+'</mfrac>';
  const par=x=>row(mo('('),x,mo(')'));
  const fn=(name,arg)=>row('<mi mathvariant="normal">'+name+'</mi>',par(arg));
  const minus=mo('−'),plus=mo('+'),eq=mo('=');
  const EX=sub('e','x'), EY=sub('e','y'), ET=sub('e','θ');
  const LX=sub('λ','x'), LY=sub('λ','y');
  const KX=sub('k','x'), KS=sub('k','s');
  const ETAX=sub('η','x'), PHIX=sub('φ','x');
  const ETA=mi('η'), PHI=mi('φ');
  const WR=sub('ω','R'),VR=sub('v','R');
  const XR=sub('x','R'),YR=sub('y','R'),TR=sub('θ','R');
  const SR=sub('s','R'),S1=sub('s','1'),S2=sub('s','2');
  const g=arg=>row(sub('g','x'),par(arg));
  const q=arg=>row(mi('q'),par(arg));
  const sat=arg=>row('<mi mathvariant="normal">sat</mi>',par(arg));
  const v1=sub('v','1s'),w1=sub('ω','1s');
  const v2=sub('v','2s'),w2=sub('ω','2s');
  const gxDef=row(KX,EX,plus,sub('χ','sat'),ETAX,sat(frac(EX,PHIX)));
  const qDef=row(KS,mi('s'),plus,sub('χ','sat'),ETA,sat(frac(mi('s'),PHI)));
  const commonV=omega=>row(VR,fn('cos',ET),plus,EY,omega,plus,g(EX));
  const baseW=row(WR,plus,LY,VR,fn('sin',ET));
  const definitions={
    'shared-vel-envelope':{tex:"|v|+\\frac{b}{2}|\\omega|\\leq V_{w,\\max}=0.5236\\ \\mathrm{m/s}",mml:row(mo('|'),mi('v'),mo('|'),plus,frac(mi('b'),mn('2')),mo('|'),mi('ω'),mo('|'),mo('≤'),sub('V','w,max'),eq,mn('0.5236'),mi('m/s'))},
    'shared-vel-scale':{tex:"\\alpha=\\min\\!\\left(1,\\frac{V_{w,\\max}}{|v_d|+\\frac b2|\\omega_d|}\\right)",mml:row(mi('α'),eq,fn('min',row(mn('1'),mo(','),frac(sub('V','w,max'),row(mo('|'),sub('v','d'),mo('|'),plus,frac(mi('b'),mn('2')),mo('|'),sub('ω','d'),mo('|'))))))},
    'shared-vel-remap':{tex:"(v,\\omega)=\\alpha(v_d,\\omega_d)",mml:row(par(row(mi('v'),mo(','),mi('ω'))),eq,mi('α'),par(row(sub('v','d'),mo(','),sub('ω','d'))))},
    'shared-acc-envelope':{tex:"|\\dot v|+\\frac b2|\\dot\\omega|\\leq A_{w,\\max}=2.0944\\ \\mathrm{m/s^2}",mml:row(mo('|'),mi('v̇'),mo('|'),plus,frac(mi('b'),mn('2')),mo('|'),mi('ω̇'),mo('|'),mo('≤'),sub('A','w,max'),eq,mn('2.0944'),mi('m/s²'))},
    'shared-acc-wheel-left':{tex:"v_{L,k+1}=v_{L,k}+\\operatorname{clamp}(v_{L,d}-v_{L,k},-A_{w,\\max}\\Delta t,+A_{w,\\max}\\Delta t)",mml:row(sub('v','L,k+1'),eq,sub('v','L,k'),plus,fn('clamp',row(sub('v','L,d'),minus,sub('v','L,k'),mo(','),minus,sub('A','w,max'),mi('Δt'),mo(','),plus,sub('A','w,max'),mi('Δt'))))},
    'shared-acc-wheel-right':{tex:"v_{R,k+1}=v_{R,k}+\\operatorname{clamp}(v_{R,d}-v_{R,k},-A_{w,\\max}\\Delta t,+A_{w,\\max}\\Delta t)",mml:row(sub('v','R,k+1'),eq,sub('v','R,k'),plus,fn('clamp',row(sub('v','R,d'),minus,sub('v','R,k'),mo(','),minus,sub('A','w,max'),mi('Δt'),mo(','),plus,sub('A','w,max'),mi('Δt'))))},
    'shared-acc-remap':{tex:"v=\\frac{v_R+v_L}{2},\\qquad\\omega=\\frac{v_R-v_L}{b}",mml:row(mi('v'),eq,frac(row(sub('v','R'),plus,sub('v','L')),mn('2')),mo(';'),mi('ω'),eq,frac(row(sub('v','R'),minus,sub('v','L')),mi('b')))},
    'smc1-r':{tex:"R_1(e_x)=k_xe_x+\\chi_{\\rm sat}\\eta_x\\operatorname{sat}(e_x/\\phi_x),\\quad R_2(s)=k_ss+\\chi_{\\rm sat}\\eta\\operatorname{sat}(s/\\phi)",mml:row(sub('R','1'),par(EX),eq,gxDef,mo(';'),sub('R','2'),par(mi('s')),eq,qDef)},
    'heading-smc-initial':{tex:"\\begin{aligned}e_{\\theta,i}&=\\operatorname{wrap}(\\operatorname{atan2}(y_{c}-y,x_{c}-x)-\\theta)\\\\ s_i&=e_{\\theta,i},\\quad v_i=0\\\\ \\omega_i&=k_i s_i+\\eta_i\\operatorname{sat}(s_i/\\phi_i)\\end{aligned}",mml:row(sub('e','θ,i'),eq,fn('wrap',row(sub('θ','target'),minus,mi('θ'))),mo(';'),sub('v','i'),eq,mn('0'),mo(';'),sub('ω','i'),eq,sub('k','i'),sub('s','i'),plus,sub('η','i'),sat(frac(sub('s','i'),sub('φ','i'))))},
    'heading-smc-terminal':{tex:"\\begin{aligned}e_{\\theta,t}&=\\operatorname{wrap}(\\theta_{\\rm path,end}-\\theta)\\\\ s_t&=e_{\\theta,t},\\quad v_t=0\\\\ \\omega_t&=k_t s_t+\\eta_t\\operatorname{sat}(s_t/\\phi_t)\\end{aligned}",mml:row(sub('e','θ,t'),eq,fn('wrap',row(sub('θ','target'),minus,mi('θ'))),mo(';'),sub('v','t'),eq,mn('0'),mo(';'),sub('ω','t'),eq,sub('k','t'),sub('s','t'),plus,sub('η','t'),sat(frac(sub('s','t'),sub('φ','t'))))},
    'body-x':{
      tex:'e_x=\\cos\\theta\\,(x_R-x)+\\sin\\theta\\,(y_R-y)',
      mml:row(EX,eq,fn('cos',mi('θ')),par(row(XR,minus,mi('x'))),plus,
              fn('sin',mi('θ')),par(row(YR,minus,mi('y'))))
    },
    'body-y':{
      tex:'e_y=-\\sin\\theta\\,(x_R-x)+\\cos\\theta\\,(y_R-y)',
      mml:row(EY,eq,minus,fn('sin',mi('θ')),par(row(XR,minus,mi('x'))),
              plus,fn('cos',mi('θ')),par(row(YR,minus,mi('y'))))
    },
    'body-heading':{
      tex:'e_\\theta=\\operatorname{wrap}(\\theta_R-\\theta)',
      mml:row(ET,eq,fn('wrap',row(TR,minus,mi('θ'))))
    },
    'carrot-radius':{
      tex:'(x_R-x)^2+(y_R-y)^2=L^2\\quad\\text{(PP-circle lookahead)}',
      mml:row(sup(par(row(XR,minus,mi('x'))),2),plus,
              sup(par(row(YR,minus,mi('y'))),2),eq,
              sup(mi('L'),2))
    },
    'carrot-window':{
      tex:'A=P_{i-2},\\quad B=P_c,\\quad C=P_{i+2}',
      mml:row(mi('A'),eq,fn('P',row(SR,minus,mi('h'))),mo(';'),
              mi('B'),eq,fn('P',SR),mo(';'),
              mi('C'),eq,fn('P',row(SR,plus,mi('h'))))
    },
    'carrot-curvature':{
      tex:'\\kappa_R=\\frac{2\\left[(B-A)\\times(C-A)\\right]}{\\lVert B-A\\rVert\\lVert C-B\\rVert\\lVert C-A\\rVert}',
      mml:row(sub('κ','R'),eq,frac(
        row(mn('2'),par(row(par(row(mi('B'),minus,mi('A'))),mo('×'),
          par(row(mi('C'),minus,mi('A')))))),
        row(mo('|'),mi('B'),minus,mi('A'),mo('|'),
            mo('|'),mi('C'),minus,mi('B'),mo('|'),
            mo('|'),mi('C'),minus,mi('A'),mo('|'))))
    },
    'reference-speed':{
      tex:'v_R=v_{\\mathrm{shared}}\\,r_{\\mathrm{speed}}\\min\\!\\left(1,\\frac{d_{\\mathrm{remain}}}{0.75\\,\\mathrm m}\\right)',
      mml:row(VR,eq,sub('v','shared'),sub('r','speed'),
        fn('min',row(mn('1'),mo(','),frac(sub('d','remain'),row(mn('0.75'),mi('m'))))))
    },
    'reference-omega':{
      tex:'\\omega_R=v_R\\,\\kappa_R',
      mml:row(WR,eq,VR,sub('κ','R'))
    },
    'denominator':{
      tex:'D=1+\\lambda_y e_x,\\qquad |D|>\\delta_D',
      mml:row(mi('D'),eq,mn('1'),plus,LY,EX,mo(';'),
        mo('|'),mi('D'),mo('|'),mo('>'),sub('δ','D'))
    },
    'switch-enable':{
      tex:'\\chi_{\\mathrm{sat}}=\\begin{cases}1 &\\text{boundary saturation enabled}\\\\0&\\text{disabled}\\end{cases}',
      mml:row(sub('χ','sat'),eq,mo('{'),
        '<mtable><mtr><mtd>'+mn('1')+'</mtd><mtd><mtext>enabled</mtext></mtd></mtr>'+
        '<mtr><mtd>'+mn('0')+'</mtd><mtd><mtext>disabled</mtext></mtd></mtr></mtable>')
    },
    'sat-definition':{
      tex:'\\operatorname{sat}(z)=\\begin{cases}-1,&z<-1\\\\z,&|z|\\le1\\\\+1,&z>1\\end{cases}',
      mml:row(sat(mi('z')),eq,mo('{'),
        '<mtable>'+
          '<mtr><mtd>'+minus+mn('1')+'</mtd><mtd>'+mi('z')+mo('<')+minus+mn('1')+'</mtd></mtr>'+
          '<mtr><mtd>'+mi('z')+'</mtd><mtd>'+mo('|')+mi('z')+mo('|')+mo('≤')+mn('1')+'</mtd></mtr>'+
          '<mtr><mtd>'+plus+mn('1')+'</mtd><mtd>'+mi('z')+mo('>')+mn('1')+'</mtd></mtr>'+
        '</mtable>')
    },
    'gx':{
      tex:'g_x(e_x)=k_x e_x+\\chi_{\\mathrm{sat}}\\eta_x\\operatorname{sat}\\!\\left(\\frac{e_x}{\\phi_x}\\right)',
      mml:row(g(EX),eq,gxDef)
    },
    'q':{
      tex:'q(s)=k_s s+\\chi_{\\mathrm{sat}}\\eta\\operatorname{sat}\\!\\left(\\frac{s}{\\phi}\\right)',
      mml:row(q(mi('s')),eq,qDef)
    },
    'smc1-s':{
      tex:'s=e_\\theta+\\lambda_y e_y+\\lambda_x e_x',
      mml:row(mi('s'),eq,ET,plus,LY,EY,plus,LX,EX)
    },
    'smc1-omega':{
      tex:'\\omega_d=\\frac{\\omega_R+\\lambda_y v_R\\sin(e_\\theta)-\\lambda_x R_1(e_x)+R_2(s)}{1+\\lambda_y e_x}',
      mml:row(sub('ω','d'),eq,frac(row(baseW,minus,LX,sub('R','1'),par(EX),plus,sub('R','2'),par(mi('s'))),
                            row(mn('1'),plus,LY,EX)))
    },
    'smc1-v':{
      tex:'v_d=v_R\\cos(e_\\theta)+e_y\\omega_d+R_1(e_x)',
      mml:row(sub('v','d'),eq,VR,fn('cos',ET),plus,EY,sub('ω','d'),plus,sub('R','1'),par(EX))
    },
    'smc1-reaching':{
      tex:'\\dot e_x=-R_1(e_x),\\qquad \\dot s=-R_2(s)\\quad\\text{(ideal only)}',
      mml:row('<mover>'+EX+mo('˙')+'</mover>',eq,minus,sub('R','1'),par(EX),mo(';'),
        '<mover>'+mi('s')+mo('˙')+'</mover>',eq,minus,sub('R','2'),par(mi('s')),mo(';'),'<mtext>ideal only</mtext>')
    },
    'smc1-ex-reaching':{
      tex:'\\dot e_x=-R_1(e_x)\\quad\\text{(ideal)}',
      mml:row('<mover>'+EX+mo('˙')+'</mover>',eq,minus,sub('R','1'),par(EX),'<mtext> (ideal)</mtext>')
    },
    'smc1-s-reaching':{
      tex:'\\dot s=-R_2(s)\\quad\\text{(ideal)}',
      mml:row('<mover>'+mi('s')+mo('˙')+'</mover>',eq,minus,sub('R','2'),par(mi('s')),'<mtext> (ideal)</mtext>')
    },
    'smc2-s':{
      tex:'s_1=e_x,\\qquad s_2=e_\\theta+\\lambda_y e_y',
      mml:row(S1,eq,EX,mo(';'),S2,eq,ET,plus,LY,EY)
    },
    'smc2-omega':{
      tex:'\\omega_{2\\mathrm s}=\\frac{\\omega_R+\\lambda_y v_R\\sin(e_\\theta)+q(s_2)}{1+\\lambda_y e_x}',
      mml:row(w2,eq,frac(row(baseW,plus,q(S2)),row(mn('1'),plus,LY,EX)))
    },
    'smc2-v':{
      tex:'v_{2\\mathrm s}=v_R\\cos(e_\\theta)+e_y\\omega_{2\\mathrm s}+g_x(e_x)',
      mml:row(v2,eq,commonV(w2))
    },
    'smc2-reaching':{
      tex:'\\dot s_1=-g_x(e_x),\\qquad\\dot s_2=-q(s_2)\\quad\\text{(ideal only)}',
      mml:row('<mover>'+S1+mo('˙')+'</mover>',eq,minus,g(EX),mo(';'),
              '<mover>'+S2+mo('˙')+'</mover>',eq,minus,q(S2))
    },
    'ex1-s':{tex:"s_1=e_x,\\qquad s_2=e_\\theta+\\lambda e_y",mml:row(S1,eq,EX,mo(';'),S2,eq,ET,plus,mi('λ'),EY)},
    'ex2-s':{tex:"s_1=\\dot e_x+c_xe_x,\\qquad s_2=e_\\theta+\\lambda e_y",mml:row(S1,eq,mi('ėₓ'),plus,sub('c','x'),EX,mo(';'),S2,eq,ET,plus,mi('λ'),EY)},
    'ex-omega':{tex:"\\omega=\\frac{\\omega_R+\\lambda v_R\\sin(e_\\theta)+R_2(s_2)}{1+\\lambda e_x}",mml:row(mi('ω'),eq,frac(row(WR,plus,mi('λ'),VR,fn('sin',ET),plus,sub('R','2'),par(S2)),row(mn('1'),plus,mi('λ'),EX)))},
    'ex1-v':{tex:"v=v_R\\cos(e_\\theta)+e_y\\omega+R_1(e_x)",mml:row(mi('v'),eq,VR,fn('cos',ET),plus,EY,mi('ω'),plus,sub('R','1'),par(EX))},
    'ex2-v':{tex:"\\dot v_{\\rm cmd}=F_x+e_y\\dot\\omega_{\\rm alg}+c_x\\dot e_x+R_1(s_1),\\quad v_{\\rm cmd}=\\int\\dot v_{\\rm cmd}\\,dt",mml:row(mi('v̇'),eq,sub('F','x'),plus,EY,mi('ω̇'),plus,sub('c','x'),mi('ėₓ'),plus,sub('R','1'),par(S1))},
    'ex-reaching':{tex:"R_j(s_j)=k_js_j+\\chi_{\\rm sat}\\eta_j\\operatorname{sat}(s_j/\\phi_j)",mml:row(sub('R','j'),par(sub('s','j')),eq,sub('k','j'),sub('s','j'),plus,sub('χ','sat'),sub('η','j'),sat(frac(sub('s','j'),sub('φ','j'))))},
    'smc1-single':{tex:"R_1(e_x)=k_xe_x+\\chi_{\\rm sat}\\eta_x\\operatorname{sat}\\!\\left(\\frac{e_x}{\\phi_x}\\right)",mml:row(sub('R','1'),par(EX),eq,KX,EX,plus,sub('χ','sat'),ETAX,sat(frac(EX,PHIX)))},
    'smc1-coupled':{tex:"R_2(s)=k_ss+\\chi_{\\rm sat}\\eta\\operatorname{sat}\\!\\left(\\frac{s}{\\phi}\\right)",mml:row(sub('R','2'),par(mi('s')),eq,KS,mi('s'),plus,sub('χ','sat'),ETA,sat(frac(mi('s'),PHI)))},
    'ey1-single':{tex:"s_1=e_y,\\qquad R_1(s_1)=k_ys_1+\\chi_{\\rm sat}\\eta_1\\operatorname{sat}(s_1/\\phi_1)",mml:row(S1,eq,EY,mo(';'),sub('R','1'),par(S1),eq,sub('k','y'),S1,plus,sub('χ','sat'),sub('η','1'),sat(frac(S1,sub('φ','1'))))},
    'ey1-coupled':{tex:"s_2=e_\\theta+\\lambda e_x,\\qquad R_2(s_2)=k_ss_2+\\chi_{\\rm sat}\\eta_2\\operatorname{sat}(s_2/\\phi_2)",mml:row(S2,eq,ET,plus,mi('λ'),EX,mo(';'),sub('R','2'),par(S2),eq,KS,S2,plus,sub('χ','sat'),sub('η','2'),sat(frac(S2,sub('φ','2'))))},
    'ey1-s1-rate':{tex:"\\dot s_1=-R_1(s_1)\\quad\\text{(ideal)}",mml:row('<mover>'+S1+mo('˙')+'</mover>',eq,minus,sub('R','1'),par(S1),'<mtext> (ideal)</mtext>')},
    'ey1-s2-rate':{tex:"\\dot s_2=-R_2(s_2)\\quad\\text{(ideal)}",mml:row('<mover>'+S2+mo('˙')+'</mover>',eq,minus,sub('R','2'),par(S2),'<mtext> (ideal)</mtext>')},
    'ey1-omega':{tex:"\\omega_d=\\frac{v_R\\sin(e_\\theta)+R_1(s_1)}{e_x}",mml:row(sub('ω','d'),eq,frac(row(VR,fn('sin',ET),plus,sub('R','1'),par(S1)),EX))},
    'ey1-v':{tex:"v_d=v_R\\cos(e_\\theta)+\\frac{\\omega_R}{\\lambda}+\\left(e_y-\\frac1\\lambda\\right)\\omega_d+\\frac{R_2(s_2)}{\\lambda}",mml:row(sub('v','d'),eq,VR,fn('cos',ET),plus,frac(WR,mi('λ')),plus,par(row(EY,minus,frac(mn('1'),mi('λ')))),sub('ω','d'),plus,frac(row(sub('R','2'),par(S2)),mi('λ')))},
    'ey1-guard':{tex:"D=e_x,\\qquad |D|\\ge\\delta_D>0",mml:row(mi('D'),eq,EX,mo(';'),mo('|'),mi('D'),mo('|'),mo('≥'),sub('δ','D'),mo('>'),mn('0'))},
    'ey2-single':{tex:"s_1=\\dot e_y+c_ye_y,\\qquad R_1(s_1)=k_ds_1+\\chi_{\\rm sat}\\eta_1\\operatorname{sat}(s_1/\\phi_1)",mml:row(S1,eq,mi('ėᵧ'),plus,sub('c','y'),EY,mo(';'),sub('R','1'),par(S1),eq,sub('k','d'),S1,plus,sub('χ','sat'),sub('η','1'),sat(frac(S1,sub('φ','1'))))},
    'ey2-dey':{tex:"\\dot e_y=v_R\\sin(e_\\theta)-\\omega e_x",mml:row(mi('ėᵧ'),eq,VR,fn('sin',ET),minus,mi('ω'),EX)},
    'ey2-fy':{tex:"F_y=v_R\\omega_R\\cos(e_\\theta)-2v_R\\omega\\cos(e_\\theta)+\\omega v-\\omega^2e_y",mml:row(sub('F','y'),eq,VR,WR,fn('cos',ET),minus,mn('2'),VR,mi('ω'),fn('cos',ET),plus,mi('ω'),mi('v'),minus,sup(mi('ω'),2),EY)},
    'ey2-wdot':{tex:"\\dot\\omega_d=\\frac{F_y+c_y\\dot e_y+R_1(s_1)}{e_x},\\qquad \\omega_d(t)=\\omega_d(0)+\\int_0^t\\dot\\omega_d\\,d\\tau",mml:row(mi('ω̇_d'),eq,frac(row(sub('F','y'),plus,sub('c','y'),mi('ėᵧ'),plus,sub('R','1'),par(S1)),EX),mo(';'),sub('ω','d'),eq,fn('integral',mi('ω̇_d')))},
    'ey2-coupled':{tex:"s_2=e_\\theta+\\lambda e_x,\\qquad R_2(s_2)=k_as_2+\\chi_{\\rm sat}\\eta_2\\operatorname{sat}(s_2/\\phi_2)",mml:row(S2,eq,ET,plus,mi('λ'),EX,mo(';'),sub('R','2'),par(S2),eq,sub('k','a'),S2,plus,sub('χ','sat'),sub('η','2'),sat(frac(S2,sub('φ','2'))))},
    'ey2-s2-rate':{tex:"\\dot s_2=-R_2(s_2)\\quad\\text{(ideal)}",mml:row(mi('ṡ₂'),eq,minus,sub('R','2'),par(S2),'<mtext> (ideal)</mtext>')},
    'ey2-v':{tex:"v_d=v_R\\cos(e_\\theta)+\\frac{\\omega_R}{\\lambda}+\\left(e_y-\\frac{1}{\\lambda}\\right)\\omega_d+\\frac{R_2(s_2)}{\\lambda}",mml:row(sub('v','d'),eq,VR,fn('cos',ET),plus,frac(WR,mi('λ')),plus,par(row(EY,minus,frac(mn('1'),mi('λ')))),sub('ω','d'),plus,frac(row(sub('R','2'),par(S2)),mi('λ')))},
    'ey2-guard':{tex:"D=e_x,\\qquad |D|\\ge\\delta_D>0\\quad\\text{(signed guard)}",mml:row(mi('D'),eq,EX,mo(';'),mo('|'),mi('D'),mo('|'),mo('≥'),sub('δ','D'),mo('>'),mn('0'))},
    'ex1-single':{tex:"s_1=e_x,\\qquad R_1(s_1)=k_xs_1+\\chi_{\\rm sat}\\eta_1\\operatorname{sat}\\!\\left(\\frac{s_1}{\\phi_1}\\right)",mml:row(S1,eq,EX,mo(';'),sub('R','1'),par(S1),eq,KX,S1,plus,sub('χ','sat'),sub('η','1'),sat(frac(S1,sub('φ','1'))))},
    'ex1-coupled':{tex:"s_2=e_\\theta+\\lambda e_y,\\qquad R_2(s_2)=k_ss_2+\\chi_{\\rm sat}\\eta_2\\operatorname{sat}\\!\\left(\\frac{s_2}{\\phi_2}\\right)",mml:row(S2,eq,ET,plus,mi('λ'),EY,mo(';'),sub('R','2'),par(S2),eq,KS,S2,plus,sub('χ','sat'),sub('η','2'),sat(frac(S2,sub('φ','2'))))},
    'ex2-single':{tex:"s_1=\\dot e_x+c_xe_x,\\qquad R_1(s_1)=k_ds_1+\\chi_{\\rm sat}\\eta_1\\operatorname{sat}\\!\\left(\\frac{s_1}{\\phi_1}\\right)",mml:row(S1,eq,mi('ėₓ'),plus,sub('c','x'),EX,mo(';'),sub('R','1'),par(S1),eq,sub('k','d'),S1,plus,sub('χ','sat'),sub('η','1'),sat(frac(S1,sub('φ','1'))))},
    'ex2-coupled':{tex:"s_2=e_\\theta+\\lambda e_y,\\qquad R_2(s_2)=k_as_2+\\chi_{\\rm sat}\\eta_2\\operatorname{sat}\\!\\left(\\frac{s_2}{\\phi_2}\\right)",mml:row(S2,eq,ET,plus,mi('λ'),EY,mo(';'),sub('R','2'),par(S2),eq,sub('k','a'),S2,plus,sub('χ','sat'),sub('η','2'),sat(frac(S2,sub('φ','2'))))},
    'rpp-look':{tex:"L=\\begin{cases}\\operatorname{clamp}(|v|t_L,L_{\\min},L_{\\max})&\\text{adaptive}\\\\L_{\\rm fixed}&\\text{fixed}\\end{cases}",mml:row(mi('L'),eq,fn('clamp',row(mo('|'),mi('v'),mo('|'),sub('t','L'),mo(','),sub('L','min'),mo(','),sub('L','max'))))},
    'rpp-curve':{tex:"\\kappa=\\frac{2y_L}{L^2},\\qquad R=\\frac1{|\\kappa|}",mml:row(mi('κ'),eq,frac(row(mn('2'),sub('y','L')),sup(mi('L'),2)),mo(';'),mi('R'),eq,frac(mn('1'),row(mo('|'),mi('κ'),mo('|'))))},
    'rpp-cost':{tex:"v_{\\rm cmd}=\\min(v_{\\rm desired},v_{\\rm curvature},v_{\\rm cost})",mml:row(sub('v','cmd'),eq,fn('min',row(sub('v','desired'),mo(','),sub('v','curvature'),mo(','),sub('v','cost'))))},
    'rpp-heading':{tex:"|e_\\theta|>\\theta_{\\rm rot}\\ \\Longrightarrow\\ v=0,\\quad|\\omega|\\leq\\omega_{\\rm rot}",mml:row(mo('|'),ET,mo('|'),mo('>'),sub('θ','rot'),mo('⇒'),mi('v'),eq,mn('0'),mo(';'),mo('|'),mi('ω'),mo('|'),mo('≤'),sub('ω','rot'))},
    'rpp-goal':{tex:"v_{\\rm approach}\\approx v_d\\frac{d_{\\rm remaining}}{d_{\\rm scaling}}",mml:row(sub('v','approach'),eq,sub('v','d'),frac(sub('d','remaining'),sub('d','scaling')))},
    'rpp-safety':{tex:"T_{\\rm check}=\\min\\left(T_{\\max},\\frac{L}{|v|}\\right)",mml:row(sub('T','check'),eq,fn('min',row(sub('T','max'),mo(','),frac(mi('L'),row(mo('|'),mi('v'),mo('|'))))))},
    'limit-angular':{
      tex:'v_{\\mathrm{cmd}}\\ge0,\\qquad |\\omega_{\\mathrm{cmd}}|\\le\\omega_{\\max}',
      mml:row(sub('v','cmd'),mo('≥'),mn('0'),mo(';'),
        mo('|'),sub('ω','cmd'),mo('|'),mo('≤'),sub('ω','max'))
    },
    'limit-accel':{
      tex:'|\\Delta v|\\le a_{\\max}\\Delta t,\\qquad |\\Delta\\omega|\\le\\alpha_{\\max}\\Delta t',
      mml:row(mo('|'),mi('Δ'),mi('v'),mo('|'),mo('≤'),sub('a','max'),
        mi('Δ'),mi('t'),mo(';'),mo('|'),mi('Δ'),mi('ω'),mo('|'),mo('≤'),
        sub('α','max'),mi('Δ'),mi('t'))
    },
    'wheel-kinematics':{
      tex:'v_{L,w}=v-\\frac{b}{2}\\omega,\\qquad v_{R,w}=v+\\frac{b}{2}\\omega,\\qquad b=0.420\\;\\mathrm{m}',
      mml:row(sub('v','L,w'),eq,mi('v'),minus,
        frac(mi('b'),mn('2')),mi('ω'),mo(';'),
        sub('v','R,w'),eq,mi('v'),plus,
        frac(mi('b'),mn('2')),mi('ω'),mo(';'),
        mi('b'),eq,mn('0.420'),mi('m'))
    },
    'wheel-rpm':{
      tex:'v_{\\mathrm{wheel,max}}=\\frac{100\\cdot2\\pi\\cdot0.050}{60}=0.52360\\;\\mathrm{m/s}',
      mml:row(sub('v','wheel,max'),eq,
        frac(row(mn('100'),mo('×'),mn('2'),mi('π'),mn('0.050')),mn('60')),
        eq,mn('0.52360'),mi('m/s'))
    },
    'limit-wheel':{
      tex:'|v|+\\frac{0.420}{2}|\\omega|\\le0.52360\\;\\mathrm{m/s}',
      mml:row(mo('|'),mi('v'),mo('|'),plus,
        frac(mn('0.420'),mn('2')),mo('|'),mi('ω'),mo('|'),
        mo('≤'),mn('0.52360'),mi('m/s'))
    },
    'limit-spin':{
      tex:'|\\omega|_{\\max,\\,v=0}=\\frac{2v_{\\mathrm{wheel,max}}}{b}=2.49333\\;\\mathrm{rad/s}',
      mml:row(mo('|'),mi('ω'),mo('|'),sub('ω','max'),eq,
        frac(row(mn('2'),sub('v','wheel,max')),mi('b')),
        eq,mn('2.49333'),mi('rad/s'))
    },
    'limit-wheel-accel':{
      tex:'|\\Delta v\\pm\\frac{0.420}{2}\\Delta\\omega|\\le\\frac{0.52360}{0.25}\\Delta t=2.09440\\Delta t',
      mml:row(mo('|'),mi('Δ'),mi('v'),mo('±'),
        frac(mn('0.420'),mn('2')),mi('Δ'),mi('ω'),mo('|'),
        mo('≤'),mn('2.09440'),mi('Δ'),mi('t'))
    }
  };

  function render(useKatex=false){
    for(const el of document.querySelectorAll('[data-formula]')){
      const formula=definitions[el.dataset.formula];
      if(!formula)continue;
      el.dataset.latex=formula.tex;
      el.title='LaTeX: '+formula.tex;
      // HTML in the fallback is built only from static, trusted literals.
      if(useKatex&&root.katex){
        try{root.katex.render(formula.tex,el,{displayMode:true,
          throwOnError:true,strict:'ignore'});
          continue;
        }catch(_){ /* keep the fully local MathML renderer */ }
      }
      el.innerHTML='<math xmlns="http://www.w3.org/1998/Math/MathML" display="block">'+
        '<mstyle displaystyle="true">'+formula.mml+'</mstyle></math>';
    }
  }
  const keys=[
    ['lambda_y','λy'],['lambda_x','λx'],['k_s','ks'],['k_x','kx'],
    ['eta','η'],['phi','φ'],['eta_x','ηx'],['phi_x','φx'],
    ['singular_guard','δD'],['max_angular_cmd','ωmax'],
    ['max_linear_accel','amax'],['max_angular_accel','αmax'],
    ['use_saturation','saturation']
  ];
  function refresh(){
    for(const group of ['1','2']){
      const box=document.getElementById('smc'+group+'-math-values');
      if(!box)continue;
      box.replaceChildren();
      for(const [name,symbol] of keys){
        const input=document.getElementById('smc'+group+'-'+name.replaceAll('_','-'));
        if(!input)continue;
        const value=name==='use_saturation'?
          (input.checked?'on':'off'):input.value;
        const chip=document.createElement('span');
        chip.className='math-value-chip';
        chip.textContent=symbol+' = '+value;
        box.append(chip);
      }
    }
  }
  function init(){
    render(false);
    refresh();
    // Optional non-blocking enhancement. If disconnected, the native
    // MathML output remains visible and usable with no external dependency.
    if(!root.katex){
      const script=document.createElement('script');
      script.async=true;
      script.src='https://cdn.jsdelivr.net/npm/katex@0.16.22/dist/katex.min.js';
      script.onload=()=>{
        const css=document.createElement('link');
        css.rel='stylesheet';
        css.href='https://cdn.jsdelivr.net/npm/katex@0.16.22/dist/katex.min.css';
        document.head.append(css);
        css.onload=()=>render(true);
      };
      document.head.append(script);
    }else render(true);
  }
  if(typeof module!=='undefined'&&module.exports){
    module.exports={definitions};
  }
  if(root)root.TrackerMath={render,refresh,definitions};
  if(typeof document!=='undefined'){
    if(document.readyState==='loading')
      document.addEventListener('DOMContentLoaded',init,{once:true});
    else init();
  }
})(typeof window!=='undefined'?window:null);
