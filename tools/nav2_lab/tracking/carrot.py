"""Robot-centered PP-circle carrot geometry and timeline reference fallback.

The full SMC C++ plugin uses the exact geometric intersection and three-point
curvature sampled here. RPP publishes its own lookahead_point; this helper is
only a clearly labelled estimate when that topic is unavailable.
"""
import math
from tracking.core import cumulative,projection,wrap


def sample(points,lengths,s):
    s=max(0.,min(float(s),lengths[-1]))
    for i in range(1,len(lengths)):
        if lengths[i]>=s:
            span=lengths[i]-lengths[i-1]
            ratio=(s-lengths[i-1])/span if span>1e-12 else 0.
            return (points[i-1][0]*(1-ratio)+points[i][0]*ratio,
                    points[i-1][1]*(1-ratio)+points[i][1]*ratio)
    return points[-1]


def circle_carrot(points,robot_x,robot_y,radius,nearest_s=None):
    """First positive arclength circle intersection, else labelled fallback."""
    lengths=cumulative(points)
    nearest=projection(points,robot_x,robot_y)["s"] if nearest_s is None else nearest_s
    best=None
    for i in range(len(points)-1):
        if lengths[i+1]<=nearest+1e-8:
            continue
        lo=max(nearest,lengths[i])
        hi=lengths[i+1]
        ax,ay=sample(points,lengths,lo)
        bx,by=sample(points,lengths,hi)
        dx,dy=bx-ax,by-ay
        ox,oy=ax-robot_x,ay-robot_y
        aa=dx*dx+dy*dy
        if aa<1e-14:continue
        bb=ox*dx+oy*dy
        disc=bb*bb-aa*(ox*ox+oy*oy-radius*radius)
        if disc < -1e-12:continue
        root=math.sqrt(max(0.,disc))
        for u in ((-bb-root)/aa,(-bb+root)/aa):
            if -1e-8<=u<=1+1e-8:
                s=lo+max(0.,min(1.,u))*(hi-lo)
                if s>nearest+1e-7 and (best is None or s<best):
                    best=s
    if best is not None:
        return best,"intersection"
    if math.dist(points[-1],(robot_x,robot_y))<radius+1e-7:
        return lengths[-1],"end_fallback"
    return nearest,"nearest_fallback"


def curvature(points,lengths,s,window):
    half=min(window,lengths[-1]/2.)
    start=max(0.,min(s-half,max(0.,lengths[-1]-2*half)))
    a=sample(points,lengths,start)
    b=sample(points,lengths,start+half)
    c=sample(points,lengths,start+2*half)
    abx,aby=b[0]-a[0],b[1]-a[1]
    bcx,bcy=c[0]-b[0],c[1]-b[1]
    acx,acy=c[0]-a[0],c[1]-a[1]
    norm=math.hypot(abx,aby)*math.hypot(bcx,bcy)*math.hypot(acx,acy)
    kappa=2*(abx*acy-aby*acx)/norm if norm>1e-12 else 0.
    yaw=math.atan2(acy,acx)
    return yaw,kappa


def reference(points,x,y,v_nominal,radius,window):
    lengths=cumulative(points)
    nearest=projection(points,x,y)["s"]
    carrot_s,reason=circle_carrot(points,x,y,radius,nearest)
    px,py=sample(points,lengths,carrot_s)
    yaw,kappa=curvature(points,lengths,carrot_s,window)
    remaining=max(0.,lengths[-1]-nearest)
    vr=v_nominal*min(1.,remaining/.75)
    if remaining<=.025:vr=0.
    return {"x":px,"y":py,"yaw":yaw,"v_ref":vr,
            "w_ref":vr*kappa,"kappa":kappa,
            "radius":radius,"fallback":reason!="intersection",
            "source":"estimated"}


def errors(x,y,yaw,ref):
    dx=ref["x"]-x;dy=ref["y"]-y
    return {"ex":math.cos(yaw)*dx+math.sin(yaw)*dy,
            "ey":-math.sin(yaw)*dx+math.cos(yaw)*dy,
            "etheta":wrap(ref["yaw"]-yaw)}


def surfaces(pose_error,config,controller):
    """Diagnostic fallback only; plugin telemetry is authoritative.

    Second-order s1 contains actual longitudinal-error derivative, so it
    cannot be reconstructed from pose errors alone without measured v/omega.
    """
    if controller in ("SMC_EX_2ND","SMC_EY_2ND"):
        return {}
    if controller not in ("SMC_1S","SMC_EY_1ST","SMC_EX_1ST"):
        return {}
    p=config[controller.lower()]
    ex,ey,et=(pose_error[key] for key in ("ex","ey","etheta"))
    lam=p["lambda_y"] if controller=="SMC_1S" else p["lam"]
    lateral=controller=="SMC_EY_1ST"
    s2=et+lam*(ex if lateral else ey)
    s1=s2+p["lambda_x"]*ex if controller=="SMC_1S" else (ey if lateral else ex)
    angular=s1 if controller=="SMC_1S" else s2
    sat=lambda value:max(-1.,min(1.,value))
    kx=p["k_y"] if lateral else p["k_x"]
    eta1=p["eta_x"] if controller=="SMC_1S" else p["eta1"]
    phi1=p["phi_x"] if controller=="SMC_1S" else p["phi1"]
    ks=p["k_s"]
    eta2=p["eta"] if controller=="SMC_1S" else p["eta2"]
    phi2=p["phi"] if controller=="SMC_1S" else p["phi2"]
    reaching=ey if lateral else ex
    gx=kx*reaching+(eta1*sat(reaching/phi1) if p["use_saturation"] else 0.)
    q=ks*angular+(eta2*sat(angular/phi2) if p["use_saturation"] else 0.)
    return {"s1":s1,"s2":0. if controller=="SMC_1S" else s2,
            "D":ex if lateral else 1+lam*ex,"gx":gx,"q":q}


def full_control(pose_error,ref,config,controller,previous_D=None):
    """Exact full laws, before speed/acceleration/wheel saturation.

    Pure deterministic mirror of the Python source lab for numerical tests.
    Ideal reaching identities are conditional on true moving-reference
    kinematics; this PP carrot generally violates that condition.
    """
    if controller not in ("SMC_1S","SMC_EY_1ST","SMC_EX_1ST"):
        raise ValueError("Unknown full SMC controller")
    p=config[controller.lower()]
    terms=surfaces(pose_error,config,controller)
    D=terms["D"]
    if controller=="SMC_EY_1ST":
        denominator=D
        regularized=abs(D)<p["singular_guard"]
        if regularized:
            if not p["ignore_singularity"]:
                raise ArithmeticError("SMC II.3 singular denominator D=e_x")
            denominator=math.copysign(p["singular_guard"],D if D else 1.)
        et=pose_error["etheta"];ey=pose_error["ey"];lam=p["lam"]
        omega=(ref["v_ref"]*math.sin(et)+terms["gx"])/denominator
        v=ref["v_ref"]*math.cos(et)+ref["w_ref"]/lam+(ey-1/lam)*omega+terms["q"]/lam
        return {"desired_v":v,"desired_w":omega,"regularized":regularized,**terms}
    if abs(D)<=p["singular_guard"] or (
            previous_D is not None and previous_D*D<0):
        raise ArithmeticError("Full SMC singular denominator D")
    et=pose_error["etheta"]
    ex=pose_error["ex"]
    ey=pose_error["ey"]
    lam=p["lambda_y"] if controller=="SMC_1S" else p["lam"]
    angular=(ref["w_ref"]+lam*ref["v_ref"]*math.sin(et)+
             terms["q"])
    if controller=="SMC_1S":
        angular-=p["lambda_x"]*terms["gx"]
    omega=angular/D
    v=ref["v_ref"]*math.cos(et)+ey*omega+terms["gx"]
    return {"desired_v":v,"desired_w":omega,**terms}



def ey_second_control(pose_error,ref,config,measured_v,measured_w,
                      omega_integral=0.,update_dt=0.):
    """Exact Python study I.4 reference for unit tests and diagnostics.

    The angular integrator is wheel-rated; the resulting desired velocities
    are otherwise raw, before SCROBOT's physical command router saturation.
    """
    from tracking.physical_limits import MAX_ANGULAR_RADPS
    p=config["smc_ey_2nd"]
    ex,ey,eth=(pose_error[k] for k in ("ex","ey","etheta"))
    vr,wr=ref["v_ref"],ref["w_ref"]
    lam,cy=p["lam"],p["c_y"]
    dey=vr*math.sin(eth)-measured_w*ex
    s1=dey+cy*ey
    s2=eth+lam*ex
    sat=lambda x:max(-1.,min(1.,x))
    R1=p["k_d"]*s1+(p["eta1"]*sat(s1/p["phi1"]) if p["use_saturation"] else 0.)
    R2=p["k_a"]*s2+(p["eta2"]*sat(s2/p["phi2"]) if p["use_saturation"] else 0.)
    Fy=vr*wr*math.cos(eth)-2*vr*measured_w*math.cos(eth)+measured_w*measured_v-measured_w*measured_w*ey
    D=ex
    regularized=abs(D)<p["singular_guard"]
    denom=math.copysign(p["singular_guard"],D if D else 1.) if regularized else D
    wdot=(Fy+cy*dey+R1)/denom
    omega=max(-MAX_ANGULAR_RADPS,min(MAX_ANGULAR_RADPS,omega_integral+wdot*update_dt))
    v=vr*math.cos(eth)+wr/lam+(ey-1/lam)*omega+R2/lam
    if not all(math.isfinite(z) for z in (s1,s2,R1,R2,Fy,wdot,omega,v)):
        raise ArithmeticError("Nonfinite I.4 controller command")
    return {"s1":s1,"s2":s2,"R1":R1,"R2":R2,"D":D,"denominator":denom,
            "dey":dey,"Fy":Fy,"wdot_cmd":wdot,"desired_w":omega,
            "desired_v":v,"regularized":regularized}
