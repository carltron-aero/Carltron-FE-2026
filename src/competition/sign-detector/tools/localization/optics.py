"""Central Mei / Double Sphere projection, plus a separate wall geometry.

Body X forward, Y left, Z up. Image-circle handedness follows the recorded
annular-camera configuration. Lens tip is a measured prior, not a solved pupil.

Projection equations: Mei & Rives, ICRA 2007 (unified camera model), and
Usenko, Demmel & Cremers, 2018, https://arxiv.org/abs/1807.08957 (Double Sphere).
Only the useful floor annulus is tested here, not a full-sphere calibration.
"""
import numpy as np

THETA0=np.radians(90+178.4)


def rotation(roll,pitch):
    cr,sr,cp,sp=np.cos(roll),np.sin(roll),np.cos(pitch),np.sin(pitch)
    return np.array([[cp,sp*sr,sp*cr],[0,cr,-sr],[-sp,cp*sr,cp*cr]])


def intrinsics(p,model):
    cx,cy,r0,xi,roll,pitch,yaw,forward=p[:8]
    alpha=p[8] if model=='double-sphere' else 0.
    f=r0*(alpha*np.sqrt(1+xi*xi)+(1-alpha)*xi)
    return cx,cy,f,xi,alpha,rotation(roll,pitch),yaw,forward


def project(body,p,model='mei'):
    cx,cy,f,xi,alpha,tilt,yaw,_=intrinsics(p,model)
    v=np.asarray(body)@tilt.T
    angle=THETA0-yaw;co,si=np.cos(angle),np.sin(angle)
    x=co*v[...,0]-si*v[...,1];y=si*v[...,0]+co*v[...,1];z=v[...,2]
    d1=np.sqrt(x*x+y*y+z*z);z1=xi*d1+z
    denom=alpha*np.sqrt(x*x+y*y+z1*z1)+(1-alpha)*z1
    denom=np.maximum(denom,1e-8)
    pixels=np.stack((cx+f*x/denom,cy+f*y/denom),axis=-1)
    if model=='mei-tangential':
        # Brown tangential/decentring terms after the unified projection,
        # matching OpenCV omnidir's p1,p2 convention; radial terms stay zero.
        mx=(pixels[...,0]-cx)/f;my=(pixels[...,1]-cy)/f;p1,p2=p[8:10]
        pixels=np.stack((cx+f*(mx+2*p1*mx*my+p2*(3*mx*mx+my*my)),
                         cy+f*(my+p1*(mx*mx+3*my*my)+2*p2*mx*my)),axis=-1)
    if model=='mei-warp':
        delta=pixels-np.array([cx,cy]);radius=np.linalg.norm(delta,axis=-1)
        d=radius-p[2];warped=p[2]+p[8]+p[9]*d+p[10]*d*d
        pixels=np.array([cx,cy])+delta*(warped/np.maximum(radius,1e-9))[...,None]
    if model=='mei-affine':
        delta=pixels-np.array([cx,cy]);stretch=np.exp(p[8])
        pixels=np.array([cx,cy])+np.stack((stretch*delta[...,0]+p[9]*delta[...,1],delta[...,1]/stretch),axis=-1)
    return pixels


def unproject(pixels,p,model='mei'):
    cx,cy,f,xi,alpha,tilt,yaw,_=intrinsics(p,model)
    pixels=np.asarray(pixels,dtype=float)
    warp_domain=True
    if model=='mei-tangential':
        target=(pixels-np.array([cx,cy]))/f;raw=target.copy();p1,p2=p[8:10]
        finite=np.isfinite(target).all(axis=-1)
        # Bounded Newton inversion. Outside the finite calibrated domain a
        # finite fallback ray is accompanied by an invalid flag.
        raw=np.nan_to_num(raw,nan=0.,posinf=0.,neginf=0.)
        in_domain=finite&(np.linalg.norm(raw,axis=-1)<2)&(abs(p1)<=.02)&(abs(p2)<=.02)
        raw=np.clip(raw,-2,2);safe_target=np.where(in_domain[...,None],target,raw)
        for _ in range(10):
            x,y=raw[...,0],raw[...,1]
            dx=x+2*p1*x*y+p2*(3*x*x+y*y)-safe_target[...,0]
            dy=y+p1*(x*x+3*y*y)+2*p2*x*y-safe_target[...,1]
            a=1+2*p1*y+6*p2*x;b=2*p1*x+2*p2*y;d=1+6*p1*y+2*p2*x
            determinant=a*d-b*b;stable=determinant>.2
            divisor=np.where(stable,determinant,1.)
            step=np.stack(((d*dx-b*dy)/divisor,(a*dy-b*dx)/divisor),axis=-1)
            raw-=np.clip(step,-.2,.2);in_domain&=stable
        x,y=raw[...,0],raw[...,1]
        check=np.stack((x+2*p1*x*y+p2*(3*x*x+y*y),y+p1*(x*x+3*y*y)+2*p2*x*y),axis=-1)
        warp_domain=in_domain&(np.max(abs(check-safe_target),axis=-1)<1e-10)
        pixels=np.array([cx,cy])+f*raw
    if model=='mei-affine':
        delta=pixels-np.array([cx,cy]);stretch=np.exp(p[8]);dy=delta[...,1]*stretch
        pixels=np.array([cx,cy])+np.stack(((delta[...,0]-p[9]*dy)/stretch,dy),axis=-1)
    if model=='mei-warp':
        delta=pixels-np.array([cx,cy]);radius=np.linalg.norm(delta,axis=-1)
        target=radius-p[2]-p[8]
        lower=-100*p[9]+10000*p[10];upper=100*p[9]+10000*p[10]
        in_annulus=(target>=lower)&(target<=upper)
        bounded=np.clip(target,lower,upper)
        discriminant=p[9]*p[9]+4*p[10]*bounded
        # Stable continuous root as the quadratic coefficient tends to zero.
        # Outside the qualified annulus return a finite ray plus invalid flag,
        # never an overflowing Newton iteration or a claim about the centre.
        d=2*bounded/(p[9]+np.sqrt(np.maximum(discriminant,1e-12)))
        raw=p[2]+d
        warp_domain=in_annulus&(discriminant>=0)&(p[9]+2*p[10]*d>.05)
        pixels=np.array([cx,cy])+delta*(raw/np.maximum(radius,1e-9))[...,None]
    mx=(pixels[...,0]-cx)/f;my=(pixels[...,1]-cy)/f
    r2=mx*mx+my*my
    inner=1-(2*alpha-1)*r2
    mz=(1-alpha*alpha*r2)/(alpha*np.sqrt(np.maximum(inner,1e-9))+1-alpha)
    inner2=mz*mz+(1-xi*xi)*r2
    k=(mz*xi+np.sqrt(np.maximum(inner2,1e-9)))/(mz*mz+r2)
    x,y,z=k*mx,k*my,k*mz-xi
    angle=THETA0-yaw;co,si=np.cos(angle),np.sin(angle)
    optical=np.stack((co*x+si*y,-si*x+co*y,z),axis=-1)
    body=optical@tilt
    body/=np.maximum(1e-10,np.linalg.norm(body,axis=-1,keepdims=True))
    return body,(inner>=0)&(inner2>=0)&warp_domain


FACES=np.array([[0,0,0,3],[3,0,0,3],[0,1,0,3],[3,1,0,3],
                [1,0,1,2],[2,0,1,2],[1,1,1,2],[2,1,1,2]],dtype=float)


def plane_ranges(xy,directions,face_indices):
    faces=FACES[np.asarray(face_indices,dtype=int)]
    axis=faces[...,1].astype(int)
    base=np.take_along_axis(np.broadcast_to(xy,directions.shape),axis[...,None],axis=-1)[...,0]
    direction=np.take_along_axis(directions,axis[...,None],axis=-1)[...,0]
    t=(faces[...,0]-base)/np.where(abs(direction)>1e-9,direction,1e-9)
    other=np.take_along_axis(np.broadcast_to(xy,directions.shape), (1-axis)[...,None],axis=-1)[...,0]
    other_direction=np.take_along_axis(directions,(1-axis)[...,None],axis=-1)[...,0]
    q=other+t*other_direction
    valid=(t>.015)&(q>=faces[...,2])&(q<=faces[...,3])
    return np.maximum(.015,t),valid


def wall_ranges(xy,directions,return_faces=False):
    """Nearest face of nominal 3 m outer / 1 m inner square, units metres."""
    x,y=xy[...,0],xy[...,1];dx,dy=directions[...,0],directions[...,1]
    hits=[]
    for wall,axis,lo,hi in FACES:
        axis=int(axis)
        direction=dx if axis==0 else dy;other=dy if axis==0 else dx
        base=x if axis==0 else y;op=y if axis==0 else x
        t=(wall-base)/np.where(abs(direction)>1e-9,direction,1e-9)
        q=op+t*other
        hits.append(np.where((t>.015)&(q>=lo)&(q<=hi),t,1e3))
    if return_faces:return np.min(hits,axis=0),np.argmin(hits,axis=0)
    return np.min(hits,axis=0)


def wall_reprojection(p,pixels,marker_pose,model='mei',height=.0865,face_indices=None):
    """Predict the base edge along each observed optical ray.

    marker_pose is supplied only in calibration/evaluation, not pose inference.
    Each candidate ray selects the physically nearest nominal wall face.
    """
    rays,domain=unproject(pixels,p,model)
    bearing=rays[...,:2]/np.maximum(1e-10,np.linalg.norm(rays[...,:2],axis=-1,keepdims=True))
    h=marker_pose[...,2];co,si=np.cos(h),np.sin(h)
    world=np.stack((co*bearing[...,0]-si*bearing[...,1],si*bearing[...,0]+co*bearing[...,1]),axis=-1)
    offset=.19822+p[7]
    camera=marker_pose[...,:2]+offset*np.stack((co,si),axis=-1)
    if face_indices is None:
        distances,faces=wall_ranges(camera,world,return_faces=True)
        segment_valid=np.ones_like(distances,dtype=bool)
    else:
        faces=face_indices
        distances,segment_valid=plane_ranges(camera,world,faces)
    z=np.broadcast_to(-np.asarray(height),distances.shape)[...,None]
    points=np.concatenate((bearing*distances[...,None],z),axis=-1)
    predicted=project(points,p,model)
    return predicted,dict(domain=domain,distance=distances,rays=rays,
                          face_indices=faces,segment_valid=segment_valid)


def initial(model):
    extra=[.6] if model=='double-sphere' else [0.,0.] if model=='mei-tangential' else []
    return np.array([562.,544.,500.,2.5,0.,0.,0.,0.]+extra)


def bounds(model):
    low=[.01] if model=='double-sphere' else [-.02,-.02] if model=='mei-tangential' else []
    high=[.95] if model=='double-sphere' else [.02,.02] if model=='mei-tangential' else []
    return (np.array([547,529,480,1.05,-.06,-.06,-.10,-.02]+low),
            np.array([577,559,520,5.0,.06,.06,.10,.02]+high))
