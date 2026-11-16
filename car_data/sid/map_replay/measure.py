import numpy as np, cv2, yaml, sys, json, os
def measure(yamlf, dbg=None):
    Y=yaml.safe_load(open(yamlf)); res=Y['resolution']
    im=cv2.imread(os.path.join(os.path.dirname(yamlf),Y['image']),-1)
    occ=(im<50).astype(np.uint8); free=(im>250).astype(np.uint8)
    # walls: dilate occupied a bit to close gaps
    walls=cv2.dilate(occ,np.ones((3,3),np.uint8),iterations=2)
    # region not wall: connected components; the corridor is the free component with most free pixels that is enclosed
    nw=(1-walls).astype(np.uint8)
    n,lab,stats,_=cv2.connectedComponentsWithStats(nw,connectivity=4)
    best=None
    for i in range(1,n):
        touches=(lab[0]==i).any() or (lab[-1]==i).any() or (lab[:,0]==i).any() or (lab[:,-1]==i).any()
        fcount=int((free[lab==i]).sum())
        if not touches and (best is None or fcount>best[1]): best=(i,fcount)
    out={'file':yamlf}
    if best is None:
        # fallback: largest free component overall
        n,lab,stats,_=cv2.connectedComponentsWithStats(free,connectivity=4); i=1+np.argmax(stats[1:,4]); best=(i,0); out['note']='corridor not enclosed by walls (fallback: largest free comp)'
    cor=((lab==best[0])).astype(np.uint8)
    cor=cv2.morphologyEx(cor,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8))
    cnts,hier=cv2.findContours(cor,cv2.RETR_CCOMP,cv2.CHAIN_APPROX_NONE)
    outer=max([c for c,h in zip(cnts,hier[0]) if h[3]<0],key=cv2.contourArea)
    holes=[c for c,h in zip(cnts,hier[0]) if h[3]>=0]
    inner=max(holes,key=cv2.contourArea) if holes else None
    def rect(c):
        (cx,cy),(w,h),ang=cv2.minAreaRect(c); L,S=max(w,h)*res,min(w,h)*res
        fill=cv2.contourArea(c)/(w*h)
        return dict(long=round(L,2),short=round(S,2),angle=round(ang,1),rect_fill=round(fill,3),perim=round(cv2.arcLength(c,True)*res,1))
    out['corridor_outer']=rect(outer)
    if inner is not None: out['inner_island']=rect(inner)
    # corner angles from polygon approx of outer contour
    def angles(c):
        p=cv2.approxPolyDP(c,0.6/res,True)[:,0,:].astype(float); A=[]
        for k in range(len(p)):
            a=p[k-1]-p[k]; b=p[(k+1)%len(p)]-p[k]
            A.append(round(np.degrees(np.arccos(np.clip(a@b/np.linalg.norm(a)/np.linalg.norm(b),-1,1))),1))
        return len(p),A
    out['outer_poly_n'],out['outer_corner_angles']=angles(outer)
    if inner is not None: out['inner_poly_n'],out['inner_corner_angles']=angles(inner)
    # centerline: skeleton-free approx = distance-transform ridge; use midpoint contour via erosion to half width
    dist=cv2.distanceTransform(cor,cv2.DIST_L2,5)
    out['corridor_width_median']=round(float(2*np.median(dist[dist>0][dist[dist>0]>=np.percentile(dist[dist>0],90)]))*res,2) if dist.max()>0 else None
    try:
        from skimage.morphology import skeletonize
        sk=skeletonize(cor>0); out['centerline_len_skeleton']=round(sk.sum()*res*1.11,1)  # ~1.11 avg step factor for 8-conn
    except Exception as e: pass
    if inner is not None:
        o_=out['corridor_outer']; i_=out['inner_island']
        out['centerline_est']=dict(long=round((o_['long']+i_['long'])/2,2),short=round((o_['short']+i_['short'])/2,2))
        out['centerline_est']['perim']=round(2*(out['centerline_est']['long']+out['centerline_est']['short']),1)
    if dbg is not None:
        vis=cv2.cvtColor(im,cv2.COLOR_GRAY2BGR); cv2.drawContours(vis,[outer],-1,(0,0,255),1)
        if inner is not None: cv2.drawContours(vis,[inner],-1,(255,0,0),1)
        for c in [outer]+([inner] if inner is not None else []):
            b=cv2.boxPoints(cv2.minAreaRect(c)).astype(int); cv2.polylines(vis,[b],True,(0,160,0),1)
        cv2.imwrite(dbg,vis)
    return out
if __name__=='__main__':
    for f in sys.argv[1:]:
        tag=os.path.basename(os.path.dirname(os.path.abspath(f)))+'_'+os.path.basename(f).replace('.yaml','')
        print(json.dumps(measure(f,os.path.join(os.path.dirname(os.path.abspath(__file__)),tag+'_measure.png'))))
