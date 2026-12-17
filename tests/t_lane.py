import os, sys, math, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'autorace_control'))
from autorace_control.geometry import BEV, pinhole_ground_homography, Pose2D
from autorace_control.lane import LaneEstimator, SRC_NAMES
from autorace_control.follower import LaneFollower
from autorace_control.params import lane_params, ctl_params, DEFAULTS as D
lane_p=lane_params(D)
ctl_p=ctl_params(D)
fx=fy=449; cx,cy=320,240; W,Hh=640,480
Hm = pinhole_ground_homography(fx,fy,cx,cy,0.10,0,0.16,math.radians(20))
G = np.linalg.inv(Hm)
def proj(P):
    q = (G @ np.c_[P, np.ones(len(P))].T).T
    return (q[:,:2]/q[:,2:3])
def render(center_fn, width=0.52, xs=np.linspace(0.12,2.0,200)):
    da=np.zeros((Hh,W),np.uint8); ll=np.zeros((Hh,W),np.uint8)
    L=[];R=[]
    for x in xs:
        y=center_fn(x); dy=(center_fn(x+1e-3)-y)/1e-3; n=np.array([-dy,1])/math.hypot(1,dy)
        L.append(np.array([x,y])+n*width/2); R.append(np.array([x,y])-n*width/2)
    L=proj(np.array(L)); R=proj(np.array(R))
    ok=lambda a:a[(a[:,1]>0)&(a[:,1]<Hh*2)]
    poly=np.vstack([L,R[::-1]]).astype(np.int32)
    cv2.fillPoly(da,[poly],1)
    cv2.polylines(ll,[L.astype(np.int32)],False,1,6); cv2.polylines(ll,[R.astype(np.int32)],False,1,6)
    # 차로 안쪽 흰 글자 흉내: ll 오검출 덩어리
    return da,ll
bev=BEV(Hm,0.10,1.40,0.70,0.01)
# 1) 직선, 차가 차로 중심보다 0.08 왼쪽 (중심선 y=-0.08), 헤딩 5° 왼쪽 틀어짐 → 중심선 기울기 -tan5°
est=LaneEstimator(lane_p,bev)
f=lambda x: -0.08 - math.tan(math.radians(5))*x
da,ll=render(f)
r=est.extract(da,ll,None)
print('straight: coef',np.round(r.coef,3),'conf',round(r.conf,2),SRC_NAMES[r.source],'width',round(r.width,3),'true c=-0.08 b=-0.087')
fol=LaneFollower(ctl_p); fol.update_lane(r,0.0)
for i in range(30): (v,w),info=fol.step(0.0+0.0,None,r,15,0.05)
print('  cmd v=%.3f w=%.3f (expect w<0, right turn)'%(v,w))
# 2) 우회전 코너 R=0.6 (중심 (0,-0.6)): y = -0.6 + sqrt(0.36-x^2)
est.reset()
g=lambda x: -0.6+math.sqrt(max(0.36-x*x,1e-6)) if x<0.59 else -0.6
da,ll=render(g, xs=np.linspace(0.12,0.58,120))
r=est.extract(da,ll,None)
print('corner: coef',np.round(r.coef,3),'conf',round(r.conf,2),SRC_NAMES[r.source], 'pts',len(r.points))
fol=LaneFollower(ctl_p); fol.update_lane(r,0.0)
for i in range(40): (v,w),info=fol.step(0.0,None,r,15,0.05)
print('  cmd v=%.3f w=%.3f  expect w≈-v/0.6=%.3f'%(v,w,-v/0.6))
# 3) ll 오른쪽만 + 노면 글자(차로 가운데 ll 오검출)
est.reset()
da,ll=render(lambda x:0.0)
L_only=ll.copy()
pts=proj(np.array([[x,0.26] for x in np.linspace(0.12,2,200)])).astype(np.int32)
cv2.polylines(L_only,[pts],False,0,10)   # 왼쪽 선 지우기
c=proj(np.array([[0.6,0.0]]))[0].astype(int); cv2.circle(L_only,tuple(c),12,1,-1)
r=est.extract(np.zeros_like(da),L_only,None)
print('right-only+glyph: coef',np.round(r.coef,3),'conf',round(r.conf,2),SRC_NAMES[r.source],'(expect c≈0)')
print('--- debug straight points')
est.reset(); da,ll=render(f); r=est.extract(da,ll,None)
for x,y,s in r.points: print(round(x,2), round(y,3), 'true', round(f(x),3), int(s))
