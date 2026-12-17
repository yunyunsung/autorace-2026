"""폐루프 시뮬: 직선 1.5m → 우회전 90°(중심선 R=0.6, 안쪽 R≈0.34, 바깥 0.86... 차로폭 0.52) → 직선.
world 에서 차로를 정의하고, 매 프레임 현재 포즈로 마스크를 렌더 → 노드와 같은 파이프라인 → 유니사이클 적분."""
import os, sys, math, numpy as np, cv2
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'autorace_control'))
from autorace_control.geometry import BEV, pinhole_ground_homography, Pose2D
from autorace_control.lane import LaneEstimator, SRC_NAMES
from autorace_control.follower import LaneFollower
from autorace_control.params import lane_params, ctl_params, DEFAULTS as D
lane_p=lane_params(D)
ctl_p=ctl_params(D)
W=0.52; R=0.6
# 중심선 (world): (0,0)→(1.5,0) 동쪽, 우회전 원호 중심 (1.5,-0.6), 이후 남쪽으로 1.5m
c=[]
for x in np.arange(-0.5,1.5,0.01): c.append((x,0.0,0.0))
for a in np.arange(0,math.pi/2,0.01/R): c.append((1.5+R*math.sin(a), -R+R*math.cos(a), -a))
for d in np.arange(0,2.0,0.01): c.append((1.5+R, -R-d, -math.pi/2))
C=np.array(c)
Lb=np.c_[C[:,0]-np.sin(C[:,2])*W/2, C[:,1]+np.cos(C[:,2])*W/2]
Rb=np.c_[C[:,0]+np.sin(C[:,2])*W/2, C[:,1]-np.cos(C[:,2])*W/2]
fx=fy=449; cx,cy=320,240; Wi,Hi=640,480
Hm=pinhole_ground_homography(fx,fy,cx,cy,0.10,0,0.16,math.radians(20)); G=np.linalg.inv(Hm)
def proj(Pb):
    q=(G@np.c_[Pb,np.ones(len(Pb))].T).T; ok=q[:,2]>1e-3
    return q[ok,:2]/q[ok,2:3], ok
def render(pose, glyph=False):
    da=np.zeros((Hi,Wi),np.uint8); ll=np.zeros((Hi,Wi),np.uint8)
    lb=pose.pts_to_base(Lb); rb=pose.pts_to_base(Rb)
    keep=(lb[:,0]>0.05)&(rb[:,0]>0.05)
    lp,_=proj(lb[keep]); rp,_=proj(rb[keep])
    if len(lp)>2:
        cv2.fillPoly(da,[np.vstack([lp,rp[::-1]]).astype(np.int32)],1)
        cv2.polylines(ll,[lp.astype(np.int32)],False,1,5); cv2.polylines(ll,[rp.astype(np.int32)],False,1,5)
    return da,ll
def nearest_err(pose):
    d=np.hypot(C[:,0]-pose.x,C[:,1]-pose.y); i=int(np.argmin(d))
    # 부호: 왼쪽 +
    th=C[i,2]; e=-(pose.x-C[i,0])*math.sin(th)+(pose.y-C[i,1])*math.cos(th)
    return e, i
for y0,yaw0,name in [(0.0,0.0,'centered'),(0.10,math.radians(8),'offset+10cm,8deg')]:
    bev=BEV(Hm,0.10,1.40,0.70,0.01); est=LaneEstimator(lane_p,bev); fol=LaneFollower(ctl_p)
    pose=Pose2D(0.0,y0,yaw0); t=0.0; dt=0.05; lat=0.10   # 추론 지연 100ms
    hist=[]; maxe=0; frame_t=-1; queue=[]
    while t<14:
        # 15fps 카메라, 지연 lat 후 결과 도착
        if t-frame_t>=1/15-1e-9:
            frame_t=t; da,ll=render(pose); queue.append((t+lat,pose.copy(),da,ll))
        while queue and queue[0][0]<=t+1e-9:
            _,pimg,da,ll=queue.pop(0); ln=est.extract(da,ll,pimg); fol.update_lane(ln,t)
        (v,w),info=fol.step(t,pose,ln if 'ln' in dir() else None,15,dt)
        pose=Pose2D(pose.x+v*math.cos(pose.yaw)*dt, pose.y+v*math.sin(pose.yaw)*dt, pose.yaw+w*dt)
        e,i=nearest_err(pose); maxe=max(maxe,abs(e)); hist.append((t,e,v,w,fol.mode))
        t+=dt
        if i>=len(C)-60: break
    modes={m:sum(1 for h in hist if h[4]==m) for m in set(h[4] for h in hist)}
    print(f'{name}: 진행 {i/len(C)*100:.0f}%, 최대 횡오차 {maxe*100:.1f}cm (바퀴 이탈 한계 ≈ {(W/2-0.11)*100:.0f}cm), 모드 {modes}')
    for th in [1.0,4.0,5.5,6.5,8.0,10.0]:
        h=min(hist,key=lambda q:abs(q[0]-th)); print(f'   t={h[0]:.1f} e={h[1]*100:+.1f}cm v={h[2]:.2f} w={h[3]:+.2f} {h[4]}')
