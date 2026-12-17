"""합성 da/ll 마스크 640x360 (직선, 차가 중심보다 8cm 왼쪽) + 실측 camera_info 1280x720 을 20Hz 로 발행"""
import os, sys, math, numpy as np, cv2, rclpy
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'autorace_control'))
from autorace_control.geometry import pinhole_ground_homography
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
Hm=pinhole_ground_homography(451.035,451.035,324.165,158.89,0.20,0,0.16,math.radians(5)); G=np.linalg.inv(Hm)
def proj(P):
    q=(G@np.c_[P,np.ones(len(P))].T).T; return (q[:,:2]/q[:,2:3]).astype(np.int32)
xs=np.linspace(0.45,2,100)
L=proj(np.c_[xs,np.full_like(xs,-0.08+0.26)]); R=proj(np.c_[xs,np.full_like(xs,-0.08-0.26)])
da=np.zeros((360,640),np.uint8); ll=np.zeros((360,640),np.uint8)
cv2.fillPoly(da,[np.vstack([L,R[::-1]])],255); cv2.polylines(ll,[L],False,255,5); cv2.polylines(ll,[R],False,255,5)
class F(Node):
    def __init__(s):
        super().__init__('fake_seg'); s.a=s.create_publisher(Image,'/ar/lane/da_mask',5); s.b=s.create_publisher(Image,'/ar/lane/ll_mask',5)
        s.c=s.create_publisher(CameraInfo,'/camera/color/camera_info',5); s.create_timer(1/20,s.t)
    def t(s):
        st=s.get_clock().now().to_msg()
        for pub,m in ((s.a,da),(s.b,ll)):
            msg=Image(); msg.header.stamp=st; msg.height,msg.width=m.shape; msg.encoding='mono8'; msg.step=640; msg.data=m.tobytes(); pub.publish(msg)
        ci=CameraInfo(); ci.header.stamp=st; ci.width,ci.height=1280,720; ci.k=[902.07,0.,648.33,0.,902.07,317.78,0.,0.,1.]; s.c.publish(ci)
rclpy.init(); rclpy.spin(F())
