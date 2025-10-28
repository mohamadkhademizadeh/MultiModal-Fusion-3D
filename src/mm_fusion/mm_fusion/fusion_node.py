import rclpy, math, time
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Pose
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np

def angle_from_u(u, fx, cx):
    # pixel x -> angle (radians) from optical axis (small-angle approx)
    return math.atan2((u - cx)/fx, 1.0)

class FusionNode(Node):
    def __init__(self):
        super().__init__('mm_fusion_node')
        p = self.declare_parameters('', [
            ('gate_dist', 1.5),
            ('radar_var', 0.3),
            ('lidar_var', 0.1),
            ('cam_bearing_var', 0.02),
            ('cam_fx', 600.0),
            ('cam_cx', 320.0),
            ('image_width', 640.0),
        ])
        self.gate = float(self.get_parameter('gate_dist').value)
        self.radar_var = float(self.get_parameter('radar_var').value)
        self.lidar_var = float(self.get_parameter('lidar_var').value)
        self.cam_bvar = float(self.get_parameter('cam_bearing_var').value)
        self.fx = float(self.get_parameter('cam_fx').value)
        self.cx = float(self.get_parameter('cam_cx').value)
        self.imgw = float(self.get_parameter('image_width').value)

        self.radar = []   # list of (x,y)
        self.lidar = []   # list of (x,y)
        self.cam_bearings = []  # list of angles (rad)

        self.sub_radar = self.create_subscription(PoseArray, '/radar/detections', self.cb_radar, 10)
        self.sub_lidar = self.create_subscription(PoseArray, '/lidar/clusters', self.cb_lidar, 10)
        self.sub_cam = self.create_subscription(Detection2DArray, '/cam/detections', self.cb_cam, 10)

        self.pub_fused = self.create_publisher(PoseArray, '/fusion/fused', 10)
        self.pub_mark = self.create_publisher(MarkerArray, '/fusion/markers', 10)
        self.get_logger().info('MultiModal fusion node started')

    def cb_radar(self, msg: PoseArray):
        pts = []
        for p in msg.poses:
            pts.append((p.position.x, p.position.y))
        self.radar = pts
        self.try_fuse()

    def cb_lidar(self, msg: PoseArray):
        pts = []
        for p in msg.poses:
            pts.append((p.position.x, p.position.y))
        self.lidar = pts
        self.try_fuse()

    def cb_cam(self, msg: Detection2DArray):
        bears = []
        for d in msg.detections:
            u = d.bbox.center.x
            ang = angle_from_u(u, self.fx, self.cx)
            bears.append(ang)
        self.cam_bearings = bears
        self.try_fuse()

    def try_fuse(self):
        # Simple strategy: associate radar ↔ lidar by nearest neighbor within gate
        fused_points = []
        used_lidar = set()
        for rx, ry in self.radar:
            best_idx = -1; best_d = 1e9
            for j, (lx, ly) in enumerate(self.lidar):
                if j in used_lidar: 
                    continue
                d = math.hypot(rx-lx, ry-ly)
                if d < best_d:
                    best_d = d; best_idx = j
            if best_idx >= 0 and best_d <= self.gate:
                lx, ly = self.lidar[best_idx]
                used_lidar.add(best_idx)
                # Blend radar & lidar by variance-weighted average
                w_r = 1.0 / max(1e-6, self.radar_var)
                w_l = 1.0 / max(1e-6, self.lidar_var)
                x_rl = (w_r*rx + w_l*lx) / (w_r + w_l)
                y_rl = (w_r*ry + w_l*ly) / (w_r + w_l)
                # Incorporate camera bearing as a constraint (closest point to a line through origin at angle theta)
                if self.cam_bearings:
                    theta = min(self.cam_bearings, key=lambda a: abs(math.atan2(y_rl, x_rl)-a))
                    # Line: y = tan(theta) * x. Project (x_rl,y_rl) onto this line
                    if abs(math.cos(theta)) < 1e-6 and abs(math.sin(theta)) < 1e-6:
                        xf,yf = x_rl,y_rl
                    else:
                        t = (x_rl*math.cos(theta) + y_rl*math.sin(theta))  # projection length on unit dir
                        xf = t * math.cos(theta)
                        yf = t * math.sin(theta)
                    # small blend towards bearing projection (trust depends on cam_bvar)
                    alpha = 1.0 / (1.0 + self.cam_bvar*100)  # tune
                    x = alpha*xf + (1-alpha)*x_rl
                    y = alpha*yf + (1-alpha)*y_rl
                else:
                    x,y = x_rl,y_rl
                fused_points.append((x,y))

        # Publish
        pa = PoseArray(); pa.header.frame_id='map'
        for x,y in fused_points:
            p = Pose(); p.position.x=float(x); p.position.y=float(y)
            pa.poses.append(p)
        self.pub_fused.publish(pa)

        ma = MarkerArray()
        # radar (red), lidar (green), fused (blue)
        def mk_sp(idx, x,y, color, ns):
            m = Marker()
            m.header.frame_id='map'; m.ns=ns; m.id=idx; m.type=Marker.SPHERE; m.action=Marker.ADD
            m.pose.position.x=float(x); m.pose.position.y=float(y); m.pose.position.z=0.0
            m.scale.x = m.scale.y = m.scale.z = 0.2
            m.color.r, m.color.g, m.color.b, m.color.a = color[0], color[1], color[2], 1.0
            return m
        idx=0
        for x,y in self.radar:
            ma.markers.append(mk_sp(idx, x,y, (1.0,0.2,0.2), 'radar')); idx+=1
        for x,y in self.lidar:
            ma.markers.append(mk_sp(idx, x,y, (0.2,1.0,0.2), 'lidar')); idx+=1
        for x,y in fused_points:
            ma.markers.append(mk_sp(idx, x,y, (0.2,0.4,1.0), 'fused')); idx+=1
        self.pub_mark.publish(ma)

def main():
    rclpy.init()
    node = FusionNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
