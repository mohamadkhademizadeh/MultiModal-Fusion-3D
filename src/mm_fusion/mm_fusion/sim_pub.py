import rclpy, math, random, time
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Pose
from vision_msgs.msg import Detection2DArray, Detection2D, BoundingBox2D, Pose2D
import numpy as np

class MultiSensorSim(Node):
    def __init__(self):
        super().__init__('sim_multisensor')
        self.rate = float(self.declare_parameter('rate', 10.0).value)
        self.noise = float(self.declare_parameter('noise', 0.2).value)
        self.targets = int(self.declare_parameter('targets', 4).value)
        self.dt = 1.0/self.rate
        self.world = [-8, 8, -6, 6]
        self.pub_radar = self.create_publisher(PoseArray, '/radar/detections', 10)
        self.pub_lidar = self.create_publisher(PoseArray, '/lidar/clusters', 10)
        self.pub_cam = self.create_publisher(Detection2DArray, '/cam/detections', 10)

        rng = np.random.default_rng(7)
        self.state = []
        for i in range(self.targets):
            x = rng.uniform(-5,5); y = rng.uniform(-3,3)
            vx = rng.uniform(-1,1); vy = rng.uniform(-1,1)
            self.state.append(np.array([x,y,vx,vy], dtype=float))
        self.timer = self.create_timer(self.dt, self.on_timer)
        self.get_logger().info(f"Sim publishing radar/lidar/camera at {self.rate} Hz")

    def on_timer(self):
        ra = PoseArray(); ra.header.frame_id='map'
        la = PoseArray(); la.header.frame_id='map'
        cam = Detection2DArray()

        for i in range(len(self.state)):
            s = self.state[i]
            # move
            s[0] += s[2]*self.dt; s[1] += s[3]*self.dt
            if not (self.world[0] < s[0] < self.world[1]): s[2] *= -1.0
            if not (self.world[2] < s[1] < self.world[3]): s[3] *= -1.0

            # radar noisy position
            pr = Pose(); pr.position.x = float(s[0] + np.random.normal(0,self.noise*1.5))
            pr.position.y = float(s[1] + np.random.normal(0,self.noise*1.5)); ra.poses.append(pr)
            # lidar centroid (less noise)
            pl = Pose(); pl.position.x = float(s[0] + np.random.normal(0,self.noise*0.7))
            pl.position.y = float(s[1] + np.random.normal(0,self.noise*0.7)); la.poses.append(pl)
            # camera bbox center in pixels (simple pinhole: u = fx * x/z + cx; here set z ~ 5m + y variance)
            det = Detection2D()
            bb = BoundingBox2D()
            fx = 600.0; cx = 320.0; z = 6.0 + 0.2*np.sin(0.3*i)  # fake depth for bearing
            u = fx * (s[0]/z) + cx + np.random.normal(0,3.0)
            bb.center.x = float(u); bb.center.y = 240.0; bb.size_x = 60.0; bb.size_y = 80.0
            det.bbox = bb
            cam.detections.append(det)

        self.pub_radar.publish(ra)
        self.pub_lidar.publish(la)
        self.pub_cam.publish(cam)

def main():
    rclpy.init()
    node = MultiSensorSim()
    rclpy.spin(node); rclpy.shutdown()

if __name__ == '__main__':
    main()
