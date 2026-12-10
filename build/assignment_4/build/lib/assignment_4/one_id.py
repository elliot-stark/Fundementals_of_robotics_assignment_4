import cv2
import numpy as np
import rclpy
import time
import math
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan
from rclpy.qos import qos_profile_sensor_data

MARKER_SIZE = 0.058
HALF_SIZE = MARKER_SIZE / 2
TAG_SIZE = np.array(
    [
    [-HALF_SIZE, HALF_SIZE, 0],
    [HALF_SIZE, HALF_SIZE, 0],
    [HALF_SIZE, -HALF_SIZE, 0],
    [-HALF_SIZE, -HALF_SIZE, 0]
    ], dtype=np.float32
)

K = np.array([[600, 0, 320], [0, 600, 240], [0, 0, 1]], dtype=np.float32)
D = np.zeros(5)

class Demo(Node):
    def __init__(self):
        super().__init__("demo")

        self.new_api = hasattr(cv2.aruco, "ArucoDetector")

        if self.new_api:
            self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.parameters = cv2.aruco.DetectorParameters()
            self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.parameters)
        else:
            self.aruco_dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50)
            self.parameters = cv2.aruco.DetectorParameters_create()
        self.bridge = CvBridge()
        self.state = "directed_towards_id_0"
        self.rotating_states = "searching"
        self.lidar_too_close = False

        self.find_aruco_marker = [0]
        self.current_target_index = 0

        # for pid
        self.target_dist = 0.2
        self.tolerance = 0.02
        self.max_speed = 0.3
        self.turn_gain = 0.4
        self.done = False

        self.kp = 0.4
        self.ki = 0.0 # 0.01
        self.kd = 0.0 # 0.1
        self.last_time = None
        self.prev_integral = 0
        self.last_error = 0


        self.publisher_ = self.create_publisher(Twist, 'abot/cmd_vel', 10)
        
        self.subscriber_ = self.create_subscription(Image, "camera/image_raw", self.image_capture_callback, 10)
        self.lidar_subscriber_ = self.create_subscription(Image, "scan", self.lidar_callback, 10)

    def image_capture_callback(self, msg):
        if self.done or self.lidar_too_close:
            return
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        frame = cv2.flip(frame, -1)
        corners, ids, rejected = self.detect(frame)

        target_id = self.find_aruco_marker[self.current_target_index]
        target_index = None
    
        # Draw detected markers
        if ids is not None:
            flat = ids.flatten()
            matches = np.where(flat == target_id)[0]
            if len(matches) > 0:
                target_index = int(matches[0])

        if target_index is not None:
            cv2.aruco.drawDetectedMarkers(
                frame, 
                [corners[target_index]], 
                ids[target_index:target_index + 1]
            )
            ok, rvec, tvec = cv2.solvePnP(TAG_SIZE, corners[target_index][0], K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                x, y, z = tvec.flatten()
                print(x, y, z)
                self.move_robot(x, z)
            else:
                self.stop_robot()
        else:
            # Spin
            self.searching_state()

        
        cv2.imshow("ArUco Detection", frame)
        cv2.waitKey(1)

    def lidar_callback(self, msg):
        self.lidar_too_close = False
        d = math.radians
        front = self.sector_min(msg, -d(20), d(20))
        left  = self.sector_min(msg,  d(20), d(90))
        right = self.sector_min(msg, -d(90), -d(20))

        cmd = Twist()
        if front < 0.4:                      # too close: stop and turn
            self.lidar_too_close = True
            cmd.linear.x = 0.0
            cmd.angular.z = 0.6 if left > right else -0.6
        else:
            cmd.linear.x = 0.15
            err = min(left, 2.0) - min(right, 2.0)   # steer toward the open side
            cmd.angular.z = max(-0.6, min(0.6, self.kp * err))
        self.publisher_.publish(cmd)

    def sector_min(scan, a_start, a_end):
        """Smallest valid distance between two angles (radians, a_start < a_end)."""
        i0 = max(0, int((a_start - scan.angle_min) / scan.angle_increment))
        i1 = min(len(scan.ranges) - 1, int((a_end - scan.angle_min) / scan.angle_increment))
        vals = [r for r in scan.ranges[i0:i1 + 1]
                if math.isfinite(r) and scan.range_min < r < scan.range_max]
        return min(vals) if vals else float('inf')


    def detect(self, frame):
        if self.new_api:
            return self.detector.detectMarkers(frame)
        return cv2.aruco.detectMarkers(frame, self.aruco_dict, parameters=self.parameters)
    
    def pid_control(self, current_dist):
        error = current_dist - self.target_dist
        curr_time = time.time()

        p = error * self.kp
        dt = 0.0
        if self.last_time is not None:
            dt = curr_time - self.last_time
        print(f"\nTIME: {dt}\n")
        self.last_time = curr_time
        self.prev_integral += error * dt
        i = self.ki * self.prev_integral

        if dt != 0.0:
            d = self.kd * (error - self.last_error) / dt
        else:
            d = 0.0

        pid = p + i + d
        self.last_error = error        
        print(f"current distance:\t{current_dist},\tpid:\t{pid}")
        return pid

    def reset_pid(self):
        self.last_time = None
        self.prev_integral = 0
        self.last_error = 0

    def robot_moving(self, x):
        vel = Twist()
        vel.linear.x = 0.5
        vel.angular.z = -1.0 * x
        self.publisher_.publish(vel)

    def stop_robot(self):
        vel = Twist()
        self.publisher_.publish(vel)

    def searching_state(self):
        vel = Twist()
        vel.angular.z = -0.5
        self.publisher_.publish(vel)

    def finish_demo(self):
        self.stop_robot()
        self.done = True


    def move_robot(self, x, z):
#        if z <= self.target_dist + self.tolerance:
#            if self.current_target_index == len(self.find_aruco_marker) - 1:
#                self.finish_demo()
#            else:
#                self.stop_robot()
#                self.reset_pid()
#                self.current_target_index +=1
#            return

        vel = Twist()
        print(f"\n\nx: {x*self.turn_gain}\n\n")
        vel.linear.x = float(np.clip(self.pid_control(z), 0.0, self.max_speed))
        vel.angular.z = -x * self.turn_gain #float(np.clip(-self.turn_gain * x, -1.0, 1.0))
        self.publisher_.publish(vel)



def main(args=None):
    rclpy.init(args=args)
    demo = Demo()
    try:
        rclpy.spin(demo)
    except KeyboardInterrupt:
        pass
    finally:
        demo.stop_robot()
        demo.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()
    

if __name__=='__main__':
    main()
