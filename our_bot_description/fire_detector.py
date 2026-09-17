#!/usr/bin/env python3
import rclpy
import random
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from gazebo_msgs.srv import DeleteEntity, SpawnEntity
import cv2
import numpy as np

try:
    from ultralytics import YOLO
    YOLO_AVAILABLE = True
except ImportError:
    YOLO_AVAILABLE = False

MODEL_SOURCE         = "/home/chakku/fire_best.pt"
CONFIDENCE_THRESHOLD = 0.45
MIN_BOX_AREA         = 2000
ANGULAR_GAIN         = 0.003
LINEAR_SPEED         = 0.5
STOP_AREA_THRESHOLD  = 40000
FIRE_MODEL_NAME      = "fire_billboard"
SEARCH_SPIN_SPEED    = 0.7
RESPAWN_DELAY        = 5.0
EXTINGUISH_DELAY     = 5.0
MAX_RESPAWNS         = 1

FIRE_SPAWN_POSITIONS = [
    ( 4.0,  4.0),
    (-4.0,  4.0),
    ( 4.0, -4.0),
    (-4.0, -4.0),
    ( 6.0,  0.0),
    ( 0.0,  6.0),
]

FIRE_SDF = """
<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="fire_billboard">
    <static>true</static>
    <link name="link">
      <visual name="fire_plane_NS">
        <pose>0 0 0.75 0 0 0</pose>
        <geometry><box><size>0.02 1.0 1.5</size></box></geometry>
        <material>
          <script>
            <uri>model://fire_billboard/materials/scripts</uri>
            <uri>model://fire_billboard/materials/textures</uri>
            <name>Fire/Billboard</name>
          </script>
        </material>
      </visual>
      <visual name="fire_plane_EW">
        <pose>0 0 0.75 0 0 1.5708</pose>
        <geometry><box><size>0.02 1.0 1.5</size></box></geometry>
        <material>
          <script>
            <uri>model://fire_billboard/materials/scripts</uri>
            <uri>model://fire_billboard/materials/textures</uri>
            <name>Fire/Billboard</name>
          </script>
        </material>
      </visual>
      <visual name="fire_base">
        <pose>0 0 0.1 0 0 0</pose>
        <geometry><cylinder><radius>0.2</radius><length>0.2</length></cylinder></geometry>
        <material>
          <ambient>1.0 0.3 0.0 1</ambient>
          <diffuse>1.0 0.3 0.0 1</diffuse>
          <emissive>0.8 0.2 0.0 1</emissive>
        </material>
      </visual>
      <light name="fire_light" type="point">
        <pose>0 0 1.0 0 0 0</pose>
        <diffuse>1.0 0.5 0.1 1</diffuse>
        <specular>0.3 0.1 0.0 1</specular>
        <attenuation>
          <range>6</range><constant>0.2</constant>
          <linear>0.4</linear><quadratic>0.1</quadratic>
        </attenuation>
        <cast_shadows>false</cast_shadows>
      </light>
    </link>
  </model>
</sdf>
"""

SMALL_FIRE_SDF = """
<?xml version="1.0" ?>
<sdf version="1.6">
  <model name="fire_billboard">
    <static>true</static>
    <link name="link">
      <visual name="fire_plane_NS">
        <pose>0 0 0.375 0 0 0</pose>
        <geometry><box><size>0.01 0.5 0.75</size></box></geometry>
        <material>
          <script>
            <uri>model://fire_billboard/materials/scripts</uri>
            <uri>model://fire_billboard/materials/textures</uri>
            <name>Fire/Billboard</name>
          </script>
        </material>
      </visual>
      <visual name="fire_plane_EW">
        <pose>0 0 0.375 0 0 1.5708</pose>
        <geometry><box><size>0.01 0.5 0.75</size></box></geometry>
        <material>
          <script>
            <uri>model://fire_billboard/materials/scripts</uri>
            <uri>model://fire_billboard/materials/textures</uri>
            <name>Fire/Billboard</name>
          </script>
        </material>
      </visual>
      <visual name="fire_base">
        <pose>0 0 0.05 0 0 0</pose>
        <geometry><cylinder><radius>0.1</radius><length>0.1</length></cylinder></geometry>
        <material>
          <ambient>1.0 0.3 0.0 1</ambient>
          <diffuse>1.0 0.3 0.0 1</diffuse>
          <emissive>0.5 0.1 0.0 1</emissive>
        </material>
      </visual>
      <light name="fire_light" type="point">
        <pose>0 0 0.5 0 0 0</pose>
        <diffuse>0.5 0.25 0.05 1</diffuse>
        <specular>0.1 0.05 0.0 1</specular>
        <attenuation>
          <range>3</range><constant>0.3</constant>
          <linear>0.5</linear><quadratic>0.2</quadratic>
        </attenuation>
        <cast_shadows>false</cast_shadows>
      </light>
    </link>
  </model>
</sdf>
"""

SEARCHING     = 'searching'
NAVIGATING    = 'navigating'
EXTINGUISHING = 'extinguishing'
RESPAWNING    = 'respawning'


class FireDetector(Node):
    def __init__(self):
        super().__init__('fire_detector')

        if not YOLO_AVAILABLE:
            self.get_logger().error("ultralytics not found!")
            raise SystemExit(1)

        self.get_logger().info(f"Loading model: {MODEL_SOURCE} ...")
        try:
            self.model = YOLO(MODEL_SOURCE)
            self.get_logger().info("Model loaded successfully.")
        except Exception as e:
            self.get_logger().error(f"Failed to load model: {e}")
            raise SystemExit(1)

        self.bridge         = CvBridge()
        self.state          = SEARCHING
        self.last_spawn_pos = (4.0, 4.0)
        self.respawn_count  = 0

        self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.cmd_pub       = self.create_publisher(Twist, '/cmd_vel',              10)
        self.annotated_pub = self.create_publisher(Image, '/fire/image_annotated', 10)
        self.detected_pub  = self.create_publisher(Bool,  '/fire/detected',        10)

        self.delete_client = self.create_client(DeleteEntity, '/delete_entity')
        self.spawn_client  = self.create_client(SpawnEntity,  '/spawn_entity')

        self.get_logger().info("FireDetector node ready — searching for fire...")

    def pick_spawn_position(self):
        choices = [p for p in FIRE_SPAWN_POSITIONS if p != self.last_spawn_pos]
        pos = random.choice(choices)
        self.last_spawn_pos = pos
        return pos

    def extinguish_fire(self):
        self.get_logger().info("Extinguishing fire...")
        if not self.delete_client.service_is_ready():
            self.delete_client.wait_for_service(timeout_sec=3.0)
        request = DeleteEntity.Request()
        request.name = FIRE_MODEL_NAME
        future = self.delete_client.call_async(request)
        future.add_done_callback(self.on_extinguished)

    def on_extinguished(self, future):
        try:
            response = future.result()
            if response.success:
                if self.respawn_count < MAX_RESPAWNS:
                    self.get_logger().info(
                        f"Fire extinguished! Respawning smaller fire in {RESPAWN_DELAY}s...")
                    self.state = RESPAWNING
                    self.respawn_count += 1
                    self.create_timer(RESPAWN_DELAY, self.respawn_fire)
                else:
                    self.get_logger().info("Fire fully extinguished! Mission complete.")
                    self.state = SEARCHING
                    self.respawn_count = 0
            else:
                self.get_logger().warn(f"Delete failed: {response.status_message}")
        except Exception as e:
            self.get_logger().error(f"Delete failed: {e}")

    def respawn_fire(self):
        if not self.spawn_client.service_is_ready():
            self.spawn_client.wait_for_service(timeout_sec=3.0)

        x, y = self.pick_spawn_position()
        self.get_logger().info(f"Respawning smaller fire at ({x}, {y})...")

        request = SpawnEntity.Request()
        request.name = FIRE_MODEL_NAME
        request.xml  = SMALL_FIRE_SDF
        request.initial_pose.position.x = x
        request.initial_pose.position.y = y
        request.initial_pose.position.z = 0.0

        future = self.spawn_client.call_async(request)
        future.add_done_callback(self.on_respawned)

    def on_respawned(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info("Smaller fire respawned! Searching...")
                self.state = SEARCHING
            else:
                self.get_logger().warn(f"Spawn failed: {response.status_message}")
        except Exception as e:
            self.get_logger().error(f"Spawn failed: {e}")

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        height, width = frame.shape[:2]
        frame_center_x = width // 2

        twist = Twist()

        if self.state in (EXTINGUISHING, RESPAWNING):
            self.detected_pub.publish(Bool(data=False))
            self.cmd_pub.publish(twist)
            return

        # ── YOLO inference ─────────────────────────────────────────────
        results = self.model(frame, verbose=False)[0]

        best_box   = None
        best_area  = 0
        fire_found = False

        for box in results.boxes:
            conf  = float(box.conf[0])
            cls   = int(box.cls[0])
            label = self.model.names[cls].lower()

            if conf < CONFIDENCE_THRESHOLD:
                continue
            if 'fire' not in label and 'smoke' not in label:
                continue

            x1, y1, x2, y2 = map(int, box.xyxy[0])
            area = (x2 - x1) * (y2 - y1)
            if area < MIN_BOX_AREA:
                continue

            fire_found = True
            cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 2)
            cv2.putText(frame, f"{label} {conf:.2f}", (x1, y1 - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            if area > best_area:
                best_area = area
                best_box  = (x1, y1, x2, y2)

        # ── HSV fallback ───────────────────────────────────────────────
        if not fire_found:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, np.array([0, 50, 50]), np.array([40, 255, 255]))
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                           cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                largest = max(contours, key=cv2.contourArea)
                area    = cv2.contourArea(largest)
                if area > MIN_BOX_AREA:
                    x, y, w, h = cv2.boundingRect(largest)
                    best_box   = (x, y, x + w, y + h)
                    best_area  = area
                    fire_found = True
                    cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 165, 255), 2)
                    cv2.putText(frame, f"fire (HSV) area={int(area)}", (x, y - 8),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)

        self.detected_pub.publish(Bool(data=fire_found))

        # ── State machine ───────────────────────────────────────────────
        if self.state == SEARCHING:
            if fire_found:
                self.get_logger().info("Fire spotted! Navigating...")
                self.state = NAVIGATING
            else:
                twist.angular.z = SEARCH_SPIN_SPEED
                cv2.putText(frame, "SEARCHING...", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)

        elif self.state == NAVIGATING:
            if not fire_found:
                self.get_logger().info("Lost fire — searching again...")
                self.state = SEARCHING
            elif best_box is not None:
                x1, y1, x2, y2 = best_box
                cx    = (x1 + x2) // 2
                error = cx - frame_center_x

                if best_area >= STOP_AREA_THRESHOLD:
                    self.state = EXTINGUISHING
                    self.get_logger().info(
                        f"Fire reached! Extinguishing in {EXTINGUISH_DELAY}s...")
                    self.create_timer(EXTINGUISH_DELAY, self.extinguish_fire)
                else:
                    twist.linear.x  = LINEAR_SPEED
                    twist.angular.z = -error * ANGULAR_GAIN

                cv2.circle(frame, (cx, (y1 + y2) // 2), 6, (0, 255, 255), -1)
                cv2.line(frame, (frame_center_x, 0),
                         (frame_center_x, height), (255, 255, 0), 1)
                cv2.putText(frame, "NAVIGATING", (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

        self.cmd_pub.publish(twist)

        annotated_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        annotated_msg.header = msg.header
        self.annotated_pub.publish(annotated_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FireDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
