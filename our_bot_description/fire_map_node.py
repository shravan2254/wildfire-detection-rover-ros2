#!/usr/bin/env python3
"""
fire_map_node.py
Reads fire prediction GeoJSON → publishes to RViz2 + sends robot to centroid.
"""
import json
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Header
from builtin_interfaces.msg import Duration

GEOJSON_PATH  = "/home/chakku/fire_prediction.geojson"
WORLD_FRAME   = "odom"
UPDATE_RATE   = 10.0  # seconds between re-reads

# ── Origin GPS point — set this to match your Gazebo world's (0,0) ────────
# Using Thiruvananthapuram as example — update to your actual origin
ORIGIN_LAT = 8.5241
ORIGIN_LON = 76.9445

# Metres per degree (approximate, good enough for small areas)
METERS_PER_LAT = 111320.0
METERS_PER_LON = 111320.0 * math.cos(math.radians(ORIGIN_LAT))


def gps_to_gazebo(lat, lon):
    """Convert GPS lat/lon to Gazebo x/y relative to origin."""
    x = (lon - ORIGIN_LON) * METERS_PER_LON
    y = (lat - ORIGIN_LAT) * METERS_PER_LAT
    return x, y


def compute_centroid(points):
    """Compute centroid of a list of (x, y) points."""
    cx = sum(p[0] for p in points) / len(points)
    cy = sum(p[1] for p in points) / len(points)
    return cx, cy


class FireMapNode(Node):
    def __init__(self):
        super().__init__('fire_map_node')

        self.marker_pub = self.create_publisher(MarkerArray, '/fire/prediction_marker', 10)
        self.goal_pub   = self.create_publisher(PoseStamped, '/fire/goal',              10)

        self.create_timer(UPDATE_RATE, self.update)
        self.get_logger().info(f"FireMapNode ready — reading {GEOJSON_PATH}")
        self.update()  # run immediately on start

    def update(self):
        try:
            with open(GEOJSON_PATH, 'r') as f:
                data = json.load(f)
        except FileNotFoundError:
            self.get_logger().warn(f"GeoJSON not found: {GEOJSON_PATH}")
            return
        except json.JSONDecodeError as e:
            self.get_logger().error(f"Invalid GeoJSON: {e}")
            return

        coords = data['geometry']['coordinates'][0]  # outer ring
        confidence = data.get('properties', {}).get('confidence', 1.0)
        pred_time  = data.get('properties', {}).get('prediction_time', 'unknown')

        # Convert GPS → Gazebo
        gazebo_points = [gps_to_gazebo(lat, lon) for lon, lat in coords]
        cx, cy = compute_centroid(gazebo_points)

        self.get_logger().info(
            f"Fire prediction loaded | time={pred_time} | "
            f"confidence={confidence:.0%} | centroid=({cx:.2f}, {cy:.2f})")

        self.publish_markers(gazebo_points, confidence)
        self.publish_goal(cx, cy)

    # ── RViz2 markers ────────────────────────────────────────────────────
    def publish_markers(self, points, confidence):
        markers = MarkerArray()
        now = self.get_clock().now().to_msg()

        # ── Polygon line strip ──
        poly = Marker()
        poly.header = Header(frame_id=WORLD_FRAME, stamp=now)
        poly.ns     = 'fire_polygon'
        poly.id     = 0
        poly.type   = Marker.LINE_STRIP
        poly.action = Marker.ADD
        poly.scale.x = 0.1
        poly.color   = ColorRGBA(r=1.0, g=0.3, b=0.0, a=0.9)
        poly.lifetime = Duration(sec=int(UPDATE_RATE) + 5)
        for x, y in points:
            p = Point()
            p.x, p.y, p.z = x, y, 0.0
            poly.points.append(p)
        markers.markers.append(poly)

        # ── Filled polygon (triangle fan from centroid) ──
        cx = sum(p[0] for p in points) / len(points)
        cy = sum(p[1] for p in points) / len(points)
        fill = Marker()
        fill.header = Header(frame_id=WORLD_FRAME, stamp=now)
        fill.ns     = 'fire_fill'
        fill.id     = 1
        fill.type   = Marker.TRIANGLE_LIST
        fill.action = Marker.ADD
        fill.scale.x = fill.scale.y = fill.scale.z = 1.0
        fill.color   = ColorRGBA(r=1.0, g=0.2, b=0.0, a=0.3)
        fill.lifetime = Duration(sec=int(UPDATE_RATE) + 5)
        for i in range(len(points) - 1):
            for px, py in [(cx, cy), points[i], points[i+1]]:
                p = Point()
                p.x, p.y, p.z = px, py, 0.0
                fill.points.append(p)
        markers.markers.append(fill)

        # ── Centroid sphere ──
        centroid = Marker()
        centroid.header = Header(frame_id=WORLD_FRAME, stamp=now)
        centroid.ns     = 'fire_centroid'
        centroid.id     = 2
        centroid.type   = Marker.SPHERE
        centroid.action = Marker.ADD
        centroid.pose.position.x = cx
        centroid.pose.position.y = cy
        centroid.pose.position.z = 0.5
        centroid.scale.x = centroid.scale.y = centroid.scale.z = 0.4
        centroid.color   = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)
        centroid.lifetime = Duration(sec=int(UPDATE_RATE) + 5)
        markers.markers.append(centroid)

        # ── Text label ──
        label = Marker()
        label.header = Header(frame_id=WORLD_FRAME, stamp=now)
        label.ns     = 'fire_label'
        label.id     = 3
        label.type   = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = cx
        label.pose.position.y = cy
        label.pose.position.z = 1.2
        label.scale.z = 0.4
        label.color   = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        label.text    = f"Fire Zone\nConf: {confidence:.0%}"
        label.lifetime = Duration(sec=int(UPDATE_RATE) + 5)
        markers.markers.append(label)

        self.marker_pub.publish(markers)

    # ── Navigation goal ──────────────────────────────────────────────────
    def publish_goal(self, x, y):
        goal = PoseStamped()
        goal.header.frame_id = WORLD_FRAME
        goal.header.stamp    = self.get_clock().now().to_msg()
        goal.pose.position.x = x
        goal.pose.position.y = y
        goal.pose.position.z = 0.0
        goal.pose.orientation.w = 1.0
        self.goal_pub.publish(goal)
        self.get_logger().info(f"Goal published → ({x:.2f}, {y:.2f})")


def main(args=None):
    rclpy.init(args=args)
    node = FireMapNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
