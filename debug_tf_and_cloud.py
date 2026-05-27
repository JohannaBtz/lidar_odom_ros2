#!/usr/bin/env python3
"""
Debug script to check TF and PointCloud2 message timing and synchronization.
Run this in another terminal while the odometry node is running.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformListener, Buffer
from geometry_msgs.msg import TransformStamped


class DebugNode(Node):
    def __init__(self):
        super().__init__('debug_tf_cloud_node')
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Subscriber to the republished cloud
        self.cloud_sub = self.create_subscription(
            PointCloud2,
            '/cloud',
            self.cloud_callback,
            10
        )
        
        self.last_cloud_time = None
        self.last_cloud_header = None
        self.last_tf_time = None
        self.frame_count = 0
        
        # Timer to periodically check TF
        self.create_timer(0.5, self.check_tf)
        
    def cloud_callback(self, msg: PointCloud2):
        self.frame_count += 1

        # Convert header stamp to float seconds for timing and to rclpy Time for TF
        hdr = msg.header.stamp
        header_secs = float(hdr.sec) + float(hdr.nanosec) * 1e-9

        if self.last_cloud_header is not None:
            last_secs = float(self.last_cloud_header.sec) + float(self.last_cloud_header.nanosec) * 1e-9
            dt = header_secs - last_secs
            print(f"\n[Frame {self.frame_count}] Cloud received")
            print(f"  Timestamp (header): {hdr.sec}.{hdr.nanosec}")
            print(f"  Frame ID: {msg.header.frame_id}")
            print(f"  Points: {msg.width * msg.height}")
            print(f"  Time between clouds: {dt:.3f}s")

            # Build an rclpy Time at the message header stamp (use nanoseconds total)
            try:
                stamp_ns = int(hdr.sec) * 10**9 + int(hdr.nanosec)
                t = rclpy.time.Time(nanoseconds=stamp_ns)

                # First check if a transform is available at that time
                if self.tf_buffer.can_transform('odom', msg.header.frame_id, t, timeout=rclpy.duration.Duration(seconds=0.1)):
                    transform = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, t)
                    print(f"  ✓ Transform available from {msg.header.frame_id} to odom")
                    self.last_tf_time = header_secs
                else:
                    print(f"  ✗ Transform not available at message time {hdr.sec}.{hdr.nanosec}")
            except Exception as e:
                print(f"  ✗ Transform lookup FAILED: {str(e)}")

        # store last header for next dt calculation
        self.last_cloud_header = msg.header.stamp
    
    def check_tf(self):
        """Periodically check if transform is available"""
        try:
            # Use the node clock's current Time directly
            now = self.get_clock().now()
            if self.tf_buffer.can_transform('odom', 'os_lidar', now, timeout=rclpy.duration.Duration(seconds=0.05)):
                transform = self.tf_buffer.lookup_transform('odom', 'os_lidar', now)
                print(f"[TF Check] Transform odom -> os_lidar: available", end="\r")
            else:
                raise RuntimeError('transform not available at current time\n')
            print(f"[TF Check] Transform odom -> os_lidar: available", end="\r")
        except Exception as e:
            print(f"[TF Check] Transform odom -> os_lidar: FAILED - {str(e)}", end="\r")

def main(args=None):
    rclpy.init(args=args)
    node = DebugNode()
    print("Debugging TF and PointCloud synchronization...")
    print("Press Ctrl+C to exit.\n")
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
