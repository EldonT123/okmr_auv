"""
Processes camera images to track motion and build a map
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from sensor_msgs.msg import Imu
from cv_bridge import CvBridge

class SlamNode(Node):
    """
    A SLAM node that processes RGB and Depth images
    """
    
    def __init__(self):
        super().__init__('slam_node')
        
        # Bridge to convert ROS images to OpenCV utilizing the cv_bridge import from above.
        self.bridge = CvBridge()
        
        # Store latest images, (What is recored in between our batch ouputs in the terminal)
        self.latest_rgb = None
        self.latest_depth = None
        
        # Feature detector (ORB - finds interesting points in images)
        self.orb = cv2.ORB_create(
            nfeatures=500,
            scaleFactor=1.2,
            nlevels=8
        )
        
        # Previous frame data (What we compare or latest batch too).
        self.prev_keypoints = None
        self.prev_descriptors = None
        
        # Feature matcher
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        
        # Frame counter (Seen in the output)
        self.frame_count = 0
        
        # Subscribe to Camera 1 RGB
        self.rgb_sub = self.create_subscription(
            Image,
            '/camera1/camera1/image_raw',
            self.rgb_callback,
            10)
        
        # Subscribe to Camera 1 Depth
        self.depth_sub = self.create_subscription(
            Image,
            '/camera1/camera1/image_depth',
            self.depth_callback,
            10)
        
        # ADD IMU subscription:
        self.imu_sub = self.create_subscription(
            Imu,
            '/camera1/camera1/imu',  # Using camera1's IMU
            self.imu_callback,
            10)
        
        # Store latest IMU data
        self.latest_imu = None
        
        #Logs to assist in telling us what is going on in our output terminal.
        self.get_logger().info('SLAM Node Started!')
        self.get_logger().info('Subscribed to Camera 1')
        self.get_logger().info('ORB feature detector initialized')
        self.get_logger().info('Subscribed to IMU')
    
    def rgb_callback(self, msg):
        """Called every time a new RGB image arrives (ie very often)"""
        try:
            # Convert ROS Image to OpenCV format
            self.latest_rgb = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            
            # Process the frame
            self.process_frame()
            
            self.frame_count += 1
            
        except Exception as e:
            self.get_logger().error(f'Error in RGB callback: {e}')
    
    def depth_callback(self, msg):
        """Called every time a new depth image arrives"""
        try:
            # Convert ROS Image to OpenCV format
            # Depth is usually 32-bit float or 16-bit unsigned int
            self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            
        except Exception as e:
            self.get_logger().error(f'Error in depth callback: {e}')
    
    def process_frame(self):
        """
        Main processing function - detect and match features. This is the goal of or slam node as we want to be able to map things and record them as we move.
        """
        if self.latest_rgb is None:
            return
        
        # Convert to grayscale
        gray = cv2.cvtColor(self.latest_rgb, cv2.COLOR_BGR2GRAY)
        
        # Detect features
        keypoints, descriptors = self.orb.detectAndCompute(gray, None)
        
        if descriptors is not None and len(keypoints) > 0:
            
            # If we have a previous frame, match features
            if self.prev_descriptors is not None:
                try:
                    # Find matching features between frames
                    matches = self.matcher.match(self.prev_descriptors, descriptors)
                    
                    # Log every 30 frames (This is done so we don't have a consint feed in our console)
                    if self.frame_count % 30 == 0:
                        self.get_logger().info(
                            f'Frame {self.frame_count}: '
                            f'Detected {len(keypoints)} features, '
                            f'Matched {len(matches)} with previous frame'
                        )
                    
                    # Estimate motion from matches (Currently not workoing as off 2026-01-29)
                    self.estimate_motion(matches, keypoints)
                    
                except Exception as e:
                    if self.frame_count % 30 == 0:
                        self.get_logger().warning(f'Matching failed: {e}')
            
            else:
                # First frame - no previous frame to match
                if self.frame_count % 30 == 0:
                    self.get_logger().info(
                        f'Frame {self.frame_count}: '
                        f'Detected {len(keypoints)} features (first frame)'
                    )
            
            # Store for next frame (What we talked about earlier for comparing batches)
            self.prev_keypoints = keypoints
            self.prev_descriptors = descriptors
    

    # It's a method of the SlamNode class, not inside process_frame (As it stands of 2026-01-29) this will always output the same thing I beieleve as I can't figure out how to properly run the
    # commands to get motion to work properly while testing.
    def estimate_motion(self, matches, keypoints):
        """
        Estimate camera motion from feature matches
        """
        if len(matches) < 8:
            # Need at least 8 matches for reliable motion estimation
            return
        
        # Sort matches by quality (lower distance = better)
        matches = sorted(matches, key=lambda x: x.distance)
        
        # Use top matches
        good_matches = matches[:min(100, len(matches))]
        
        # Extract matched point coordinates
        prev_pts = np.float32([
            self.prev_keypoints[m.queryIdx].pt for m in good_matches
        ]).reshape(-1, 1, 2)
        
        curr_pts = np.float32([
            keypoints[m.trainIdx].pt for m in good_matches
        ]).reshape(-1, 1, 2)
        
        try:
            # Calculate Essential Matrix
            # This relates the two camera positions
            E, mask = cv2.findEssentialMat(
                prev_pts,
                curr_pts,
                focal=500.0,           # Approximate - should come from camera_info
                pp=(320.0, 240.0),     # Principal point - image center
                method=cv2.RANSAC,
                prob=0.999,
                threshold=1.0
            )
            
            # Recover rotation and translation from Essential Matrix
            _, R, t, mask = cv2.recoverPose(E, prev_pts, curr_pts)
            
            # Calculate translation magnitude
            translation = np.linalg.norm(t)
            
            # Log occasionally
            if self.frame_count % 30 == 0:
                self.get_logger().info(
                    f'  Motion: translation={translation:.4f}, '
                    f'good_matches={len(good_matches)}'
                )
            
        except Exception as e:
            if self.frame_count % 30 == 0:
                self.get_logger().warning(f'Motion estimation failed: {e}')

    def imu_callback(self, msg):
        """Called when IMU data arrives"""
        self.latest_imu = msg
        
        # Log occasionally
        if self.frame_count % 100 == 0:
            # Orientation is a quaternion (x, y, z, w)
            q = msg.orientation
            self.get_logger().info(
                f'IMU Orientation: x={q.x:.3f}, y={q.y:.3f}, '
                f'z={q.z:.3f}, w={q.w:.3f}'
            )

def main(args=None):
    rclpy.init(args=args)
    slam_node = SlamNode()
    
    try:
        rclpy.spin(slam_node)
    except KeyboardInterrupt:
        pass
    
    slam_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
