#!/usr/bin/env python3

import time
import math

import rclpy
from rclpy.node import Node

from rcl_interfaces.msg import ParameterType, ParameterDescriptor, FloatingPointRange, ParameterEvent

import numpy as np

from parameter_event_handler.parameter_event_handler import ParameterEventHandler

# Frenet
from frenet_conversion.frenet_converter import FrenetConverter

# Transformations
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_geometry_msgs.tf2_geometry_msgs import _transform_to_affine, _build_affine

# Messages
from visualization_msgs.msg import MarkerArray, Marker
from f110_msgs.msg import WpntArray, Obstacle, ObstacleArray
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point, PoseStamped
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


class TimedRingBuffer:
    def __init__(self, size=100):
        self.size = size
        
        self.ptr = 0
        
        self.time_buffer = np.array([0.0] * size)
        self.transform_buffer = [np.zeros((4, 4))] * size
        
    def _time_to_timestamp(self, time:Time) -> float:
        return time.sec + time.nanosec / 1_000_000_000
        
    def write(self, time:Time, element):
        self.time_buffer[self.ptr] = self._time_to_timestamp(time)
        self.transform_buffer[self.ptr] = element
        self.ptr = (self.ptr + 1) % self.size
        # print(f'adding new value {self.ptr}')
        
    def _lerp_matrix(self, value:float, min:float, max:float, A:np.ndarray, B:np.ndarray) -> np.ndarray:
        alpha = (value - min) / (max - min)
        return (1 - alpha) * A + alpha * B
    
    def find_best_match_simple(self, time:Time):
        timestamp = self._time_to_timestamp(time)
        
        timedeltas = np.abs(self.time_buffer - timestamp)
        best_match = np.argmin(timedeltas)
        
        if abs(timestamp - timedeltas[best_match]) > 0.5:     # max allowed transform age
            print(f'no match found')
            return None
        
        return self.transform_buffer[best_match]
        
        
    def find_best_match(self, time:Time):
        timestamp = self._time_to_timestamp(time)
        
        timedeltas = np.abs(self.time_buffer - timestamp)
        best_matches = np.argsort(timedeltas)
        
        if len(best_matches) < 2:
            return None
        
        index_a, index_b, *_ = best_matches
        
        A, B = self.transform_buffer[index_a], self.transform_buffer[index_b]
        time_a, time_b = self.time_buffer[index_a], self.time_buffer[index_b]
        
        # print(f'dt: {min(abs(timestamp - time_a), abs(timestamp - time_b))}')
        
        if min(abs(timestamp - time_a), abs(timestamp - time_b)) > 0.5:     # max allowed transform age
            print(f'no match found')
            return None
        
        if A is None and B is None:
            return None
        
        if A is not None:
            return A
        
        if B is not None:
            return B
        
        return self._lerp_matrix(timestamp, time_a, time_b, A, B)

class ObstacleDetector(Node):
    PREPROCESS_CONV_SIZE = 3
    MAX_LIDAR_DIST = 9.0
    
    def __init__(self):
        super().__init__('obstacle_detection',
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        
        self.track_bounds: MarkerArray = None
        self.waypoints: np.ndarray = None
        self.scan: LaserScan = None
        self.gb_max_s: float = None
        self.s:float = None
        self.t:float = None
        
        self.clustering_dist = 0.15
        self.min_pointcloud_size = 4.0
        self.boundary_rejection_threshold = 0.3
        self.max_scan_distance = 5.0
        self.min_scan_distance = 0.5
        
        self.t_laser = None
        
        self.odom_transforms = TimedRingBuffer()
        
        self.raw_pub = self.create_publisher(MarkerArray, "/obstacles/raw", 10)
        self.mrks_pub = self.create_publisher(MarkerArray, "/obstacles/points", 10)
        self.obs_bounds_pub = self.create_publisher(MarkerArray, "/obstacles/bounds", 10)
        self.obs_pub = self.create_publisher(ObstacleArray, "/obstacles/detected_obs", 10)
        self.scan_dist_changed_pub = self.create_publisher(Float32, "/obstacles/scan_dist_update", 10)
        
        param_dicts = [{'name' : 'min_pointcloud_size',     # Add rqt parameters
                        'default' : self.min_pointcloud_size,
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=1.0, to_value=10.0, step=1.0)])},
                       {'name' : 'boundary_rejection_threshold',
                        'default' : self.boundary_rejection_threshold,
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.001)])},
                       {'name' : 'max_scan_distance',
                        'default' : self.max_scan_distance,
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.001)])},
                       {'name' : 'min_scan_distance',
                        'default' : self.min_scan_distance,
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=10.0, step=0.001)])},
                       {'name' : 'clustering_dist',
                        'default' : self.clustering_dist,
                        'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=2.0, step=0.001)])}
                       ]
        params = self._delcare_dyn_parameters(param_dicts)
        self.set_parameters(params)
        
        self.param_handler = ParameterEventHandler(self)
        self.callback_handle = self.param_handler.add_parameter_event_callback(
            callback=self._param_cb, 
        )
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.create_subscription(MarkerArray, '/trackbounds/markers', self._bounds_cb, 10)
        self.create_subscription(WpntArray, '/global_waypoints', self._gb_cb, 10)
        self.create_subscription(PoseStamped,'/car_state/pose',  self._car_state_cb, 10)
        self.create_subscription(Odometry, '/car_state/frenet/odom', self._frenet_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        
        # Wait for critical Messages and services
        self._logger.info("[Obstacle Detection] Waiting for messages...")
        
        while rclpy.ok() and (self.waypoints is None or self.track_bounds is None):
            rclpy.spin_once(self)
        
        #Frenet Converter
        self.converter = self.initialize_converter()
        
        self.track_s, self.track_d = self.converter.get_frenet(self.track_bounds[:, 0], self.track_bounds[:, 1])

        inner_boundary_condition = self.track_d < 0
        
        self.track = np.stack((self.track_s, self.track_d), axis=1)
        self.inner_track, self.outer_track = self.track[inner_boundary_condition],  self.track[~inner_boundary_condition]
        
        self._logger.info("[Obstacle Detection] Ready!")
        
        self.rate = 20 # Hz
        self.create_timer(1/self.rate, self.loop)
        
    
    def _param_cb(self, parameter_event:ParameterEvent):
        if parameter_event.node != "/obstacle_detection":
            return
        
        self.min_pointcloud_size = self.get_parameter('min_pointcloud_size').value
        self.boundary_rejection_threshold = self.get_parameter('boundary_rejection_threshold').value
        self.clustering_dist = self.get_parameter('clustering_dist').value
        self.max_scan_distance = self.get_parameter('max_scan_distance').value
        self.min_scan_distance = self.get_parameter('min_scan_distance').value
        
        value = Float32()
        value.data = self.max_scan_distance
        self.scan_dist_changed_pub.publish(value)
                
    def _delcare_dyn_parameters(self, param_dicts:list):
        params = []
        for param_dict in param_dicts:
            param = self.declare_parameter(param_dict['name'], param_dict['default'], param_dict['descriptor'])
            params.append(param)
        return params
    
    def _bounds_cb(self, data:MarkerArray):
        """
        Callback function for the track bounds topic. Saves the track bounds in a numpy array

        Args:
            data (MarkerArray): the track bounds received from the topic as a MarkerArray
        """
        
        self.track_bounds = np.array([[marker.pose.position.x, marker.pose.position.y] for marker in data.markers])
        
    
    def _frenet_cb(self, data:Odometry):
        self.s, self.t = data.pose.pose.position.x, data.pose.pose.position.y
    
    
    def _pose_to_transform(self, pose_stamped:PoseStamped) -> np.ndarray:
        pose = pose_stamped.pose
        return _build_affine(
            translation = [
                pose.position.x,
                pose.position.y,
                pose.position.z
            ],
            rotation = [
                pose.orientation.w,
                pose.orientation.x,
                pose.orientation.y,
                pose.orientation.z
            ]
        )
    
    
    def _car_state_cb(self, data:PoseStamped):
        transform = self._pose_to_transform(data)
        
        self.odom_transforms.write(data.header.stamp, transform)    
    
    
    def _scan_cb(self, data: LaserScan) -> None:
        """
        Callback function for the laser scan topic.

        Args:
            data : LaserScan
                The laser scan data received from the topic.
        """
        self.scan = data
    
    
    def _gb_cb(self, data: WpntArray) -> None:
        """
        Callback function for the global waypoints topic.

        Args:
            data : WpntArray
                The global waypoints data received from the topic.
        """

        self.waypoints = np.array([[wpnt.x_m, wpnt.y_m, wpnt.psi_rad] for wpnt in data.wpnts])
        if self.gb_max_s is None:
            self.gb_max_s = data.wpnts[-1].s_m
      
            
    def initialize_converter(self) -> FrenetConverter:
        """
        Initialize the FrenetConverter object
        """
        # wait for the global waypoints
        while rclpy.ok() and self.waypoints is None:
            rclpy.spin_once(self)

        # Initialize the FrenetConverter object
        converter = FrenetConverter(self.waypoints[:, 0], self.waypoints[:, 1], self.waypoints[:, 2])
        self._logger.info("[Obstacle Detection] initialized FrenetConverter object")
        return converter
    
    
    def laser_to_map(self, x: np.ndarray, y: np.ndarray, time_of_scan:Time) -> np.ndarray:
        """
        Converts a point from the laser frame of reference to the map frame of reference

        Args:
            point: a np.array in map frame with shape (2,)

        Returns:
            np.ndarray: a np.array in base_link frame with shape (2,)
        """        
        
        if self.tf_buffer.can_transform('map', 'laser', time_of_scan):
            T = _transform_to_affine(
                self.tf_buffer.lookup_transform('map', 'laser', time_of_scan)
            )
        else:
            T_car = self.odom_transforms.find_best_match(time_of_scan)
            
            if T_car is None:           # no transform found aborting
                return None, None
            
            T_laser = _transform_to_affine(
                self.tf_buffer.lookup_transform('base_link', 'laser', time_of_scan)
            )
            
            T = T_car @ T_laser

        pts_h = np.stack([x, y, np.zeros_like(x), np.ones_like(x)], axis=1)

        transformed = (T @ pts_h.T).T

        return transformed[:, 0], transformed[:, 1]
    
    
    def get_pointcloud_from_scan(self) -> tuple[np.ndarray, np.ndarray]:
        """

        Args:
            ranges: The raw LiDAR scan array.

        Returns:
            A preprocessed LiDAR scan array.

        """
        
        time_of_scan = self.scan.header.stamp
        
        # self.get_logger().error(f'range: {len(scan.ranges)} {scan.angle_min} {scan.angle_max}')
        
        angles = np.linspace(self.scan.angle_min, self.scan.angle_max, len(self.scan.ranges))
        
        x = np.cos(angles) * self.scan.ranges
        y = np.sin(angles) * self.scan.ranges
        
        return self.laser_to_map(x, y, time_of_scan)
    
    
    def _xy_to_markers(self, points:list[np.ndarray], mrks: MarkerArray, r=0.0, g=0.0, b=0.0):
        """
        Converts a xy point to a Marker

        Args:
            x (float): x coordinate of the point
            y (float): y coordinate of the point
            mrks (MarkerArray): The MarkerArray to append the new marker to

        Returns:
            Marker: The created marker
        """
        
        mrk = Marker()
        mrk.header.frame_id = "map"
        mrk.header.stamp = self.get_clock().now().to_msg()
        mrk.type = Marker.SPHERE_LIST
        mrk.scale.x = 0.1
        mrk.scale.y = 0.1
        mrk.scale.z = 0.1
        mrk.color.a = 1.0
        mrk.color.r = r
        mrk.color.g = g
        mrk.color.b = b
        
        mrk.id = len(mrks.markers)

        mrk.points = [Point(x=p[0], y=p[1], z=0.0) for p in points]

        return mrk

    # Main loop that runs until ros shutdown
    def loop(self):
        t_inital = time.time()
        while rclpy.ok() and self.scan is None:     # wait for scans to be awailable
            rclpy.spin_once(self)
            
        ranges = np.array(self.scan.ranges)
        
        scans_x, scans_y = self.get_pointcloud_from_scan()
                
        if scans_x is None or scans_y is None:     # TODO: No new transform available?
            self.get_logger().error('failed to generate a pointcloud from scan')
            return
        
        t_pointcloud = time.time()
                
        scans_s, scans_d = self.converter.get_frenet(scans_x, scans_y)

        t_frenet = time.time()

        # Boundary rejection

        # Stack scans as (N, 4): [x, y, s, d]
        scans = np.stack((scans_x, scans_y, scans_s, scans_d), axis=1)
        
        clipping_condition = (ranges < self.max_scan_distance) & (ranges > self.min_scan_distance)
                
        clipped_scans = scans[clipping_condition]             
        
        # self.get_logger().info(f'rejecting {len(clipped_scans)} of {len(scans)}')
        
        raw_markers = MarkerArray()
        raw_markers.markers.append(self._xy_to_markers([candidate[:2] for candidate in clipped_scans], raw_markers, r=1.0))
        self.raw_pub.publish(raw_markers)

        # Split into inner / outer
        is_inner = clipped_scans[:, 3] < 0
        inner_scans = clipped_scans[is_inner]
        outer_scans = clipped_scans[~is_inner]


        def boundary_rejection(scans_subset, track):
            """Return scans that are NOT rejected by boundary condition."""
            track_s = track[:, 0]
            track_d = track[:, 1]

            scans_s = scans_subset[:, 2]
            scans_d = scans_subset[:, 3]

            diff = np.abs(track_s[None, :] - scans_s[:, None]) % self.gb_max_s             # Pairwise distance in s (with wrap-around)

            idx = np.argmin(diff, axis=1)            # Find closest boundary point
            closest_d = track_d[idx]

            keep_mask = (np.abs(closest_d) > np.abs(scans_d) + self.boundary_rejection_threshold)    # reject scans outside the track (bigger d than track)

            return scans_subset[keep_mask]

        inner_candidates = boundary_rejection(inner_scans, self.inner_track)
        outer_candidates = boundary_rejection(outer_scans, self.outer_track)

        # Combine results
        candidates = np.concatenate([inner_candidates, outer_candidates])
        
        candidate_markers = MarkerArray()
        candidate_markers.markers.append(self._xy_to_markers([candidate[:2] for candidate in candidates], candidate_markers, g=1.0))
        self.mrks_pub.publish(candidate_markers)
        
        if not len(candidates):
            return        
        
        t_boundary = time.time()
        
        # Clustering
        
        pointclouds = []
        current_pointcloud = [candidates[0]]
        
        for candidate in candidates[1:]: 
            if math.dist(current_pointcloud[-1][:2], candidate[:2]) > self.clustering_dist:
                if len(current_pointcloud) < self.min_pointcloud_size:
                    continue        # point cloud is too small                
                
                pointclouds.append(np.array(current_pointcloud))
                current_pointcloud = [candidate]
            else:
                current_pointcloud.append(candidate)
                
        if len(current_pointcloud) > self.min_pointcloud_size:
            pointclouds.append(np.array(current_pointcloud))
                
        # self.get_logger().info(f'Clustered into {len(pointclouds)}')
        
        t_clustering = time.time()
        
        obs_array = ObstacleArray()
        
        bounds_markers = MarkerArray()
        
        for cloud in pointclouds:
            obstacle = Obstacle()
            center_x, center_y = np.mean(cloud, axis=0)[:2]
            center_s, center_d = self.converter.get_frenet((center_x, ), (center_y,))
            
            obstacle.s_center, obstacle.d_center = center_s[0], center_d[0]
            
            cloud_s = cloud[:, 2]
            cloud_d = cloud[:, 3]
            
            obstacle.s_start, obstacle.s_end = cloud_s[0], cloud_s[-1]
            min_d = np.min(cloud_d)
            max_d = np.max(cloud_d)
            
            # visualization
            
            min_d_point = cloud[np.argmin(cloud_d), :2]
            max_d_point = cloud[np.argmax(cloud_d), :2]
            
            bounds_markers.markers.append(self._xy_to_markers((min_d_point, max_d_point, cloud[0, :], cloud[-1, :], (center_x, center_y,)), bounds_markers, b=1.0))

            if min_d < 0:
                obstacle.d_right = min_d
                obstacle.d_left = max_d
            else:
                obstacle.d_right = max_d
                obstacle.d_left = min_d
                
            obs_array.obstacles.append(obstacle)
        
        self.obs_pub.publish(obs_array)
        
        self.obs_bounds_pub.publish(bounds_markers)
        
        t_detection = time.time()        
        
        self.get_logger().info(f'total: {time.time() - t_inital:.4f}s, pointcloud: {t_pointcloud - t_inital:.4f}, frenet: {t_frenet - t_pointcloud:.4f}, boundary: {t_boundary - t_frenet:.4f}, clustering: {t_clustering - t_boundary:.4f}, detection: {t_detection - t_clustering:.4f}')
        
def main():
    rclpy.init()
    node = ObstacleDetector()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()