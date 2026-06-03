#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from rcl_interfaces.msg import ParameterType, ParameterDescriptor, FloatingPointRange, ParameterEvent

import numpy as np
from scipy.optimize import linear_sum_assignment

from frenet_conversion.frenet_converter import FrenetConverter
from parameter_event_handler.parameter_event_handler import ParameterEventHandler


# Messages
from visualization_msgs.msg import MarkerArray, Marker
from f110_msgs.msg import WpntArray, Obstacle, ObstacleArray
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32

class ObstacleTracker(Node):    
    class ObstacleTrack:
        
        def __init__(self, node:'ObstacleTracker', obs:Obstacle):
            self.node = node
            
            self._update_from_obst(obs)
            
            self.ttl = self.node.obs_ttl
            
        def _update_from_obst(self, obs:Obstacle):
            self.center_x, self.center_y = self.node.converter.get_cartesian(obs.s_center, obs.d_center)
            self.min_s = obs.s_start
            self.max_s = obs.s_end
            self.min_d = obs.d_right
            self.max_d = obs.d_left
            
        def _filter(self, a:float, b:float) -> float:
            return a * (1 - self.node.filter) + b * self.node.filter
        
        @property
        def is_dead(self) -> bool:
            return self.ttl <= 0
        
        @property
        def center(self) -> tuple[float, float]:
            return self.center_x, self.center_y
        
        def update(self, obs:Obstacle | None) -> None:
            if obs is None:
                self.ttl -= 1
                return
            
            self.ttl = self.node.obs_ttl
                
            new_center_x, new_center_y = self.node.converter.get_cartesian(obs.s_center, obs.d_center)
            
            if math.dist((new_center_x, new_center_y), self.center) > self.node.max_deviation:
                self._update_from_obst(obs)
            
            self.center_x = self._filter(self.center_x, new_center_x)
            self.center_y = self._filter(self.center_y, new_center_y)
            
            self.min_s = self._filter(self.min_s, obs.s_start)
            self.max_s = self._filter(self.max_s, obs.s_end)
            self.min_d = self._filter(self.min_d, obs.d_right)
            self.max_d = self._filter(self.max_d, obs.d_left)
            
        def to_obstacle(self) -> Obstacle:
            obs = Obstacle()
            
            (obs.s_center,), (obs.d_center,) = self.node.converter.get_frenet((self.center_x,), (self.center_y,))
            
            obs.s_start = self.min_s
            obs.s_end = self.max_s
            obs.d_right = self.min_d
            obs.d_left = self.max_d

            return obs
            
    def __init__(self):
        super().__init__('obstacle_tracker',
                         allow_undeclared_parameters=True,
                         automatically_declare_parameters_from_overrides=True)
        
        self.odom:Odometry = None
        self.new_obstacles:list[Obstacle] = []
        self.obstacles:list[ObstacleTracker.ObstacleTrack] = []
        self.max_scan_distance = 3.0
        
        self.filter = 0.2
        self.obs_ttl = 20
        self.max_deviation = 0.05
        
        self.gb_max_s: float = None
        
        self.new_data = False
        
        self.obs_pub = self.create_publisher(ObstacleArray, "/obstacles/obs", 10)
        self.mrks_pub = self.create_publisher(MarkerArray, "/obstacles/smooth", 10)
        
        param_dicts = [
            {
                'name' : 'filter',
                'default' : self.filter,
                'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=1.0, step=0.001)])
            },
            {
                'name' : 'obs_ttl',
                'default' : float(self.obs_ttl),
                'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=100.0, step=1.0)])
            },
            {
                'name' : 'max_deviation',
                'default' : self.max_deviation,
                'descriptor' : ParameterDescriptor(type=ParameterType.PARAMETER_DOUBLE, floating_point_range=[FloatingPointRange(from_value=0.0, to_value=2.0, step=0.001)])
            }
        ]
        params = self._delcare_dyn_parameters(param_dicts)
        self.set_parameters(params)
        
        self.param_handler = ParameterEventHandler(self)
        self.callback_handle = self.param_handler.add_parameter_event_callback(
            callback=self._param_cb, 
        )
        
        
        self.create_subscription(ObstacleArray, '/obstacles/detected_obs', self._detected_cb, 10)
        self.create_subscription(WpntArray, '/global_waypoints', self._gb_cb, 10)
        self.create_subscription(Odometry, '/car_state/frenet/odom', self._odom_cb, 10)
        self.create_subscription(Float32, '/obstacles/scan_dist_update', self._scan_dist_update_cb, 10)
        
        # Wait for critical Messages and services
        self._logger.info("[Obstacle Tracker] Waiting for messages...")
        
        while rclpy.ok() and (self.odom is None or self.gb_max_s is None or self.waypoints is None):
            rclpy.spin_once(self)
        
        #Frenet Converter
        self.converter = self.initialize_converter()
        
        self._logger.info("[Obstacle Tracker] Ready!")
        
        self.rate = 20 # Hz
        self.create_timer(1/self.rate, self.loop)
    
    
    def _odom_cb(self, data: Odometry):
        # self.get_logger().error('odom callback')
        self.odom = data
        
        
    def _detected_cb(self, data:ObstacleArray):
        self.new_obstacles = data.obstacles
        
    
    def _param_cb(self, parameter_event:ParameterEvent):
        if parameter_event.node != "/obstacle_tracker":
            return
        
        self.get_logger().error('updating parameter')
        
        self.obs_ttl = int(self.get_parameter('obs_ttl').value)
        self.filter = self.get_parameter('filter').value
        self.max_deviation = self.get_parameter('max_deviation').value
                    
    def _scan_dist_update_cb(self, data:Float32):
        self.get_logger().error(f'updated scan distance to {data.data}')
        self.max_scan_distance = data.data
        
        
    def _delcare_dyn_parameters(self, param_dicts:list):
        params = []
        for param_dict in param_dicts:
            param = self.declare_parameter(param_dict['name'], param_dict['default'], param_dict['descriptor'])
            params.append(param)
        return params
    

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

        new_centers = np.array([
            self.converter.get_cartesian(obs.s_center, obs.d_center) 
            for obs in self.new_obstacles
        ]).reshape(-1, 2)
                
        old_centers = np.array([
            obs.center for obs in self.obstacles
        ]).reshape(-1, 2)
                
        cost_matrix = np.linalg.norm(
            new_centers[:, np.newaxis, :] - old_centers[np.newaxis, :, :], 
            axis=-1
        )
        
        MAX_DISTANCE = 3
        
        cost_matrix[cost_matrix > MAX_DISTANCE] = 1e20
        
        rows, cols = linear_sum_assignment(cost_matrix)
        
        self.get_logger().info(f'{rows}, {cols}, {len(old_centers)}, {len(new_centers)}')
                
        matched_tracks = set()
        matched_detections = set()
        
        for detection, track in zip(rows, cols):
            if cost_matrix[detection, track] > 1:
                continue
                        
            self.obstacles[track].update(self.new_obstacles[detection])
            
            matched_tracks.add(track)
            matched_detections.add(detection)

        unmatched_tracks = (
            set(range(len(old_centers)))
            - matched_tracks
        )

        unmatched_detections = (
            set(range(len(new_centers)))
            - matched_detections
        )
        
        for unmatched_detection in unmatched_detections:
            obstacle = self.new_obstacles[unmatched_detection]
            self.get_logger().info(f'adding track')
            self.obstacles.append(ObstacleTracker.ObstacleTrack(self, obstacle))
        
        obstacles_to_remove:list[ObstacleTracker.ObstacleTrack] = []
        
        for unmatched_track in unmatched_tracks:
            obs = self.obstacles[unmatched_track]
            obs.update(None)
            
            if obs.is_dead:
                self.get_logger().info(f'deleting track {unmatched_track}')
                obstacles_to_remove.append(obs)
                
        for obs in obstacles_to_remove:
            self.obstacles.remove(obs)
                    
        candidate_markers = MarkerArray()
        candidate_markers.markers.append(self._xy_to_markers([obs.center for obs in self.obstacles], candidate_markers, r=1.0, b=1.0))
        self.mrks_pub.publish(candidate_markers)
                
        self.new_obstacles = []
        
        smoothed_obstacles = ObstacleArray()
        smoothed_obstacles.obstacles = [obs.to_obstacle() for obs in self.obstacles]
        self.obs_pub.publish(smoothed_obstacles)
            
def main():
    rclpy.init()
    node = ObstacleTracker()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()