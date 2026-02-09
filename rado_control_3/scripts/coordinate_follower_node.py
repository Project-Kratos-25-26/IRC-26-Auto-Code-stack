#!/usr/bin/env python3
"""
Mission Manager with Nav2 Integration
Converts GPS waypoints to map coordinates and sends goals to Nav2
Falls back to cone following for final approach
"""
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration
from std_msgs.msg import String, Float64 , Int32
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import NavSatFix
from nav2_msgs.action import NavigateToPose, FollowWaypoints
from tf2_ros import Buffer, TransformListener, LookupException, ConnectivityException, ExtrapolationException
import os
import time
import math
from pathlib import Path
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from cone_msgs.action import FollowCone
class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')

        # Parameters
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        # State machine
        self.internal_state = 'WAITING_FOR_AUTONOMOUS'
        
        # Goal queue: {0: goal_dict, 1: goal_dict, ...} - supports up to 10 waypoints (indices 0-9)
        self.goal_queue = {}
        self.current_goal_index = 0
        self.current_goal = None
        
        
        # Navigation State (robot position in map frame)
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_heading = 0.0
        
        # --- TUNING PARAMETERS ---
        self.cone_switch_distance = 3  # Meters - when to switch from Nav2 to cone following
        self.nav2_goal_tolerance = 2.0   # Nav2 goal tolerance
        self.nav2_timeout = 300.0        # Nav2 navigation timeout (seconds)
        # -------------------------

        # Path Setup - use rado_control_3 directly (Orin structure)
        home = str(Path.home())
        self.mission_file_path = os.path.join(
            home, 'ros2_ws/src/rado_control_3/config/mission_plan.txt'
        )

        # TF2 Setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publishers
        # Cone following action client
        self.cone_action_client = ActionClient(self, FollowCone, 'cone_follow')
        # Publisher to notify GUI of mission progress
        self.mission_status_pub = self.create_publisher(
            String, '/mission/status', 10
        )
        # Publisher for navigation mode (for velocity mux in state_manager)
        self.nav_mode_pub = self.create_publisher(
            String, '/navigation/mode', 10
        )

        self.change_mode = self.create_publisher(
            String, '/sys/command', 10
        )

        self.drop_box_pub = self.create_publisher(
            Int32, '/dropmotor', 10
        )



        # Subscribers
        self.create_subscription(
            String, '/system/state', self.state_callback, 10
        )
        self.create_subscription(
            String, '/sys/command', self.gcs_command_callback, 10
        )
        self.create_subscription(
            String, '/auto/cone_follow/status', self.cone_status_callback, 10
        )
        # Subscribe to GUI goal selection
        self.create_subscription(
            String, '/mission/set_goal', self.set_goal_callback, 10
        )

        # Nav2 Action Clients
        self.nav2_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.waypoint_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        
        # Goal handles for each action type
        self.nav2_goal_handle = None      # For NavigateToPose (single goal)
        self.waypoint_goal_handle = None  # For FollowWaypoints (multi-waypoint)
        
        # Track which navigation mode is active: 'SINGLE', 'WAYPOINTS', or None
        self.active_nav_mode = None

        # Timer
        self.timer = self.create_timer(0.2, self.control_loop)
        
        # Load mission and wait for Nav2

        self.internal_state = 'WAITING_FOR_PROCEED'
        
        self.get_logger().info('Mission Manager (Nav2 Integrated) Initialized.')
        self.get_logger().info(f'Loaded(self.current_goal) mission goal.')
        
        self.current_batch_indices = []

        # Wait for Nav2 action server
        self.create_timer(1.0, self.check_nav2_ready)

    def check_nav2_ready(self):
        """Check if Nav2 action servers are available"""
        nav_ready = self.nav2_client.server_is_ready()
        wp_ready = self.waypoint_client.server_is_ready()
        if not nav_ready or not wp_ready:
            self.get_logger().info(
                f'Waiting for Nav2 action servers... (navigate_to_pose: {nav_ready}, follow_waypoints: {wp_ready})',
                throttle_duration_sec=5
            )
        else:
            self.get_logger().info('Nav2 action servers are ready!')

    def gcs_command_callback(self, msg):
        """Handle commands from ground control station"""
        command = msg.data.upper().strip()
        
        if command == 'PROCEED':
            if self.internal_state == 'WAITING_FOR_PROCEED':
                # Start processing the mission
                if self.current_goal:
                    self.internal_state = 'NAV2'
                    # Check if we have queue mode or legacy single goal mode
                    if self.goal_queue:
                        self.get_logger().info("\\n" + "="*50)
                        self.get_logger().info("[PROCEED] Starting queue navigation mode")
                        self.get_logger().info(f"[PROCEED] Queue has {len(self.goal_queue)} goal(s)")
                        self.get_logger().info("="*50)
                        self.execute_next_batch()
                    else:
                        # Legacy single goal mode (GOAL|type|color|x|y)
                        self.get_logger().info("\\n" + "="*50)
                        self.get_logger().info("[PROCEED] Starting single goal navigation mode")
                        self.get_logger().info(f"[PROCEED] Goal: {self.current_goal['type']} {self.current_goal['color']} at ({self.current_goal['x']:.2f}, {self.current_goal['y']:.2f})")
                        self.get_logger().info("="*50)
                        self.send_single_nav2_goal()
                else:
                    self.get_logger().warn("[PROCEED] No goal set - please set a goal first!")
        elif command == 'MANUAL':
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.cancel_nav2_goal()
            # Set navigation mode to IDLE
            mode_msg = String()
            mode_msg.data = 'IDLE'
            self.nav_mode_pub.publish(mode_msg)
            # Clear the queue on manual stop
            self.goal_queue = {}
            self.current_goal = None
            self.current_goal_index = 0
            
            self.get_logger().info("Mission stopped. Queue cleared.")
        elif command == 'CANCEL':
            self.cancel_nav2_goal()
            # Set navigation mode to IDLE
            mode_msg = String()
            mode_msg.data = 'IDLE'
            self.nav_mode_pub.publish(mode_msg)
            self.internal_state = 'WAITING_FOR_PROCEED'

    def set_goal_callback(self, msg):
        """Handle goal messages from GUI or command line"""
        self.get_logger().info(f"[DEBUG] Received goal message: '{msg.data}'")
        
        try:
            parts = msg.data.split('|')
            self.get_logger().info(f"[DEBUG] Parsed parts: {parts}, count: {len(parts)}")

            # New QUEUE format: QUEUE|INDEX|type|color|x|y (supports indices 0-9 for up to 10 waypoints)
            if len(parts) == 6 and parts[0].upper() == 'QUEUE':
                index = int(parts[1])
                if index not in range(10):  # Support indices 0-9
                    self.get_logger().warn(f"Invalid queue index: {index}. Must be 0-9.")
                    return
                
                # Auto-clear queue on new mission start (Index 0)
                if index == 0:
                    self.get_logger().info("Received Goal 0 -> Clearing previous queue for new mission.")
                    self.goal_queue.clear()
                    self.current_goal = None
                    self.current_goal_index = 0
                    if hasattr(self, 'current_batch_indices'):
                        self.current_batch_indices = []
                    self.internal_state = 'WAITING_FOR_PROCEED'
                
                goal = {
                    'type': parts[2].lower().strip(),
                    'color': parts[3].lower().strip(),
                    'x': float(parts[4]),
                    'y': float(parts[5])
                }
                self.goal_queue[index] = goal
                self.get_logger().info(
                    f"Queue[{index}] set: {goal['type']} {goal['color']} at "
                    f"({goal['x']:.2f}, {goal['y']:.2f})"
                )
                
                # Set current goal to first queued index, ready to proceed
                # Only reset pointer if we are in a waiting state (not incorrectly resetting mid-mission)
                if self.goal_queue and self.internal_state in ['WAITING_FOR_PROCEED', 'WAITING_FOR_AUTONOMOUS']:
                    first_idx = min(self.goal_queue.keys())
                    self.current_goal_index = first_idx
                    self.current_goal = self.goal_queue[first_idx]
                    # Don't force WAITING_FOR_PROCEED if we are somehow AUOTONOMOUS (though we check that above)
                    self.internal_state = 'WAITING_FOR_PROCEED'
                    queued_indices = sorted(self.goal_queue.keys())
                    self.get_logger().info(f"Queue has {len(queued_indices)} waypoint(s): {queued_indices}. Ready to proceed.")
        
            # Legacy GOAL format: GOAL|type|color|x|y
            elif len(parts) == 5 and parts[0].upper() == 'GOAL':
                self.current_goal = {
                    'type': parts[1].lower().strip(),
                    'color': parts[2].lower().strip(),
                    'x': float(parts[3]),
                    'y': float(parts[4])
                }
                self.goal_queue = {}  # Clear queue for legacy mode
                self.current_goal_index = -1  # Indicate legacy mode

                self.get_logger().info(
                    f"✅ GOAL SET: {self.current_goal['type']} "
                    f"{self.current_goal['color']} at "
                    f"({self.current_goal['x']:.2f}, {self.current_goal['y']:.2f})"
                )
                self.get_logger().info(f"[DEBUG] current_goal is now: {self.current_goal}")
                self.get_logger().info(f"[DEBUG] internal_state was: {self.internal_state}")
                
                # If we're waiting for autonomous and now have a goal, start navigating
                if self.internal_state == 'WAITING_FOR_AUTONOMOUS':
                    self.internal_state = 'NAV2'
                    self.get_logger().info("\n" + "="*50)
                    self.get_logger().info("[NAV2] Single goal received while AUTONOMOUS - starting navigation!")
                    self.get_logger().info(f"[NAV2] Goal: {self.current_goal['type']} {self.current_goal['color']} at ({self.current_goal['x']:.2f}, {self.current_goal['y']:.2f})")
                    self.get_logger().info("="*50)
                    self.send_single_nav2_goal()
                else:
                    self.internal_state = 'WAITING_FOR_PROCEED'
                    self.get_logger().info(f"[DEBUG] Changed internal_state to: {self.internal_state}")
            else:
                self.get_logger().warn(f"Invalid goal format: {msg.data}. Expected GOAL|type|color|x|y or QUEUE|index|type|color|x|y")
        except Exception as e:
            self.get_logger().error(f"Failed to parse goal: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())


    def state_callback(self, msg):
        """Handle rover state changes"""
        state = msg.data.upper().strip()
        
        if state == 'AUTONOMOUS':
            # Only start navigation if we're not already navigating
            if self.internal_state in ['NAV2', 'CONE']:
                # Already navigating, ignore repeated AUTONOMOUS messages
                return
            
            if self.current_goal:
                # Goal is set, start navigating
                self.internal_state = 'NAV2'
                if self.goal_queue:
                    self.get_logger().info("\\n" + "="*50)
                    self.get_logger().info(f"[AUTONOMOUS] Starting queue mission at index {self.current_goal_index}")
                    self.get_logger().info(f"[AUTONOMOUS] Queue has {len(self.goal_queue)} goal(s)")
                    self.get_logger().info("="*50)
                    self.execute_next_batch()
                else:
                    # Legacy single goal mode
                    self.get_logger().info("\\n" + "="*50)
                    self.get_logger().info("[AUTONOMOUS] Starting single goal navigation")
                    self.get_logger().info(f"[AUTONOMOUS] Goal: {self.current_goal['type']} {self.current_goal['color']} at ({self.current_goal['x']:.2f}, {self.current_goal['y']:.2f})")
                    self.get_logger().info("="*50)
                    self.send_single_nav2_goal()
            else:
                # No goal yet, wait for goal to be set
                if self.internal_state != 'WAITING_FOR_AUTONOMOUS':
                    self.internal_state = 'WAITING_FOR_AUTONOMOUS'
                    self.get_logger().info("AUTONOMOUS received - waiting for goal to be set...")
        elif state == 'MANUAL':
            if self.internal_state in ['NAV2', 'CONE']:
                self.internal_state = 'WAITING_FOR_PROCEED'
                self.cancel_nav2_goal()

    def gps_callback(self, msg):
        """Update current position from TF (map -> base_link)"""
        # GPS callback kept for compatibility, but we now get position from TF
        pass
    
    def update_robot_position(self):
        """Get current robot position from TF (map -> base_link)"""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1)
            )
            self.current_x = transform.transform.translation.x
            self.current_y = transform.transform.translation.y
            return True
        except (LookupException, ConnectivityException, ExtrapolationException) as e:
            self.get_logger().warn(
                f'Failed to get robot position from TF: {e}',
                throttle_duration_sec=2
            )
            return False

    def cone_status_callback(self, msg):
        """Handle cone following status updates"""
        if self.internal_state == 'CONE' and msg.data == 'SUCCESS':
            self.handle_arrival()

    def send_nav2_goal(self):
        """Send navigation goal to Nav2 - uses FollowWaypoints for queue mode, NavigateToPose for single goal"""
        
        # Queue mode: use FollowWaypoints with all waypoints
        if self.goal_queue:
            if not self.waypoint_client.server_is_ready():
                self.get_logger().error('FollowWaypoints action server not available!')
                self.internal_state = 'WAITING_FOR_PROCEED'
                return
            
            # Build list of poses from queue
            poses = []
            queued_indices = sorted(self.goal_queue.keys())
            for idx in queued_indices:
                goal = self.goal_queue[idx]
                pose = PoseStamped()
                pose.header.frame_id = self.map_frame
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x = goal['x']
                pose.pose.position.y = goal['y']
                pose.pose.position.z = 0.0
                pose.pose.orientation.w = 1.0
                poses.append(pose)
                self.get_logger().info(f'Waypoint {idx}: ({goal["x"]:.2f}, {goal["y"]:.2f})')
            
            # Create FollowWaypoints goal
            goal_msg = FollowWaypoints.Goal()
            goal_msg.poses = poses
            
            self.get_logger().info(f'Sending FollowWaypoints with {len(poses)} waypoints')
            
            # Set navigation mode to NAV2 for velocity mux
            mode_msg = String()
            mode_msg.data = 'NAV2'
            self.nav_mode_pub.publish(mode_msg)
            self.get_logger().info('Navigation mode set to NAV2')
            
            # Track that we're using FollowWaypoints mode
            self.active_nav_mode = 'WAYPOINTS'
            
            # Send goal
            send_goal_future = self.waypoint_client.send_goal_async(
                goal_msg,
                feedback_callback=self.waypoint_feedback_callback
            )
            send_goal_future.add_done_callback(self.waypoint_goal_response_callback)
        
        # Legacy mode: use NavigateToPose for single goal
        else:
            if not self.nav2_client.server_is_ready():
                self.get_logger().error('Nav2 action server not available!')
                self.internal_state = 'WAITING_FOR_PROCEED'
                return

            # Get x, y directly from goal (already in map coordinates)
            x = self.current_goal['x']
            y = self.current_goal['y']

            # Create Nav2 goal
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose.header.frame_id = self.map_frame
            goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
            goal_msg.pose.pose.position.x = x
            goal_msg.pose.pose.position.y = y
            goal_msg.pose.pose.position.z = 0.0
            goal_msg.pose.pose.orientation.w = 1.0

            self.get_logger().info(f'Sending Nav2 goal to map coords: ({x:.2f}, {y:.2f})')

            # Set navigation mode to NAV2 for velocity mux
            mode_msg = String()
            mode_msg.data = 'NAV2'
            self.nav_mode_pub.publish(mode_msg)
            self.get_logger().info('Navigation mode set to NAV2')

            # Track that we're using NavigateToPose mode
            self.active_nav_mode = 'SINGLE'
            
            # Send goal
            send_goal_future = self.nav2_client.send_goal_async(
                goal_msg,
                feedback_callback=self.nav2_feedback_callback
            )
            send_goal_future.add_done_callback(self.nav2_goal_response_callback)

    def send_single_nav2_goal(self):
        """Send a single NavigateToPose goal for legacy GOAL| format messages"""
        if not self.nav2_client.server_is_ready():
            self.get_logger().error('[NAV2] NavigateToPose action server not available!')
            self.internal_state = 'WAITING_FOR_PROCEED'
            return
        
        if not self.current_goal:
            self.get_logger().error('[NAV2] No current goal set!')
            self.internal_state = 'WAITING_FOR_PROCEED'
            return

        # Get x, y directly from goal (already in map coordinates)
        x = self.current_goal['x']
        y = self.current_goal['y']

        # Create Nav2 goal
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = self.map_frame
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.w = 1.0

        self.get_logger().info(f'[NAV2] Sending single NavigateToPose goal to map coords: ({x:.2f}, {y:.2f})')
        self.get_logger().info(f'[NAV2] Goal type: {self.current_goal["type"]}, color: {self.current_goal["color"]}')

        # Set navigation mode to NAV2 for velocity mux
        mode_msg = String()
        mode_msg.data = 'NAV2'
        self.nav_mode_pub.publish(mode_msg)
        self.get_logger().info('[NAV2] Navigation mode set to NAV2')

        # Track that we're using NavigateToPose mode
        self.active_nav_mode = 'SINGLE'
        
        # Send goal
        send_goal_future = self.nav2_client.send_goal_async(
            goal_msg,
            feedback_callback=self.nav2_feedback_callback
        )
        send_goal_future.add_done_callback(self.nav2_goal_response_callback)

    def waypoint_goal_response_callback(self, future):
        """Handle FollowWaypoints goal acceptance/rejection"""
        self.waypoint_goal_handle = future.result()
        
        if not self.waypoint_goal_handle.accepted:
            self.get_logger().error('FollowWaypoints goal was rejected!')
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.active_nav_mode = None
            return

        self.get_logger().info('FollowWaypoints goal accepted, navigating through waypoints...')
        
        # Get result asynchronously
        result_future = self.waypoint_goal_handle.get_result_async()
        result_future.add_done_callback(self.waypoint_result_callback)

    def waypoint_feedback_callback(self, feedback_msg):
        """Handle FollowWaypoints feedback"""
        feedback = feedback_msg.feedback
        current_wp = feedback.current_waypoint
        
        self.get_logger().info(
            f'FollowWaypoints feedback - Current waypoint: {current_wp}',
            throttle_duration_sec=2
        )
        
        # Update current goal index based on feedback
        # Use stored batch indices to map feedback index (0..N) to actual queue indices
        if hasattr(self, 'current_batch_indices') and current_wp < len(self.current_batch_indices):
            self.current_goal_index = self.current_batch_indices[current_wp]
            # Verify index exists in queue (safety check)
            if self.current_goal_index in self.goal_queue:
                self.current_goal = self.goal_queue[self.current_goal_index]

    def waypoint_result_callback(self, future):
        """Handle FollowWaypoints result"""
        result = future.result().result
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info('FollowWaypoints batch succeeded!')
            
            # Check if the last goal requires Cone Follow
            end_idx = self.current_batch_end_index
            end_goal = self.goal_queue.get(end_idx)
            
            self.current_goal_index = end_idx # Update current pointer
            self.current_goal = end_goal
            
            if end_goal and ('cone' in end_goal['type'].lower() or 'pickup' in end_goal['type'].lower() or 'dropoff' in end_goal['type'].lower()):
                 self.get_logger().info(f"Goal {end_idx} requires Cone Follow. Switching...")
                 self.internal_state = 'CONE'
                 self.active_nav_mode = None
                 self.waypoint_goal_handle = None
                 self.send_cone_follow_goal()
            else:
                 # Just a waypoint batch (unlikely given requirement, but handled)
                 self.get_logger().info("Batch done, no cone follow needed. Moving to next.")
                 self.current_goal_index += 1
                 self.execute_next_batch()
                
        elif status == 5:  # CANCELED
            self.get_logger().info('FollowWaypoints was canceled')
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.active_nav_mode = None
            self.waypoint_goal_handle = None
        elif status == 6:  # ABORTED
            self.get_logger().info('FollowWaypoints was aborted')
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.active_nav_mode = None
            self.waypoint_goal_handle = None
        else:
            self.get_logger().error(f'FollowWaypoints failed with status: {status}')
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.active_nav_mode = None
            self.waypoint_goal_handle = None

    def nav2_goal_response_callback(self, future):
        """Handle Nav2 NavigateToPose goal acceptance/rejection (legacy single goal mode)"""
        self.nav2_goal_handle = future.result()
        
        if not self.nav2_goal_handle.accepted:
            self.get_logger().error('Nav2 goal was rejected!')
            self.internal_state = 'WAITING_FOR_PROCEED'
            return

        self.get_logger().info('Nav2 goal accepted, navigating...')
        
        # Get result asynchronously
        result_future = self.nav2_goal_handle.get_result_async()
        result_future.add_done_callback(self.nav2_result_callback)

    def nav2_feedback_callback(self, feedback_msg):
        """Handle Nav2 NavigateToPose feedback (legacy single goal mode)"""
        feedback = feedback_msg.feedback
        
        # Calculate distance to goal using map coordinates
        if self.current_goal and self.update_robot_position():
            dist = self.get_distance_to_goal(
                self.current_x, self.current_y,
                self.current_goal['x'], self.current_goal['y']
            )
            
            self.get_logger().info(
                f'Nav2 feedback - Distance remaining: {dist:.2f}m',
                throttle_duration_sec=2
            )

    def nav2_result_callback(self, future):
        """Handle Nav2 NavigateToPose result (legacy single goal mode)"""
        result = future.result().result
        status = future.result().status
        
        if status == 4:  # SUCCEEDED
            self.get_logger().info("\n" + "="*50)
            self.get_logger().info('[NAV2] ✅ Navigation to goal SUCCEEDED!')
            self.get_logger().info(f'[NAV2] Goal was: {self.current_goal}')
            self.get_logger().info("="*50)
            
            self.active_nav_mode = None
            self.nav2_goal_handle = None
            
            # Check if goal type requires cone following (pickup/dropoff)
            goal_type = self.current_goal.get('type', '').lower() if self.current_goal else ''
            if 'pickup' in goal_type or 'dropoff' in goal_type:
                self.get_logger().info(f'[NAV2] Goal type is "{goal_type}" - switching to CONE FOLLOWER')
                self.internal_state = 'CONE'
                self.send_cone_follow_goal()
            else:
                # Just a navigation goal, mark complete
                self.get_logger().info(f'[NAV2] Goal type is "{goal_type}" - no cone follow needed')
                self.get_logger().info('[NAV2] Navigation goal complete!')
                self.handle_single_goal_complete()
                
        elif status == 5:  # CANCELED
            self.get_logger().info('Nav2 navigation was canceled')
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.active_nav_mode = None
            self.nav2_goal_handle = None
        elif status == 6:  # ABORTED
            self.get_logger().info('Nav2 navigation was aborted')
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.active_nav_mode = None
            self.nav2_goal_handle = None
        else:
            self.get_logger().error(f'Nav2 navigation failed with status: {status}')
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.active_nav_mode = None
            self.nav2_goal_handle = None

    def cancel_nav2_goal(self):
        """Cancel current Nav2 navigation goal (handles both NavigateToPose and FollowWaypoints)"""
        if self.active_nav_mode == 'WAYPOINTS' and self.waypoint_goal_handle is not None:
            self.get_logger().info('Canceling FollowWaypoints goal...')
            self.waypoint_goal_handle.cancel_goal_async()
            self.waypoint_goal_handle = None
        elif self.active_nav_mode == 'SINGLE' and self.nav2_goal_handle is not None:
            self.get_logger().info('Canceling NavigateToPose goal...')
            self.nav2_goal_handle.cancel_goal_async()
            self.nav2_goal_handle = None
        else:
            # Fallback: try to cancel both if mode unknown
            if self.waypoint_goal_handle is not None:
                self.get_logger().info('Canceling FollowWaypoints goal...')
                self.waypoint_goal_handle.cancel_goal_async()
                self.waypoint_goal_handle = None
            if self.nav2_goal_handle is not None:
                self.get_logger().info('Canceling NavigateToPose goal...')
                self.nav2_goal_handle.cancel_goal_async()
                self.nav2_goal_handle = None
        
        self.active_nav_mode = None

    def send_cone_follow_goal(self):
        """Send cone following action goal"""
        if not self.cone_action_client.server_is_ready():
            self.get_logger().warn('Cone follow action server not available, waiting...')
            self.cone_action_client.wait_for_server()
        
        goal_msg = FollowCone.Goal()
        goal_msg.color = self.current_goal['color']
        goal_msg.type = self.current_goal['type']
        
        self.get_logger().info(
            f"Sending cone follow goal: {goal_msg.type.upper()} {goal_msg.color.upper()}"
        )
        
        # Set navigation mode to CONE for velocity mux
        mode_msg = String()
        mode_msg.data = 'CONE'
        self.nav_mode_pub.publish(mode_msg)
        self.get_logger().info('Navigation mode set to CONE')
        
        send_goal_future = self.cone_action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.cone_follow_feedback_callback
        )
        send_goal_future.add_done_callback(self.cone_follow_goal_response_callback)

    def cone_follow_goal_response_callback(self, future):
        """Handle cone follow action goal acceptance/rejection"""
        goal_handle = future.result()
        
        if not goal_handle.accepted:
            self.get_logger().error('Cone follow goal was rejected!')
            self.internal_state = 'WAITING_FOR_PROCEED'
            return
        
        self.get_logger().info('Cone follow goal accepted, executing...')
        
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.cone_follow_result_callback)

    def cone_follow_feedback_callback(self, feedback_msg):
        """Handle cone follow action feedback"""
        feedback = feedback_msg.feedback
        self.get_logger().info(
            f'Cone follow feedback - Distance: {feedback.distance_to_cone:.2f}m, Status: {feedback.status}',
            throttle_duration_sec=2
        )

    def cone_follow_result_callback(self, future):
        """Handle cone follow action result"""
        result = future.result().result
        
        if result.success:
            self.get_logger().info(f'Cone following succeeded: {result.message}')
            self.handle_arrival()
        else:
            self.get_logger().error(f'Cone following failed: {result.message}')
            # IMPORTANT: Clear goal to prevent infinite loop when AUTONOMOUS is still being published
            # Set navigation mode to IDLE
            mode_msg = String()
            mode_msg.data = 'IDLE'
            self.nav_mode_pub.publish(mode_msg)
            # self.current_goal = None # DON'T clear goal yet, maybe retry?
            # For now, per instructions "wait for success", we might want to retry or just stop.
            # But the code says "always switch to manual at the last cone's success", implying we need success.
            # If fail, we stop to avoid safety issues.
            self.internal_state = 'WAITING_FOR_PROCEED'
            self.get_logger().info("Cone follow failed. Sending IDLE. User must PROCEED or RESTART.")

    def handle_arrival(self):
        """Called when cone following succeeds"""
        self.get_logger().info(
            f"Cone Follow Success at Index {self.current_goal_index}"
        )
        
        # Check if we have more goals
        sorted_indices = sorted(self.goal_queue.keys())
        if not sorted_indices: # Should not happen if we are here
             self.handle_mission_complete()
             return

        if self.current_goal_index == sorted_indices[-1]:
             # Reached the very end - NO DROP, just finish
             self.get_logger().info("Last goal reached. Switching to MANUAL.")
             self.drop_from_cachebox()
             self.handle_mission_complete()
        else:
             # Intermediate goal - DROP and proceed
             self.drop_from_cachebox()
             
             self.get_logger().info("Intermediate goal done. Proceeding to next batch...")
             self.current_goal_index += 1
             self.internal_state = 'NAV2'
             self.execute_next_batch()

    def handle_mission_complete(self):
        """Called when entire mission queue is complete"""
        self.get_logger().info("Mission complete! All waypoints reached.")
        
        # Notify GUI
        type_str = self.current_goal['type'] if self.current_goal else "MISSION"
        status_msg = String()
        status_msg.data = f"COMPLETE|{type_str}"
        self.mission_status_pub.publish(status_msg)
        
        # Set navigation mode to IDLE
        mode_msg = String()
        mode_msg.data = 'IDLE'
        self.nav_mode_pub.publish(mode_msg)
        
        # Publish MANUAL to /sys/command to trigger switch_mode.sh via gui_backend
        manual_cmd_msg = String()
        manual_cmd_msg.data = "MANUAL"
        self.change_mode.publish(manual_cmd_msg)
        
        # Clear state
        self.goal_queue = {}
        self.current_goal = None
        self.current_goal_index = 0
        self.internal_state = 'WAITING_FOR_PROCEED'
        self.get_logger().info("Switched to MANUAL mode (Sent MANUAL command).")

    def handle_single_goal_complete(self):
        """Called when a single GOAL| navigation completes (non-pickup/dropoff type)"""
        self.get_logger().info("\\n" + "="*50)
        self.get_logger().info("[NAV2] ✅ Single goal navigation COMPLETE!")
        self.get_logger().info(f"[NAV2] Goal was: {self.current_goal}")
        self.get_logger().info("="*50)
        
        # Notify GUI
        type_str = self.current_goal['type'] if self.current_goal else "NAV"
        status_msg = String()
        status_msg.data = f"COMPLETE|{type_str}"
        self.mission_status_pub.publish(status_msg)
        
        # Set navigation mode to IDLE
        mode_msg = String()
        mode_msg.data = 'IDLE'
        self.nav_mode_pub.publish(mode_msg)
        
        # Clear state
        self.current_goal = None
        self.internal_state = 'WAITING_FOR_PROCEED'
        self.get_logger().info("[NAV2] Ready for next goal. State -> WAITING_FOR_PROCEED")
    
    def execute_next_batch(self):
        """Finds next batch of waypoints to navigate through (using FollowWaypoints)."""
        if not self.goal_queue:
            self.get_logger().info("Mission Complete: No more goals in queue.")
            self.handle_mission_complete()
            return

        sorted_indices = sorted(self.goal_queue.keys())
        
        # Find where to start: current_goal_index
        if self.current_goal_index not in sorted_indices:
             # Try to find next valid index
             valid = [i for i in sorted_indices if i >= self.current_goal_index]
             if not valid:
                 self.handle_mission_complete()
                 return
             self.current_goal_index = valid[0]

        start_idx = self.current_goal_index
        batch_indices = []
        
        # Scan forward to find the sub-array
        for i in sorted_indices:
            if i < start_idx:
                continue
            
            goal = self.goal_queue[i]
            batch_indices.append(i)
            
            # Stop if we hit a cone/pickup type logic - this marks the END of the batch
            if 'cone' in goal['type'].lower() or 'pickup' in goal['type'].lower():
                break
        
        if not batch_indices:
            self.handle_mission_complete()
            return

        # Send batch to FollowWaypoints
        self.send_follow_waypoints_batch(batch_indices)

    def send_follow_waypoints_batch(self, batch_indices):
        """Send NavigateThroughPoses action for a list of indices"""
        if not self.waypoint_client.server_is_ready():
            self.get_logger().error('FollowWaypoints server not ready!')
            return

        poses = []
        self.get_logger().info(f"Starting Batch: Indices {batch_indices}")
        
        for idx in batch_indices:
            goal = self.goal_queue[idx]
            pose = PoseStamped()
            pose.header.frame_id = self.map_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = goal['x']
            pose.pose.position.y = goal['y']
            pose.pose.orientation.w = 1.0
            poses.append(pose)
            self.get_logger().info(f"  -> Index {idx}: ({goal['x']:.2f}, {goal['y']:.2f}) [{goal['type']}]")

        goal_msg = FollowWaypoints.Goal()
        goal_msg.poses = poses
        
        # Track end index to know if we need to follow cone at the end
        self.current_batch_end_index = batch_indices[-1]
        self.current_batch_indices = batch_indices # Store for feedback mapping

        # Set mode
        mode_msg = String()
        mode_msg.data = 'NAV2'
        self.nav_mode_pub.publish(mode_msg)
        self.active_nav_mode = 'WAYPOINTS'
        
        future = self.waypoint_client.send_goal_async(goal_msg, feedback_callback=self.waypoint_feedback_callback)
        future.add_done_callback(self.waypoint_goal_response_callback)

    def drop_from_cachebox(self):
        """Simulate dropping from cachebox"""
        self.get_logger().info("Executing drop_from_cachebox()...")
        time.sleep(1.0) # Simulate delay
        msg = Int32()
        msg.data = 1  # Command to drop
        self.drop_box_pub.publish(msg)
        self.get_logger().info("Drop complete.")

        
        return True



    def get_distance_to_goal(self, x1, y1, x2, y2):
        """Calculate Euclidean distance between two map coordinates"""
        return math.sqrt((x2 - x1)**2 + (y2 - y1)**2)

    def control_loop(self):
        """Main control loop - minimal, most logic is event-driven"""
        # The control loop is now mostly event-driven via callbacks
        # This loop can be used for periodic status checks if needed
        pass


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()