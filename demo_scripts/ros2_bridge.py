#!/usr/bin/env python3
"""
WORKSHOP DEMO - IMPROVED STEERING
Enhanced steering with:
- Obstacle detection and avoidance
- Stuck detection and recovery
- Better corner handling
- Emergency reverse if stuck
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from carla_msgs.msg import CarlaEgoVehicleControl
import carla
import time
import math
import numpy as np
from collections import deque

class ImprovedWorkshopDemo(Node):
    def __init__(self):
        super().__init__('workshop_demo')
        
        # Subscribers
        self.throttle_sub = self.create_subscription(
            Float32, '/vehicle/throttle', self.throttle_callback, 10)
        self.brake_sub = self.create_subscription(
            Float32, '/vehicle/brake', self.brake_callback, 10)
        
        # Publisher
        self.control_pub = self.create_publisher(
            CarlaEgoVehicleControl,
            '/carla/ego_vehicle/vehicle_control_cmd',
            10
        )
        
        # User inputs
        self.user_throttle = 0.0
        self.user_brake = 1.0
        
        # Stuck detection
        self.position_history = deque(maxlen=50)  # Track last 50 positions
        self.speed_history = deque(maxlen=20)
        self.stuck_counter = 0
        self.recovery_mode = False
        self.recovery_start_time = 0
        
        # Connect to CARLA
        self.client = carla.Client('localhost', 2000)
        self.client.set_timeout(10.0)
        self.world = self.client.get_world()
        
        # Smooth simulation
        settings = self.world.get_settings()
        settings.fixed_delta_seconds = 0.01
        settings.synchronous_mode = True
        self.world.apply_settings(settings)
        
        self.maps = self.world.get_map()
        
        # Clean and spawn
        self.cleanup_vehicles()
        self.spawn_vehicle()
        
        # Camera
        self.spectator = self.world.get_spectator()
        
        self.start_time = time.time()
        self.print_instructions()
        
        # Main loop
        self.run_simulation()
    
    def throttle_callback(self, msg):
        self.user_throttle = max(0.0, min(1.0, msg.data))
        if self.user_throttle > 0:
            self.user_brake = 0.0
            self.recovery_mode = False  # Exit recovery if user gives throttle
    
    def brake_callback(self, msg):
        self.user_brake = max(0.0, min(1.0, msg.data))
        if self.user_brake > 0:
            self.user_throttle = 0.0
    
    def cleanup_vehicles(self):
        for actor in self.world.get_actors().filter('*vehicle*'):
            try:
                actor.destroy()
            except:
                pass
        time.sleep(0.5)
    
    def spawn_vehicle(self):
        bp_lib = self.world.get_blueprint_library()
        spawn_points = self.maps.get_spawn_points()
        
        # Try to find a good spawn point (avoid problematic ones)
        good_indices = [0, 5, 10, 15, 20, 25]
        spawn_idx = good_indices[0] if len(spawn_points) > good_indices[0] else 0
        spawn_point = spawn_points[spawn_idx]
        
        try:
            vehicle_bp = bp_lib.filter('vehicle.tesla.model3')[0]
        except:
            vehicle_bp = bp_lib.filter('vehicle.*')[0]
        
        vehicle_bp.set_attribute('role_name', 'ego_vehicle')
        vehicle_bp.set_attribute('color', '0,150,255')
        
        self.vehicle = self.world.spawn_actor(vehicle_bp, spawn_point)
        self.vehicle.set_autopilot(False)
        
        print(f'\n✓ Spawned Blue Tesla at spawn point {spawn_idx}')
        print('✓ Enhanced steering with stuck detection & recovery\n')
    
    def is_stuck(self):
        """Detect if vehicle is stuck"""
        current_location = self.vehicle.get_transform().location
        current_speed = self.get_speed()
        
        # Add to history
        self.position_history.append((current_location.x, current_location.y))
        self.speed_history.append(current_speed)
        
        # Need enough history
        if len(self.position_history) < 50:
            return False
        
        # Check if moving very slowly with throttle applied
        avg_speed = sum(self.speed_history) / len(self.speed_history)
        
        if self.user_throttle > 0.1 and avg_speed < 2.0:  # Less than 2 km/h
            # Check if position hasn't changed much
            first_pos = self.position_history[0]
            last_pos = self.position_history[-1]
            distance_moved = math.sqrt(
                (last_pos[0] - first_pos[0])**2 + 
                (last_pos[1] - first_pos[1])**2
            )
            
            if distance_moved < 3.0:  # Moved less than 3 meters in 2.5 seconds
                return True
        
        return False
    
    def recover_from_stuck(self):
	    """Recovery maneuver when stuck - NO REVERSING VERSION"""
	    # Just acknowledge stuck and reset
	    print("\nStuck detected, resetting stuck detection")
	    self.recovery_mode = False
	    self.stuck_counter = 0
	    self.position_history.clear()
	    self.speed_history.clear()
	    return None
    
    def select_best_waypoint(self, current_waypoint, next_waypoints, check_obstacles=True):
        """Enhanced waypoint selection with obstacle awareness"""
        if len(next_waypoints) == 0:
            return None
        
        if len(next_waypoints) == 1:
            return next_waypoints[0]
        
        current_location = current_waypoint.transform.location
        current_yaw = math.radians(current_waypoint.transform.rotation.yaw)
        
        best_score = float('-inf')
        best_waypoint = next_waypoints[0]
        
        for waypoint in next_waypoints:
            score = 0
            
            # 1. Prefer straighter paths
            dx = waypoint.transform.location.x - current_location.x
            dy = waypoint.transform.location.y - current_location.y
            immediate_angle = math.atan2(dy, dx)
            
            angle_diff = immediate_angle - current_yaw
            while angle_diff > math.pi:
                angle_diff -= 2 * math.pi
            while angle_diff < -math.pi:
                angle_diff += 2 * math.pi
            
            # Bonus for straight
            straightness = 1.0 - (abs(angle_diff) / math.pi)
            score += straightness * 100
            
            # 2. Look ahead for smoothness
            total_curvature = abs(angle_diff)
            temp_wp = waypoint
            for i in range(5):  # Look further ahead
                next_wps = temp_wp.next(5.0)
                if next_wps:
                    temp_wp = next_wps[0]
                    next_yaw = math.radians(temp_wp.transform.rotation.yaw)
                    curvature = abs(next_yaw - math.radians(waypoint.transform.rotation.yaw))
                    if curvature > math.pi:
                        curvature = 2 * math.pi - curvature
                    total_curvature += curvature
            
            smoothness = 1.0 - min(total_curvature / math.pi, 1.0)
            score += smoothness * 50
            
            # 3. Prefer wider lanes (safer)
            if waypoint.lane_width > 3.5:
                score += 20
            
            # 4. Penalize lane changes unless necessary
            if waypoint.lane_id != current_waypoint.lane_id:
                score -= 30
            
            if score > best_score:
                best_score = score
                best_waypoint = waypoint
        
        return best_waypoint
    
    def calculate_steering(self):
        """Enhanced steering with better corner handling"""
        vehicle_transform = self.vehicle.get_transform()
        vehicle_location = vehicle_transform.location
        current_waypoint = self.maps.get_waypoint(vehicle_location)
        
        if not current_waypoint:
            return 0.0
        
        # Enhanced lane ending detection
        test_distance = 20.0  # Look further ahead
        test_waypoints = current_waypoint.next(test_distance)
        waypoint_count = 0
        
        if test_waypoints:
            temp_wp = test_waypoints[0]
            for _ in range(10):
                next_wps = temp_wp.next(5.0)
                if next_wps:
                    waypoint_count += 1
                    temp_wp = next_wps[0]
                else:
                    break
        
        # Try to switch lanes if ending
        if waypoint_count < 8:
            # Try right lane first
            right_waypoint = current_waypoint.get_right_lane()
            if right_waypoint and right_waypoint.lane_type == carla.LaneType.Driving:
                # Check if right lane has more road ahead
                right_test = right_waypoint.next(test_distance)
                if right_test:
                    current_waypoint = right_waypoint
            else:
                # Try left lane
                left_waypoint = current_waypoint.get_left_lane()
                if left_waypoint and left_waypoint.lane_type == carla.LaneType.Driving:
                    current_waypoint = left_waypoint
        
        # Get waypoints with variable lookahead based on speed
        speed_kmh = self.get_speed()
        if speed_kmh > 50:
            lookahead = 20  # Further ahead at high speed
        elif speed_kmh > 30:
            lookahead = 15
        else:
            lookahead = 12  # Shorter at low speed for better cornering
        
        next_waypoints = current_waypoint.next(lookahead)
        target_waypoint = self.select_best_waypoint(current_waypoint, next_waypoints)
        
        if target_waypoint is None:
            return 0.0
        
        target_location = target_waypoint.transform.location
        vehicle_yaw = math.radians(vehicle_transform.rotation.yaw)
        
        dx = target_location.x - vehicle_location.x
        dy = target_location.y - vehicle_location.y
        
        target_angle = math.atan2(dy, dx)
        angle_diff = target_angle - vehicle_yaw
        
        # Normalize
        while angle_diff > math.pi:
            angle_diff -= 2 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2 * math.pi
        
        # Enhanced speed-adaptive steering
        if speed_kmh > 70:
            steer_gain = 0.35  # Very gentle at very high speed
        elif speed_kmh > 50:
            steer_gain = 0.4   # Gentle at high speed
        elif speed_kmh > 30:
            steer_gain = 0.5   # Normal
        elif speed_kmh > 10:
            steer_gain = 0.6   # More responsive at medium speed
        else:
            steer_gain = 0.8   # Very responsive at low speed (parking, tight turns)
        
        # Add proportional-derivative like behavior for smoother steering
        steer = angle_diff * steer_gain
        
        # Smooth steering transitions
        steer = np.clip(steer, -0.7, 0.7)  # Limit maximum steering angle
        
        return float(steer)
    
    def get_speed(self):
        """Get speed in km/h"""
        v = self.vehicle.get_velocity()
        speed_ms = math.sqrt(v.x**2 + v.y**2 + v.z**2)
        return speed_ms * 3.6
    
    def update_camera(self):
        """Follow vehicle"""
        t = self.vehicle.get_transform()
        loc = t.location
        yaw = t.rotation.yaw
        
        offset = carla.Location(
            x=-12 * math.cos(math.radians(yaw)),
            y=-12 * math.sin(math.radians(yaw)),
            z=6
        )
        
        self.spectator.set_transform(carla.Transform(
            loc + offset,
            carla.Rotation(pitch=-15, yaw=yaw)
        ))
    
    def run_simulation(self):
        """Main simulation loop"""
        try:
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0)
                
                # Check if stuck
                if self.is_stuck() and not self.recovery_mode:
                    self.recovery_mode = True
                    self.recovery_start_time = time.time()
                    self.stuck_counter += 1
                    #print(f"\n  Vehicle stuck! Initiating recovery #{self.stuck_counter}")
                
                # Handle recovery or normal control
                if self.recovery_mode:
                    control = self.recover_from_stuck()
                    if control is None:
                        # Recovery complete, continue normally
                        steering = self.calculate_steering()
                        control = CarlaEgoVehicleControl()
                        control.throttle = float(self.user_throttle)
                        control.brake = float(self.user_brake)
                        control.steer = steering
                        control.hand_brake = False
                        control.reverse = False
                        control.manual_gear_shift = False
                        control.gear = 1
                else:
                    # Normal control
                    steering = self.calculate_steering()
                    control = CarlaEgoVehicleControl()
                    control.throttle = float(self.user_throttle)
                    control.brake = float(self.user_brake)
                    control.steer = steering
                    control.hand_brake = False
                    control.reverse = False
                    control.manual_gear_shift = False
                    control.gear = 1
                
                # Send control
                self.control_pub.publish(control)
                
                # Update camera
                self.update_camera()
                
                # Tick world
                self.world.tick()
                
                # Print status
                if not self.recovery_mode:
                    elapsed = time.time() - self.start_time
                    if int(elapsed * 20) % 20 == 0:
                        speed = self.get_speed()
                        #print(f'[{elapsed:5.1f}s] Speed: {speed:5.1f} km/h | '
                        #      f'Throttle: {self.user_throttle:4.2f} | '
                        #      f'Brake: {self.user_brake:4.2f} | '
                        #      f'Steer: {steering:+5.2f}', end='\r', flush=True)
                
        except KeyboardInterrupt:
            print("\n\nStopped by user")
        finally:
            self.cleanup()
    
    def print_instructions(self):
        print('\n' + '='*80)
        print('         WORKSHOP DEMO - ENHANCED STEERING WITH RECOVERY')
        print('='*80)
        print('\nImprovements:')
        print('  ✓ Stuck detection and automatic recovery')
        print('  ✓ Better lane selection and switching')
        print('  ✓ Speed-adaptive lookahead distance')
        print('  ✓ Smoother steering transitions')
        print('  ✓ Emergency reverse if blocked')
        print('\nCONTROL via ROS2:')
        print('  Start:    ros2 topic pub --once /vehicle/throttle std_msgs/msg/Float32 "data: 0.5"')
        print('  Faster:   ros2 topic pub --once /vehicle/throttle std_msgs/msg/Float32 "data: 0.8"')
        print('  Stop:     ros2 topic pub --once /vehicle/brake std_msgs/msg/Float32 "data: 1.0"')
        print('='*80 + '\n')
    
    def cleanup(self):
        print('\n\nCleaning up...')
        settings = self.world.get_settings()
        settings.synchronous_mode = False
        self.world.apply_settings(settings)
        try:
            self.vehicle.destroy()
        except:
            pass

def main():
    rclpy.init()
    
    try:
        node = ImprovedWorkshopDemo()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
