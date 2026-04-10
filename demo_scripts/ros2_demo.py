#!/usr/bin/env python3
"""
Autopilot Vehicle ROS2 Publisher with Proper Control
Same setup as workshop demo but with intelligent waypoint-based control
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import carla
import time
import math
import numpy as np

class AutopilotPublisher(Node):
    def __init__(self):
        super().__init__('autopilot_publisher')
        
        # Publishers
        self.odometry_pub = self.create_publisher(Odometry, '/carla/ego_vehicle/odometry', 10)
        self.v2x_pub = self.create_publisher(String, '/v2x/ego_vehicle/broadcast', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/vehicles/ego_vehicle/pose', 10)
        self.speed_pub = self.create_publisher(Float32, '/vehicles/ego_vehicle/speed', 10)
        
        # Connect to CARLA
        self.client = carla.Client('localhost', 2000)
        self.client.set_timeout(10.0)
        self.world = self.client.get_world()
        self.world = self.client.load_world("Town01")
        
        # Better frame rate settings
        settings = self.world.get_settings()
        settings.fixed_delta_seconds = 0.01  # 20 FPS
        settings.synchronous_mode = True
        settings.no_rendering_mode = False
        self.world.apply_settings(settings)
        
        self.tm = self.client.get_trafficmanager(8000)
        
        self.maps = self.world.get_map()
        
        # Target speed
        self.target_speed_kmh = 50.0  # 50 km/h target
        
        # Clean and spawn
        self.cleanup_vehicles()
        self.spawn_vehicle()
        
        # Camera
        self.spectator = self.world.get_spectator()
        
        self.start_time = time.time()
        self.print_startup()
        
        # Run
        self.run_simulation()
    
    def cleanup_vehicles(self):
        for actor in self.world.get_actors().filter('*vehicle*'):
            try:
                actor.destroy()
            except:
                pass
        time.sleep(0.5)
    
    def spawn_vehicle(self):
        """Spawn vehicle"""
        bp_lib = self.world.get_blueprint_library()
        spawn_points = self.maps.get_spawn_points()
        
        spawn_idx = 0
        spawn_point = spawn_points[spawn_idx]
        
        try:
            vehicle_bp = bp_lib.filter('vehicle.tesla.model3')[0]
        except:
            vehicle_bp = bp_lib.filter('vehicle.*')[0]
        
        vehicle_bp.set_attribute('role_name', 'ego_vehicle')
        vehicle_bp.set_attribute('color', '0,150,255')
        
        self.vehicle = self.world.spawn_actor(vehicle_bp, spawn_point)
        self.vehicle.set_autopilot(True, self.tm.get_port())

        
        print(f'\nSpawned Blue Tesla at spawn point {spawn_idx}')
        print('Control: Script-based waypoint following\n')
    
    
    def get_speed(self):
        v = self.vehicle.get_velocity()
        speed_ms = math.sqrt(v.x**2 + v.y**2 + v.z**2)
        return speed_ms * 3.6  # km/h
    
    def publish_data(self):
        """Publish to ROS2 topics"""
        elapsed = time.time() - self.start_time
        
        try:
            transform = self.vehicle.get_transform()
            location = transform.location
            rotation = transform.rotation
            velocity = self.vehicle.get_velocity()
            
            speed_kmh = self.get_speed()
            speed_ms = speed_kmh / 3.6
            
            # Odometry
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = 'map'
            odom.child_frame_id = 'ego_vehicle'
            
            odom.pose.pose.position.x = location.x
            odom.pose.pose.position.y = location.y
            odom.pose.pose.position.z = location.z
            
            yaw_rad = math.radians(rotation.yaw)
            odom.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
            odom.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
            
            odom.twist.twist.linear.x = velocity.x
            odom.twist.twist.linear.y = velocity.y
            odom.twist.twist.linear.z = velocity.z
            
            self.odometry_pub.publish(odom)
            
            # Pose
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = 'map'
            pose.pose.position.x = location.x
            pose.pose.position.y = location.y
            pose.pose.position.z = location.z
            pose.pose.orientation = odom.pose.pose.orientation
            self.pose_pub.publish(pose)
            
            # Speed
            speed_msg = Float32()
            speed_msg.data = speed_kmh
            self.speed_pub.publish(speed_msg)
            
            # V2X CSV
            v2x_data = (f"{round(elapsed, 2)},EGO_VEHICLE,"
                       f"{round(location.x, 2)},"
                       f"{round(location.y, 2)},"
                       f"{round(location.z, 2)},"
                       f"{round(speed_ms, 2)},"
                       f"{round(speed_kmh, 2)},"
                       f"{round(rotation.yaw, 2)}")
            
            v2x_msg = String()
            v2x_msg.data = v2x_data
            self.v2x_pub.publish(v2x_msg)
            
            # Print every 0.5 seconds
            if int(elapsed * 2) % 1 == 0 and int(elapsed * 20) % 10 == 0:
                print(f'[{elapsed:5.1f}s] Speed: {speed_kmh:5.1f} km/h | '
                      f'Pos: ({location.x:7.1f}, {location.y:7.1f})', end='\r', flush=True)
            
        except Exception as e:
            self.get_logger().error(f'Error: {e}')
    
    def update_camera(self):
        """Camera follow"""
        try:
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
        except:
            pass
    
    def run_simulation(self):
        """Main loop"""
        try:
            frame_count = 0
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0)
                
                # Publish data every frame (20Hz)
                self.publish_data()
                
                # Update camera every frame
                self.update_camera()
                
                # Tick world
                self.world.tick()
                
                frame_count += 1
                
        except KeyboardInterrupt:
            print("\n\nStopped")
        finally:
            self.cleanup()
    
    def print_startup(self):
        print('\nROS2 Topics:')
        print('  /carla/ego_vehicle/odometry')
        print('  /v2x/ego_vehicle/broadcast')
        print('  /vehicles/ego_vehicle/pose')
        print('  /vehicles/ego_vehicle/speed')
        print('\nMonitor: ros2 topic echo /v2x/ego_vehicle/broadcast')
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
        node = AutopilotPublisher()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
