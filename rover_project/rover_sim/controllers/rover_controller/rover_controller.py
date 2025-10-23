"""rover_controller controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
from controller import Robot
import json
import socket
from typing import Optional, Tuple, Any

#def send_velocity_command(
#    v_left: float,
#    v_right: float,
#    target: Tuple[str, int],
#    reply_bind: Optional[Tuple[str, int]] = None,
#    timeout_s: float = 1.0,
#) -> Optional[Any]:
#    """
#    Send left/right wheel velocities (m/s) as a JSON UDP command with 'm'.
#
#    Args:
#        v_left: Left wheel velocity in m/s.
#        v_right: Right wheel velocity in m/s.
#        target: (host, port) of the receiver (e.g., ('192.168.1.42', 9000)).
#        reply_bind: (host, port) to bind for reply (e.g., ('0.0.0.0', 9001)), or None if no reply expected.
#        timeout_s: Seconds to wait for reply before giving up.
#
#    Returns:
#        Parsed JSON reply if reply_bind is set and reply arrives, else None.
#    """
#    payload = {"command": "m", "left_mps": v_left, "right_mps": v_right}
#    data = json.dumps(payload).encode("utf-8")
#    print(f" sock {tx}")
#    # Send
#
#    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
#        tx.sendto(data, target)
#
#    # if reply_bind is None:
#        # return None
#
#    # Receive (if expecting reply)
#    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx:
#       
#        rx.settimeout(timeout_s)
#        rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
#        rx.bind(reply_bind)
#        try:
#            packet, _addr = rx.recvfrom(65535)
#            return json.loads(packet.decode("utf-8"))
#        except socket.timeout:
#            return None



if __name__ == "__main__":
    
    # Create the Robot instance.
    robot = Robot()
    
    # Time step of the current world. (milliseconds)
    timestep = 100
    max_speed = 6.28
    
    # Network info
    #ip = "192.168.8.200"
    #port = 9000

    # UDP socket creation
    #try:
    #    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    #    sock.settimeout(10)
    #    print("Connection established")
    #except socket.error as e:
    #    print(f"Error creating socket: {e}")
    #    sock = None
    
    left_motor = robot.getDevice('left_axle')
    right_motor = robot.getDevice('right_axle')
    
    left_motor.setPosition(float('inf'))
    left_motor.setVelocity(0.0)
    
    right_motor.setPosition(float('inf'))
    right_motor.setVelocity(0.0)
    
    num_side = 4
    length_side = 0.5
        
    wheel_radius = 0.0687/2
    linear_velocity = wheel_radius * 2 * 3.14159
    
    duration_side = length_side/linear_velocity
    
    start_time = robot.getTime()
    
    angle_of_rotation = (2 * 3.14159) / num_side
    distance_between_wheels = 0.2076
    rate_of_rotation = (2 * linear_velocity) / distance_between_wheels
    duration_turn = angle_of_rotation / rate_of_rotation
    
    rot_start_time = start_time + duration_side
    rot_end_time = rot_start_time + duration_turn
    
    # Main loop:
    # - perform simulation steps until Webots is stopping the controller
    while robot.step(timestep) != -1:
        # Read the sensors:
        # Enter here functions to read sensor data, like:
        #  val = ds.getValue()
    
        # Process sensor data here.
    
        # Enter here functions to send actuator commands, like:
        #  motor.setPosition(10.0)
        
        current_time = robot.getTime()
        
        left_speed = -max_speed
        right_speed = max_speed
        
        if rot_start_time < current_time < rot_end_time:
            left_speed = -max_speed
            right_speed = -max_speed
            
        elif current_time > rot_end_time:
            rot_start_time = current_time + duration_side
            rot_end_time = rot_start_time + duration_turn
        
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)
        
        #print("Left Speed: {}, Left Speed (m/s): {}".format(0.695*(left_speed * wheel_radius) + 0.35, -left_speed * wheel_radius))
        #print("Right Speed: {}, Right Speed (m/s): {}".format(0.695*(right_speed * wheel_radius) + 0.35, -right_speed * wheel_radius))
        
        #left_motor_command = 0.695*(left_speed * wheel_radius) + 0.35
        #right_motor_command = 0.695*(right_speed * wheel_radius) + 0.35
        
        
        #if not(sock == None):
        #    send_velocity_command(left_motor_command, right_motor_command, (ip, port))
        #pass
    
    # Enter here exit cleanup code.
