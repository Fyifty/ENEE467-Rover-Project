# json_m_sender.py
# Webots controller that sends UDP JSON "m" commands with left/right velocities (m/s).
# Drop this file under: <your_world_dir>/controllers/json_m_sender/
# In Webots, set your robot's controller to "json_m_sender".

from controller import Robot
import socket
import json
import time
from typing import Tuple

# ========= USER CONFIG =========
TARGET_IP = "192.168.8.200"   # <-- change to your device
TARGET_PORT = 9000           # <-- change to your device's UDP listen port
SEND_HZ = 10                 # messages per second (e.g., 5, 10, 20)
PROFILE = "constant"         # "constant" | "square" | "ramp" | "custom"
LEFT_CONST = 0.25            # m/s (used by "constant")
RIGHT_CONST = 0.25           # m/s (used by "constant")

# Square profile params (alternates between fwd & stop)
SQUARE_V = 0.25              # m/s
SQUARE_PERIOD_S = 2.0        # seconds per leg

# Ramp profile params (ramps up then down)
RAMP_V_MIN = 0.0             # m/s
RAMP_V_MAX = 0.4             # m/s
RAMP_PERIOD_S = 4.0          # full up+down cycle

# Custom sequence: list of (duration_s, v_left, v_right)
CUSTOM_STEPS = [
    (1.0,  0.20, 0.20),
    (1.0,  0.20, -0.20),  # spin right in place
    (1.0,  0.30, 0.30),
    (1.0,  0.00, 0.00),
]
# ========= END USER CONFIG =====

def now_ms() -> int:
    return int(time.time() * 1000)

class MCommandSender:
    """
    Sends {"cmd":"m","left":<m/s>,"right":<m/s>,"seq":<int>,"t_ms":<int>} over UDP.
    """
    def __init__(self, ip: str, port: int, hz: int):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.period = 1.0 / max(hz, 1)
        self.next_send = time.time()
        self.seq = 0

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass

    def due(self) -> bool:
        return time.time() >= self.next_send

    def schedule_next(self):
        # Keep stable rate even if a tick was late.
        self.next_send += self.period
        # If we fell behind a lot, snap to now to avoid drifting forever.
        if self.next_send < time.time() - self.period:
            self.next_send = time.time() + self.period

    def send_m(self, v_left: float, v_right: float):
        self.seq += 1
        payload = {
            "cmd": "m",
            "left_mps": float(v_left),
            "right_mps": float(v_right),
        }
        buf = json.dumps(payload).encode("utf-8")
        try:
            self.sock.sendto(buf, self.addr)
        except OSError:
            # Non-blocking socket may occasionally hit EWOULDBLOCK; ignore and continue
            pass

class ProfileGenerator:
    """
    Generates (v_left, v_right) per call based on elapsed sim time.
    """
    def __init__(self, profile_name: str):
        self.name = profile_name
        self.custom_idx = 0
        self.custom_elapsed = 0.0
        self.custom_total = sum(step[0] for step in CUSTOM_STEPS) if CUSTOM_STEPS else 0.0

    def velocities(self, t: float) -> Tuple[float, float]:
        if self.name == "constant":
            return LEFT_CONST, RIGHT_CONST
        elif self.name == "square":
            # Toggle between SQUARE_V forward and 0 every SQUARE_PERIOD_S seconds
            phase = int((t // SQUARE_PERIOD_S) % 2)
            v = SQUARE_V if phase == 0 else 0.0
            return v, v
        elif self.name == "ramp":
            # Triangle wave between RAMP_V_MIN and RAMP_V_MAX
            period = max(RAMP_PERIOD_S, 1e-6)
            u = (t % period) / period  # 0..1
            # up 0..0.5, down 0.5..1
            if u <= 0.5:
                v = RAMP_V_MIN + (RAMP_V_MAX - RAMP_V_MIN) * (u / 0.5)
            else:
                v = RAMP_V_MAX - (RAMP_V_MAX - RAMP_V_MIN) * ((u - 0.5) / 0.5)
            return v, v
        elif self.name == "custom" and CUSTOM_STEPS:
            # Walk through timed steps
            t_mod = t % self.custom_total if self.custom_total > 0 else 0.0
            acc = 0.0
            for dur, vl, vr in CUSTOM_STEPS:
                if t_mod < acc + dur:
                    return vl, vr
                acc += dur
            # Fallback
            return 0.0, 0.0
        else:
            # Unknown profile: default stop
            return 0.0, 0.0

def main():
    # Webots setup
    robot = Robot()
    basic_timestep_ms = int(100)  # e.g., 16 ms

    timestep = 100
    max_speed = 6
    timestep = max(basic_timestep_ms, 1)

    sender = MCommandSender(TARGET_IP, TARGET_PORT, SEND_HZ)
    profile = ProfileGenerator(PROFILE)

    print(f"[json_m_sender] Target={TARGET_IP}:{TARGET_PORT}, rate={SEND_HZ}Hz, profile={PROFILE}")
    start_wall = time.time()
    left_motor = robot.getDevice('left_axle')
    right_motor = robot.getDevice('right_axle')
    left_motor.setPosition(float('inf'))
    right_motor.setPosition(float('inf'))
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    num_side = 4
    length_side = 0.5
        
    wheel_radius = 0.0687/2
    linear_velocity = wheel_radius * max_speed
    duration_side = length_side/linear_velocity
    
    start_time = robot.getTime()
    
    angle_of_rotation = (6.283185) / num_side
    distance_between_wheels = 0.187
    rate_of_rotation = ( 2*linear_velocity) / distance_between_wheels
    duration_turn = angle_of_rotation / rate_of_rotation
    
    rot_start_time = start_time + duration_side
    rot_end_time = rot_start_time + duration_turn
    
    try:
        while robot.step(timestep) != -1:
            # t = time.time() - start_wall  # wall-clock seconds since controller start
            # if sender.due():
                # v_left, v_right = profile.velocities(t)
                # sender.send_m(v_left, v_right)
                # sender.schedule_next()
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

            # print("Left Speed: {}, Left Speed (m/s): {}".format(0.695*(left_speed * wheel_radius) + 0.35, -left_speed * wheel_radius))
            # print("Right Speed: {}, Right Speed (m/s): {}".format(0.695*(right_speed * wheel_radius) + 0.35, -right_speed * wheel_radius))
          
            left_motor_command = left_speed * wheel_radius
            # right_motor_command = 0.695*(right_speed * wheel_radius) + 0.35
            right_motor_command = right_speed * wheel_radius
            # sender.send_m(left_motor_command, right_motor_command)
            sender.send_m(-1.0*left_motor_command, right_motor_command)
            print(f"left motor command: {left_motor_command}, right: {right_motor_command}")
            
    except KeyboardInterrupt:
        pass
    finally:
        # Send a stop on exit to be nice (optional)
        try:
            sender.send_m(0.0, 0.0)
        except Exception:
            pass
        sender.close()
        print("[json_m_sender] closed.")

if __name__ == "__main__":
    main()