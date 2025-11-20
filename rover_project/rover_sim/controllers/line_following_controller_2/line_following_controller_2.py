"""line_following_controller controller."""

from controller import Robot
import socket
import json
import time
import cv2
import numpy as np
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

    robot = Robot()
    basic_timestep_ms = int(100)  # e.g., 16 ms
    
    timestep = 100
    max_speed = 6.28
    timestep = max(basic_timestep_ms, 1)
    
    wheel_radius = 0.0687/2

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
    
    camera = robot.getDevice('camera')
    camera.enable(timestep)
    width = camera.getWidth()
    height = camera.getHeight()

    try:
        while robot.step(timestep) != -1:
            
            # Get image from camera (raw byte string)
            image = camera.getImage()

            # Convert Webots image to OpenCV format (numpy array)
            # Webots image is in BGRA format
            img_array = np.frombuffer(image, np.uint8).reshape((height, width, 4))
            frame = cv2.cvtColor(img_array, cv2.COLOR_BGRA2BGR)

            # ---- Begin line tracking ----

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            _, binary = cv2.threshold(blurred, 100, 255, cv2.THRESH_BINARY_INV)

            roi = binary[int(height * 0.6):height, :]
            contours, _ = cv2.findContours(roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            offset = 0
            line_found = False
            
            if contours:
                largest = max(contours, key=cv2.contourArea)
                M = cv2.moments(largest)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    cy = int(M['m01'] / M['m00']) + int(height * 0.6)
                    offset = cx - width // 2
                    line_found = True

                    # Draw visualizations (optional, for debugging)
                    #cv2.drawContours(frame[int(height * 0.6):, :], [largest], -1, (0, 255, 0), 2)
                    #cv2.circle(frame, (cx, cy), 5, (0, 0, 255), -1)
                    #cv2.line(frame, (width // 2, height), (cx, cy), (255, 0, 0), 2)
             
            # --- Control Logic ---
            if line_found:
                steering = 0.06 * offset
                left_speed = 0.5*max_speed + steering
                right_speed = 0.5*max_speed - steering

                # Clamp speeds
                left_speed = max(min(left_speed, max_speed), -max_speed)
                right_speed = max(min(right_speed, max_speed), -max_speed)
            else:
                # Line not found
                left_speed = 0.5 * max_speed
                right_speed = 0.5 * max_speed

            left_motor.setVelocity(-left_speed)
            right_motor.setVelocity(right_speed)
            
            # Display frame (optional)
            #cv2.imshow("Camera", frame)
            cv2.imshow("Binary View", binary)
            if cv2.waitKey(1) & 0xFF == 27:
                break
                
            print(offset)

        cv2.destroyAllWindows()
            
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
