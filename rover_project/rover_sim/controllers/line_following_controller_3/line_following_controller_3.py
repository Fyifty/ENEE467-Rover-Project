"""openCV_test controller."""

from controller import Robot
import time
import cv2
import numpy as np
import math
import heapq

robot = Robot()
basic_timestep_ms = int(16)  # e.g., 16 ms
    
max_speed = 6.28/2
timestep = max(basic_timestep_ms, 1)
    
wheel_base = 0.192
wheel_radius = 0.0687/2
distance_between_wheels = 0.192
linear_velocity = wheel_radius * 2 * 3.14159
    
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
ROW = width
COL = height
    
cam_dist_off_m = 0.0537
cam_width_m = 0.440
cam_height_m = 0.4783
pixel_unit_x = cam_width_m/width
pixel_unit_y = cam_height_m/height
    
start_time = robot.getTime()

class Cell:
    def __init__(self):
        self.parent_i = 0  # Parent cell's row index
        self.parent_j = 0  # Parent cell's column index
        self.f = float('inf')  # Total cost of the cell (g + h)
        self.g = float('inf')  # Cost from start to this cell
        self.h = 0  # Heuristic cost from this cell to destination

def find_start_end(grid):
    # Default target and source positions in A* algorithm
    target_sum = 0
    target_pos = [-1,-1]
    target_list = []
    source_sum = 0
    source_pos = [-1,-1]
    source_list = []
    
    # Find the highest(position) point in the grid to use as the destination
    for i in range(len(grid)):
        for j in range(len(grid[i])):
            if grid[i,j] == 1:
                target_pos = [i,-1]
                target_list.append(j + 1)
        if target_list != []:
            break
    
    for i in range(len(target_list)):
        target_sum = target_sum + target_list[i]
    
    if  len(target_list) == 0:
        target_pos = [-1,-1] 
    elif len(target_list) == 1:
        target_pos[1] = target_list[0] - 1
    else:
        target_pos[1] = int(target_sum/len(target_list)) - 1
        
    # Find the lowest(position) point in the grid to use as the source
    for i in range(len(grid)- 1, -1, -1):
        for j in range(len(grid[i])- 1, -1, -1):
            if grid[i,j] == 1:
                source_pos = [i,-1]
                source_list.append(j + 1)
        if source_list != []:
            break
    
    for i in range(len(source_list)):
        source_sum = source_sum + source_list[i]
    
    if  len(source_list) == 0:
        source_pos = [-1,-1] 
    elif len(source_list) == 1:
        source_pos[1] = source_list[0] - 1
    else:
        source_pos[1] = int(source_sum/len(source_list)) - 1
        
    return(source_pos, target_pos)

def apply_dist_weight(grid, height):
    
    w_grid = []
    for i in range(len(grid)):
        row = []
        for j in range(len(grid[i])):
            if grid[i,j] == 0:
                row.append(1 - 0.9*(i/height)**2)
            else: 
                row.append(1)
        w_grid.append(row)
                
    return w_grid  

def apply_path_weight(path):
    
    w_path = []
    if path != [-1]:
        for i in range(len(path)):
            p = path[i].copy()
            p.append(len(path) - i) 
            w_path.append(p)
    
    return w_path
    
def get_image_grids():

    image = camera.getImage()
    
    img_array = np.frombuffer(image, np.uint8).reshape((height, width, 4))
    frame = cv2.cvtColor(img_array, cv2.COLOR_BGRA2BGR)
    
    # Warp perspective to be top down
    src_im_pnts = np.float32([[0, 0],[width, 0], [width, height], [0, height]])
    dst_im_pnts = np.float32([[0, 0],[width, 0], [width - width*0.4, height], [0 + width*0.4, height]])
    H = cv2.getPerspectiveTransform(src_im_pnts, dst_im_pnts)
    
    frame_H = cv2.warpPerspective(frame, H, (width, height))
    
    # Fill in blinds spots
    r_blind = np.array([[width - width*0.4, height],[width, height],[width, 0]], np.int32)
    l_blind = np.array([[0, height - 1],[0 + width*0.4, height],[0, 0]], np.int32)
    frame_H = cv2.fillPoly(frame_H, pts=[r_blind], color=(255, 255, 255))
    frame_H = cv2.fillPoly(frame_H, pts=[l_blind], color=(255, 255, 255))
    
    gray = cv2.cvtColor(frame_H, cv2.COLOR_BGR2GRAY)
    #blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    _, binary = cv2.threshold(gray, 80, 255, cv2.THRESH_BINARY_INV)
    
    # Binary grid for line detection
    binary_grid = (cv2.bitwise_not(binary) - 255)
    
    # Linear scaled weighed grid for adaptability
    weighed_grid = apply_dist_weight(binary_grid, height)
    
    # Purely to show the weighed gradiant for distance
    weighed_array = np.array(weighed_grid, dtype=np.float32)
    frame_weighed = (weighed_array * 255).astype(np.uint8)
    
    cv2.imshow("H-transform Camera", frame_H)
    cv2.imshow('Weighed Camera', frame_weighed)
    
    return (binary_grid, weighed_grid)

def is_valid(row, col, ROW, COL):
    return (row >= 0) and (row < ROW) and (col >= 0) and (col < COL)

# Cell is traversable if cost > 0
def is_traversable(grid, row, col):
    return grid[row][col] > 0

def is_destination(row, col, dest):
    return row == dest[0] and col == dest[1]

def calculate_h_value(row, col, dest):
    # Euclidean distance as heuristic
    return math.sqrt((row - dest[0])**2 + (col - dest[1])**2)
    
def trace_path(cell_details, dest):
    #print("The Path is:")
    path = []
    row, col = dest
    while not (cell_details[row][col].parent_i == row and cell_details[row][col].parent_j == col):
        path.append([row, col])
        row, col = cell_details[row][col].parent_i, cell_details[row][col].parent_j
    path.append([row, col])
    path.reverse()
    #for p in path:
    #    print("->", p, end=" ")
    #print()
    return(path)

def follow_path(path):
    
    print("!!!")
    #position = [width/2 - 1, height + 0.0537/pixel_unit_y]
    position = [width/2 - 1, height + (0.0537/pixel_unit_y)/1]
    angle = 0
    
    for i in range(1):
    #for i in range(int(len(path)/1)):
        print(path)
        print(position)
        print(angle*(180/3.14159))
        p = path[i].copy()
        print(p)
            
        dx = (p[1] - position[0] + 1) * pixel_unit_x  # in m
        dy = (position[1] - p[0] + 1) * pixel_unit_y  # in m
            
        if dy != 0:
            angle_of_rotation = math.atan(dx/dy) - angle
        else:
            angle_of_rotation = 0
        
        #print(angle_of_rotation*(180/3.14159))
                
        rate_of_rotation = (2 * (linear_velocity)) / distance_between_wheels
        duration_turn = abs(angle_of_rotation) / rate_of_rotation
        duration_forward = dy/linear_velocity
                
        print(dx, dy)
        #print(" ")
                
        left_speed = 0
        right_speed = 0
                
        steps_turn = int((duration_turn*100) / timestep)
        steps_forward = int((duration_forward*100) / timestep)
    
        print(f"Turning for {steps_turn} steps ({duration_turn}s)")
        print(f"Forward for {steps_forward} steps ({duration_forward}s)")
                    
        if angle_of_rotation < 0:
            left_speed = max_speed
            right_speed = max_speed
        else:
            left_speed = -max_speed
            right_speed = -max_speed
                   
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)
                
        for i in range(steps_turn):
            robot.step(timestep)
    
        left_speed = -max_speed
        right_speed = max_speed
                   
        left_motor.setVelocity(left_speed)
        right_motor.setVelocity(right_speed)
                
        for j in range(steps_forward):
            robot.step(timestep)
                
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)
        
        angle = angle_of_rotation
        
        position[0] = position[0] + (dx/pixel_unit_x - 1)
        position[1] = position[1] - (dy/pixel_unit_y - 1)
        #print(position)
        
        print(" ")

def a_star_search(grid, src, dest):
    if not is_valid(src[0], src[1], ROW, COL) or not is_valid(dest[0], dest[1], ROW, COL):
        print("Source or destination is invalid")
        return [-1]

    if not is_traversable(grid, src[0], src[1]) or not is_traversable(grid, dest[0], dest[1]):
        print("Source or destination is blocked")
        return [-1]

    if is_destination(src[0], src[1], dest):
        print("We are already at the destination")
        return [-1]

    closed_list = [[False for _ in range(COL)] for _ in range(ROW)]
    cell_details = [[Cell() for _ in range(COL)] for _ in range(ROW)]

    i, j = src
    cell_details[i][j].f = 0
    cell_details[i][j].g = 0
    cell_details[i][j].h = 0
    cell_details[i][j].parent_i = i
    cell_details[i][j].parent_j = j

    open_list = []
    heapq.heappush(open_list, (0.0, i, j))
    found_dest = False

    directions = [
        (0, 1), (0, -1), (1, 0), (-1, 0),
        (1, 1), (1, -1), (-1, 1), (-1, -1)
    ]

    while open_list:
        f, i, j = heapq.heappop(open_list)
        closed_list[i][j] = True

        for dir in directions:
            new_i, new_j = i + dir[0], j + dir[1]

            if is_valid(new_i, new_j, ROW, COL) and is_traversable(grid, new_i, new_j) and not closed_list[new_i][new_j]:
                if is_destination(new_i, new_j, dest):
                    cell_details[new_i][new_j].parent_i = i
                    cell_details[new_i][new_j].parent_j = j
                    #print("Destination found")
                    path = trace_path(cell_details, dest)
                    found_dest = True

                # Base movement cost (1 for straight, sqrt(2) for diagonal)
                step_cost = math.sqrt(2) if abs(dir[0]) + abs(dir[1]) == 2 else 1.0

                # Include terrain cost
                g_new = cell_details[i][j].g + step_cost * grid[new_i][new_j]
                h_new = calculate_h_value(new_i, new_j, dest)
                f_new = g_new + h_new

                if cell_details[new_i][new_j].f == float('inf') or cell_details[new_i][new_j].f > f_new:
                    heapq.heappush(open_list, (f_new, new_i, new_j))
                    cell_details[new_i][new_j].f = f_new
                    cell_details[new_i][new_j].g = g_new
                    cell_details[new_i][new_j].h = h_new
                    cell_details[new_i][new_j].parent_i = i
                    cell_details[new_i][new_j].parent_j = j

    if not found_dest:
        print("Failed to find the destination cell")
        return [-1]
    else:
        return path


# Main loop:
# - perform simulation steps until Webots is stopping the controller

def main():

    time.sleep(1)
    
    try:
        while robot.step(timestep) != -1:
            
            path = [-1]

            binary_grid, weighed_grid = get_image_grids();
    
            source, destination = find_start_end(binary_grid)
            path = a_star_search(weighed_grid, source, destination)
            
            if cv2.waitKey(1) & 0xFF == 27:
                break
            
            if path != [-1]:
                follow_path(path)
                
            print(" ")
            
    except KeyboardInterrupt:
        pass
                
if __name__ == "__main__":
    main()
    
                
