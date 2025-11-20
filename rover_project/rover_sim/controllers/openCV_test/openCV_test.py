"""openCV_test controller."""

from controller import Robot
import time
import cv2
import numpy as np
import math
import heapq

# create the Robot instance.
robot = Robot()

# get the time step of the current world.
basic_timestep_ms = int(100)  # e.g., 16 ms
timestep = max(basic_timestep_ms, 1)

camera = robot.getDevice('camera')
camera.enable(timestep)
width = camera.getWidth()
height = camera.getHeight()

ROW = width
COL = height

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

def apply_dist_weight(grid):
    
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

def is_valid(row, col):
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
    print("The Path is:")
    path = []
    row, col = dest
    while not (cell_details[row][col].parent_i == row and cell_details[row][col].parent_j == col):
        path.append((row, col))
        row, col = cell_details[row][col].parent_i, cell_details[row][col].parent_j
    path.append((row, col))
    path.reverse()
    for p in path:
        print("->", p, end=" ")
    print()

def a_star_search(grid, src, dest):
    if not is_valid(src[0], src[1]) or not is_valid(dest[0], dest[1]):
        print("Source or destination is invalid")
        return

    if not is_traversable(grid, src[0], src[1]) or not is_traversable(grid, dest[0], dest[1]):
        print("Source or destination is blocked")
        return

    if is_destination(src[0], src[1], dest):
        print("We are already at the destination")
        return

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

            if is_valid(new_i, new_j) and is_traversable(grid, new_i, new_j) and not closed_list[new_i][new_j]:
                if is_destination(new_i, new_j, dest):
                    cell_details[new_i][new_j].parent_i = i
                    cell_details[new_i][new_j].parent_j = j
                    print("Destination found")
                    trace_path(cell_details, dest)
                    found_dest = True
                    return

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
        return 0
    else:
        return 1


# Main loop:
# - perform simulation steps until Webots is stopping the controller
while robot.step(timestep) != -1:

    image = camera.getImage()
    
    img_array = np.frombuffer(image, np.uint8).reshape((height, width, 4))
    frame = cv2.cvtColor(img_array, cv2.COLOR_BGRA2BGR)
    
    # Warp perspective to be top down
    src_im_pnts = np.float32([[0, 0],[width, 0], [width, height], [0, height]])
    dst_im_pnts = np.float32([[0, 0],[width, 0], [width - width*0.4, height], [0 + width*0.4, height]])
    H = cv2.getPerspectiveTransform(src_im_pnts, dst_im_pnts)
    
    frame_H = cv2.warpPerspective(frame, H, (width, height))
    
    # Fill in blinds spots
    r_blind = np.array([[width - width*0.4, height - 1],[width, height],[width, 0]], np.int32)
    l_blind = np.array([[0, height - 1],[0 + width*0.4, height],[0, 0]], np.int32)
    frame_H = cv2.fillPoly(frame_H, pts=[r_blind], color=(255, 255, 255))
    frame_H = cv2.fillPoly(frame_H, pts=[l_blind], color=(255, 255, 255))
    
    gray = cv2.cvtColor(frame_H, cv2.COLOR_BGR2GRAY)
    blurred = cv2.GaussianBlur(gray, (5, 5), 0)
    _, binary = cv2.threshold(blurred, 100, 255, cv2.THRESH_BINARY_INV)
    
    # Binary grid for line detection
    binary_grid = (cv2.bitwise_not(binary) - 255)
    
    # Weighed grid for adaptability to line resolution
    # farther away
    weighed_grid = apply_dist_weight(binary_grid)
    
    source, destination = find_start_end(binary_grid)
    print("Source:", source, binary_grid[source[0], source[1]])
    print("Destination:", destination, binary_grid[destination[0], destination[1]])
    
    a_star_search(weighed_grid, source, destination)
    
    weighed_array = np.array(weighed_grid, dtype=np.float32)
    frame_weighed = (weighed_array * 255).astype(np.uint8)
    
    cv2.imshow("H-transform Camera", frame_H)
    cv2.imshow('Weighed Camera', frame_weighed)
    
    print(" ")
    #print(weighed_array)
    if cv2.waitKey(1) & 0xFF == 27:
                break
                
    #offset

# Enter here exit cleanup code.
