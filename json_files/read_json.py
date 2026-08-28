import json
import numpy as np
from WORLD.epuck import *
from WORLD.shapes import *

# *************************************************************************
# ***************************** GENERAL ***********************************
# *************************************************************************
def read_general (file_name: str ):
    num_trials       = 0
    num_iterations   = 0 
    seed_from_file   = 0
    delta_t          = 0.0
    try:
        with open(file_name, 'r') as file:
            data = json.load(file)
            for k, v in data["experiment"][0]["duration"].items():
                if k == "num_trials":
                    num_trials = int(v)
                elif k == "num_iterations":
                    num_iterations = int(v)
                elif k == "seed":
                    seed_from_file = int(v)
                elif k == "delta_t(ms)":
                    delta_t =  float(v)
    except FileNotFoundError:
        print(f"Error: (read_general) The file '.json' was not found in {file_name}")
    return num_trials, num_iterations, seed_from_file, delta_t

# *************************************************************************
# ***************************** ARENA *************************************
# *************************************************************************
def read_arena (file_name: str):
    ring_arena    = []
    square_arena  = []
    try:
        with open(file_name, 'r') as file:
            data         = json.load(file)
            for k, v in data["experiment"][1]["arena"].items():    
                if k == "perimetral round wall [x,y,z,radius,height,rx,ry,rz,floor_tile_xsize,floor_tile_ysize,colour]":
                    if np.any(v):
                        for n in range(len(v)):
                            ring_arena.append(Ring_arena(v[n][0:3], v[n][3], v[n][4], v[n][5:8], v[n][8:10], v[n][10:13]))
                elif k == "perimetral square wall [x,y,z,l,w,h,rx,ry,rz,floor_tile_xsize,floor_tile_ysize,colour]":
                    if np.any(v):
                        for n in range(len(v)):
                            square_arena.append(Square_arena(v[n][0:3], v[n][3:6], v[n][6:9], v[n][9:11], v[n][11:14]))
    except FileNotFoundError:
        print(f"Error: (read_arena) The file '.json' was not found in {file_name}")
    if ring_arena:
        return ring_arena
    elif square_arena:
        return square_arena
    else:
        return list()
    
# *************************************************************************
# **************************** CYLINDER ***********************************
# *************************************************************************
def read_cylinder (file_name: str):
    cylinder = []    
    try:
        with open(file_name, 'r') as file:
            data        = json.load(file)   
            for k, v in data["experiment"][2]["round_obstacle"].items():
                if k == "[x,y,z,radius,height,rx,ry,rz,colour]":
                    if np.any(v):
                        for n in range(len(v)):
                            cylinder.append(Cylinder(v[n][0:3], v[n][3], v[n][4], v[n][5:8], v[n][8:11]))
    except FileNotFoundError:
        print(f"Error: (read_cylinder) The file '.json' was not found in {file_name}")
    return cylinder

# *************************************************************************
# ***************************** CUBOID ************************************
# *************************************************************************
def read_cuboid (file_name: str ):
    cuboid = []
    try:
        with open(file_name, 'r') as file:
            data        = json.load(file)
            for k, v in data["experiment"][3]["cuboid_obstacle"].items():
                # print(k)
                if k == "[x,y,z,l,w,h,rx,ry,rz,colour]":
                    if np.any(v):
                        for n in range(len(v)):
                            cuboid.append(Cuboid(v[n][0:3], v[n][3:6], v[n][6:9], v[n][9:12]))
    except FileNotFoundError:
        print(f"Error: (read_cuboid) The file '.json' was not found in {file_name}")
    return cuboid
                
# *************************************************************************
# ***************************** EPUCK *************************************
# *************************************************************************
def read_robot (file_name: str, delta_t: float):
    epuck = [] 
    try:
        with open(file_name, 'r') as file:
            data        = json.load(file)
            for k, v in data["experiment"][4]["e_pucks"].items():
                if k == "[x,y,z,rx,ry,rz,colour]":
                    if np.any(v):
                        v = np.array(v)
                        for id in range(len(v)):
                            epuck.append(Epuck_robot(id, v[id][0:3], v[id][3:6], v[id][6:9], np.zeros(2), delta_t ))
                    
    except FileNotFoundError:
        print(f"Error: (read_robot) The file '.json' was not found in {file_name}")
    return epuck
