import numpy as np
from WORLD.shapes import Cylinder as Cylinder, Ring_arena as Ring_arena, Square_arena as Square_arena

class Fl_sensors():

    def __init__ ( self, offset: float, **kwargs ):
        self.nb_sensors = 1
        self.offset     = offset
        self.fl_reading = 0
        self.fl_pos     = np.zeros(3) 
        super().__init__(**kwargs)
    
    def reset_fl_sensors( self ):
        self.fl_reading = 0
        
    def compute_fl_reading(self, epuck: Cylinder, arena: list):
        self.fl_pos[0] = epuck.pos[0] + self.offset * np.cos(epuck.rot[2])
        self.fl_pos[1] = epuck.pos[1] + self.offset * np.sin(epuck.rot[2])
        self.fl_pos[2] = epuck.pos[2]
        floor_local = arena[0].R.T @ (self.fl_pos - arena[0].pos)
        # Origin in the arena left/low corner
        floor_local[0] += (arena[0].dim[0]*0.5)
        floor_local[1] += (arena[0].dim[1]*0.5)
        col = int(np.floor(floor_local[0] / arena[0].tile_xy_size[0]))
        row = int(np.floor(floor_local[1] / arena[0].tile_xy_size[1]))
        self.fl_reading = arena[0].floor_map[row][col]
        # print(self.fl_reading)
            