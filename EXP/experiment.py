import numpy as np

from json_files.read_json import read_arena
from json_files.read_json import read_cylinder
from json_files.read_json import read_cuboid
from json_files.read_json import read_robot

class Exp( ):
    
    def __init__ (self, json_file: str, num_trials: int, num_iterations: int,  delta_t: float ):
        self.arena                          = read_arena (json_file )
        self.cylinders                      = read_cylinder( json_file ) 
        self.cuboids                        = read_cuboid( json_file )
        self.epucks                         = read_robot(json_file, (delta_t*0.001) )
        self.num_trials                     = num_trials
        self.num_iterations                 = num_iterations
        self.trial                          = 0
        self.iter                           = 0

    def init_all_trials( self ):
        self.trial = 0
    
    def init_single_trial( self ):
        for index, ep in enumerate(self.epucks): 
            np.copyto(ep.pos, ep.init_pos )
            np.copyto(ep.rot, ep.init_rot )
            ep.FSM.reset( )
        self.arena[0].build_floor_map() 
        self.update_sensors( )
        self.iter = 0
        
    def finalise_single_trial( self ):
        if( self.iter >= self.num_iterations):
            self.trial = self.trial + 1
            return False
        else:
            return True
        
    
    def finalise_all_trials( self ):
        if( self.trial == self.num_trials):
            return False
        else:
            return True
    
    def engine( self, trial_id ):
        self.init_single_trial( )
        while ( self.finalise_single_trial() ):
            self.update_positions( )
            self.update_sensors( )
        return trial_id,  self.trial, self.iter

    def update_positions( self ):
        for ep in self.epucks:    
            ep.make_movement( np.array(ep.FSM.update( ep.IR.ir_reading )))
            # ep.make_movement( np.array([0.6, 0.6]))

    def update_sensors( self ):
        for ep in (self.epucks): 
            ep.reset_sensors( )
        
        for ep in (self.epucks): 
            ep.update_sensors( self.epucks, self.arena, self.cylinders, self.cuboids )
        
        self.iter += 1