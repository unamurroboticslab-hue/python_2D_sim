import numpy as np


class Comm ():
    
    def __init__ ( self ):
        self.opinion = 0
        
    def reset_comm (self, opinion ):
        self.opinion = opinion
        
    def update_comm (self, epuck: Cylinder  ):
        if(epuck.COMM.opinion == 1):
            self.opinion = 2
        