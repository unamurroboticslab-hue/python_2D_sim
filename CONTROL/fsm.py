import numpy as np
from numpy.typing import NDArray

class Fsm( ):
    
    def __init__(self, rho:np.float64, fm_length:np.int64, wheel_distance:np.float64, wheel_radius:np.float64, max_rot_speed:np.float64, delta_t:np.float64):
        self.rho                             = rho
        self.init_forward_movement_length    = fm_length
        self.forward_movement_noise          = (self.init_forward_movement_length * 0.1) # 10% noise
        self.wheel_distance                  = wheel_distance 
        self.wheel_radius                    = wheel_radius
        self.max_rot_speed                   = max_rot_speed
        self.delta_t                         = delta_t
        
        self.max_forward_output              = 0.7 # max_output in [0.5, 1.0]
        self.max_reverse_output              = 1.0 - self.max_forward_output # max_output in [0.0, 0.5]
        self.is_time_to_move_forward         = True
        self.forward_movement_length         = fm_length
        self.turning_length                  = 0
        self.turning_side_already_computed   = False
        self.output                          = np.zeros(2)

    #  --------------------------------------------------------
    
    def set_random_turn_length( self ):
        # theta is the angle that the epuck chassis has to turn
        theta = self.wrapped_cauchy(mu=0.0, rho=self.rho, size=None)
        
        if theta > 0 :
            self.output = np.array([self.max_reverse_output, self.max_forward_output]) # right turn based on theta sign
        elif theta < 0 :
            self.output = np.array([self.max_forward_output, self.max_reverse_output]) # left turn based on theta sign
        elif theta == 0 :
            self.output = np.array([self.max_forward_output, self.max_forward_output])
            return 0
    
        # vr and vl right and left linear wheel velocity
        vr = (self.output[0] * (2.0 * self.max_rot_speed) - self.max_rot_speed) * self.wheel_radius
        vl = (self.output[1] * (2.0 * self.max_rot_speed) - self.max_rot_speed) * self.wheel_radius
        
        omega = (vr - vl) / self.wheel_distance  # rad/s
        time = abs(theta / omega)
        return int(np.ceil(time / self.delta_t ))

    def wrapped_cauchy(self, mu=0.0, rho=0.5, size=None):
        """
        Sample angles from a Wrapped Cauchy distribution.

        Parameters
        ----------
        mu : float
            Location parameter, in radians.
        rho : float
            Concentration parameter, 0 (brownian) <= rho < 1 (straight).
        size : int or tuple, optional
            Number/shape of samples.

        Returns
        -------
        theta : ndarray
            Samples in [-pi, pi).
        """
        u = np.random.uniform(0, 1, size=size)

        theta = mu + 2 * np.arctan(
            (1 - rho) / (1 + rho) * np.tan(np.pi * (u - 0.5))
        )
        return (theta + np.pi) % (2 * np.pi) - np.pi

    #  --------------------------------------------------------
    
    def turn_to_avoid_obstacle( self ):
        if not self.turning_side_already_computed:
            self.turning_side_already_computed = True
            if( np.random.rand()  > 0.5 ):
                self.output = np.array([self.max_reverse_output, self.max_forward_output])
            else:
                self.output = np.array([self.max_forward_output, self.max_reverse_output])
        return self.output
        
    #  --------------------------------------------------------

    def check_for_collisions( self, ir_readings: NDArray[np.float64] ):
        index = [3,4]
        ir = np.delete(ir_readings, index)
        for i in ir:
            if not i < 0.1:
                return False
        # At this point we can say there is no collisions
        self.turning_side_already_computed = False
        return True
    
    #  --------------------------------------------------------
    
    def move_forward(self ):
        self.output = np.array([self.max_forward_output, self.max_forward_output])
        self.forward_movement_length -= 1
        if self.forward_movement_length < 0 :
            self.is_time_to_move_forward = False
            self.turning_length = self.set_random_turn_length( )
        return self.output
            
    #  --------------------------------------------------------
    
    def turn_on_spot( self ):
        self.turning_length = self.turning_length - 1 
        if self.turning_length < 0:
            self.is_time_to_move_forward = True
            self.reset()
        return self.output
            
    #  --------------------------------------------------------
    
    def reset ( self ):
        self.forward_movement_length = self.init_forward_movement_length + (np.random.randint(2.0*self.forward_movement_noise) - self.forward_movement_noise)

    #  --------------------------------------------------------
    
    def update ( self, ir_readings: NDArray[np.float64]):
        if( self.check_for_collisions( ir_readings ) ):
            if self.is_time_to_move_forward :
                return self.move_forward( )
            else:
                return self.turn_on_spot( )
        else:
            return self.turn_to_avoid_obstacle( )