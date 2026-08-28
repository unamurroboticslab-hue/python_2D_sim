import numpy as np
from numpy.typing import NDArray
from WORLD.shapes import Cuboid as Cuboid, Cylinder as Cylinder, Diff_drive_robot as Diff_drive_robot, Ring_arena as Ring_arena, Square_arena as Square_arena

class Ir_sensors():

    def __init__ ( self, **kwargs ):
        self.nb_sensors         = 8
        self.ir_range           = 0.04
        self.ir_ray_full_length = 0.077  # self.ir_range + self.robot_radius   
        self.noise_level        = 1.0
        self.max_ir_reading     = 4095.0
        self.ir_angle           = np.array([0.3, 0.8, (np.pi * 0.5), 2.64, -2.64, -(np.pi * 0.5), -0.8, -0.3])
        self.ir_angle_in2pi     = np.array([0.3, 0.8, (np.pi * 0.5), 2.64, 3.64, 4.71, 5.48, 5.98])
        self.ir_reading         = np.zeros(self.nb_sensors)
        self.ir_distance        = np.zeros(self.nb_sensors)
        self.ray_end_pos        = np.zeros((self.nb_sensors, 2))
        self.abs_ir_angle_in2pi = np.zeros(self.nb_sensors)
        super().__init__(**kwargs)
                    
    def reset_ir_ray_distance( self, epuck: Cylinder ):
        for ir in range( len(self.ir_distance) ):
            self.ir_distance[ir] = self.ir_range
            self.compute_ir_ray_end_pos( epuck, ir )

    def update_ir_sensors( self ):
        self.compute_ir_reading ( )
        self.add_ir_noise( )
    
    def compute_ir_reading( self ):
        for ir in range( self.nb_sensors ):
            self.ir_reading[ir] = -1
            if (self.ir_distance[ir] > 0.03 and self.ir_distance[ir] <= 0.04):
                self.ir_reading[ir] = -20600 * self.ir_distance[ir] + 924
            elif ( self.ir_distance[ir] > 0.02 and self.ir_distance[ir] <= 0.03):
                self.ir_reading[ir] = -37000 * self.ir_distance[ir] + 1416
            elif ( self.ir_distance[ir] > 0.01 and self.ir_distance[ir] <= 0.02):
                self.ir_reading[ir] = -153500 * self.ir_distance[ir] + 3746
            elif ( self.ir_distance[ir] > 0.005 and self.ir_distance[ir] <= 0.01):
                self.ir_reading[ir] = -252600 * self.ir_distance[ir] + 4737
            elif ( self.ir_distance[ir] >= 0.0 and self.ir_distance[ir] <= 0.005 ):
                self.ir_reading[ir] = -124200 * self.ir_distance[ir] + 4095
    
    def add_ir_noise( self ):
        for ir in range( self.nb_sensors ):
            if( self.ir_reading[ir] == -1.0 ):
                # just background noise
                self.ir_reading[ir] = np.random.randint(0, 150) * self.noise_level
            else:
                noise = int(np.random.normal(0.0, 50.0)) * self.noise_level
                self.ir_reading[ir] += noise
                if( self.ir_reading[ir] > self.max_ir_reading ):
                    self.ir_reading[ir] = self.max_ir_reading
                elif ( self.ir_reading[ir] < 0.0 ):
                    self.ir_reading[ir] = 0.0
            self.ir_reading[ir] /= float(self.max_ir_reading)
        
    def compute_ir_ray_end_pos( self, epuck: Cylinder, ir: int ):
        self.abs_ir_angle_in2pi[ir] = self.ir_angle_in2pi[ir] + epuck.rot[2] # + self.ir_angle[ir]
        if ( self.abs_ir_angle_in2pi[ir]  >= (2.0 * np.pi) ) :
            self.abs_ir_angle_in2pi[ir]  -= (2.0 * np.pi)
        # elif ( self.abs_ir_angle_in2pi[ir]  < 0.0 ) :
        #     self.abs_ir_angle_in2pi[ir]  += (2.0 * np.pi)
        self.ray_end_pos[ir][0] = epuck.pos[0] + (self.ir_ray_full_length * np.cos(self.abs_ir_angle_in2pi[ir]))
        self.ray_end_pos[ir][1] = epuck.pos[1] + (self.ir_ray_full_length * np.sin(self.abs_ir_angle_in2pi[ir]))
        # print(f"{ir} {self.ray_end_pos[ir,]}")


    # ************************************************************************************
    # These are the functions that compute IR distance to cylidrical objects
    # ************************************************************************************
    def update_ir_ray_dist_cyl(self, robot: Cylinder, obj: Cylinder, rob_target_dist: float ):
        # Theta is the angle of the object wrt the robot (self)
        # gamma is the length of the tangent from robot(self) to cylinder base
        theta = np.arctan2(obj.pos[1] - robot.pos[1], obj.pos[0] - robot.pos[0])
        if theta < 0:
            theta = (2.0*np.pi) + theta
        theta = theta - robot.rot[2]
        if theta < 0:
            theta = (2.0*np.pi) + theta
        gamma = np.arcsin( obj.radius/(rob_target_dist + (robot.radius + obj.radius)) )
        
        # Here I check which ir falls within the sector [lower_bound ; upper_bound]
        # facing and potentially hitting the object
        upper_bound = theta + gamma
        lower_bound = theta - gamma
        for ir in range( self.nb_sensors ):
            alpha_angle = None
            if upper_bound <= (2.0 * np.pi) and lower_bound >= 0.0 :
                if upper_bound >= self.ir_angle_in2pi[ir] and lower_bound <= self.ir_angle_in2pi[ir]:
                    alpha_angle = np.absolute(theta - self.ir_angle_in2pi[ir])
            elif lower_bound < 0.0 :
                if upper_bound >= self.ir_angle_in2pi[ir] or ((2.0*np.pi)+lower_bound) <= self.ir_angle_in2pi[ir]:
                    alpha_angle = np.absolute(theta - self.ir_angle_in2pi[ir])
            elif upper_bound > (2.0 * np.pi) :
                if (upper_bound-(2.0 * np.pi)) >= self.ir_angle_in2pi[ir] or lower_bound <= self.ir_angle_in2pi[ir]:
                    alpha_angle = np.absolute(theta - self.ir_angle_in2pi[ir])
        
            if alpha_angle is not None:
                dist = self.ir_range
                if alpha_angle < 0.01:
                    dist = rob_target_dist # - (robot.radius + obj.radius)
                else:
                    dist = self.compute_segment_circle_distance(robot, obj, ir, rob_target_dist, alpha_angle)
                
                if( dist > self.ir_range) :
                    print(f"In compute_dist_to_cylinder - ERROR dist[{ir}] = {dist}")
                elif ( dist < self.ir_distance[ir] ):
                    self.ir_distance[ir] = dist

    def compute_segment_circle_distance(self, robot: Cylinder, obj: Cylinder, ir: int, rob_target_dist: float, alpha_angle: float): 
        a1_side = np.linalg.norm(self.ray_end_pos[ir,] - obj.pos[0:2]) 
        if a1_side > obj.radius :
            return self.ir_range * 0.95
        phi_value = np.around((np.sin(alpha_angle)/a1_side) * (rob_target_dist+(robot.radius + obj.radius)), 2)
        if( phi_value > 1.0 ):
            phi_value = 1.0
        elif ( phi_value < 0.0 ):
            phi_value = 0.0
        beta_angle = np.around(np.pi - np.arcsin( phi_value ), 2)
        gamma_angle = np.arcsin( (a1_side/obj.radius) * np.sin(beta_angle) )
        miu_angle = np.pi - (beta_angle + gamma_angle)
        g_side = (obj.radius/np.sin(beta_angle)) * np.sin(miu_angle)
        return self.ir_ray_full_length - g_side - robot.radius    
    # # ************************************************************************************
    # # ************************************************************************************

    # # ************************************************************************************
    # # This is the function that computes IR distance to ring arena
    # # ************************************************************************************
    def update_ir_ray_dist_ring( self, robot: Cylinder, ring_arena: Ring_arena, rob_arena_centre_dist: float ):
        for ir in range( self.nb_sensors ):
            dist = self.ir_range
            if np.linalg.norm(self.ray_end_pos[ir,] - ring_arena.pos[0:2]) > ring_arena.radius:
                theta = np.arctan2(robot.pos[1] - ring_arena.pos[1], robot.pos[0] - ring_arena.pos[0])
                if (theta < 0):
                    theta = (np.pi*2.0) + theta

                if np.around(self.abs_ir_angle_in2pi[ir], 4) == np.around(theta, 4) :
                    rob_arena_centre_dist = np.linalg.norm(robot.pos - ring_arena.pos)
                    dist = np.around(ring_arena.radius - rob_arena_centre_dist, 4) - robot.radius 
                else:
                    if self.abs_ir_angle_in2pi[ir] < theta: 
                        compl_alpha = theta - self.abs_ir_angle_in2pi[ir]
                    else: 
                        compl_alpha = self.abs_ir_angle_in2pi[ir] - theta
                    alpha = np.pi - compl_alpha
                    
                    beta = np.arcsin((np.sin(alpha) * rob_arena_centre_dist)/ring_arena.radius)
                    if beta < 0:
                        beta = (2.0 * np.pi) + beta
                    gamma = np.pi - beta - alpha
                    dist = ((np.sin(gamma) * ring_arena.radius)/ np.sin(alpha)) - robot.radius
                    if( dist > self.ir_range) :
                        print(f"In compute_dist_to_perimetral_wall - ERROR dist = {dist}")
                    elif ( dist < self.ir_distance[ir] ):
                        self.ir_distance[ir] = dist
    # # ************************************************************************************
    # # ************************************************************************************
    def update_ir_ray_dist_cuboid (self, robot: Cylinder, cub: Cuboid):
        # bearing of the cuboid wrt the robot facing direction
        theta = np.arctan2(cub.pos[1] - robot.pos[1], cub.pos[0] - robot.pos[0])
        if (theta < 0):
            theta = (np.pi*2.0) + theta
        bearing = theta - robot.rot[2]
        if (bearing < 0):
            bearing = (2.0*np.pi) + bearing
        
        # compute interval within which irs can detect object
        inf_bound = bearing - (np.pi * 0.3) # bearing - 60 degrees
        if(inf_bound < 0.0 ):
            inf_bound = (np.pi*2) + inf_bound
        sup_bound = bearing + (np.pi * 0.3) # bearing + 60 degrees
        if( sup_bound > (np.pi*2)):
            sup_bound = sup_bound - (np.pi*2)
    
        # check which ir falls in target interval around bearing
        for ir in range( self.nb_sensors ):
            if( sup_bound > inf_bound ):
                if ( (inf_bound < self.ir_angle_in2pi[ir]) and (sup_bound > self.ir_angle_in2pi[ir]) ):
                    self.update_ir_ray_dist_walls(robot.radius, cub, ir, robot.pos[0:2], self.ray_end_pos[ir])
            else:
                if ( (inf_bound < self.ir_angle_in2pi[ir]) or (sup_bound > self.ir_angle_in2pi[ir]) ):
                    self.update_ir_ray_dist_walls(robot.radius, cub, ir, robot.pos[0:2], self.ray_end_pos[ir])
    
    # **********************************************************************************************
    # The following are the functions computing IR distance to 
    # the sides of a polyhedron (square arena or cuboid)
    # ***********************************************************************************************
    def update_ir_ray_dist_walls (self, robot_radius: int, cub: Cuboid, ir: int, C: NDArray[np.float64], D: NDArray[np.float64]):
        for i in range(len(cub.coorners_xy_coord)):
            A = cub.coorners_xy_coord[i%4][0:2]
            B = cub.coorners_xy_coord[(i+1)%4][0:2]
            if self.segments_intersect( A, B, C, D) :
                upper = (A[0] - D[0]) * (D[1] - C[1]) - (A[1] - D[1]) * (D[0] - C[0])
                down  = (A[0] - B[0]) * (D[1] - C[1]) - (A[1] - B[1]) * (D[0] - C[0])
                t = upper/down
                x = A[0] + t * (B[0] - A[0])
                y = A[1] + t * (B[1] - A[1])
                dist = np.abs(np.linalg.norm(C[0:2] - np.array([x, y])) - robot_radius)
                if ( dist < self.ir_distance[ir] ):
                    self.ir_distance[ir] = dist
                break
    
    def segments_intersect(self, p1, q1, p2, q2):
        # True if segments p1-q1 e p2-q2 intersect
        o1 = self.orientation(p1, q1, p2)
        o2 = self.orientation(p1, q1, q2)
        o3 = self.orientation(p2, q2, p1)
        o4 = self.orientation(p2, q2, q1)

        # General case
        if o1 != o2 and o3 != o4:
            return True
        # Special cases (collinearity)
        if o1 == 0 and self.on_segment(p1, p2, q1):
            return True
        if o2 == 0 and self.on_segment(p1, q2, q1):
            return True
        if o3 == 0 and self.on_segment(p2, p1, q2):
            return True
        if o4 == 0 and self.on_segment(p2, q1, q2):
            return True
        return False

    def orientation(self, p, q, r): 
        val = (q[1] - p[1]) * (r[0] - q[0]) - (q[0] - p[0]) * (r[1] - q[1])
        eps = 1e-9
        if abs(val) < eps:
            return 0
        return 1 if val > 0 else -1
    
    def on_segment(self, p, q, r):
        # Check whether q lies on the segment pr.
        # Assume that p, q and r are collinear.
        return (min(p[0], r[0]) <= q[0] <= max(p[0], r[0]) and min(p[1], r[1]) <= q[1] <= max(p[1], r[1]))