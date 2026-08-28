import numpy as np
from numpy.typing import NDArray
from SENSORS.ir_sensors import Ir_sensors
from SENSORS.fl_sensors import Fl_sensors
from SENSORS.communication import Comm
from WORLD.shapes import *
from CONTROL.fsm import *

class Epuck_robot( Diff_drive_robot ):

    def __init__ ( self, id: np.int64, pos: NDArray[np.float64], rot: NDArray[np.float64], colour: NDArray[np.float64], linear_vel: NDArray[np.float64], delta_t: float ):
        # Epuck dimensions in meters
        self.wheel_distance         = 0.052 
        self.wheel_radius           = 0.0205
        self.robot_radius           = 0.037 
        self.robot_height           = 0.055
        self.max_rot_speed          = 2.0 * np.pi
        self.communication_distance = 0.3 
        
        super().__init__(id=id, 
                        pos=pos, 
                        rot=rot, 
                        linear_vel = linear_vel,
                        wheel_distance = self.wheel_distance, 
                        wheel_radius = self.wheel_radius, 
                        radius = self.robot_radius, 
                        height = self.robot_height, 
                        max_rot_speed = self.max_rot_speed,
                        colour = colour, 
                        delta_t = delta_t )
        self.IR  = Ir_sensors()
        self.FL  = Fl_sensors( self.robot_radius*0.9 )
        self.COMM = Comm()
        self.FSM = Fsm(0.8, 40, self.wheel_distance, self.wheel_radius, self.max_rot_speed, self.delta_t )
        
    def reset_sensors( self ):
        # Here we do all resetting for whatever stype of sensors of robot self
        self.IR.reset_ir_ray_distance( self )
        self.FL.reset_fl_sensors( )
        # self.COMM.reset_comm( )
    
    # ************************************************************************************
    # Update of all sensors and communication devices
    # ************************************************************************************
    def update_sensors( self, epucks_list: list, arena: list, cylinders: list, cuboids: list ):
        # Here we first update the ir ray distance to all objects in the arena
        # The we update the IR sensors readings
        self.robot_robot_interactions_including_communication( epucks_list )
        self.robot_arena_walls_interactions( arena )
        self.robot_cylinder_interactions( cylinders )
        self.robot_cuboid_interactions( cuboids )
        self.IR.update_ir_sensors( )
        
        # Here we update the floor sensor readings
        self.FL.compute_fl_reading( self, arena )
    
    # ************************************************************************************
    # Update of the ray distance with respect to other robots
    # Update robot-robot communication signals (NOT DONE YET)
    # ************************************************************************************    
    def robot_robot_interactions_including_communication( self, epucks_list: list ):
        index = epucks_list.index(self) # This is the index in the epucks_list of robot epuck
        list_length = len(epucks_list)
        if(index < (list_length-1) ):
            for other in range(index+1, list_length, 1):
                rob_rob_dist = np.linalg.norm(self.pos - epucks_list[other].pos) - (self.radius + epucks_list[other].radius)
                if rob_rob_dist < 0.0:
                    print(f"COLLISION !!! Robot [{index}] and robot [{other}] are colliding - resolve collisions")
                else:
                    if rob_rob_dist < self.communication_distance:
                        self.COMM.update_comm ( epucks_list[other] )
                        epucks_list[other].COMM.update_comm ( self )
                    
                    if rob_rob_dist < self.IR.ir_range :
                        self.IR.update_ir_ray_dist_cyl(self, epucks_list[other], rob_rob_dist)
                        epucks_list[other].IR.update_ir_ray_dist_cyl(epucks_list[other], self, rob_rob_dist)
    
    # ************************************************************************************
    # Update of the ray distance with respect to other arena walls
    # ************************************************************************************
    def robot_arena_walls_interactions( self, arena: list ):
        if len(arena):
            if isinstance(arena[0], Ring_arena):
                rob_arena_centre_dist = np.linalg.norm(self.pos - arena[0].pos)
                in_out_dist = np.around( arena[0].radius - (rob_arena_centre_dist + self.radius), 2)
                if  in_out_dist > 0 :
                    if in_out_dist < self.IR.ir_range :
                        self.IR.update_ir_ray_dist_ring(self, arena[0], rob_arena_centre_dist )
                else:
                    print(f"COLLISION !!! The robot in [{self.pos[0]}, {self.pos[1]}] is outside the ring arena - resolve problem")
            elif isinstance(arena[0], Square_arena):  # Here we compute di ir of epuck with respect to square arena walls
                # Rotation (Z axis) and translation of robot position in square arena coordinates
                robot_local = arena[0].R.T @ (self.pos - arena[0].pos)
                # Distances of robot postion to square areana walls
                d_left    = robot_local[0] + arena[0].dim[0]*0.5
                d_right   = arena[0].dim[0]*0.5 - robot_local[0]
                d_front   = robot_local[1] + arena[0].dim[1]*0.5
                d_back    = arena[0].dim[1]*0.5 - robot_local[1]
                near_wall = (d_left < self.IR.ir_ray_full_length or d_right < self.IR.ir_ray_full_length or d_front < self.IR.ir_ray_full_length or d_back < self.IR.ir_ray_full_length)
                radius = self.radius
                collision_to_wall = (d_left < radius or d_right < radius or d_front < radius or d_back < radius)
                # check which ir falls in target interval around bearing and update IR distance
                if near_wall:
                    for ir in range( self.IR.nb_sensors ):
                        self.IR.update_ir_ray_dist_walls(self.radius, arena[0], ir, self.pos[0:2], self.IR.ray_end_pos[ir])
                elif collision_to_wall:
                    print(f"COLLISION !!! The robot in [{self.pos[0]}, {self.pos[1]}] is outside the square arena - resolve problem")
                    
                    
    # ************************************************************************************
    # Update of the ray distance with respect to cylinders
    # ************************************************************************************
    def robot_cylinder_interactions(self, cylinders: list):
        for cyl in cylinders:
            rob_cylinder_dist = np.linalg.norm(self.pos - cyl.pos) - (cyl.radius + self.radius)
            if rob_cylinder_dist < 0:
                print(f"COLLISION !!! The robot in [{self.pos[0]}, {self.pos[1]}] is colliding with cylinder {cylinders.index(cyl)}")  
            elif rob_cylinder_dist < self.IR.ir_range :
                self.IR.update_ir_ray_dist_cyl(self, cyl, rob_cylinder_dist )

    # ************************************************************************************
    # Update of the ray distance with respect to cuboid
    # ************************************************************************************
    def robot_cuboid_interactions( self, cuboids: list):
        for cub in cuboids:
            dist = cub.dist_cuboid_robot( self )
            if  dist < (self.radius-0.0005)**2:
                print(f"COLLISION !!! The robot in [{self.pos[0]}, {self.pos[1]}] is colliding with cuboid {cuboids.index(cub)} - dist = {np.sqrt(dist)}")
            elif dist < self.IR.ir_ray_full_length**2:
                self.IR.update_ir_ray_dist_cuboid(self, cub )
    
    
    
    def draw(self):
        super().draw ()
        glPushMatrix()
        glTranslatef(self.pos[0], self.pos[2], self.pos[1])    
        # ---- Draw epuck headings on the cylinder upper side ----
        #Rotation (headings) of the Diff drive robot body    
        x = self.radius * np.cos(self.rot[2])
        z = self.radius * np.sin(self.rot[2])
        glDisable(GL_LIGHTING)
        glLineWidth(3.0)
        glBegin(GL_LINES)
        glColor3f(1.0, 1.0, 0.0)
        glVertex3f(0.0, self.height + 0.001, 0.0)
        glVertex3f(x, self.height + 0.001, z)
        glEnd()
        glLineWidth(1.0)    
        glEnable(GL_LIGHTING)
        
        # ---- Draw robot ir sensors rays ----
        new_ir_angle = np.zeros(self.IR.nb_sensors)
        full_lenght  = np.zeros(self.IR.nb_sensors)
        for ir in range(self.IR.nb_sensors):
            new_ir_angle[ir] = self.rot[2] + self.IR.ir_angle[ir]
            if new_ir_angle[ir] < 0.0:
                new_ir_angle[ir] += 2.0*np.pi
            elif new_ir_angle[ir] > (2.0 * np.pi):
                new_ir_angle[ir] -= (2.0 * np.pi)
            full_lenght[ir] = self.radius + self.IR.ir_distance[ir]
            
            # print(f"full_lenght[{ir}]=full_lenght distance[{ir}]={self.distance}")
            
            x = full_lenght[ir] * np.cos(new_ir_angle[ir])
            z = full_lenght[ir] * np.sin(new_ir_angle[ir])
            # print(f"R[{ir}] x = {x}, y = {z}")
            # Irot = {self.rot[2]}, ir_angle[ir] = {self.IR.ir_angle[ir]}, 
            glDisable(GL_LIGHTING)
            glLineWidth(3.0)
            glColor3f(1.0, 0.0, 0.0)
            glBegin(GL_LINES)
            glVertex3f(0.0, self.height - 0.002, 0.0)
            glVertex3f(x, self.height - 0.002, z)
            glEnd()
            glLineWidth(1.0)    
            glEnable(GL_LIGHTING)
        glPopMatrix()

    
if __name__ == "__main__" :
    rob = Epuck_robot(0, np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(2), 0.1)