import numpy as np
from numpy.typing import NDArray

from OpenGL.GL import *
from OpenGL.GLU import *

class Shapes ():
    def __init__ ( self, pos: NDArray[np.float64], dim: NDArray[np.float64], rot: NDArray[np.float64], colour: NDArray[np.float64] ):
        self.pos    = pos # pos[0] = x, pos[1] = y pos[2] = z
        self.dim    = dim
        self.rot    = rot # in RADIANT : rot[0] = roll-rx, rot[1] = pitch-ry rot[2] = yaw-rz
        self.rot[0] = 0.0 # Rotations on the x axis are not allowed yet
        self.rot[1] = 0.0 # Rotations on the y axis are not allowed yet
        # 3x3 Rotation matrix (Z axis) 
        self.R      = np.array([[np.cos(self.rot[2]), -np.sin(self.rot[2]), 0.0], [np.sin(self.rot[2]), np.cos(self.rot[2]), 0.0], [0, 0, 1]])
        
        self.colour = colour # colour[0] = RED in [0,1],  
                            # colour[1] = GREEN in [0,1], 
                            # colour[2] = BLUE in [0,1], 
    
class Cylinder(Shapes):
    def __init__ (self, pos: NDArray[np.float64], radius: np.float64, height: np.float64, rot: NDArray[np.float64], colour: NDArray[np.float64] ):
        super().__init__(pos, np.array([radius*2.0, radius*2.0, 0.0]), rot, colour )
        self.radius = radius
        self.height = height

    def draw (self, slices=64):
        glPushMatrix()
        # ---- Trslate the cylinder body ----
        glTranslatef(self.pos[0], self.pos[2], self.pos[1]) 
        #Rotation of the cylinder body
        DEG_rot = np.rad2deg(self.rot) # from RADIANTS to DEGREES
        glRotatef(DEG_rot[0], 1.0, 0.0, 0.0)
        glRotatef(DEG_rot[1], 0.0, 0.0, 1.0)
        glRotatef(DEG_rot[2], 0.0, 1.0, 0.0)

        glColor3f(self.colour[0], self.colour[1], self.colour[2])  
        step = 2 * np.pi / slices
        # ---- Cylinder body ----
        glBegin(GL_QUAD_STRIP)
        for i in range(slices + 1):
            a = i * step
            x = np.cos(a)
            z = np.sin(a)
            glNormal3f(x, 0, z)
            glVertex3f(self.radius * x, 0.0, self.radius * z)
            glVertex3f(self.radius * x, self.height, self.radius * z)
        glEnd()
        
        # ---- Lower side ----
        glNormal3f(0, -1, 0)
        glBegin(GL_TRIANGLE_FAN)
        glVertex3f(0, 0, 0)
        for i in range(slices + 1):
            a = -i * step
            glVertex3f(self.radius * np.cos(a), 0.0, self.radius * np.sin(a))
        glEnd()
        # ---- Upper side ----
        glNormal3f(0, 1, 0)
        glBegin(GL_TRIANGLE_FAN)
        glVertex3f(0, self.height, 0)
        for i in range(slices + 1):
            a = i * step
            glVertex3f(self.radius * np.cos(a), self.height, self.radius * np.sin(a))
        glEnd()
        glPopMatrix()

class Diff_drive_robot(Cylinder):
    def __init__(self, id: int, pos: NDArray[np.float64], rot: NDArray[np.float64], linear_vel: NDArray[np.float64], wheel_distance: np.float64, wheel_radius: np.float64, radius: np.float64, height: np.float64, max_rot_speed: np.float64, colour: NDArray[np.float64], delta_t: float ):
        super().__init__ (pos, radius, height, rot, colour )
        self.id                  = id
        self.init_pos            = np.zeros(3)
        self.init_rot            = np.zeros(3)
        self.old_pos             = np.zeros(3)
        self.old_rot             = np.zeros(3)
        self.linear_vel          = linear_vel # [0] left wheel - [1] right wheel 
        self.delta_t             = delta_t
        self.max_rot_speed       = max_rot_speed
        
        np.copyto(self.init_pos, pos )
        np.copyto(self.init_rot, rot )
        np.copyto(self.old_pos,  pos )
        np.copyto(self.old_rot,  rot )
        
        self.wheel_distance      = wheel_distance 
        self.wheel_radius        = wheel_radius

        self.pos_noise            = 0.0 #0.01
        self.rot_noise            = 0.0 #np.pi/360.0 #  about 0.0087
        self.vel_noise            = 0.0
    
    def add_noise( self, element: NDArray[np.float64], noise_level: np.float64, high_threshold: np.float64, low_threshold: np.float64):
        for i in range(len(element)):
            element[i] += 2.0 * np.random.rand() * noise_level - noise_level
            if( element[i] > high_threshold ):
                element[i] = high_threshold 
            elif ( element[i] < low_threshold ):
                element[i] = low_threshold
    
    def update_old_pos_rot( self ):
        np.copyto(self.old_pos, self.pos )
        np.copyto(self.old_rot, self.rot )
                
    def make_movement(self, to_motors: NDArray[np.float64]):
        self.update_old_pos_rot()
        # self.add_noise( to_motors, self.vel_noise, 1.0, 0.0)
        self.move( to_motors )
        # self.add_noise( self.pos, self.pos_noise, 1.0, 0.0)
        # self.add_noise( self.rot, self.rot_noise, 2.0*np.pi, 0.0)
                
    def move( self, to_motors: NDArray[np.float64] ):
        rot_speed = np.zeros(2)
        for i in range(len(to_motors)):
            # wheel rotation speed set between [-2PI, 2PI]
            rot_speed[i] = (to_motors[i] * (2.0 * self.max_rot_speed)) - self.max_rot_speed 
            # print( f" rot_speed[{i}] = {rot_speed[i]}" )
            
        # Set linear velocity from wheels' rotational speed
        for i in range (len(self.linear_vel)):
            self.linear_vel[i] = np.around(rot_speed[i] * self.wheel_radius,2)
            # print( f"lin_vel[{i}] = {self.linear_vel[i]}" )
        
        if ( self.linear_vel[0] != self.linear_vel[1] ):
            R = (0.5 * self.wheel_distance) * ((self.linear_vel[1]+self.linear_vel[0])/(self.linear_vel[1]-self.linear_vel[0]))
            # print(f"R= {R}, sum = {self.linear_vel[1]+self.linear_vel[0]}")
            omega = (self.linear_vel[1]-self.linear_vel[0])/self.wheel_distance
            ICC_x = self.pos[0] - R * np.sin(self.rot[2])
            ICC_y = self.pos[1] + R * np.cos(self.rot[2])
            # print(f" {ICC_x}  {self.pos[0]} {ICC_y}  {self.pos[0]}")
            omegaDeltaT = omega * self.delta_t
            a4 = np.array([])
            a1 = np.array([[np.cos(omegaDeltaT), -np.sin(omegaDeltaT), 0.0], [np.sin(omegaDeltaT),  np.cos(omegaDeltaT), 0.0], [0.0, 0.0, 1.0]])
            a2 = np.array((self.pos[0] - ICC_x, self.pos[1] - ICC_y, self.rot[2]))
            a3 = np.array((ICC_x, ICC_y, (omegaDeltaT) ))
            a4 = np.add(np.dot(a1, a2), a3)
        else:
            v = self.linear_vel[0]
            a1 = np.array([v * np.cos(self.rot[2]), v * np.sin(self.rot[2]), 0])
            a2 = np.array((self.pos[0], self.pos[1], self.rot[2]))
            a4 = np.add(a1 * self.delta_t, a2)
            
        self.pos[0] = a4[0]
        self.pos[1] = a4[1]
        self.rot[2] = a4[2]
                
        if ( self.rot[2] >= (2.0 * np.pi) ) :
            self.rot[2] -= (2.0 * np.pi)
        if ( self.rot[2] < 0.0 ) :
            self.rot[2] += (2.0 * np.pi)
        
    
    def draw( self ):
        super().draw ()

class Ring_arena(Shapes):
    def __init__ (self, pos: NDArray[np.float64], radius: np.float64, height: np.float64, rot: NDArray[np.float64], tile_xy_size: list, colour: NDArray[np.float64]):
        super().__init__(pos, np.array([radius*2.0, radius*2.0, 0.0]), rot, colour)
        self.radius       = radius
        self.height       = height
        self.floor_map    = []
        self.tile_xy_size = list(tile_xy_size)
        self.build_floor_map( )
    
    def build_floor_map(self ):
        nb_tiles_row = int((self.dim[0]*100)/(self.tile_xy_size[1]*100.0))
        nb_tiles_col = int((self.dim[1]*100)/(self.tile_xy_size[0]*100.0))        
        self.floor_map = [[0 for _ in range(nb_tiles_col)] for _ in range(nb_tiles_row)]
        
        for row in range(len(self.floor_map)):
            for col in range(len(self.floor_map[row])):
                value = (row + col) % 2
                self.floor_map[row][col] = value
                
    def draw (self, slices=48):
        glPushMatrix()
        glTranslatef(self.pos[0], self.pos[2], self.pos[1])
        #Rotation of the ring body
        DEG_rot = np.rad2deg(self.rot) # from RADIANTS to DEGREES
        glRotatef(DEG_rot[0], 1.0, 0.0, 0.0)
        glRotatef(DEG_rot[1], 0.0, 0.0, 1.0)
        glRotatef(DEG_rot[2], 0.0, 1.0, 0.0)
        glColor3f(self.colour[0], self.colour[1], self.colour[2]) 
        # glMaterialfv(GL_FRONT, GL_DIFFUSE, (0.9, 0.6, 0.2, 1))
        # half_h = height / 2.0
        step = 2 * np.pi / slices
        glBegin(GL_QUAD_STRIP)
        for i in range(slices + 1):
            angle = i * step
            x = np.cos(angle)
            z = np.sin(angle)
            # Normal
            glNormal3f(x, 0, z)
            # Low Vertex
            glVertex3f(self.radius * x, 0.0, self.radius * z)
            # High Vertex
            glVertex3f(self.radius * x, self.height, self.radius * z)
        glEnd()
        glPopMatrix()
        self.draw_floor()
        
    def draw_floor( self ):
        glPushMatrix()
        # Translation of cuboud body
        glTranslatef(self.pos[0], self.pos[2], self.pos[1])
        #Rotation of the ring body
        DEG_rot = np.rad2deg(self.rot) # from RADIANTS to DEGREES
        glRotatef(DEG_rot[0], 1.0, 0.0, 0.0)
        glRotatef(DEG_rot[1], 0.0, 0.0, 1.0)
        glRotatef(-DEG_rot[2], 0.0, 1.0, 0.0)
        glBegin(GL_QUADS)
        
        x_start = -self.dim[0]/2.0
        z_start = -self.dim[1]/2.0 
        for row in range(len(self.floor_map)):
            for col in range(len(self.floor_map[row])):
                value = self.floor_map[row][col]
                glColor3f(value, value, value)
                x0 = x_start + col * (self.tile_xy_size[0])
                z0 = z_start + row * (self.tile_xy_size[1])
                x1 = x0 + (self.tile_xy_size[0])
                z1 = z0 + (self.tile_xy_size[1])
                glVertex3f(x0, 0, z0)
                glVertex3f(x1, 0, z0)
                glVertex3f(x1, 0, z1)
                glVertex3f(x0, 0, z1)
        glEnd()
        glPopMatrix()
        
class Cuboid (Shapes):
    def __init__ ( self, pos: NDArray[np.float64], dim: NDArray[np.float64], rot: NDArray[np.float64], colour: NDArray[np.float64] ):
        super().__init__(pos, dim, rot, colour)
        self.coorners_xy_coord = []
        self.compute_cuboid_corners_coodinate()
            
    def compute_cuboid_corners_coodinate(self):
        a = b = 1
        Q = []
        for i in range(4):
            P = np.array([a*self.dim[0]*0.5, b*self.dim[1]*0.5, 0 ])
            if not(i%2):
                b = -b
            else:
                a = -a
            Q.append(P)
        # Rotation and after translation of array Q
        self.coorners_xy_coord = (self.R @ np.array(Q).T).T + self.pos
    
    def dist_cuboid_robot( self, robot: Cylinder ):
        # Robot coordinates in cuboid axis
        robot_local = self.R.T @ (robot.pos - self.pos)
        # point of box closest to robot
        closest_x = np.clip(robot_local[0], - self.dim[0]*0.5, self.dim[0]*0.5)
        closest_y = np.clip(robot_local[1], - self.dim[1]*0.5, self.dim[1]*0.5)
        dx = robot_local[0] - closest_x
        dy = robot_local[1] - closest_y
        return dx*dx + dy*dy
        
    def draw(self):
        glPushMatrix()
        # Translation of cuboud body
        glTranslatef(self.pos[0], self.pos[2] + (self.dim[2]*0.5), self.pos[1])
        #Rotation of the cuboid body
        DEG_rot = np.rad2deg(self.rot) # from RADIANTS to DEGREES
        glRotatef(DEG_rot[0], 1.0, 0.0, 0.0)
        glRotatef(DEG_rot[1], 0.0, 0.0, 1.0)
        glRotatef(-DEG_rot[2], 0.0, 1.0, 0.0)
        glScalef(self.dim[0], self.dim[2], self.dim[1])
        
        glColor3f(self.colour[0], self.colour[1], self.colour[2])
        s = 0.5 
        glBegin(GL_QUADS)

        # Front (Z = +0.5)
        glVertex3f(-s, -s,  s)
        glVertex3f( s, -s,  s)
        glVertex3f( s,  s,  s)
        glVertex3f(-s,  s,  s)

        # Back (Z = -0.5)
        glVertex3f(-s, -s, -s)
        glVertex3f(-s,  s, -s)
        glVertex3f( s,  s, -s)
        glVertex3f( s, -s, -s)

        # Top (Y = +0.5)
        glVertex3f(-s,  s, -s)
        glVertex3f(-s,  s,  s)
        glVertex3f( s,  s,  s)
        glVertex3f( s,  s, -s)
    
        # Bottom (Y = -0.5)
        glVertex3f(-s, -s, -s)
        glVertex3f( s, -s, -s)
        glVertex3f( s, -s,  s)
        glVertex3f(-s, -s,  s)

        # Right (X = +0.5)
        glVertex3f( s, -s, -s)
        glVertex3f( s,  s, -s)
        glVertex3f( s,  s,  s)
        glVertex3f( s, -s,  s)

        # Left (X = -0.5)
        glVertex3f(-s, -s, -s)
        glVertex3f(-s, -s,  s)
        glVertex3f(-s,  s,  s)
        glVertex3f(-s,  s, -s)

        glEnd()
        glPopMatrix()


class Square_arena(Cuboid):
    def __init__ ( self, pos: NDArray[np.float64], dim: NDArray[np.float64], rot: NDArray[np.float64], tile_xy_size: list, colour: NDArray[np.float64] ):
        super().__init__(pos, dim, rot, colour)
        self.floor_map      = []
        self.tile_xy_size   = list(tile_xy_size)
        self.build_floor_map( )
        
    def build_floor_map(self ):
        nb_tiles_row = int((self.dim[0]*100)/(self.tile_xy_size[1]*100.0))
        nb_tiles_col = int((self.dim[1]*100)/(self.tile_xy_size[0]*100.0))        
        self.floor_map = [[0 for _ in range(nb_tiles_col)] for _ in range(nb_tiles_row)]
        
        for row in range(len(self.floor_map)):
            for col in range(len(self.floor_map[row])):
                value = (row + col) % 2
                self.floor_map[row][col] = value

    def _normal(self, a, b, c):
        ux, uy, uz = b[0]-a[0], b[1]-a[1], b[2]-a[2]
        vx, vy, vz = c[0]-a[0], c[1]-a[1], c[2]-a[2]
        nx = uy*vz - uz*vy
        ny = uz*vx - ux*vz
        nz = ux*vy - uy*vx
        l = (nx*nx + ny*ny + nz*nz) ** 0.5
        if l > 0:
            nx /= l
            ny /= l
            nz /= l
        return nx, ny, nz
    
    def _quad(self, v1, v2, v3, v4):
        n = self._normal(v1, v2, v3)
        glNormal3f(*n)

        glVertex3fv(v1)
        glVertex3fv(v2)
        glVertex3fv(v3)
        glVertex3fv(v4)


    def draw (self): # width, height, depth, thickness):
        thickness = 0.01
        if thickness <= 0:
            return
        if thickness * 2 >= min(self.dim[1],self.dim[2],self.dim[0]):  #  width, height, depth):
            raise ValueError("Thickness too large")
        ox = self.dim[1] * 0.5  # width  * 0.5
        oy = self.dim[2] * 0.5 # height * 0.5
        oz = self.dim[0] * 0.5 # depth  * 0.5

        ix = ox - thickness
        iy = oy - thickness
        iz = oz - thickness

        glPushMatrix()
        glTranslatef(self.pos[0], self.pos[2], self.pos[1])
        # glTranslatef(self.pos[0], self.pos[2], self.pos[1])

        #Rotation of the ring body
        DEG_rot = np.rad2deg(self.rot) # from RADIANTS to DEGREES
        glRotatef(DEG_rot[0], 1.0, 0.0, 0.0)
        glRotatef(DEG_rot[1], 0.0, 0.0, 1.0)
        glRotatef(-DEG_rot[2], 0.0, 1.0, 0.0)
        glColor3f(self.colour[0], self.colour[1], self.colour[2])
        
        glBegin(GL_QUADS)
        
        # ==========================
        # FRONT (+Z)
        # ==========================
        self._quad((-ox,-oy, oz), ( ox,-oy, oz), ( ox, oy, oz), (-ox, oy, oz))
        self._quad((-ix, oy, iz), ( ix, oy, iz), ( ix,-iy, iz), (-ix,-iy, iz))
        self._quad((-ox,-oy, oz), ( ox,-oy, oz), ( ix,-iy, iz), (-ix,-iy, iz))
        self._quad(( ox,-oy, oz), ( ox, oy, oz), ( ix, iy, iz), ( ix,-iy, iz))
        self._quad(( ox, oy, oz), (-ox, oy, oz), (-ix, iy, iz), ( ix, iy, iz))
        self._quad((-ox, oy, oz), (-ox,-oy, oz), (-ix,-iy, iz), (-ix, iy, iz))

        # ==========================
        # BACK (-Z)
        # ==========================
        self._quad(( ox,-oy,-oz), (-ox,-oy,-oz), (-ox, oy,-oz), ( ox, oy,-oz))
        self._quad(( ix,-iy,-iz), (-ix,-iy,-iz), (-ix, iy,-iz), ( ix, iy,-iz))
        self._quad(( ox,-oy,-oz), (-ox,-oy,-oz), (-ix,-iy,-iz), ( ix,-iy,-iz))
        self._quad((-ox,-oy,-oz), (-ox, oy,-oz), (-ix, iy,-iz), (-ix,-iy,-iz))
        self._quad((-ox, oy,-oz), ( ox, oy,-oz), ( ix, iy,-iz), (-ix, iy,-iz))
        self._quad(( ox, oy,-oz), ( ox,-oy,-oz), ( ix,-iy,-iz), ( ix, iy,-iz))

        # ==========================
        # LEFT (-X)
        # ==========================
        self._quad((-ox,-oy,-oz), (-ox,-oy, oz), (-ox, oy, oz), (-ox, oy,-oz))
        self._quad((-ix,-iy,-iz), (-ix, iy,-iz), (-ix, iy, iz), (-ix,-iy, iz))
        self._quad((-ox,-oy,-oz), (-ox,-oy, oz), (-ix,-iy, iz), (-ix,-iy,-iz))
        self._quad((-ox,-oy, oz), (-ox, oy, oz), (-ix, iy, iz), (-ix,-iy, iz))
        self._quad((-ox, oy, oz), (-ox, oy,-oz), (-ix, iy,-iz), (-ix, iy, iz))
        self._quad((-ox, oy,-oz), (-ox,-oy,-oz), (-ix,-iy,-iz), (-ix, iy,-iz))

        # ==========================
        # RIGHT (+X)
        # ==========================
        self._quad(( ox,-oy, oz), ( ox,-oy,-oz), ( ox, oy,-oz), ( ox, oy, oz))
        self._quad(( ix,-iy, iz), ( ix, iy, iz), ( ix, iy,-iz), ( ix,-iy,-iz))
        self._quad(( ox,-oy, oz), ( ox,-oy,-oz), ( ix,-iy,-iz), ( ix,-iy, iz))
        self._quad(( ox,-oy,-oz), ( ox, oy,-oz), ( ix, iy,-iz), ( ix,-iy,-iz))
        self._quad(( ox, oy,-oz), ( ox, oy, oz), ( ix, iy, iz), ( ix, iy,-iz))
        self._quad(( ox, oy, oz), ( ox,-oy, oz), ( ix,-iy, iz), ( ix, iy, iz))
        glEnd()
        glPopMatrix()
        self.draw_floor()
                
    # # ==========================
    # # TOP (+Y)
    # # ==========================
    # _quad((-ox, oy, oz), ( ox, oy, oz), ( ox, oy,-oz), (-ox, oy,-oz))
    # _quad((-ix, iy,-iz), ( ix, iy,-iz), ( ix, iy, iz), (-ix, iy, iz))
    # _quad((-ox, oy, oz), ( ox, oy, oz), ( ix, iy, iz), (-ix, iy, iz))
    # _quad(( ox, oy, oz), ( ox, oy,-oz), ( ix, iy,-iz), ( ix, iy, iz))
    # _quad(( ox, oy,-oz), (-ox, oy,-oz), (-ix, iy,-iz), ( ix, iy,-iz))
    # _quad((-ox, oy,-oz), (-ox, oy, oz), (-ix, iy, iz), (-ix, iy,-iz))

    # # ==========================
    # # BOTTOM (-Y)
    # # ==========================
    # _quad((-ox,-oy,-oz), ( ox,-oy,-oz), ( ox,-oy, oz), (-ox,-oy, oz))
    # _quad((-ix,-iy, iz), ( ix,-iy, iz), ( ix,-iy,-iz), (-ix,-iy,-iz))
    # _quad((-ox,-oy,-oz), ( ox,-oy,-oz), ( ix,-iy,-iz), (-ix,-iy,-iz))
    # _quad(( ox,-oy,-oz), ( ox,-oy, oz), ( ix,-iy, iz), ( ix,-iy,-iz))
    # _quad(( ox,-oy, oz), (-ox,-oy, oz), (-ix,-iy, iz), ( ix,-iy, iz))
    # _quad((-ox,-oy, oz), (-ox,-oy,-oz), (-ix,-iy,-iz), (-ix,-iy, iz))
    
    def draw_floor( self ):
        glPushMatrix()
        # Translation of cuboud body
        glTranslatef(self.pos[0], self.pos[2], self.pos[1])
        #Rotation of the ring body
        DEG_rot = np.rad2deg(self.rot) # from RADIANTS to DEGREES
        glRotatef(DEG_rot[0], 1.0, 0.0, 0.0)
        glRotatef(DEG_rot[1], 0.0, 0.0, 1.0)
        glRotatef(-DEG_rot[2], 0.0, 1.0, 0.0)
        glBegin(GL_QUADS)
        
        x_start = -self.dim[0]/2.0
        z_start = -self.dim[1]/2.0 
        for row in range(len(self.floor_map)):
            for col in range(len(self.floor_map[row])):
                value = self.floor_map[row][col]
                glColor3f(value, value, value)
                x0 = x_start + col * (self.tile_xy_size[0])
                z0 = z_start + row * (self.tile_xy_size[1])
                x1 = x0 + (self.tile_xy_size[0])
                z1 = z0 + (self.tile_xy_size[1])
                glVertex3f(x0, 0, z0)
                glVertex3f(x1, 0, z0)
                glVertex3f(x1, 0, z1)
                glVertex3f(x0, 0, z1)
        glEnd()
        glPopMatrix()
    
