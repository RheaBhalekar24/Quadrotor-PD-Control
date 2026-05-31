import numpy as np
import matplotlib.pyplot as plt

################ Polynomial straight trajectory #################
def basis_matrix(t):
    return np.array([
        [1, t, t**2, t**3, t**4, t**5],
        [0, 1 , 2*t , 3*t**2 ,4*t**3, 5*t**4],
        [0, 0, 2, 6*t,12*t**2, 20*t**3]
    ])
def a_matrix(t0,tf):
    M_t0 = basis_matrix(t0)
    M_tf = basis_matrix(tf)

    A = np.vstack([M_t0,M_tf])
    return A
def poly_coeff(p0,v0,a0,pf,vf,af,t0,tf):
    A = a_matrix(t0,tf)
    b = np.array([p0,v0,a0,pf,vf,af])
    # a = np.linalg.inv(A) @ b.reshape(6,1)
    a = np.linalg.solve(A, b)

    return a 

def eval_poly(a, t):
    B = basis_matrix(t)
    return np.dot(B, a)  # returns [pos, vel, acc]  

############### Circualar trajectory #####################

def circular(t,R=1,t_start = 5, t_end = 10,w=0):
    traj_time = t_end - t_start
    # total radians of circle = 2 pi 
    # angular vel = constant = 2 pi / traj_time

    w = 2*np.pi/traj_time
    t_c = t - t_start

    # defining x and y and z coordinates
    x = R*np.cos(w*t_c)
    y = R*np.sin(w*t_c)

    z = 1

    # Linear Velocity in circular part 
    vx = -w*R*np.sin(w*t_c)
    vy = w*R*np.cos(w*t_c)
    vz = 0
    
    # Linear acceleration in circular part 
    ax = -w**2*R*np.cos(w*t_c)
    ay = -w**2*R*np.sin(w*t_c)
    az = 0

    pos = np.array([x, y, z])
    vel = np.array([vx, vy, vz])
    acc = np.array([ax, ay, az])
    return pos, vel, acc







def circle(t, tf=8):
    """
    Generate the desired state of a drone following a circular trajectory.

    The function computes the drone’s position, velocity, and acceleration
    at a given time 't' while following a circular trajectory.

    Parameters:
        t (float): Current time (in seconds).
        tf (float): Total trajectory duration.

    Returns:
        desired_state (dict): 
            - 'pos'   (np.ndarray, shape (3,)): Desired position [x, y, z].
            - 'vel'   (np.ndarray, shape (3,)): Desired velocity [vx, vy, vz].
            - 'acc'   (np.ndarray, shape (3,)): Desired acceleration [ax, ay, az].
            - 'jerk'  (np.ndarray, shape (3,)): Desired jerk (set to zero).
            - 'yaw'   (float): Desired yaw angle (set to zero).
            - 'yawdot' (float): Desired yaw rate (set to zero).
    """

    """
    Write your code here.
    """
    ########## Set your dersired position to ####################
    p0 = np.array([0, 0, 0.5])
    pf = np.array([1, 0, 1])
    v0 = vf = np.array([0, 0, 0])
    a0 = af = np.array([0, 0, 0])
    t0, tf = 0, 5
    t0 = 0
    t1 = 5

    pos = np.zeros(3)
    vel = np.zeros(3)
    acc = np.zeros(3)
    for i in range(3):
        a = poly_coeff(p0[i], v0[i], a0[i], pf[i], vf[i], af[i], t0, t1)
        vals = eval_poly(a, t-t0)
        pos[i] = vals[0]
        vel[i] = vals[1]
        acc[i] = vals[2]

    desired_state = {
        'pos': pos,
        'vel': vel,
        'acc': acc,
        'jerk': np.array([0, 0, 0]),
        'yaw': 0,
        'yawdot': 0
    }

    return desired_state

def get_back(t,pos_c,vel_c,acc_c):
    """
    Generate the desired state of a drone following a circular trajectory.

    The function computes the drone’s position, velocity, and acceleration
    at a given time 't' while following a circular trajectory.

    Parameters:
        t (float): Current time (in seconds).
        tf (float): Total trajectory duration.

    Returns:
        desired_state (dict): 
            - 'pos'   (np.ndarray, shape (3,)): Desired position [x, y, z].
            - 'vel'   (np.ndarray, shape (3,)): Desired velocity [vx, vy, vz].
            - 'acc'   (np.ndarray, shape (3,)): Desired acceleration [ax, ay, az].
            - 'jerk'  (np.ndarray, shape (3,)): Desired jerk (set to zero).
            - 'yaw'   (float): Desired yaw angle (set to zero).
            - 'yawdot' (float): Desired yaw rate (set to zero).
    """

    """
    Write your code here.
    """
    ########## Set your dersired position to ####################
    pf = np.array([0, 0, 0.5])
    p0 = pos_c
    # v0 = vel_c
    # vf = np.array([0, 0, 0])
    # a0 = acc_c
    # af = np.array([0, 0, 0])

    v0 = np.array([0, 0, 0])        
    vf = np.array([0, 0, 0])
    a0 = np.array([0, 0, 0])
    af = np.array([0, 0, 0])

    
    
    t0 = 10
    t1 = 15
    t_eval = max(t0, min(t, t1))

    pos = np.zeros(3)
    vel = np.zeros(3)
    acc = np.zeros(3)
    for i in range(3):
        a = poly_coeff(p0[i], v0[i], a0[i], pf[i], vf[i], af[i], t0, t1)
        local_t = max(0, min(t-t0, t1-t0))
        # vals = eval_poly(a, t-t0)
        # vals = eval_poly(a, local_t)
        vals = eval_poly(a, t_eval)
        pos[i] = vals[0]
        vel[i] = vals[1]
        acc[i] = vals[2]

    desired_state = {
        'pos': pos,
        'vel': vel,
        'acc': acc,
        'jerk': np.array([0, 0, 0]),
        'yaw': 0,
        'yawdot': 0
    }

    return desired_state


def circle_traj():
    timesteps = np.linspace(0, 15, 400)
    pos_traj = np.zeros((len(timesteps), 3))
    vel_traj = np.zeros((len(timesteps), 3))
    acc_traj = np.zeros((len(timesteps), 3))
    threshold = 1e-8
    for idx, t in enumerate(timesteps):
        if t <= 5:
            state = circle(t)
            pos_traj[idx, :] = state['pos']
            vel_traj[idx, :] = state['vel']
            acc_traj[idx, :] = state['acc']
        elif t>5 and t<=10:
            pos, vel, acc = circular(t)
            pos_traj[idx, :] = pos
            vel_traj[idx, :] = vel
            acc_traj[idx, :] = acc
        elif t>10 and t<=15:
            pos_circ, vel_circ, acc_circ = circular(10)
            # pos_circ = np.array([1,0,1])
            # vel_circ = np.array([0,0,0])
            # acc_circ = np.array([0,0,0])
            # print(t)
            pos_circ = np.where(np.abs(pos_circ) < threshold, 0, pos_circ)
            vel_circ = np.where(np.abs(vel_circ) < threshold, 0, vel_circ)
            acc_circ = np.where(np.abs(acc_circ) < threshold, 0, acc_circ)

            state = get_back(t,pos_circ,vel_circ ,acc_circ)
            pos_traj[idx, :] = state['pos']
            vel_traj[idx, :] = state['vel']
            acc_traj[idx, :] = state['acc']

    return timesteps, pos_traj, vel_traj, acc_traj


if __name__ == "__main__":
    circle_traj()




