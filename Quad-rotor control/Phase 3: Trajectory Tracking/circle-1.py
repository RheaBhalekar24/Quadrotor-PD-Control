import numpy as np
import matplotlib.pyplot as plt

################ Polynomial straight trajectory #################
def basis_matrix(t):
    return np.array([
        [1, t, t**2, t**3, t**4, t**5],
        [0, 1 , 2*t , 3*t**2 ,4*t**3, 5*t**4],
        [0, 0, 2, 6*t,12*t**2, 20*t**3]
    ])

def a_matrix(t0, tf):
    M_t0 = basis_matrix(t0)
    M_tf = basis_matrix(tf)
    A = np.vstack([M_t0, M_tf])
    return A

def poly_coeff(p0, v0, a0, pf, vf, af, t0, tf):
    A = a_matrix(t0, tf)
    b = np.array([p0, v0, a0, pf, vf, af])
    a = np.linalg.solve(A, b)
    return a 

def eval_poly(a, t):
    B = basis_matrix(t)
    return np.dot(B, a)  # [pos, vel, acc]  

############### Circular segment #####################

def circular(t,t_start, t_end,R=1):
    """
    Pure circular motion between t_start and t_end in the XY-plane, z fixed.
    """
    
    a = poly_coeff(0.0, 0.0, 0.0, 2.0*np.pi,0.0, 0.0, t_start, t_end)
    vals = eval_poly(a, t)
    theta= vals[0]
    w = vals[1]
    alpha = vals[2]
    pos = np.array([R*np.cos(theta), R*np.sin(theta), 1.0])
    vel = np.array([-w*R*np.sin(theta), w*R*np.cos(theta),0.0])
    acc = np.array([-alpha*R*np.sin(theta)- w**2*R*np.cos(theta), alpha*R*np.cos(theta)- w**2*R*np.sin(theta),0.0])
    # traj_time = t_end - t_start
    # w = 2*np.pi / traj_time           # angular velocity
    # t_c = t - t_start                 # local time on the circle

    # # position
    # x = R*np.cos(w*t_c)
    # y = R*np.sin(w*t_c)
    # z = 1

    # # velocity
    # vx = -w*R*np.sin(w*t_c)
    # vy =  w*R*np.cos(w*t_c)
    # vz = 0
    
    # # acceleration
    # ax = -w**2*R*np.cos(w*t_c)
    # ay = -w**2*R*np.sin(w*t_c)
    # az = 0

    # pos = np.array([x, y, z])
    # vel = np.array([vx, vy, vz])
    # acc = np.array([ax, ay, az])
    return pos, vel, acc

################ First segment (0–5s): polynomial up #####################

def straight_up_segment(t, t0, t1):
    """
    5th-order poly from p0=[0,0,0.5] to pf=[1,0,1] with zero vel/acc at both ends.
    """
    p0 = np.array([0, 0, 0.5])
    pf = np.array([1, 0, 1])
    v0 = vf = np.array([0, 0, 0])
    a0 = af = np.array([0, 0, 0])

    # clamp time into [t0, t1]
    local_t = np.clip(t, t0, t1) - t0

    pos = np.zeros(3)
    vel = np.zeros(3)
    acc = np.zeros(3)

    for i in range(3):
        a = poly_coeff(p0[i], v0[i], a0[i], pf[i], vf[i], af[i], t0, t1)
        vals = eval_poly(a, local_t)
        pos[i] = vals[0]
        vel[i] = vals[1]
        acc[i] = vals[2]

    return pos, vel, acc

################ Return segment (10–15s): poly back #####################

def get_back(t, pos_c, vel_c, acc_c, t0, t1):
    """
    Polynomial segment that goes from `pos_c` at t0 back to [0,0,0.5] at t1.
    Currently starts and ends with zero vel/acc for simplicity.
    """
    pf = np.array([0, 0, 0.5])
    p0 = pos_c

    # If you want to match circular end vel/acc, uncomment these:
    # v0 = vel_c
    # a0 = acc_c
    # vf = np.array([0, 0, 0])
    # af = np.array([0, 0, 0])

    # For now, keep it simple: zero vel/acc at both ends
    v0 = np.array([0, 0, 0])
    vf = np.array([0, 0, 0])
    a0 = np.array([0, 0, 0])
    af = np.array([0, 0, 0])

    # clamp time
    t_eval = np.clip(t, t0, t1)

    pos = np.zeros(3)
    vel = np.zeros(3)
    acc = np.zeros(3)

    for i in range(3):
        a = poly_coeff(p0[i], v0[i], a0[i], pf[i], vf[i], af[i], t0, t1)
        vals = eval_poly(a, t_eval)
        pos[i] = vals[0]
        vel[i] = vals[1]
        acc[i] = vals[2]

    return pos, vel, acc

################ High-level circle() used by trajectory_tracking.py #######

def circle(t,T=15):
    """
    Main interface used by trajectory_tracking.py

    Piecewise trajectory:
    - 0  <= t <= 5  : polynomial from [0,0,0.5] to [1,0,1]
    - 5  <  t <= 10 : circular trajectory (radius 1, z=1)
    - 10 <  t <= 15 : polynomial going back to [0,0,0.5]
    - t > 15        : hold final position [0,0,0.5]
    """
    seg = T/3
    if t <= seg:
        pos, vel, acc = straight_up_segment(t,t0=0,t1=seg)
    elif t <= 2*seg:
        pos, vel, acc = circular(t, t_start=seg, t_end=2*seg,R=1)
    elif t <= 3*seg:
        # get the circle state at t=10 as start of return segment
        # pos_circ, vel_circ, acc_circ = circular(10,t_start=5, t_end=10,R=1)
        pos_circ, vel_circ, acc_circ = circular(2*seg,t_start=seg, t_end=2*seg,R=1)


        # clean up near-zero numerical noise
        threshold = 1e-8
        pos_circ = np.where(np.abs(pos_circ) < threshold, 0, pos_circ)
        vel_circ = np.where(np.abs(vel_circ) < threshold, 0, vel_circ)
        acc_circ = np.where(np.abs(acc_circ) < threshold, 0, acc_circ)

        pos, vel, acc = get_back(t, pos_circ, vel_circ, acc_circ, t0=2*seg, t1=3*seg)
    else:
        # after the whole trajectory, just hover at the final point
        pos = np.array([0, 0, 0.5])
        vel = np.array([0, 0, 0])
        acc = np.array([0, 0, 0])

    desired_state = {
        'pos': pos,
        'vel': vel,
        'acc': acc,
        'jerk': np.array([0, 0, 0]),
        'yaw': 0.0,
        'yawdot': 0.0
    }
    return desired_state

################ Optional: function to generate full trajectory for plotting ########

# def circle_traj2():
#     timesteps = np.linspace(0, 15, 400)
#     pos_traj = np.zeros((len(timesteps), 3))
#     vel_traj = np.zeros((len(timesteps), 3))
#     acc_traj = np.zeros((len(timesteps), 3))

#     for idx, t in enumerate(timesteps):
#         state = circle_traj(t)
#         pos_traj[idx, :] = state['pos']
#         vel_traj[idx, :] = state['vel']
#         acc_traj[idx, :] = state['acc']

#     return timesteps, pos_traj, vel_traj, acc_traj
