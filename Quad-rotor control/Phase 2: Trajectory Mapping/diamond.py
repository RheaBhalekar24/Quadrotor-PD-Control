import numpy as np
import matplotlib.pyplot as plt 
from circle import basis_matrix,a_matrix,poly_coeff,eval_poly



################### Y - Z plane trajectory #####################################
def diamond(t,u0,uf,tfinal=8):
    """
    Generate the desired state of a drone following a diamond-shaped trajectory.

    The function computes the drone’s position, velocity, and acceleration at
    any given time 't' while following a diamond-shaped trajectory.

    Parameters:
        t (float): Current time (in seconds).
        tfinal (float): Total trajectory duration.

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

    p0 = np.array([0, u0[1], u0[2]])
    pf = np.array([0, uf[1], uf[2]])
    v0 = vf = np.array([0, 0, 0])
    a0 = af = np.array([0, 0, 0])
    t0, tf = 0, 2
    t0 = 0
    t1 = 2
    t_eval = max(t0, min(t, t1))

    pos = np.zeros(3)
    vel = np.zeros(3)
    acc = np.zeros(3)
    for i in range(3):
        a = poly_coeff(p0[i], v0[i], a0[i], pf[i], vf[i], af[i], t0, t1)
        # vals = eval_poly(a, t-t0)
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
##########################################################

############# X trajectory #############################
x0, xf = 0.0, 1.0
vx0 = vxf = 0.0
ax0 = axf = 0.0
tx0, txf = 0.0, 8.0

a_x = poly_coeff(x0, vx0, ax0, xf, vxf, axf, tx0, txf)
def x_traj(t):
    t_eval = np.clip(t, tx0, txf)
    p, v, a = eval_poly(a_x, t_eval)
    return p, v, a

############################################################

def diamond_traj():
    timesteps = np.linspace(0, 8, 400)
    u = 0.707

    pos_traj = np.zeros((len(timesteps), 3))
    vel_traj = np.zeros((len(timesteps), 3))
    acc_traj = np.zeros((len(timesteps), 3))
    threshold = 1e-8
    for idx, t in enumerate(timesteps):
        if t <= 2:
            state = diamond(t,np.array([0,0,0]),np.array([0,u,u]))
            pos_traj[idx, :] = state['pos']
            vel_traj[idx, :] = state['vel']
            acc_traj[idx, :] = state['acc']
        elif t>2 and t<=4:
            state = diamond(t,np.array([0,u,u]),np.array([0,0,2*u]))
            pos_traj[idx, :] = state['pos']
            vel_traj[idx, :] = state['vel']
            acc_traj[idx, :] = state['acc']
        elif t>4 and t<=6:
            state = diamond(t,np.array([0,0,2*u]),np.array([0,-u,u]))
            pos_traj[idx, :] = state['pos']
            vel_traj[idx, :] = state['vel']
            acc_traj[idx, :] = state['acc']
        elif t>6 and t<=8:
            state = diamond(t,np.array([0,-u,u]),np.array([0,0,0]))
            pos_traj[idx, :] = state['pos']
            vel_traj[idx, :] = state['vel']    
        
        px, vx, ax = x_traj(t)
        pos_traj[idx, 0] = px
        vel_traj[idx, 0] = vx
        acc_traj[idx, 0] = ax
        acc_traj[idx, :] = state['acc']  
    return timesteps, pos_traj, vel_traj, acc_traj


    # # Plot pos, vel, acc vs time
    # labels = ['x', 'y', 'z']
    # plt.figure(figsize=(12,8))
    # for i in range(3):
    #     plt.subplot(3,1,i+1)
    #     plt.plot(timesteps, pos_traj[:,i], label=f'{labels[i]} position')
    #     plt.plot(timesteps, vel_traj[:,i], '--', label=f'{labels[i]} velocity')
    #     plt.plot(timesteps, acc_traj[:,i], ':', label=f'{labels[i]} acceleration')
    #     plt.title(f'{labels[i]} axis')
    #     plt.xlabel('Time [s]')
    #     plt.legend()
    # plt.tight_layout()
    # plt.show()

    # # Plot 3D trajectory
    # fig = plt.figure()
    # ax = fig.add_subplot(111, projection='3d')
    # ax.plot(pos_traj[:,0], pos_traj[:,1], pos_traj[:,2], label='Position Trajectory')
    # ax.scatter(0,0,0.5, color='red', label='Start')
    # ax.scatter(1,0,1, color='green', label='End')
    # ax.set_xlabel('X')
    # ax.set_ylabel('Y')
    # ax.set_zlabel('Z')
    # ax.legend()
    # plt.title("Diamond Trajectory")
    # plt.show()

    # fig, axs = plt.subplots(1, 3, figsize=(15, 4))

    # # X–Y plane
    # axs[0].plot(pos_traj[:,0], pos_traj[:,1])
    # axs[0].set_xlabel('X')
    # axs[0].set_ylabel('Y')
    # axs[0].set_title('X–Y projection')
    # axs[0].axis('equal')

    # # X–Z plane
    # axs[1].plot(pos_traj[:,0], pos_traj[:,2])
    # axs[1].set_xlabel('X')
    # axs[1].set_ylabel('Z')
    # axs[1].set_title('X–Z projection')
    # axs[1].axis('equal')

    # # Y–Z plane
    # axs[2].plot(pos_traj[:,1], pos_traj[:,2])
    # axs[2].set_xlabel('Y')
    # axs[2].set_ylabel('Z')
    # axs[2].set_title('Y–Z projection')
    # axs[2].axis('equal')

    # plt.tight_layout()
    # plt.show()

if __name__ == "__main__":
    diamond_traj()




    


