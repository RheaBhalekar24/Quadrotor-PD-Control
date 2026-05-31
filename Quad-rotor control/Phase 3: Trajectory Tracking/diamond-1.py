import numpy as np
import matplotlib.pyplot as plt
# Using the basis/poly helpers from circle.py
from gym_pybullet_drones.trajectory.circle import basis_matrix, a_matrix, poly_coeff, eval_poly

################### Y - Z plane segment (between u0 and uf) #####################################
def diamond_segment(t, u0, uf, seg_t0, seg_t1,v0, vf ,a0,af):
    """
    5th-order polynomial segment in Y–Z (X fixed at 0) between u0 and uf
    over [seg_t0, seg_t1].
    u0, uf: 3D vectors, but only y,z are used.
    """
    
    p0 = np.array([0, u0[1], u0[2]])
    pf = np.array([0, uf[1], uf[2]])
    # v0 = vf = np.array([0, 0, 0])
    # a0 = af = np.array([0, 0, 0])

    # clamp t to the segment
    t_eval = np.clip(t, seg_t0, seg_t1)

    pos = np.zeros(3)
    vel = np.zeros(3)
    acc = np.zeros(3)

    for i in range(3):
        a = poly_coeff(p0[i], v0[i], a0[i], pf[i], vf[i], af[i], seg_t0, seg_t1)
        vals = eval_poly(a, t_eval)
        pos[i] = vals[0]
        vel[i] = vals[1]
        acc[i] = vals[2]

    return pos, vel, acc

##########################################################
############# X trajectory (0 → 1 over 0–8s) #############
x0, xf = 0.0, 1.0
vx0 = vxf = 0.0
ax0 = axf = 0.0
'''change time here '''
tx0, txf = 0.0, 8.0

a_x = poly_coeff(x0, vx0, ax0, xf, vxf, axf, tx0, txf)

def x_traj(t):
    t_eval = np.clip(t, tx0, txf)
    p, v, a = eval_poly(a_x, t_eval)
    return p, v, a

############################################################
#############diamond() for trajectory_tracking.py ############

def diamond(t, tfinal=8):
    """
    Main interface used by trajectory_tracking.py

    Diamond in the Y–Z plane, moving along X with a smooth poly:

    Time breakdown (Y–Z):
    - 0   <= t <= 2 : (0,0)     -> ( u,  u)
    - 2   <  t <= 4 : ( u, u)   -> (0, 2u)
    - 4   <  t <= 6 : (0,2u)    -> (-u, u)
    - 6   <  t <= 8 : (-u, u)   -> (0,  0)

    X(t): polynomial from 0 → 1 over [0, 8].
    For t > tfinal, we just hold the final state.
    """
    u = 0.707

    seg = tfinal/4
    # ---------------------------
    # Compute boundaries
    # ---------------------------
    p1_0 = np.array([0, 0,   0.1])
    p1_f = np.array([0, u,   u])

    p2_0 = p1_f
    p2_f = np.array([0, 0, 2*u])

    p3_0 = p2_f
    p3_f = np.array([0,-u,   u])

    p4_0 = p3_f
    p4_f = np.array([0, 0,   0])

    #------------------------------
    # Boundary continuity states
    # ---------------------------

    # Segment 1 initial conditions
    v1_0 = np.zeros(3)
    a1_0 = np.zeros(3)
    v1_f = np.zeros(3)
    a1_f = np.zeros(3)
    #------------------------------
     # Compute end state of seg1 at exactly t=2
    p1_end, v1_end, a1_end = diamond_segment(seg,
                                             p1_0, p1_f,
                                             0.0, seg,
                                             v1_0, v1_f,
                                             a1_0, a1_f)

    # For segment 2
    v2_0 = v1_end
    a2_0 = a1_end
    v2_f = np.zeros(3)
    a2_f = np.zeros(3)

    p2_end, v2_end, a2_end = diamond_segment(2*seg,
                                             p2_0, p2_f,
                                             seg, 2*seg,
                                             v2_0, v2_f,
                                             a2_0, a2_f)

    # For segment 3
    v3_0 = v2_end
    a3_0 = a2_end
    v3_f = np.zeros(3)
    a3_f = np.zeros(3)

    p3_end, v3_end, a3_end = diamond_segment(3*seg,
                                             p3_0, p3_f,
                                             2*seg, 3*seg,
                                             v3_0, v3_f,
                                             a3_0, a3_f)

    # For segment 4
    v4_0 = v3_end
    a4_0 = a3_end
    v4_f = np.zeros(3)
    a4_f = np.zeros(3)

    # -----------------------------------------------
    segement_time = tfinal/4
    # ---------------------------
   
    # ---------------------------
    if t <= tfinal/4:
        pos_yz, vel_yz, acc_yz = diamond_segment(t,
                                                 p1_0, p1_f,
                                                 0.0, segement_time,
                                                 v1_0, v1_f,
                                                 a1_0, a1_f)

    elif t <= tfinal/2:
        pos_yz, vel_yz, acc_yz = diamond_segment(t,
                                                 p2_0, p2_f,
                                                 segement_time, 2*segement_time,
                                                 v2_0, v2_f,
                                                 a2_0, a2_f)

    elif t <= 0.75*tfinal:
        pos_yz, vel_yz, acc_yz = diamond_segment(t,
                                                 p3_0, p3_f,
                                                 2*segement_time, 3*segement_time,
                                                 v3_0, v3_f,
                                                 a3_0, a3_f)

    elif t <= tfinal:
        pos_yz, vel_yz, acc_yz = diamond_segment(t,
                                                 p4_0, p4_f,
                                                 3*segement_time, tfinal,
                                                 v4_0, v4_f,
                                                 a4_0, a4_f)

    else:
        pos_yz, vel_yz, acc_yz = diamond_segment(t,
                                                 p4_0, p4_f,
                                                 3*segement_time, tfinal,
                                                 v4_0, v4_f,
                                                 a4_0, a4_f)


    
    # X motion 
    px, vx, ax = x_traj(t if t <= tfinal else tfinal)

    # Combine X with Y–Z
    pos = pos_yz.copy()
    vel = vel_yz.copy()
    acc = acc_yz.copy()

    pos[0] = px
    vel[0] = vx
    acc[0] = ax

    desired_state = {
        'pos': pos,
        'vel': vel,
        'acc': acc,
        'jerk': np.array([0, 0, 0]),
        'yaw': 0.0,
        'yawdot': 0.0
    }

    return desired_state


###########################################################




if __name__ == "__main__":
    # quick local check 
    t, p, v, a = diamond()
   
    # plt.figure()
    # plt.plot(p[:,1], p[:,2])
    # plt.xlabel("Y")
    # plt.ylabel("Z")
    # plt.axis("equal")
    # plt.title("Diamond trajectory in Y–Z")
    # plt.show()
    pass
