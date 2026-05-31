
import matplotlib.pyplot as plt
import numpy as np
from circle import circle_traj
from diamond import diamond_traj


def plot_circle():
    t_circle, pos_traj, vel_traj, acc_traj = circle_traj()

    labels = ['x', 'y', 'z']
    plt.figure(figsize=(12, 8))
    for i in range(3):
        plt.subplot(3, 1, i+1)
        plt.plot(t_circle, pos_traj[:, i], label=f'{labels[i]} position')
        plt.plot(t_circle, vel_traj[:, i], '--', label=f'{labels[i]} velocity')
        plt.plot(t_circle, acc_traj[:, i], ':', label=f'{labels[i]} acceleration')
        plt.title(f'{labels[i]} axis (circle)')
        plt.xlabel('Time [s]')
        plt.legend()
    plt.tight_layout()
    plt.show()

    # 3D trajectory
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    ax.plot(pos_traj[:, 0], pos_traj[:, 1], pos_traj[:, 2], label='Circle position')
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.legend()
    plt.title("Circle + straight + return trajectory")
    plt.show()

    #2D projection

    fig, axs = plt.subplots(1, 3, figsize=(15, 4))

    # X–Y plane
    axs[0].plot(pos_traj[:,0], pos_traj[:,1])
    axs[0].set_xlabel('X')
    axs[0].set_ylabel('Y')
    axs[0].set_title('X–Y projection')
    axs[0].axis('equal')

    # X–Z plane
    axs[1].plot(pos_traj[:,0], pos_traj[:,2])
    axs[1].set_xlabel('X')
    axs[1].set_ylabel('Z')
    axs[1].set_title('X–Z projection')
    axs[1].axis('equal')

    # Y–Z plane
    axs[2].plot(pos_traj[:,1], pos_traj[:,2])
    axs[2].set_xlabel('Y')
    axs[2].set_ylabel('Z')
    axs[2].set_title('Y–Z projection')
    axs[2].axis('equal')

    plt.tight_layout()
    plt.show()


def plot_diamond():
    t_diamond, pos_traj, vel_traj, acc_traj = diamond_traj()

    labels = ['x', 'y', 'z']
    plt.figure(figsize=(12, 8))
    for i in range(3):
        plt.subplot(3, 1, i+1)
        plt.plot(t_diamond, pos_traj[:, i], label=f'{labels[i]} position')
        plt.plot(t_diamond, vel_traj[:, i], '--', label=f'{labels[i]} velocity')
        plt.plot(t_diamond, acc_traj[:, i], ':', label=f'{labels[i]} acceleration')
        plt.title(f'{labels[i]} axis (diamond)')
        plt.xlabel('Time [s]')
        plt.legend()
    plt.tight_layout()
    plt.show()

    # 3D trajectory
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')
    ax.plot(pos_traj[:, 0], pos_traj[:, 1], pos_traj[:, 2], label='Diamond position')
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.legend()
    plt.title("Diamond trajectory")
    plt.show()

    # 2D trajectory
    fig, axs = plt.subplots(1, 3, figsize=(15, 4))

    # X–Y plane
    axs[0].plot(pos_traj[:,0], pos_traj[:,1])
    axs[0].set_xlabel('X')
    axs[0].set_ylabel('Y')
    axs[0].set_title('X–Y projection')
    axs[0].axis('equal')

    # X–Z plane
    axs[1].plot(pos_traj[:,0], pos_traj[:,2])
    axs[1].set_xlabel('X')
    axs[1].set_ylabel('Z')
    axs[1].set_title('X–Z projection')
    axs[1].axis('equal')

    # Y–Z plane
    axs[2].plot(pos_traj[:,1], pos_traj[:,2])
    axs[2].set_xlabel('Y')
    axs[2].set_ylabel('Z')
    axs[2].set_title('Y–Z projection')
    axs[2].axis('equal')

    plt.tight_layout()
    plt.show()


def main():
    plot_circle()
    plot_diamond()


if __name__ == "__main__":
    main()
