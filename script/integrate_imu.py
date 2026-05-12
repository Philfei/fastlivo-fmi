from math import sqrt, cos, sin
import numpy as np
import argparse

def read_imu_data(file_path):
    times, ax, ay, az, wx, wy, wz = [], [], [], [], [], [], []
    with open(file_path, 'r') as f:
        for line in f.readlines():
            if line.startswith('#'):
                continue
            values = line.split()
            times.append(float(values[0]))
            ax.append(float(values[1]))
            ay.append(float(values[2]))
            az.append(float(values[3]))
            wx.append(float(values[4]))
            wy.append(float(values[5]))
            wz.append(float(values[6]))
    return [times, ax, ay, az, wx, wy, wz]

def get_prior(orig_traj_path):
    times = []
    p0x, p0y, p0z = 0, 0, 0
    q0x, q0y, q0z, q0w = 0, 0, 0, 1
    with open(orig_traj_path, 'r') as f:
        for line in f.readlines():
            if line.startswith('#'):
                continue
            values = line.split()
            times.append(float(values[0]))
            p0x = float(values[1])
            p0y = float(values[2])
            p0z = float(values[3])
            q0x = float(values[4])
            q0y = float(values[5])
            q0z = float(values[6])
            q0w = float(values[7])
            break
    return times, p0x, p0y, p0z, q0x, q0y, q0z, q0w

def save_integrate_traj(save_path, times, px, py, pz, qx, qy, qz, qw):
    with open(save_path, 'w') as f:
        for i in range(len(times)-1):
            f.write('{} {} {} {} {} {} {} {}\n'.format(times[i], px[i], py[i], pz[i], qx[i], qy[i], qz[i], qw[i]))

def quat_multi(qx1, qy1, qz1, qw1, qx2, qy2, qz2, qw2):
    qw = qw1 * qw2 - qx1 * qx2 - qy1 * qy2 - qz1 * qz2
    qx = qw1 * qx2 + qx1 * qw2 + qy1 * qz2 - qz1 * qy2
    qy = qw1 * qy2 - qx1 * qz2 + qy1 * qw2 + qz1 * qx2
    qz = qw1 * qz2 + qx1 * qy2 - qy1 * qx2 + qz1 * qw2
    norm = sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    qw /= norm
    qx /= norm
    qy /= norm
    qz /= norm
    return qx, qy, qz, qw

def update_quat(qx, qy, qz, qw, wx, wy, wz, dt):
    omega_mag = sqrt(wx**2 + wy**2 + wz**2)
    if omega_mag < 1e-8:
        return qx, qy, qz, qw
    axis_x = wx / omega_mag
    axis_y = wy / omega_mag
    axis_z = wz / omega_mag
    angle = omega_mag * dt
    half_angle = 0.5 * angle
    sin_half = sin(half_angle)
    cos_half = cos(half_angle)
    dqw = cos_half
    dqx = axis_x * sin_half
    dqy = axis_y * sin_half
    dqz = axis_z * sin_half
    return quat_multi(qx, qy, qz, qw, dqx, dqy, dqz, dqw)

def quaternion_to_rotation_matrix(x, y, z, w):
    R = np.array([
        [1 - 2*y*y - 2*z*z, 2*x*y - 2*w*z,     2*x*z + 2*w*y],
        [2*x*y + 2*w*z,     1 - 2*x*x - 2*z*z, 2*y*z - 2*w*x],
        [2*x*z - 2*w*y,     2*y*z + 2*w*x,     1 - 2*x*x - 2*y*y]
    ])
    return R

def quaternion_from_rotaion_matrix(matrix):
    """
    计算旋转矩阵的四元数表示
    """
    m = matrix
    tr = m[0, 0] + m[1, 1] + m[2, 2]

    if tr > 0:
        S = np.sqrt(tr + 1.0) * 2  # S = 4 * w
        qw = 0.25 * S
        qx = (m[2, 1] - m[1, 2]) / S
        qy = (m[0, 2] - m[2, 0]) / S
        qz = (m[1, 0] - m[0, 1]) / S
    elif (m[0, 0] > m[1, 1]) and (m[0, 0] > m[2, 2]):
        S = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2  # S = 4 * x
        qw = (m[2, 1] - m[1, 2]) / S
        qx = 0.25 * S
        qy = (m[0, 1] + m[1, 0]) / S
        qz = (m[0, 2] + m[2, 0]) / S
    elif m[1, 1] > m[2, 2]:
        S = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2  # S = 4 * y
        qw = (m[0, 2] - m[2, 0]) / S
        qx = (m[0, 1] + m[1, 0]) / S
        qy = 0.25 * S
        qz = (m[1, 2] + m[2, 1]) / S
    else:
        S = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2  # S = 4 * z
        qw = (m[1, 0] - m[0, 1]) / S
        qx = (m[0, 2] + m[2, 0]) / S
        qy = (m[1, 2] + m[2, 1]) / S
        qz = 0.25 * S

    return qx, qy, qz, qw

def so3_skew(axis):
    """
    计算SO(3)的反对称矩阵
    """
    return np.array([
        [0, -axis[2], axis[1]],
        [axis[2], 0, -axis[0]],
        [-axis[1], axis[0], 0]
    ])

def so3_exp(omega):
    """
    计算SO(3)的指数映射
    """
    theta = np.linalg.norm(omega)
    if theta < 1e-8:
        return np.eye(3)
    axis = omega / theta
    sin_theta = np.sin(theta)
    cos_theta = np.cos(theta)
    return cos_theta * np.eye(3) + (1 - cos_theta) * np.outer(axis, axis) + sin_theta * so3_skew(axis)

def accel_world(ax, ay, az, qx, qy, qz, qw, g):
    rot = quaternion_to_rotation_matrix(qx, qy, qz, qw)
    a_body = np.array([ax, ay, az])
    return rot @ a_body - g

def euler_step(pos, vel, quat, acc_body, gyr, dt, g):
    """
    用欧拉法更新 pos, vel, quat
    """

    delta_theta = [gyr[i] * dt for i in range(3)]
    delta_vel_b = [acc_body[i] * dt for i in range(3)]
    rot = quaternion_to_rotation_matrix(*quat)
    # acc_body0 = acc_body + rot.transpose() @ g
    # delta_vel_b = [acc_body0[i] * dt for i in range(3)]
    vel_comp = rot @ (0.5 * np.cross(np.array(delta_theta), np.array(delta_vel_b)))
    # print(vel_comp)

    # 计算世界坐标系下的加速度
    a_world = accel_world(*acc_body, *quat, g)
    
    # 更新速度和位置（欧拉法）
    vel_new = vel + a_world * dt + vel_comp 
    # vel_new = vel + a_world * dt
    pos_new = pos + (vel + vel_new) / 2 * dt
    
    # 更新四元数
    quat_new = update_quat(*quat, *gyr, dt)
    
    return pos_new, vel_new, quat_new


if __name__ == '__main__':
    # 添加命令行参数解析
    parser = argparse.ArgumentParser(description='IMU data integration for trajectory generation')
    parser.add_argument('-i', '--imu', type=str, default='./imu_reading.txt', 
                        help='Input IMU data file (default: ./imu_reading.txt)')
    parser.add_argument('-t', '--traj', type=str, default='./traj_tum.txt', 
                        help='Input trajectory file (default: ./traj_tum.txt)')
    parser.add_argument('-o', '--output', type=str, default='./traj_imu_integrate.txt', 
                        help='Output integrated trajectory file (default: ./traj_imu_integrate.txt)')
    args = parser.parse_args()

    imu_path = args.imu
    orig_traj_path = args.traj
    save_path = args.output

    imu_data = read_imu_data(imu_path)
    prior_data = get_prior(orig_traj_path)

    times = imu_data[0]
    px, py, pz, qxs, qys, qzs, qws = [], [], [], [], [], [], []

    pos = np.array([prior_data[1], prior_data[2], prior_data[3]])
    vel = np.zeros(3)
    quat = [prior_data[4], prior_data[5], prior_data[6], prior_data[7]]

    g = np.array([0, 0, 9.80])

    px.append(pos[0])
    py.append(pos[1])
    pz.append(pos[2])
    qxs.append(quat[0])
    qys.append(quat[1])
    qzs.append(quat[2])
    qws.append(quat[3])

    axs, ays, azs = imu_data[1], imu_data[2], imu_data[3]
    wxs, wys, wzs = imu_data[4], imu_data[5], imu_data[6]

    dtheta0 = np.array([0, 0, 0])
    dvel0 = np.array([0, 0, 0])

    for i in range(1, len(times)):
        dt = times[i] - times[i-1]
        acc_body = [axs[i], ays[i], azs[i]]
        gyr = [wxs[i], wys[i], wzs[i]]
        # pos, vel, quat = euler_step(pos, vel, quat, acc_body, gyr, dt, g)

        rot = quaternion_to_rotation_matrix(*quat)

        dvel1 = np.array(acc_body) * dt
        dtheta1 = np.array(gyr) * dt

        dvfb = dvel1 + np.cross(dtheta1, dvel1) / 2.0 + (np.cross(dtheta0, dvel1) + np.cross(dvel0, dtheta1)) / 12.0
        vel_new = vel + rot @ dvfb - g * dt
        # vel_new = vel + (rot @ np.array(acc_body) - g) * dt

        pos_new = pos + (vel + vel_new) / 2.0 * dt

        dtheta_temp = dtheta1 + np.cross(dtheta0, dtheta1) / 12.0
        rot_new = rot @ so3_exp(dtheta_temp)
        quat_new = quaternion_from_rotaion_matrix(rot_new)
        # quat_new = update_quat(*quat, *dtheta_temp, 1.0)

        pos = pos_new
        vel = vel_new
        quat = quat_new

        dtheta0 = dtheta1
        dvel0 = dvel1

        px.append(pos[0])
        py.append(pos[1])
        pz.append(pos[2])
        qxs.append(quat[0])
        qys.append(quat[1])
        qzs.append(quat[2])
        qws.append(quat[3])

    save_integrate_traj(save_path, times, px, py, pz, qxs, qys, qzs, qws)
