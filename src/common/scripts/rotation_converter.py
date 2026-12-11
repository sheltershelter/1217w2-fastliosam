# coding=utf-8

import numpy as np
from scipy.spatial.transform import Rotation as R

def deg2rad(deg):
    return deg / 180.0 * np.pi

def rad2deg(rad):
    return rad * 180.0 / np.pi

def euler_to_other(euler_angles, degrees=False):
    r = R.from_euler('xyz', euler_angles, degrees=degrees)
    rotation_matrix = r.as_matrix()
    quaternion = r.as_quat()
    return rotation_matrix, quaternion

def quaternion_to_other(quaternion, degrees=False):
    r = R.from_quat(quaternion)
    rotation_matrix = r.as_matrix()
    euler_angles = r.as_euler('xyz', degrees=degrees)
    return rotation_matrix, euler_angles

def rotation_matrix_to_other(rotation_matrix, degrees=False):
    r = R.from_matrix(rotation_matrix)
    euler_angles = r.as_euler('xyz', degrees=degrees)
    quaternion = r.as_quat()
    return euler_angles, quaternion

# 将复制的旋转矩阵格式转换为Python列表的列表
def convert_clipboard_rotation_matrix(clipboard_format):
    formatted_str = clipboard_format.replace(';', '')
    return [[float(num) for num in row.split()] for row in formatted_str.strip().split('\n')]

# ---------------------------------------------------- Usage ----------------------------------------------------

# 1. 欧拉角 -> 其他
euler_angles_deg = [1.0, 0, 0]  # 角度欧拉角
euler_angles_rad = [deg2rad(angle) for angle in euler_angles_deg]# 角度欧拉角
# euler_angles_rad = [3.5, -4.345, -3.5]  # 弧度欧拉角

rotation_matrix, quaternion = euler_to_other(euler_angles_rad)
print("--------------- 欧拉角（输入, rad）: ---------------", euler_angles_rad)
print("旋转矩阵:\n", rotation_matrix)
print("四元数:", quaternion)
print("\n")

# # 2. 四元数 -> 其他
# quaternion = [0.00287193879876, 0.000490978323766, -0.988723207132, 0.14972618537]  # 四元数

# rotation_matrix, euler_angles = quaternion_to_other(quaternion)
# print("--------------- 四元数（输入）: ---------------", quaternion)
# print("旋转矩阵:\n", rotation_matrix)
# print("欧拉角(弧度):", euler_angles)
# print("欧拉角(角度):", [rad2deg(angle) for angle in euler_angles])
# print("\n")

# 3. 旋转矩阵 -> 其他
# clipboard_rotation_matrix = """                 
# 0.999999  -0.00145395 -0.000855371 
#   0.00145457     0.999999  0.000718823   
#  0.000854328 -0.000720107     0.999999
# """             
# rotation_matrix = convert_clipboard_rotation_matrix(clipboard_rotation_matrix)  

# euler_angles, quaternion = rotation_matrix_to_other(rotation_matrix)
# print("--------------- 旋转矩阵（输入） ---------------")
# print("欧拉角(弧度):", euler_angles)
# print("欧拉角(角度):", [rad2deg(angle) for angle in euler_angles])
# print("四元数:", quaternion)
# print("\n")
