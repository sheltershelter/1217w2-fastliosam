"""设备 NED 世界系到 ROS ENU 世界系的坐标转换。

四元数采用 (x, y, z, w)，表示从机体系到世界系的主动旋转。
"""
import math


def _multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def body_to_flu(vector, convention):
    """FRD(前右下) -> FLU(前左上)；源数据已是 FLU 时保持不变。"""
    x, y, z = vector
    return (x, -y, -z) if convention == "frd" else (x, y, z)


def orientation_to_enu(quaternion, convention):
    """R_ENU_FLU = R_ENU_NED * R_NED_DEVICE * R_DEVICE_FLU。"""
    norm = math.sqrt(sum(v * v for v in quaternion))
    if not math.isfinite(norm) or norm == 0.0:
        raise ValueError("无效的姿态四元数")
    q = tuple(v / norm for v in quaternion)
    s = math.sqrt(0.5)
    q = _multiply((s, s, 0.0, 0.0), q)  # 世界系 NED -> ENU
    if convention == "frd":
        q = _multiply(q, (1.0, 0.0, 0.0, 0.0))  # 机体系 FLU -> FRD
    return q


def world_to_body(vector, quaternion):
    """将 ENU 世界系向量旋转到该四元数定义的 FLU 机体系。"""
    x, y, z, w = quaternion
    conjugate = (-x, -y, -z, w)
    return _multiply(_multiply(conjugate, (*vector, 0.0)), quaternion)[:3]
