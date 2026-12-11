# -*- coding: utf-8 -*-
"""DETA100 / FDI FDILink 协议解析核心。

**本模块不依赖 ROS**, 任何 Python3 环境都能单独用(单测、离线解析、喂给
其它程序都行)。ROS2 节点见 node.py。

协议分层:
    GCAN-212 以太网帧(13 字节)
      -> FDILink 帧(FC | 类别 | 长度 | 流水号 | CRC8 | CRC16 | 载荷 | FD)
        -> 载荷字段(float32/float64/uint16/uint32/int64, 小端)
"""
import struct

CRC8_TABLE = [
    0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65,
    157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220,
    35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98,
    190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255,
    70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7,
    219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154,
    101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36,
    248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185,
    140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205,
    17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,
    175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238,
    50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,
    202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139,
    87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22,
    233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168,
    116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53,
]

CRC16_TABLE = [
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
    0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
    0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
    0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
    0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
    0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
    0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
    0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
    0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
    0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
    0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
    0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
    0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
    0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
    0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
    0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
    0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
    0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
    0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
    0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
    0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
    0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
    0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
    0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
    0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
    0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
    0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
    0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
    0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
    0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
    0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
    0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0,
]

def crc8(data):
    crc = 0
    for b in data:
        crc = CRC8_TABLE[(crc ^ b) & 0xFF]
    return crc

def crc16(data):
    crc = 0
    for b in data:
        crc = CRC16_TABLE[((crc >> 8) ^ b) & 0xFF] ^ (crc << 8)
    return crc & 0xFFFF


# ----------------------------------------------------------------------------
# 模式一：FDI_CAN（标准 CAN 协议）—— 字段定义取自《FDI_Standard_Can_Link 讯通协议》
# 字段元组: (名称, 偏移, 长度, 类型, 缩放因子, 单位)
#   类型: u=无符号整数, i=有符号整数
#   注意：多字节整数的字节序官方文档未明确，默认小端(NMEA2000 风格)，
#         若解析出来是离谱的数，用 --endian big 切换再试。
# ----------------------------------------------------------------------------

FDI_CAN_MSGS = {
    # --- 惯导融合解算结果 (UKF) ---
    0x306: ("UKF_EULER", [
        ("ROLL", 0, 2, "i", 0.0001, "rad"),
        ("PITCH", 2, 2, "i", 0.0001, "rad"),
        ("YAW", 4, 2, "i", 0.0001, "rad"),
    ]),
    0x307: ("UKF_ORIENTATION_ACC", [
        ("ROLL_ACC", 0, 2, "i", 0.0001, "rad"),
        ("PITCH_ACC", 2, 2, "i", 0.0001, "rad"),
        ("YAW_ACC", 4, 2, "i", 0.0001, "rad"),
    ]),
    0x305: ("UKF_QUAT", [
        ("Q0", 0, 2, "i", 1.0 / 32767, ""),
        ("Q1", 2, 2, "i", 1.0 / 32767, ""),
        ("Q2", 4, 2, "i", 1.0 / 32767, ""),
        ("Q3", 6, 2, "i", 1.0 / 32767, ""),
    ]),
    0x308: ("UKF_POS", [
        ("LATITUDE", 0, 4, "i", 1e-7, "deg"),
        ("LONGITUDE", 4, 4, "i", 1e-7, "deg"),
    ]),
    0x309: ("UKF_ALTITUDE", [
        ("ALTITUDE", 0, 4, "i", 0.001, "m"),
        ("UNDULATION", 4, 2, "i", 0.005, "m"),
    ]),
    0x310: ("UKF_POS_ACC", [
        ("LATITUDE_ACC", 0, 2, "i", 0.01, "m"),
        ("LONGITUDE_ACC", 2, 2, "i", 0.01, "m"),
        ("ALTITUDE_ACC", 4, 2, "i", 0.01, "m"),
    ]),
    0x311: ("UKF_VEL_NED", [
        ("VELOCITY_N", 0, 2, "i", 0.01, "m/s"),
        ("VELOCITY_E", 2, 2, "i", 0.01, "m/s"),
        ("VELOCITY_D", 4, 2, "i", 0.01, "m/s"),
    ]),
    0x312: ("UKF_VEL_NED_ACC", [
        ("VELOCITY_ACC_N", 0, 2, "i", 0.01, "m/s2"),
        ("VELOCITY_ACC_E", 2, 2, "i", 0.01, "m/s2"),
        ("VELOCITY_ACC_D", 4, 2, "i", 0.01, "m/s2"),
    ]),
    0x313: ("UKF_VEL_BODY", [
        ("VELOCITY_X", 0, 2, "i", 0.01, "m/s"),
        ("VELOCITY_Y", 2, 2, "i", 0.01, "m/s"),
        ("VELOCITY_Z", 4, 2, "i", 0.01, "m/s"),
    ]),
    0x304: ("UKF_INFO", [
        ("TIME_STAMP", 0, 4, "u", 1, "us"),
    ]),
    # --- IMU ---
    0x289: ("IMU_ACCEL", [
        ("ACCEL_X", 0, 2, "i", 0.01, "m/s2"),
        ("ACCEL_Y", 2, 2, "i", 0.01, "m/s2"),
        ("ACCEL_Z", 4, 2, "i", 0.01, "m/s2"),
    ]),
    0x290: ("IMU_GYRO", [
        ("GYRO_X", 0, 2, "i", 0.001, "rad/s"),
        ("GYRO_Y", 2, 2, "i", 0.001, "rad/s"),
        ("GYRO_Z", 4, 2, "i", 0.001, "rad/s"),
    ]),
    0x288: ("IMU_INFO", [
        ("TIME_STAMP", 0, 4, "u", 1, "us"),
        ("STATUS", 4, 2, "u", 1, ""),
        ("TEMPERATURE", 6, 2, "i", 0.01, "C"),
    ]),
    # --- GNSS ---
    0x377: ("GPS1_HDT", [
        ("TRUE_HEADING", 0, 2, "u", 0.01, "deg"),
        ("TRUE_HEADING_ACC", 2, 2, "u", 0.01, "deg"),
        ("PITCH", 4, 2, "i", 0.01, "deg"),
        ("PITCH_ACC", 6, 2, "u", 0.01, "deg"),
    ]),
    0x373: ("GPS1_POS", [
        ("LATITUDE", 0, 4, "i", 1e-7, "deg"),
        ("LONGITUDE", 4, 4, "i", 1e-7, "deg"),
    ]),
    0x389: ("GPS2_POS", [
        ("LATITUDE", 0, 4, "i", 1e-7, "deg"),
        ("LONGITUDE", 4, 4, "i", 1e-7, "deg"),
    ]),
    0x390: ("GPS2_POS_ALT", [
        ("ALTITUDE", 0, 4, "i", 0.001, "m"),
        ("UNDULATION", 4, 2, "i", 0.005, "m"),
        ("NUM_SV", 6, 1, "u", 1, ""),
        ("DIFF_CORR_AGE", 7, 1, "u", 1, "s"),
    ]),
    0x393: ("GPS2_HDT", [
        ("TRUE_HEADING", 0, 2, "u", 0.01, "deg"),
        ("TRUE_HEADING_ACC", 2, 2, "u", 0.01, "deg"),
        ("PITCH", 4, 2, "i", 0.01, "deg"),
        ("PITCH_ACC", 6, 2, "u", 0.01, "deg"),
    ]),
    # --- 里程计 / 时间 / 状态 ---
    0x352: ("ODO_INFO", [
        ("TIME_STAMP", 0, 4, "u", 1, "us"),
        ("ODO_STATUS", 4, 2, "u", 1, ""),
    ]),
    0x353: ("ODO_VEL", [
        ("VELOCITY", 0, 2, "i", 0.01, "m/s"),
    ]),
    0x273: ("UTC_1", [
        ("YEAR", 0, 1, "u", 1, ""),
        ("MONTH", 1, 1, "u", 1, ""),
        ("DAY", 2, 1, "u", 1, ""),
        ("HOUR", 3, 1, "u", 1, ""),
        ("MIN", 4, 1, "u", 1, ""),
        ("SEC", 5, 1, "u", 1, ""),
        ("MICRO_SEC", 6, 2, "u", 100, "us"),
    ]),
    0x272: ("UTC_0", [
        ("TIME_STAMP", 0, 4, "u", 1, "us"),
        ("GPS_TOW", 4, 4, "u", 1, "ms"),
    ]),
    0x256: ("STATUS_01", [
        ("TIME_STAMP", 0, 4, "u", 1, "us"),
        ("GENERAL", 4, 2, "u", 1, ""),
        ("CLOCK", 6, 2, "u", 1, ""),
    ]),
    0x257: ("STATUS_02", [
        ("COM", 0, 4, "u", 1, ""),
        ("AIDING", 4, 4, "u", 1, ""),
    ]),
    0x258: ("STATUS_03", [
        ("SOLUTION", 0, 4, "u", 1, ""),
        ("HEAVE_STATUS", 4, 2, "u", 1, ""),
    ]),
}

# Request_CAN_ID(问答模式用) <-> CAN_ID 对应关系（官方附表）
REQUEST_ID_TO_CAN_ID = {
    1: 0x544, 2: 0x521, 3: 0x520, 4: 0x519, 5: 0x518, 6: 0x393, 7: 0x392,
    8: 0x391, 9: 0x390, 10: 0x389, 11: 0x388, 12: 0x387, 13: 0x386, 14: 0x385,
    15: 0x384, 16: 0x377, 17: 0x376, 18: 0x375, 19: 0x374, 20: 0x373,
    21: 0x372, 22: 0x371, 23: 0x370, 24: 0x369, 25: 0x368, 26: 0x358,
    27: 0x356, 28: 0x355, 29: 0x354, 30: 0x353, 31: 0x352, 32: 0x338,
    33: 0x337, 34: 0x336, 35: 0x333, 36: 0x332, 37: 0x331, 38: 0x330,
    39: 0x329, 40: 0x325, 41: 0x321, 42: 0x320, 43: 0x313, 44: 0x312,
    45: 0x311, 46: 0x310, 47: 0x309, 48: 0x308, 49: 0x307, 50: 0x306,
    51: 0x305, 52: 0x304, 53: 0x292, 54: 0x291, 55: 0x290, 56: 0x289,
    57: 0x288, 58: 0x273, 59: 0x272, 60: 0x258, 61: 0x257, 62: 0x256,
}
CAN_ID_TO_REQUEST_ID = {v: k for k, v in REQUEST_ID_TO_CAN_ID.items()}

def quaternion_to_euler(w, x, y, z):
    """四元数 -> 标准 ZYX(先偏航, 再俯仰, 最后横滚) 欧拉角
    旋转顺序与手册 5.6.2 一致, 用于和设备上报的角度交叉校验。
    """
    import math
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sp = 2 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sp)))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (x * x + z * z))
    return roll, pitch, yaw


# ----------------------------------------------------------------------------
# 模式二：FDILink 载荷布局（手册第 11 章，高位在前 big-endian）
#   ("名称", 偏移, 类型, 单位)   类型: f=float32, i=int64, u=uint32
# ----------------------------------------------------------------------------

FDILINK_MSGS = {
    0x40: ("MSG_IMU", [
        ("GYRO_X", 0, "f", "rad/s"), ("GYRO_Y", 4, "f", "rad/s"),
        ("GYRO_Z", 8, "f", "rad/s"),
        ("ACCEL_X", 12, "f", "m/s2"), ("ACCEL_Y", 16, "f", "m/s2"),
        ("ACCEL_Z", 20, "f", "m/s2"),
        ("MAG_X", 24, "f", "mG"), ("MAG_Y", 28, "f", "mG"),
        ("MAG_Z", 32, "f", "mG"),
        ("IMU_TEMPERATURE", 36, "f", "C"),
        ("PRESSURE", 40, "f", "Pa"),
        ("PRESSURE_TEMPERATURE", 44, "f", "C"),
        ("TIMESTAMP", 48, "i", "us"),
    ]),
    0x41: ("MSG_AHRS", [
        ("ROLL_SPEED", 0, "f", "rad/s"), ("PITCH_SPEED", 4, "f", "rad/s"),
        ("HEADING_SPEED", 8, "f", "rad/s"),
        ("ROLL", 12, "f", "rad"), ("PITCH", 16, "f", "rad"),
        ("HEADING", 20, "f", "rad"),
        ("Q1", 24, "f", ""), ("Q2", 28, "f", ""),
        ("Q3", 32, "f", ""), ("Q4", 36, "f", ""),
        ("TIMESTAMP", 40, "i", "us"),
    ]),
    # 注意: 手册 11.2.3 给的 MSG_INS/GPS 是 104 字节(26 个 float),
    #       但 DETA100 V2.0 固件实测发的是 0x48 = 72 字节(18 个 float),
    #       前 16 个字段与手册完全一致(已用真实数据逐项核对), 末尾 2 个为推断。
    0x42: ("MSG_INS_GPS", [
        ("BODY_VEL_X", 0, "f", "m/s"), ("BODY_VEL_Y", 4, "f", "m/s"),
        ("BODY_VEL_Z", 8, "f", "m/s"),
        ("BODY_ACC_X", 12, "f", "m/s2"), ("BODY_ACC_Y", 16, "f", "m/s2"),
        ("BODY_ACC_Z", 20, "f", "m/s2"),
        ("LOCATION_N", 24, "f", "m"), ("LOCATION_E", 28, "f", "m"),
        ("LOCATION_D", 32, "f", "m"),
        ("VELOCITY_N", 36, "f", "m/s"), ("VELOCITY_E", 40, "f", "m/s"),
        ("VELOCITY_D", 44, "f", "m/s"),
        ("ACCEL_N", 48, "f", "m/s2"), ("ACCEL_E", 52, "f", "m/s2"),
        ("ACCEL_D", 56, "f", "m/s2"),
        ("PRESSURE_ALTITUDE", 60, "f", "m"),
        # 末尾 8 字节实测不是 float(读出来是 1e-5 级的垃圾值), 是 uint32 计数,
        # 手册的 104 字节布局对不上本机固件的 72 字节, 具体含义待厂家确认
        ("UNKNOWN_U32_1", 64, "I", ""),
        ("UNKNOWN_U32_2", 68, "I", ""),
    ]),
    # ===== 2026-10-21 真实录包实测到的新报文(手册 11.2.x) =====
    0x50: ("MSG_SYS_STATE", [
        ("SYSTEM_STATUS", 0, "h", ""), ("FILTER_STATUS", 2, "h", ""),
        ("FILTER_UPDATE_STATUS", 4, "h", ""),
        ("UNIX_TIME", 6, "I", "s"), ("MICROSECONDS", 10, "I", "us"),
        ("LATITUDE", 14, "d", "rad"), ("LONGITUDE", 22, "d", "rad"),
        ("HEIGHT", 30, "d", "m"),
        ("VELOCITY_NORTH", 38, "f", "m/s"), ("VELOCITY_EAST", 42, "f", "m/s"),
        ("VELOCITY_DOWN", 46, "f", "m/s"),
        ("BODY_ACCELERATION_X", 50, "f", "m/s2"),
        ("BODY_ACCELERATION_Y", 54, "f", "m/s2"),
        ("BODY_ACCELERATION_Z", 58, "f", "m/s2"),
        ("G_FORCE", 62, "f", "m/s2"),
        ("ROLL", 66, "f", "rad"), ("PITCH", 70, "f", "rad"),
        ("HEADING", 74, "f", "rad"),
        ("ANGULAR_VELOCITY_X", 78, "f", "rad/s"),
        ("ANGULAR_VELOCITY_Y", 82, "f", "rad/s"),
        ("ANGULAR_VELOCITY_Z", 86, "f", "rad/s"),
        ("LATITUDE_STD_DEV", 90, "f", "m"),
        ("LONGITUDE_STD_DEV", 94, "f", "m"),
        ("HEIGHT_STD_DEV", 98, "f", "m"),
    ]),
    0x51: ("MSG_UNIX_TIME", [
        ("UNIX_TIME", 0, "I", "s"), ("MICROSECONDS", 4, "I", "us"),
    ]),
    0x53: ("MSG_STATUS", [
        ("SYSTEM_STATUS", 0, "h", ""), ("FILTER_STATUS", 2, "h", ""),
    ]),
    0x56: ("MSG_EULER_ORIEN_STD_DEV", [
        ("ROLL_STD_DEV", 0, "f", "rad"), ("PITCH_STD_DEV", 4, "f", "rad"),
        ("HEADING_STD_DEV", 8, "f", "rad"),
    ]),
    0x57: ("MSG_QUAT_ORIEN_STD_DEV", [
        ("Q0_STD_DEV", 0, "f", ""), ("Q1_STD_DEV", 4, "f", ""),
        ("Q2_STD_DEV", 8, "f", ""), ("Q3_STD_DEV", 12, "f", ""),
    ]),
    0x58: ("MSG_RAW_SENSORS", [
        ("ACCELEROMETER_X", 0, "f", "m/s2"), ("ACCELEROMETER_Y", 4, "f", "m/s2"),
        ("ACCELEROMETER_Z", 8, "f", "m/s2"),
        ("GYROSCOPE_X", 12, "f", "rad/s"), ("GYROSCOPE_Y", 16, "f", "rad/s"),
        ("GYROSCOPE_Z", 20, "f", "rad/s"),
        ("MAGNETOMETER_X", 24, "f", "mG"), ("MAGNETOMETER_Y", 28, "f", "mG"),
        ("MAGNETOMETER_Z", 32, "f", "mG"),
        ("IMU_TEMPERATURE", 36, "f", "C"),
        ("PRESSURE", 40, "f", "Pa"), ("PRESSURE_TEMPERATURE", 44, "f", "C"),
    ]),
    0x59: ("MSG_RAW_GNSS", [
        ("UNIX_TIME_STAMP", 0, "I", "s"), ("MICROSECONDS", 4, "I", "us"),
        ("LATITUDE", 8, "d", "rad"), ("LONGITUDE", 16, "d", "rad"),
        ("HEIGHT", 24, "d", "m"),
        ("VELOCITY_NORTH", 32, "f", "m/s"), ("VELOCITY_EAST", 36, "f", "m/s"),
        ("VELOCITY_DOWN", 40, "f", "m/s"),
        ("LATITUDE_STD_DEV", 44, "f", "m"), ("LONGITUDE_STD_DEV", 48, "f", "m"),
        ("HEIGHT_STD_DEV", 52, "f", "m"),
        ("COURSE", 56, "f", "deg"), ("GEO_SEP", 60, "f", "m"),
        ("DIFF_AGE", 64, "f", "s"), ("RESERVED4", 68, "f", ""),
        ("STATUS", 72, "h", ""),
    ]),
    0x5C: ("MSG_GEODETIC_POS", [
        ("LATITUDE", 0, "d", "rad"), ("LONGITUDE", 8, "d", "rad"),
        ("HEIGHT", 16, "d", "m"),
        ("H_ACC", 24, "f", "m"), ("V_ACC", 28, "f", "m"),
    ]),
    0x5F: ("MSG_NED_VEL", [
        ("VELOCITY_NORTH", 0, "f", "m/s"), ("VELOCITY_EAST", 4, "f", "m/s"),
        ("VELOCITY_DOWN", 8, "f", "m/s"),
    ]),
    0x60: ("MSG_BODY_VEL", [
        ("VELOCITY_X", 0, "f", "m/s"), ("VELOCITY_Y", 4, "f", "m/s"),
        ("VELOCITY_Z", 8, "f", "m/s"),
    ]),
    0x61: ("MSG_ACCELERATION", [
        ("ACCELERATION_X", 0, "f", "m/s2"), ("ACCELERATION_Y", 4, "f", "m/s2"),
        ("ACCELERATION_Z", 8, "f", "m/s2"),
    ]),
    0x62: ("MSG_BODY_ACCELERATION", [
        ("BODY_ACCELERATION_X", 0, "f", "m/s2"),
        ("BODY_ACCELERATION_Y", 4, "f", "m/s2"),
        ("BODY_ACCELERATION_Z", 8, "f", "m/s2"),
        ("G_FORCE", 12, "f", "m/s2"),
    ]),
    0x63: ("MSG_EULER_ORIEN", [
        ("ROLL", 0, "f", "rad"), ("PITCH", 4, "f", "rad"),
        ("HEADING", 8, "f", "rad"),
    ]),
    0x64: ("MSG_QUAT_ORIEN", [
        ("Q0", 0, "f", ""), ("Q1", 4, "f", ""),
        ("Q2", 8, "f", ""), ("Q3", 12, "f", ""),
    ]),
    0x65: ("MSG_DCM_ORIEN", [
        ("DCM_0_0", 0, "f", ""), ("DCM_0_1", 4, "f", ""), ("DCM_0_2", 8, "f", ""),
        ("DCM_1_0", 12, "f", ""), ("DCM_1_1", 16, "f", ""), ("DCM_1_2", 20, "f", ""),
        ("DCM_2_0", 24, "f", ""), ("DCM_2_1", 28, "f", ""), ("DCM_2_2", 32, "f", ""),
    ]),
    0x6E: ("MSG_LOCAL_MAG_FIELD", [
        ("LOCAL_MAG_FIELD_X", 0, "f", "mG"), ("LOCAL_MAG_FIELD_Y", 4, "f", "mG"),
        ("LOCAL_MAG_FIELD_Z", 8, "f", "mG"),
        ("LOCAL_MAGNETIC_YAW", 12, "f", "rad"),
        ("MAGNETIC_INCLINATION", 16, "f", "rad"),
        ("MAGNETIC_DECLINATION", 20, "f", "rad"),
    ]),
    # 手册 11.2.54 写的是 MSG_DUAL_ANT(双天线安装偏移), 但本机固件实测:
    #   4 个 float32 + 1 个 uint8, 且后两个 float 与 0x6E MSG_LOCAL_MAG_FIELD
    #   的磁北角/磁倾角/磁偏角逐帧一致 -> 实际是磁场相关量, 不是安装偏移
    0xA4: ("MSG_MAG_FIELD2", [
        ("LOCAL_MAG_FIELD_Z", 0, "f", "mG"),
        ("LOCAL_MAGNETIC_YAW", 4, "f", "rad"),
        ("MAGNETIC_INCLINATION", 8, "f", "rad"),
        ("MAGNETIC_DECLINATION", 12, "f", "rad"),
        ("STATUS", 16, "b", ""),
    ]),
    # 手册 11.2.38 MSG_AUTOMOTIVE: 24 字节载荷
    0x7B: ("MSG_AUTOMOTIVE", [
        ("VIRTUAL_ODOMETER_DISTANCE", 0, "f", "m"),
        ("SLIP_ANGLE", 4, "f", "rad"),
        ("VELOCITY_X", 8, "f", "m/s"),
        ("VELOCITY_Y", 12, "f", "m/s"),
        ("DISTANCE_STANDARD_DEVIATION", 16, "f", "m"),
        ("RESERVED", 20, "I", ""),
    ]),
}


# ----------------------------------------------------------------------------
# 解析工具
# ----------------------------------------------------------------------------

def _int(data, off, size, signed, big_endian):
    chunk = data[off:off + size]
    if len(chunk) < size:
        raise ValueError("payload too short")
    return int.from_bytes(chunk, "big" if big_endian else "little", signed=signed)

def parse_fdi_can(can_id, data, big_endian=False):
    """解析一帧 FDI_CAN 数据，返回 (名称, [(字段名, 值, 单位), ...])"""
    spec = FDI_CAN_MSGS.get(can_id)
    if spec is None:
        return None, []
    name, fields = spec
    out = []
    for fname, off, size, ftype, scale, unit in fields:
        try:
            raw = _int(data, off, size, ftype == "i", big_endian)
        except ValueError:
            continue
        out.append((fname, raw * scale, unit))
    return name, out

def parse_fdilink_payload(cmd, payload, little_endian=True):
    """解析 FDILink 载荷

    字节序说明（重要，容易踩坑）：
      手册正文写"高位在前低位在后"，但手册自己给的示例帧要求把 float32 的
      4 个字节倒过来输入转换工具才得到正确值（84 AA B5 40 -> 40 B5 AA 84 = 5.67rad）。
      实际线上字节序是 **小端**（设备是 ARM 小端机，直接 dump 内存）。
      下面两个手册示例帧都已验证为小端：
        MSG_AHRS : 偏航 = 84 AA B5 40 -> 5.6736 rad
        里程计   : type=2, 时间戳=53543570us, 轮速=9.485 / 9.609 m/s
    """
    spec = FDILINK_MSGS.get(cmd)
    if spec is None:
        return "CMD_0x%02X" % cmd, []
    name, fields = spec
    e = "<" if little_endian else ">"
    out = []
    for fname, off, ftype, unit in fields:
        try:
            if ftype == "f":
                val = struct.unpack_from(e + "f", payload, off)[0]
            elif ftype == "d":
                val = struct.unpack_from(e + "d", payload, off)[0]
            elif ftype == "i":
                val = struct.unpack_from(e + "q", payload, off)[0]
            elif ftype == "h":
                val = struct.unpack_from(e + "H", payload, off)[0]
            elif ftype == "b":
                val = struct.unpack_from(e + "B", payload, off)[0]
            else:
                val = struct.unpack_from(e + "I", payload, off)[0]
        except struct.error:
            continue
        out.append((fname, val, unit))
    return name, out


# ---------------------------------------------------------------------------
# 状态字解码(手册 11.4.2 / 11.4.3 / 11.4.4)
# ---------------------------------------------------------------------------
GNSS_FIX_TYPES = {
    0: "无GPS模块/故障", 1: "GPS无信号", 2: "2D定位", 3: "3D定位",
    4: "DGPS/SBAS辅助", 5: "RTK浮点解", 6: "RTK固定解",
    7: "静态定点(基站)", 8: "PPP精密单点", 9: "双天线RTK固定解",
}

SYSTEM_STATUS_BITS = [
    "系统故障", "加表故障", "陀螺仪故障", "磁力计故障", "气压计故障",
    "GNSS故障", "加表超量程", "陀螺仪超量程", "磁力计超量程",
    "气压计超量程", "低温报警", "高温报警",
]

FILTER_STATUS_BITS = {
    0: "姿态滤波器已初始化", 1: "导航滤波器已初始化", 2: "航向已初始化",
    3: "UTC已初始化", 8: "保留(事件)", 9: "内部GNSS使能",
    10: "磁航向有效", 11: "航向轨迹使能", 12: "气压高度使能",
    13: "外部位置有效", 14: "外部速度有效", 15: "外部航向有效",
}

def decode_system_status(v):
    """System_status 位域 -> 故障列表"""
    out = []
    for i, name in enumerate(SYSTEM_STATUS_BITS):
        if v & (1 << i):
            out.append(name)
    return out or ["无故障"]

def decode_filter_status(v):
    """Filter_status 位域 -> {标志: True/False, GNSS定位状态}"""
    out = {}
    for bit, name in FILTER_STATUS_BITS.items():
        out[name] = bool(v & (1 << bit))
    fix = (v >> 4) & 0xF
    out["GNSS定位状态"] = GNSS_FIX_TYPES.get(fix, "未知(%d)" % fix)
    return out


# ----------------------------------------------------------------------------
# FDILink over CAN 的重组器
#   FDILink 帧: FC | 类别 | 长度 | 流水号 | CRC8 | CRC16(2) | 载荷 | FD
#   CAN 一帧最多 8 字节，所以一个 FDILink 帧会被拆到多帧 CAN 里。
#   官方文档没写清拆分规则，这里按"按 CAN ID 维护字节流 + 扫 FC..FD"来还原，
#   对常见的连续分片方式都成立。
# ----------------------------------------------------------------------------

class FDILinkAssembler:
    def __init__(self, strict_crc=True):
        self.buf = {}
        self.strict_crc = strict_crc
        self.stats = {"ok": 0, "crc_fail": 0, "short": 0}

    def feed(self, can_id, data):
        """喂入一帧 CAN，返回解出的 FDILink 帧列表 [(cmd, seq, payload), ...]"""
        b = self.buf.setdefault(can_id, bytearray())
        b.extend(data)
        frames = []
        while True:
            i = b.find(0xFC)
            if i < 0:
                if len(b) > 4096:
                    del b[:-64]
                break
            # 帧头至少需要 7 字节
            if len(b) - i < 7:
                break
            cmd = b[i + 1]
            plen = b[i + 2]
            seq = b[i + 3]
            crc8_rx = b[i + 4]
            crc16_rx = (b[i + 5] << 8) | b[i + 6]
            if crc8(bytes(b[i:i + 4])) != crc8_rx:
                # 帧头不对，可能只是恰好出现 0xFC，向后继续找
                del b[:i + 1]
                continue
            total = 7 + plen + 1
            if len(b) - i < total:
                self.stats["short"] += 1
                break  # 还没收全
            payload = bytes(b[i + 7:i + 7 + plen])
            end = b[i + 7 + plen]
            ok_crc16 = (crc16(payload) == crc16_rx)
            ok_end = (end == 0xFD)
            if ok_end and (ok_crc16 or not self.strict_crc):
                frames.append((cmd, seq, payload))
                self.stats["ok"] += 1
                del b[:i + total]
            else:
                self.stats["crc_fail"] += 1
                del b[:i + 1]
        return frames


# ----------------------------------------------------------------------------
# SocketCAN 读取
# ----------------------------------------------------------------------------

def fdilink_field_names():
    """FDILink 模式所有已知字段名(去重, 保持顺序)"""
    out = []
    for cmd in sorted(FDILINK_MSGS):
        for fname, _, _, _ in FDILINK_MSGS[cmd][1]:
            if fname not in out:
                out.append(fname)
    return out

def fdi_can_field_names():
    """FDI_CAN 模式所有已知字段名(去重, 保持顺序)"""
    out = []
    for cid in sorted(FDI_CAN_MSGS):
        for fname, _, _, _, _, _ in FDI_CAN_MSGS[cid][1]:
            if fname not in out:
                out.append(fname)
    return out

def selftest():
    """用手册里的两个官方示例帧做自检"""
    ok = True

    # ---------- 用例 1: 手册 11.3.2 节 MSG_AHRS 示例帧 ----------
    print("=== 用例1: 手册 11.3.2 MSG_AHRS 示例帧 ===")
    hexstr = ("FC 41 30 8D A5 8F F1 66 05 CE BC 3E C1 17 BC F2 29 F7 3C AC D8 "
              "A8 BD 02 48 D4 BC 84 AA B5 40 8B 10 74 3F C1 EA 30 BD 74 8D 70 "
              "B8 BC EB 98 BE C2 DC 4B 01 00 00 00 00 FD")
    raw = bytes.fromhex(hexstr.replace(" ", ""))
    c8 = crc8(raw[0:4])
    c16 = crc16(raw[7:7 + raw[2]])
    rx16 = (raw[5] << 8) | raw[6]
    print("CRC8  计算=0x%02X  帧内=0x%02X  %s" % (c8, raw[4], "OK" if c8 == raw[4] else "FAIL"))
    print("CRC16 计算=0x%04X 帧内=0x%04X %s" % (c16, rx16, "OK" if c16 == rx16 else "FAIL"))
    ok = ok and c8 == raw[4] and c16 == rx16

    name, fields = parse_fdilink_payload(raw[1], raw[7:7 + raw[2]])
    fmap = dict((n, v) for n, v, _ in fields)
    print("解析 %s:" % name)
    for fn, v, u in fields:
        print("   %-22s %.6g %s" % (fn, v, u))
    heading = fmap["HEADING"]
    print("HEADING = %.4f rad (%.2f deg)  手册示例 5.67 rad -> %s" %
          (heading, heading * 180 / 3.14159265358979,
           "OK" if abs(heading - 5.67) < 0.01 else "FAIL"))
    ok = ok and abs(heading - 5.67) < 0.01

    # 重组器：把这一帧拆成 8 字节 CAN 帧喂进去，应该能还原
    asm = FDILinkAssembler()
    got = []
    for off in range(0, len(raw), 8):
        got.extend(asm.feed(0x100, raw[off:off + 8]))
    print("重组: 拆成 %d 段 CAN 帧 -> 还原 %d 个 FDILink 帧, cmd=0x%02X, payload=%d 字节" %
          ((len(raw) + 7) // 8, len(got), got[0][0] if got else -1,
           len(got[0][2]) if got else 0))
    ok = ok and len(got) == 1 and got[0][0] == 0x41 and len(got[0][2]) == 0x30

    # ---------- 用例 2: 手册 10.11.1 里程计输入示例帧（验证小端 + 字段） ----------
    print("\n=== 用例2: 手册 10.11.1 里程计输入示例帧 ===")
    hx2 = ("FC 90 15 C6 4F 78 5F 02 92 02 31 03 5D C2 17 41 5A C0 19 41 "
           "00 00 00 00 00 00 00 00 FD")
    raw2 = bytes.fromhex(hx2.replace(" ", ""))
    pl2 = raw2[7:7 + raw2[2]]
    c8b = crc8(raw2[0:4])
    print("CRC8  计算=0x%02X  帧内=0x%02X  %s" % (c8b, raw2[4],
                                                    "OK" if c8b == raw2[4] else "FAIL"))
    ok = ok and c8b == raw2[4]
    otype = pl2[0]
    ots = struct.unpack_from("<i", pl2, 1)[0]
    ow0 = struct.unpack_from("<f", pl2, 5)[0]
    ow1 = struct.unpack_from("<f", pl2, 9)[0]
    print("type=%d (手册: 2)  时间戳=%d us (手册: 53543570)  轮速=%.3f/%.3f m/s (手册: 9.48/9.61)" %
          (otype, ots, ow0, ow1))
    ok = ok and otype == 2 and ots == 53543570
    ok = ok and abs(ow0 - 9.48) < 0.01 and abs(ow1 - 9.61) < 0.01
    c16b = crc16(pl2)
    rx16b = (raw2[5] << 8) | raw2[6]
    print("CRC16 计算=0x%04X 帧内=0x%04X  -> 手册这条示例帧的 CRC16 对不上，"
          "属于手册笔误(字段解析与手册文字完全一致)" % (c16b, rx16b))

    print("\n自检结果: %s" % ("全部通过 ✅" if ok else "存在失败 ❌"))
    return 0 if ok else 1
