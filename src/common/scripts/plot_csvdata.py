'''
Author: Boyi Yuan
Date: 2024-12-28 12:27:46
LastEditTime: 2024-12-28 12:32:55
FilePath: /111/common/scripts/plot_csvdata.py
Description: 用于绘制控制部分向底盘发送的数据和传感器测量得到的实际执行的数据

Copyright (c) 2024 by betterYBY@outlook.com, All Rights Reserved. 
'''
import pandas as pd
import matplotlib.pyplot as plt

# 读取CSV文件
# namepiece根据文件后缀名自己改
namepiece = ''
imugnss = pd.read_csv('src/common/csv/imu_gnss' + namepiece + '.csv')
cmd = pd.read_csv('src/common/csv/cmd' + namepiece + '.csv')

# 将时间戳转换为相对时间
imugnss['timestamp'] = imugnss['timestamp'] - imugnss['timestamp'][0]
cmd['timestamp'] = cmd['timestamp'] - cmd['timestamp'][0]

# 将 Pandas Series 转换为 NumPy 数组
imugnss_timestamp = imugnss['timestamp'].to_numpy()
imugnss_vx = imugnss['v_x'].to_numpy()
imugnss_wz = imugnss['w_z'].to_numpy()

cmd_timestamp = cmd['timestamp'].to_numpy()
cmd_vx = cmd['v_x'].to_numpy()
cmd_wz = cmd['w_z'].to_numpy()

# 绘制第一个图
plt.figure(1)
plt.plot(imugnss_timestamp, imugnss_vx, 'r-', label='imugnss')
plt.plot(cmd_timestamp, cmd_vx, 'b-', label='cmd')
plt.legend()
plt.title('v_x')

# 绘制第二个图
plt.figure(2)
plt.plot(imugnss_timestamp, imugnss_wz, 'r-', label='imugnss')
plt.plot(cmd_timestamp, cmd_wz, 'b-', label='cmd')
plt.legend()
plt.title('w_z')

# 显示图形
plt.show()
