#pragma once

#include <iostream>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>			//Linux 标准头文件，定义了各种符号常数和类型
#include <string.h>		
#include <errno.h>			//错误号头文件，包含系统中各种出错号。

#include <net/if.h>			//用来配置和获取ip地址，掩码，MTU等接口信息的
#include <sys/types.h>		//类型头文件，定义了基本的系统数据类型。
#include <sys/socket.h>		//定义socket的头文件
#include <sys/ioctl.h>		//包含设备I/O通道管理的函数

#include <linux/can.h>		//包含了SocketCAN中大部分的数据结构和函数
#include <linux/can/raw.h>	


/// @brief SocketCan类实现将底层硬件can接口数据传输的封装，只需要在所需要的地方创建类对象，调用read或者write函数即可实现读写操作
class SocketCan
{
public:
    SocketCan(std::string & name);
    SocketCan(std::string & name, long & timeout);
    ~SocketCan();

    int filter(int id);
    inline int read(struct can_frame &frame) { return ::read(socket_, &frame, sizeof(frame)); }
    inline int write(struct can_frame &frame){ return ::write(socket_, &frame, sizeof(frame)); }

private:
    int socket_;
    std::string name_;
    long timeout_;  //ms

    int init();
};

