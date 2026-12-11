#include "serial_unpack/inclinometer_serial_manager.h"

#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace
{
speed_t toBaudrate(uint32_t baudrate)
{
    switch (baudrate)
    {
    case 9600:
        return B9600;
    case 19200:
        return B19200;
    case 38400:
        return B38400;
    case 57600:
        return B57600;
    case 115200:
        return B115200;
    case 230400:
        return B230400;
    case 460800:
        return B460800;
    case 921600:
        return B921600;
    default:
        return B115200;
    }
}
} // namespace

namespace Inclinometer
{
SerialPort::~SerialPort()
{
    close();
}

bool SerialPort::open(const std::string & port, uint32_t baudrate, uint32_t timeout_ms)
{
    close();
    timeout_ms_ = timeout_ms;

    fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
    {
        return false;
    }

    termios options{};
    if (tcgetattr(fd_, &options) != 0)
    {
        close();
        return false;
    }

    cfmakeraw(&options);
    const speed_t speed = toBaudrate(baudrate);
    cfsetispeed(&options, speed);
    cfsetospeed(&options, speed);
    options.c_cflag |= static_cast<tcflag_t>(CLOCAL | CREAD);
    options.c_cflag &= static_cast<tcflag_t>(~PARENB);
    options.c_cflag &= static_cast<tcflag_t>(~CSTOPB);
    options.c_cflag &= static_cast<tcflag_t>(~CSIZE);
    options.c_cflag |= CS8;
    options.c_cc[VMIN] = 0;
    options.c_cc[VTIME] = static_cast<cc_t>(std::min<uint32_t>(timeout_ms_ / 100, 255));

    if (tcsetattr(fd_, TCSANOW, &options) != 0)
    {
        close();
        return false;
    }
    tcflush(fd_, TCIOFLUSH);
    return true;
}

void SerialPort::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialPort::isOpen() const
{
    return fd_ >= 0;
}

size_t SerialPort::available() const
{
    if (fd_ < 0)
    {
        return 0;
    }

    int bytes_available = 0;
    if (ioctl(fd_, FIONREAD, &bytes_available) != 0 || bytes_available < 0)
    {
        return 0;
    }
    return static_cast<size_t>(bytes_available);
}

size_t SerialPort::read(std::vector<uint8_t> & buffer, size_t size) const
{
    if (fd_ < 0 || size == 0)
    {
        return 0;
    }

    buffer.resize(size);
    const ssize_t bytes_read = ::read(fd_, buffer.data(), size);
    if (bytes_read <= 0)
    {
        buffer.clear();
        return 0;
    }

    buffer.resize(static_cast<size_t>(bytes_read));
    return static_cast<size_t>(bytes_read);
}

/* ======================  InclinometerSerialManager  ====================== */
InclinometerSerialManager::InclinometerSerialManager(const rclcpp::Node::SharedPtr & node, bool & success) : node_(node)
{
    inclinometer_pub_ = node_->create_publisher<sensor_msgs::msg::Imu>("/inclinometer/raw_data", 10);

    node_->declare_parameter<std::string>("inclinometer.port", "/dev/inclinometer");
    node_->declare_parameter<int>("inclinometer.baudrate", 9600);
    node_->declare_parameter<int>("inclinometer.timeout", 2000);

    const std::string port = node_->get_parameter("inclinometer.port").as_string();
    const uint32_t baudrate = static_cast<uint32_t>(node_->get_parameter("inclinometer.baudrate").as_int());
    const uint32_t timeout = static_cast<uint32_t>(node_->get_parameter("inclinometer.timeout").as_int());

    if (!serial_.open(port, baudrate, timeout))
    {
        RCLCPP_ERROR(node_->get_logger(), "Unable to open port [%s] with baudrate [%u]. Please check port name, baudrate!", port.c_str(), baudrate);
        success = false;
        return;
    }

    RCLCPP_INFO(node_->get_logger(), "Port [%s] with baudrate [%u] is opened.", port.c_str(), baudrate);
    success = true;
}

InclinometerSerialManager::~InclinometerSerialManager()
{
    serial_.close();
}

void InclinometerSerialManager::run()
{
    receive_thread_ = std::thread(&InclinometerSerialManager::receiveThread, this);
    receive_thread_.detach();
}

void InclinometerSerialManager::receiveThread()
{
    rclcpp::Rate loop_rate(100);

    std::vector<uint8_t> new_buffer;
    std::vector<uint8_t> last_remaining_buffer;    // 存放上次保留的内容
    std::vector<uint8_t> cat_buffer;               // 存放拼接后的内容
    Inclinometer::Frame data_frame;

    // 一帧长度
    // 1 Byte 设备地址码
    // 1 Byte 功能码
    // 1 Byte 数据长度
    // 52 Byte 数据
    // 2 Byte crc校验
    const int protocol_len = 5 + sizeof(Inclinometer::Frame);

    while (rclcpp::ok())
    {
        if(serial_.available())
        {
            // 读取数据
            size_t n = serial_.available();
            new_buffer.clear();
            serial_.read(new_buffer, n);

            // 拼接数据
            cat_buffer.clear();
            cat_buffer.insert(cat_buffer.end(), last_remaining_buffer.begin(), last_remaining_buffer.end()); //将last_remaining_buffer压入
            cat_buffer.insert(cat_buffer.end(), new_buffer.begin(), new_buffer.end()); //继续将new_buffer压入
            // last_remaining_buffer.clear();
            size_t data_len = cat_buffer.size();

            for (size_t i = 0; i < data_len; i++)
            {
                // modbus
                // 第一位：设备地址码。只有一个，默认为0x01
                if(cat_buffer[i] == 0x01)
                {
                    // 判断是否存在完整帧
                    if(data_len - i >= static_cast<size_t>(protocol_len))
                    {
                        // 判断特定位置数据是否合规
                        // 第二位：功能码。只读取数据，为0x03
                        // 第三位：数据长度。当前定死为52个字节
                        if(cat_buffer[i + 1] != 0x03 || cat_buffer[i + 2] != sizeof(Inclinometer::Frame))
                        {
                            continue;
                        }
                        // 最后两个字节crc校验
                        boost::crc_optimal<16, 0x8005, 0xffff, 0x0000, true, true> crc_modbus_;
                        for (int j = 0; j < protocol_len - 2; j++)
                        {
                            crc_modbus_.process_byte(cat_buffer[i + j]);
                        }
                        uint16_t crc_checksum = cat_buffer[i + protocol_len - 2] | cat_buffer[i + protocol_len - 1] << 8;
                        if (crc_modbus_.checksum() != crc_checksum)
                        {
                            continue;   // crc校验失败
                        }

                        // 得到合规的frame后进行处理
                        data_frame.set_frame(cat_buffer, i + 3);
                        sensor_msgs::msg::Imu msg;
                        msg.header.frame_id = "inclinometer";
                        msg.header.stamp = node_->now();
                        msg.orientation.x = data_frame.get_x_quaternion();
                        msg.orientation.y = data_frame.get_y_quaternion();
                        msg.orientation.z = data_frame.get_z_quaternion();
                        msg.orientation.w = data_frame.get_w_quaternion();
                        msg.angular_velocity.x = data_frame.get_x_angular();
                        msg.angular_velocity.y = data_frame.get_y_angular();
                        msg.angular_velocity.z = data_frame.get_z_angular();
                        msg.linear_acceleration.x = data_frame.get_x_acc();
                        msg.linear_acceleration.y = data_frame.get_y_acc();
                        msg.linear_acceleration.z = data_frame.get_z_acc();
                        // 不要问我为什么这么变换四元数，这个传感器的坐标系很诡异
                        // 我只知道这么变换完，直接用rpy就是车辆坐标系下的rpy
                        // 前提是roll 和 pitch 都在-90deg ~ 90deg内变化（yaw 360deg都可以）。这样才能保证rpy是正确的
                        // 一般情况下roll 和 pitch 都不会超过+-90deg 除非翻车了
                        tf2::Quaternion q;
                        q.setX(msg.orientation.x);
                        q.setY(msg.orientation.y);
                        q.setZ(msg.orientation.z);
                        q.setW(msg.orientation.w);
                        double yaw, pitch, roll;
                        tf2::getEulerYPR(q, pitch, roll, yaw);
                        roll = -roll;
                        pitch = -pitch;
                        yaw -= M_PI_2;
                        if (yaw < -M_PI)
                        {
                            yaw += 2 * M_PI;
                        }
                        msg.orientation_covariance[0] = roll;
                        msg.orientation_covariance[1] = pitch;
                        msg.orientation_covariance[2] = yaw;

                        inclinometer_pub_->publish(msg);
                        // RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 200, "roll = %.2f, pitch = %.2f, yaw = %.2f", roll, pitch, yaw);

                        i += protocol_len;
                    }
                    // 如果不存在完整帧，则将剩余数据保存
                    else
                    {
                        last_remaining_buffer.clear();
                        last_remaining_buffer.insert(last_remaining_buffer.end(), cat_buffer.begin() + i, cat_buffer.end()); // 合并两个vector，两帧拼接
                        break;  // 当前内容检测完毕，无完整帧，则直接快进到下一次读取新数据
                    }
                }
            }
        }

        loop_rate.sleep();
    }
}

} // namespace Inclinometer
