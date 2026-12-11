#pragma once
#include <cstdint>
#include <vector>
#include <string>


class TcpSocket
{
public:
    TcpSocket();    // 默认构造的是客户端的套接字
    TcpSocket(const int c_sock, const std::string & s_ip, const uint16_t s_port,
                                const std::string & c_ip, const uint16_t c_port)    // 构造的是服务端监听后返回的套接字
        : fd_(c_sock), s_ip_(s_ip), c_ip_(c_ip), s_port_(s_port), c_port_(c_port) {}
    ~TcpSocket(); 

    int ConnectToHost(const std::string & ip, const uint16_t port);
    int RecvN(char * msg, const int size);
    bool RecvN(std::vector<uint8_t> & msg, const int size);
    int SendN(const char * msg, const int size);
    bool SendN(const std::vector<uint8_t> & msg);
    bool SendN(const std::vector<uint8_t> & msg, const int size);

    const std::string & GetClientIP() const { return c_ip_; }
    const std::string & GetServerIP() const { return s_ip_; }
    uint16_t GetClientPort() const { return c_port_; }
    uint16_t GetServerPort() const { return s_port_; }

private:
    int fd_;            // 通信的套接字
    std::string s_ip_;  // 服务端的IP地址
    std::string c_ip_;  // 客户端的IP地址
    uint16_t s_port_;   // 服务端的端口号
    uint16_t c_port_;   // 客户端的端口号
};

class TcpServer
{
public:
    TcpServer();
    ~TcpServer();
    
    int SetListen(const uint16_t port, const int num = 128);
    TcpSocket Accept();

    const std::string & GetServerIP() const { return s_ip_; }
    uint16_t GetServerPort() const { return s_port_; }

private:
    int fd_;    // 监听的套接字
    std::string s_ip_;  // 服务端的IP地址
    uint16_t s_port_;   // 服务端的端口号
};
