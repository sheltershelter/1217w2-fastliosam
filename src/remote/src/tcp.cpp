#include "remote/tcp.h"

#include <sys/socket.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>


TcpSocket::TcpSocket()
{
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
}

TcpSocket::~TcpSocket()
{
    ::close(fd_);
}

int TcpSocket::ConnectToHost(const std::string & ip, const uint16_t port)
{
    sockaddr_in serv_addr;
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(port);
    serv_addr.sin_addr.s_addr = inet_addr(ip.c_str());

    int ret = ::connect(fd_, (struct sockaddr *)&serv_addr, sizeof(serv_addr));
    if (ret == -1)
    {
        return -1;
    }
    s_ip_ = ip;
    s_port_ = port;

    sockaddr_in clnt_addr;
    socklen_t client_addr_len = sizeof(clnt_addr);
    if (getsockname(fd_, (sockaddr *)&clnt_addr, &client_addr_len) == 0)
    {
        char c_ip[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &clnt_addr.sin_addr, c_ip, INET_ADDRSTRLEN);
        const uint16_t c_port = ntohs(clnt_addr.sin_port);

        c_ip_ = std::string(c_ip);
        c_port_ = c_port;
    }

    return ret;
}

int TcpSocket::RecvN(char * msg, const int size)
{
    int length = 0;
    int n = -1;
    while (length < size)
    {
        // 0 表示断开连接；-1表示异常
        n = ::recv(fd_, msg + length, size - length, 0);
        if (n <= 0)
        {
            return -1;
        }

        length += n;
    }
    return length;
}

bool TcpSocket::RecvN(std::vector<uint8_t> & msg, const int size)
{
    std::vector<char> buf(static_cast<size_t>(size));
    const int n = RecvN(buf.data(), size);
    if (n != size)
    {
        return false;
    }
    msg.resize(n);
    for (int i = 0; i < n; i++)
    {
        msg[i] = static_cast<uint8_t>(buf[i]);
    }
    return true;
}

int TcpSocket::SendN(const char * msg, const int size)
{
    int length = 0;
    int n = -1;
    while (length < size)
    {
        // 0 表示断开连接；-1表示异常
        n = ::send(fd_, msg + length, size - length, 0);
        if (n <= 0)
        {
            return -1;
        }

        length += n;
    }
    return length;
}

bool TcpSocket::SendN(const std::vector<uint8_t> & msg)
{
    return SendN(msg, msg.size());
}

bool TcpSocket::SendN(const std::vector<uint8_t> & msg, const int size)
{
    return SendN(reinterpret_cast<const char *>(msg.data()), size) == size;
}


TcpServer::TcpServer()
{
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
}

TcpServer::~TcpServer()
{
    ::close(fd_);
}

int TcpServer::SetListen(const uint16_t port, const int num)
{
    struct sockaddr_in serv_addr;
    serv_addr.sin_family = AF_INET;
    serv_addr.sin_port = htons(port);
    serv_addr.sin_addr.s_addr = INADDR_ANY;
    int ret = ::bind(fd_, (struct sockaddr *)&serv_addr, sizeof(serv_addr));
    if (ret == -1)
    {
        return -1;
    }

    char s_ip[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &serv_addr.sin_addr, s_ip, INET_ADDRSTRLEN);
    const uint16_t s_port = ntohs(serv_addr.sin_port);
    s_ip_ = std::string(s_ip);
    s_port_ = s_port;

    ret = ::listen(fd_, num);
    if (ret == -1)
    {
        return -1;
    }
    return ret;
}

TcpSocket TcpServer::Accept()
{
    sockaddr_in clnt_addr;
    socklen_t addrlen = sizeof(sockaddr_in);
    int cfd = ::accept(fd_, (struct sockaddr *)&clnt_addr, &addrlen);
    char c_ip[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &clnt_addr.sin_addr, c_ip, INET_ADDRSTRLEN);
    const uint16_t c_port = ntohs(clnt_addr.sin_port);

    return TcpSocket(cfd, s_ip_, s_port_, std::string(c_ip), c_port);
}
