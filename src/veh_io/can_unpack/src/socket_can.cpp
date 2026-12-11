#include "can_unpack/socket_can.h"


SocketCan::SocketCan(std::string & name) : name_(name), timeout_(1000l)
{ 
    init();	
}

SocketCan::SocketCan(std::string & name, long & timeout) : name_(name), timeout_(timeout)
{ 
    init();
}

SocketCan::~SocketCan() 
{ 
    ::close(socket_); 
}

int SocketCan::init()
{    
    sockaddr_can addr;  
    ifreq ifr;  
    struct timeval timeout{};

    // name size
    const size_t iface_name_size = strlen(name_.c_str()) + 1;
    if (iface_name_size > IFNAMSIZ) 
    {
        std::cout << " Can socket " << name_ << "create fail." << std::endl;
        return -1;
    }

    // Create the socket  
    // if ((socket_ = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW)) < 0) 
    if ((socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) 
    {  
        std::cout << " Can socket " << name_ << "create fail." << std::endl;
        return -1;
    } 

    // Locate the interface you wish to use  
    strcpy(ifr.ifr_name, name_.c_str());  
    const int ioctl_result = ioctl(socket_, SIOCGIFINDEX, &ifr);  
    if (ioctl_result < 0) 
    {
        std::cout << " Can socket " << name_ << " bind fail." << std::endl;
        ::close(socket_);
        socket_ = -1;
 
        return -1;
    }
  
    // Bind the socket to the CAN interface  
    addr.can_family = AF_CAN;  
    addr.can_ifindex = ifr.ifr_ifindex;  
    const int bind_result = bind(socket_, (struct sockaddr *)&addr, sizeof(addr));  
    if (bind_result < 0) 
    {
        std::cout << " Can socket " << name_ << " bind fail." << std::endl;
        ::close(socket_);
        socket_ = -1;
   
        return -1;
    }

    timeout.tv_sec = (timeout_ / 1000);
    timeout.tv_usec = (timeout_ % 1000) * 1000;
    //SO_RCVTIMEO参数表示设置socket接收超时时间
    if (setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, (char *) & timeout, sizeof(timeout)) < 0) 
    {
        std::cout << " Can socket " << name_ << " receive timeout." << std::endl;

        return -1;
    } 

    return 0;
}

int SocketCan::filter(int id)
{
    if (id >= 0x7FF) 
    {
        std::cout << " Can " << name_ << " filter id:" << std::hex << id << " too big." << std::endl;
        std::cout.unsetf(std::ios::hex);
        return -1;
    }

    can_filter filter;
    filter.can_id = id;
    filter.can_mask = CAN_EFF_MASK;
    setsockopt(socket_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter));
    return 0;
}
