#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "radar_parser/msg/udp_msg.hpp"
#include "udp_parser_node.cpp"  // 包含解析节点的定义

class RadarConn : public rclcpp::Node {
 public:
  RadarConn() : Node("udp_receiver_node") {
    // 参数声明
    this->declare_parameter("tunnel_id", 0);
    this->declare_parameter("host_ip", "10.13.1.252");
    this->declare_parameter("radar_ip", "10.13.1.119");
    this->declare_parameter("multicast_group", "224.0.2.2");
    this->declare_parameter("multicast_port", 42102);
    this->declare_parameter("buffer_size", 36000);

    tunnel_id_ = this->get_parameter("tunnel_id").as_int();
    host_ip_ = this->get_parameter("host_ip").as_string();
    radar_ip_ = this->get_parameter("radar_ip").as_string();
    multicast_group_ = this->get_parameter("multicast_group").as_string();
    multicast_port_ = this->get_parameter("multicast_port").as_int();
    buffer_size_ = this->get_parameter("buffer_size").as_int();

    parser_ = std::make_unique<RadarParser>();
    // 初始化socket
    if (!init_socket()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize socket");
      rclcpp::shutdown();
    }

    // 启动接收线程
    recv_thread_ = std::thread(&RadarConn::publish, this);
  }

  ~RadarConn() {
    if (recv_thread_.joinable()) {
      recv_thread_.join();
    }
    if (sock_ >= 0) {
      close(sock_);
    }
  }

 private:
  bool init_socket() {
    sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "socket creation failed");
      return false;
    }

    int reuse = 1;
    if (setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0) {
      RCLCPP_ERROR(this->get_logger(), "setsockopt SO_REUSEADDR failed");
      return false;
    }

    // 绑定到端口
    struct sockaddr_in addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(multicast_port_);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (bind(sock_, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
      RCLCPP_ERROR(this->get_logger(), "bind failed");
      return false;
    }

    // 加入多播组
    struct ip_mreq mreq;
    mreq.imr_multiaddr.s_addr = inet_addr(multicast_group_.c_str());
    mreq.imr_interface.s_addr = inet_addr(host_ip_.c_str());

    if (setsockopt(sock_, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) < 0) {
      RCLCPP_ERROR(this->get_logger(), "setsockopt IP_ADD_MEMBERSHIP failed");
      return false;
    }

    return true;
  }

  void publish() {
    std::vector<uint8_t> buffer(buffer_size_);
    struct sockaddr_in sender_addr;
    socklen_t sender_len = sizeof(sender_addr);

    while (rclcpp::ok()) {
      ssize_t recv_len = recvfrom(sock_, buffer.data(), buffer_size_, 0,
                                  (struct sockaddr *)&sender_addr, &sender_len);
      if (recv_len < 0) {
        RCLCPP_ERROR(this->get_logger(), "recvfrom failed");
        continue;
      }

      // 检查源IP
      char ip_str[INET_ADDRSTRLEN];
      inet_ntop(AF_INET, &(sender_addr.sin_addr), ip_str, INET_ADDRSTRLEN);
      if (radar_ip_ != ip_str) {
        continue;
      }

      // auto msg = radar_parser::msg::UdpMsg();
      radar_parser::msg::UdpMsg msg;
      msg.header.stamp = this->now();
      msg.ip = ip_str;
      msg.data.assign(buffer.begin(), buffer.begin() + recv_len);

      // pub_->publish(msg);
      parser_->callback(msg);
    }
  }

  int tunnel_id_;
  std::string host_ip_;
  std::string radar_ip_;
  std::string multicast_group_;
  int multicast_port_;
  int buffer_size_;

  int sock_{-1};
  // rclcpp::Publisher<radar_parser::msg::UdpMsg>::SharedPtr pub_;
  std::thread recv_thread_;
  std::unique_ptr<RadarParser> parser_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);  
  rclcpp::spin(std::make_shared<RadarConn>());
  rclcpp::shutdown();
  return 0;
}