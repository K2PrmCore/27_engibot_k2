#ifndef ENGIBOT_ARM_HARDWARE__SOCKET_CAN_HPP__
#define ENGIBOT_ARM_HARDWARE__SOCKET_CAN_HPP__

#include <linux/can.h>
#include <sys/socket.h>
#include <net/if.h>

#include <chrono>
#include <string>
#include <vector>
#include<unordered_map>


namespace engibot_arm_hardware
{

enum class CanIOResult : std::uint8_t
{
  OK,
  ERROR,
  NO_DATA,
  WOULD_BLOCK,
};

class SocketCAN final
{
public:

    /**
   * @brief Construct a new Can Driver object
   * 
   * @param ifname 指定的Can网口名称
   */
  SocketCAN(const std::string ifname);
  ~SocketCAN();

  SocketCAN(const SocketCAN &) = delete;
  SocketCAN & operator=(const SocketCAN &) = delete;

public:
  /**
   * @brief 
   * 
   * @param interface_name 
   * @return true 
   * @return false 
   */
  bool open(const std::string & interface_name);

  /**
   * @brief 
   * 
   */
  void close() noexcept;

  /**
   * @brief 
   * 
   * @return true 
   * @return false 
   */
  bool is_open() const noexcept;

  /**
   * @brief 
   * 
   * @return int 
   */
  int native_handle() const noexcept;

  /**
   * @brief 
   * 
   * @return const std::string& 
   */
  const std::string & interface_name() const noexcept;

  /**
   * @brief 
   * 
   * @param frame 
   * @return CanIOResult 
   */
  CanIOResult send(const can_frame & frame);

  /**
   * @brief 接收CAN消息读取最新的一帧
   * 
   * @param frame 
   * @return CanIOResult 
   */
  CanIOResult receive(can_frame & frame);

  /**
   * @brief 接收CAN消息读取所有未读帧，并去重
   * 
   * @param frames 要接收的CAN帧数组
   * @return true 成功
   * @return false 失败
   */
  CanIOResult receiveAllUniqueMessages(std::vector<can_frame>& frames);

  /**
   * @brief 接收CAN消息读取所有未读帧，包括重复帧
   * 
   * @param frames 要接收的CAN帧数组
   * @return true 成功
   * @return false 失败
   */
  CanIOResult receiveAllMessages(std::vector<can_frame>& frames);

  /**
   * @brief 检查CAN状态，其只会检查到socket和网口状态,并不会检查指定can设备之后的操作
   * 
   * @return true CAN状态正常
   * @return false CAN状态异常
   */
  bool isCanOk();

  /**
   * @brief 重新打开CAN socket
   * 
   * @return true 
   * @return false 
   */
  bool reopen(const std::string & interface_name);


private:
  //fd
  int socket_fd_{-1};

  struct sockaddr_can addr_;
  struct ifreq ifr_;

  bool can_is_ok_ = false;

  std::string interface_name_;

  // Reused dedupe map for receiveAllUniqueMessages().
  std::unordered_map<uint32_t, std::size_t> dedupe_frame_indices_;

private:
  void set_errno_error(const std::string & operation);

  /**
   * @brief Set the Can State object
   * 
   * @param state 
   */
  void setCanState(bool state) {
      can_is_ok_ = state;
  }

};


}  // namespace engibot_arm_hardware

#endif  // ENGIBOT_ARM_HARDWARE__SOCKET_CAN_HPP__
