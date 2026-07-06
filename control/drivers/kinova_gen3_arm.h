#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <Eigen/Core>

#include "drake/common/drake_assert.h"
#include "drake/common/text_logging.h"

#ifdef KALKI_KORTEX_ENABLED
// Forward declare Kinova classes to hide the header files from end users.
namespace Kinova {
namespace Api {

class ITransportClient;
class IRouterClient;
class SessionManager;

namespace InterconnectConfig {
class InterconnectConfigClient;
}
namespace DeviceManager {
class DeviceManagerClient;
}
namespace ActuatorConfig {
class ActuatorConfigClient;
}
namespace Base {
class BaseClient;
}  // namespace Base
namespace BaseCyclic {
class BaseCyclicClient;
class Feedback;
class Command;
}  // namespace BaseCyclic

}  // namespace Api
}  // namespace Kinova
#endif  // KALKI_KORTEX_ENABLED

namespace kalki {
namespace hardware {

class KinovaGen3Arm {
 public:
  KinovaGen3Arm();
  ~KinovaGen3Arm();

  enum class ForceTorqueInterfaceType {
    kNone,
    kUart,
    kEthernetTcp,
  };

  // Connect() must be called before Start().
  void Connect(const std::string& ip_address,
               ForceTorqueInterfaceType force_torque_interface =
                   ForceTorqueInterfaceType::kNone,
               const std::string& ft_sensor_ip_address = "");
  void Disconnect();

  // Start() must be called before SetJointPositions(). After Start(), call
  // SetJointPositions() at 1 kHz until Stop() is called.
  void Start();
  void Stop();

  // Sends joint + gripper commands and refreshes internal state.
  // gripper_position: 0 = fully open, 100 = fully closed (Kinova convention).
  void SetJointPositions(const Eigen::VectorXd& joint_positions,
                         double gripper_position);
  void StartTorqueControl();
  void StopTorqueControl();
  void SetJointTorques(const Eigen::VectorXd& joint_torques, const Eigen::VectorXd& joint_positions,
                       double gripper_position);

  // Returns continuous joint positions (unwrapped) and gripper position.
  void GetJointPositions(Eigen::VectorXd* joint_positions,
                         double* gripper_position) const;

  void GetJointVelocities(Eigen::VectorXd* joint_velocities) const;
  void GetJointTorques(Eigen::VectorXd* joint_torques) const;
  void GetGripperState(double* gripper_position, double* gripper_velocity) const;
  void GetGripperCurrent(double* gripper_current) const;

  // F/T UART/TCP interface (if enabled via Connect).
  void WriteFt(const char* tx_data, uint16_t num_bytes);
  bool GetFtChar(char* data);

  // Expansion board configuration.
  void ConfigureExpansionBoard();
  void EnableExpansionEthernet();

  int num_actuators() const {
    return static_cast<int>(joint_positions_.size());
  }

 private:
#ifdef KALKI_KORTEX_ENABLED
  // Non-real-time interface.
  std::unique_ptr<Kinova::Api::ITransportClient> transport_;
  std::unique_ptr<Kinova::Api::IRouterClient> router_;
  std::unique_ptr<Kinova::Api::SessionManager> session_manager_;
  std::unique_ptr<Kinova::Api::Base::BaseClient> base_;

  // Real-time interface.
  std::unique_ptr<Kinova::Api::ITransportClient> transport_real_time_;
  std::unique_ptr<Kinova::Api::IRouterClient> router_real_time_;
  std::unique_ptr<Kinova::Api::SessionManager> session_manager_real_time_;
  std::unique_ptr<Kinova::Api::BaseCyclic::BaseCyclicClient> base_cyclic_;

  std::unique_ptr<Kinova::Api::ActuatorConfig::ActuatorConfigClient>
      actuator_config_;

  // The interface messages.
  std::unique_ptr<Kinova::Api::BaseCyclic::Command> base_command_;
  std::unique_ptr<Kinova::Api::BaseCyclic::Feedback> base_feedback_;

  // Force torque sensor interface.
  std::unique_ptr<Kinova::Api::DeviceManager::DeviceManagerClient>
      device_manager_;
  std::unique_ptr<Kinova::Api::InterconnectConfig::InterconnectConfigClient>
      interconnect_;

  void ReadInterconnectId();
  int32_t ConnectSocket(const char* ip_address, uint16_t port);
  bool GetSocketChar(int32_t sock, char* result_ptr);

  uint32_t interconnect_device_id_ = 0;
  uint32_t bridge_id_ = 0;
  ForceTorqueInterfaceType force_torque_interface_{
      ForceTorqueInterfaceType::kNone};
  int32_t ft_socket_ = 0;
  bool first_ft_data_received_ = false;

  // Circular RX buffer for F/T data.
  static constexpr size_t kFtRxBufferCapacity = 10 * 256;
  char ft_rx_buffer_[kFtRxBufferCapacity];
  uint16_t ft_rx_buffer_write_index_ = 0;
  uint16_t ft_rx_buffer_read_index_ = 0;
  uint16_t ft_rx_buffer_num_available_ = 0;
  void ReadFt();

  // Locally stored state data.
  Eigen::VectorXd previous_joint_positions_;
  Eigen::VectorXd joint_positions_;
  Eigen::VectorXd joint_velocities_;
  Eigen::VectorXd joint_torques_;
  Eigen::VectorXd joint_torques_cmd_;
  double gripper_position_ = 0.0;
  double gripper_velocity_ = 0.0;
  double gripper_current_ = 0.0;

  bool torque_mode_enabled_ = false;
#else
  // No-Kortex build: keep the layout minimal.
  Eigen::VectorXd joint_positions_;
#endif  // KALKI_KORTEX_ENABLED
};

}  // namespace hardware
}  // namespace kalki
