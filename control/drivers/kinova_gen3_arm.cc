#include "control/drivers/kinova_gen3_arm.h"

#ifdef KALKI_KORTEX_ENABLED

#include <arpa/inet.h>
#include <cmath>
#include <csignal>
#include <netinet/in.h>
#include <stdexcept>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <BaseClientRpc.h>
#include <BaseCyclicClientRpc.h>
#include <DeviceManagerClientRpc.h>
#include <InterconnectConfigClientRpc.h>
#include <KDetailedException.h>
#include <RouterClient.h>
#include <SessionManager.h>
#include <TransportClientTcp.h>
#include <TransportClientUdp.h>
#include <ActuatorConfigClientRpc.h>

#include "drake/common/drake_throw.h"
#include "drake/common/text_logging.h"

namespace kalki {
namespace hardware {
namespace {

constexpr uint32_t kPort = 10000;
constexpr uint32_t kPortRealTime = 10001;
constexpr const char kUsername[] = "admin";
constexpr const char kPassword[] = "admin";
constexpr uint32_t kSessionInactivityTimeoutMs = 60000;
constexpr uint32_t kConnectionInactivityTimeoutMs = 2000;

// Kinova implements a proportional controller on the velocity of the gripper
// when in position control with these values.
constexpr double kGripperVelocityGain = 2.2;
constexpr double kGripperMinPositionError = 1.5;

// UART parameters are chosen to match Sunrise (SRI) force/torque sensor
// interface boards.
void SetUartConfig(Kinova::Api::Common::UARTConfiguration* uart_config,
                   bool enabled) {
  uart_config->set_port_id(
      Kinova::Api::InterconnectConfig::UART_PORT_EXPANSION);
  uart_config->set_enabled(enabled);
  uart_config->set_speed(Kinova::Api::Common::UART_SPEED_115200);
  uart_config->set_word_length(Kinova::Api::Common::UART_WORD_LENGTH_8);
  uart_config->set_stop_bits(Kinova::Api::Common::UART_STOP_BITS_1);
  uart_config->set_parity(Kinova::Api::Common::UART_PARITY_NONE);
}

// Ethernet parameters are chosen to match Sunrise (SRI) force/torque sensor
// interface boards. When using the Ethernet interface, the sensor's IP address
// must be set to 10.20.0.50.
void SetEthernetConfig(
    Kinova::Api::InterconnectConfig::EthernetConfiguration* ethernet_config,
    bool enabled) {
  ethernet_config->set_device(
      Kinova::Api::InterconnectConfig::ETHERNET_DEVICE_EXPANSION);
  ethernet_config->set_enabled(enabled);
  ethernet_config->set_speed(
      Kinova::Api::InterconnectConfig::ETHERNET_SPEED_100M);
  ethernet_config->set_duplex(
      Kinova::Api::InterconnectConfig::ETHERNET_DUPLEX_FULL);
}

}  // namespace

KinovaGen3Arm::KinovaGen3Arm() = default;

KinovaGen3Arm::~KinovaGen3Arm() {
  if (transport_ != nullptr) {
    Disconnect();
  }
}

void KinovaGen3Arm::Connect(const std::string& ip_address,
                            ForceTorqueInterfaceType force_torque_interface,
                            const std::string& ft_sensor_ip_address) {
  force_torque_interface_ = force_torque_interface;

  auto error_callback = [](Kinova::Api::KError error) {
    drake::log()->warn("Kinova error on construction: {}",
                       error.toString());
  };

  drake::log()->info("Connecting to Gen3 arm at {}:{}", ip_address, kPort);
  transport_ =
      std::make_unique<Kinova::Api::TransportClientTcp>();
  router_ = std::make_unique<Kinova::Api::RouterClient>(
      transport_.get(), error_callback);
  transport_->connect(ip_address, kPort);
  drake::log()->info("Connected (non-real-time).");

  drake::log()->info("Connecting to Gen3 arm (real-time) at {}:{}.",
                     ip_address, kPortRealTime);
  transport_real_time_ =
      std::make_unique<Kinova::Api::TransportClientUdp>();
  router_real_time_ = std::make_unique<Kinova::Api::RouterClient>(
      transport_real_time_.get(), error_callback);
  transport_real_time_->connect(ip_address, kPortRealTime);
  drake::log()->info("Connected (real-time).");

  Kinova::Api::Session::CreateSessionInfo create_session_info;
  create_session_info.set_username(kUsername);
  create_session_info.set_password(kPassword);
  create_session_info.set_session_inactivity_timeout(
      kSessionInactivityTimeoutMs);
  create_session_info.set_connection_inactivity_timeout(
      kConnectionInactivityTimeoutMs);

  session_manager_ =
      std::make_unique<Kinova::Api::SessionManager>(router_.get());
  session_manager_->CreateSession(create_session_info);
  session_manager_real_time_ =
      std::make_unique<Kinova::Api::SessionManager>(router_real_time_.get());
  session_manager_real_time_->CreateSession(create_session_info);

  base_ = std::make_unique<Kinova::Api::Base::BaseClient>(router_.get());
  base_cyclic_ =
      std::make_unique<Kinova::Api::BaseCyclic::BaseCyclicClient>(
          router_real_time_.get());
  base_feedback_ = std::make_unique<Kinova::Api::BaseCyclic::Feedback>();
  base_command_ = std::make_unique<Kinova::Api::BaseCyclic::Command>();
  actuator_config_ =
      std::make_unique<Kinova::Api::ActuatorConfig::ActuatorConfigClient>(
          router_.get());


  if (force_torque_interface_ != ForceTorqueInterfaceType::kNone) {
    ConfigureExpansionBoard();
    if (force_torque_interface_ == ForceTorqueInterfaceType::kUart) {
      // Enable and configure UART on interconnect.
      Kinova::Api::Common::UARTConfiguration uart_config;
      const bool kEnabled = true;
      SetUartConfig(&uart_config, kEnabled);
      interconnect_->SetUARTConfiguration(uart_config,
                                          interconnect_device_id_);

      // Enable port bridging on the base.
      Kinova::Api::Base::BridgeConfig bridge_config;
      bridge_config.set_device_identifier(interconnect_device_id_);
      bridge_config.set_bridgetype(Kinova::Api::Base::BRIDGE_TYPE_UART);
      const auto bridge_result = base_->EnableBridge(bridge_config);
      if (bridge_result.status() !=
          Kinova::Api::Base::BRIDGE_STATUS_OK) {
        throw std::runtime_error("Failed to enable UART bridging.");
      }
      bridge_id_ = bridge_result.bridge_id().bridge_id();
      Kinova::Api::Base::BridgeIdentifier bridge_identifier;
      bridge_identifier.set_bridge_id(bridge_id_);
      bridge_config = base_->GetBridgeConfig(bridge_identifier);
      const int16_t base_port =
          static_cast<uint16_t>(bridge_config.port_config().out_port());
      const uint16_t interconnect_port =
          static_cast<uint16_t>(bridge_config.port_config().target_port());
      drake::log()->info(
          "Bridge ID# {} created between Interconnect (dev# {}) port {} "
          "and external port #{}",
          bridge_id_, interconnect_device_id_, interconnect_port, base_port);

      // Open TCP socket to bridge port.
      ft_socket_ = ConnectSocket(ip_address.c_str(), base_port);
      if (ft_socket_ < 0) {
        throw std::runtime_error("Failed to open TCP socket for UART bridge.");
      }
    } else if (force_torque_interface_ ==
               ForceTorqueInterfaceType::kEthernetTcp) {
      EnableExpansionEthernet();
      constexpr uint16_t kFtTcpPort = 4008;
      ft_socket_ =
          ConnectSocket(ft_sensor_ip_address.c_str(), kFtTcpPort);
      if (ft_socket_ < 0) {
        throw std::runtime_error("Failed to open TCP socket for F/T sensor.");
      }
      constexpr int kReceiveBufferSize = 256;
      setsockopt(ft_socket_, SOL_SOCKET, SO_RCVBUF,
                 &kReceiveBufferSize, sizeof(kReceiveBufferSize));
    }
  }
}

void KinovaGen3Arm::EnableExpansionEthernet() {
  drake::log()->info("Enabling the Expansion Ethernet.");
  Kinova::Api::InterconnectConfig::EthernetConfiguration ethernet_config;
  const bool kEnabled = true;
  SetEthernetConfig(&ethernet_config, kEnabled);
  interconnect_->SetEthernetConfiguration(ethernet_config,
                                          interconnect_device_id_);
}

void KinovaGen3Arm::ConfigureExpansionBoard() {
  interconnect_ =
      std::make_unique<Kinova::Api::InterconnectConfig::InterconnectConfigClient>(
          router_.get());
  device_manager_ =
      std::make_unique<Kinova::Api::DeviceManager::DeviceManagerClient>(
          router_.get());
  ReadInterconnectId();
  if (interconnect_device_id_ == 0) {
    throw std::runtime_error("No interconnect board found.");
  }
}

void KinovaGen3Arm::Disconnect() {
  if (session_manager_) {
    session_manager_->CloseSession();
  }
  if (session_manager_real_time_) {
    session_manager_real_time_->CloseSession();
  }

  if (router_) {
    router_->SetActivationStatus(false);
  }
  if (transport_) {
    transport_->disconnect();
  }
  if (router_real_time_) {
    router_real_time_->SetActivationStatus(false);
  }
  if (transport_real_time_) {
    transport_real_time_->disconnect();
  }
  drake::log()->info("Disconnected from Kinova Gen3.");

  base_command_.reset();
  base_feedback_.reset();
  base_.reset();
  base_cyclic_.reset();
  actuator_config_.reset();
  torque_mode_enabled_ = false;
  session_manager_.reset();
  session_manager_real_time_.reset();
  router_.reset();
  router_real_time_.reset();
  transport_.reset();
  transport_real_time_.reset();
}

void KinovaGen3Arm::Start() {
  DRAKE_DEMAND(base_feedback_ != nullptr);

  try {
    auto servoing_mode = Kinova::Api::Base::ServoingModeInformation();
    servoing_mode.set_servoing_mode(
        Kinova::Api::Base::ServoingMode::LOW_LEVEL_SERVOING);
    base_->SetServoingMode(servoing_mode);

    const int actuator_count = base_->GetActuatorCount().count();
    *base_feedback_ = base_cyclic_->RefreshFeedback();

    previous_joint_positions_.resize(actuator_count);
    joint_positions_.resize(actuator_count);
    joint_velocities_.resize(actuator_count);
    joint_torques_.resize(actuator_count);
    joint_torques_cmd_.resize(actuator_count);
    base_command_->clear_actuators();

    drake::log()->info("Starting KinovaGen3Arm with {} actuators.",
                       actuator_count);

    for (int i = 0; i < actuator_count; ++i) {
      const float position_degrees = base_feedback_->actuators(i).position();
      const float velocity_dps = base_feedback_->actuators(i).velocity();
      double pos_rad = position_degrees * M_PI / 180.0;
      double vel_rad = velocity_dps * M_PI / 180.0;

      if (pos_rad > +M_PI) pos_rad -= 2 * M_PI;
      if (pos_rad < -M_PI) pos_rad += 2 * M_PI;

      joint_positions_[i] = pos_rad;
      joint_velocities_[i] = vel_rad;
      previous_joint_positions_[i] = pos_rad;

      base_command_->add_actuators()->set_position(position_degrees);
    }

    base_command_->mutable_interconnect()
        ->mutable_command_id()
        ->set_identifier(0);
    base_command_->mutable_interconnect()
        ->mutable_gripper_command()
        ->add_motor_cmd();
  } catch (Kinova::Api::KDetailedException& kinova_exception) {
    throw std::runtime_error(std::string("Kortex error in Start(): ") +
                             kinova_exception.what());
  } catch (std::runtime_error& runtime_exception) {
    throw std::runtime_error(std::string("Runtime error in Start(): ") +
                             runtime_exception.what());
  }
}

void KinovaGen3Arm::StartTorqueControl() {
  DRAKE_DEMAND(base_feedback_ != nullptr);

  if (torque_mode_enabled_) {
    drake::log()->info("StartTorqueControl() called but torque mode already enabled.");
    return;
  }

  try {
    // Clear faults before going to torque mode.
    base_->ClearFaults();

    auto servoing_mode = Kinova::Api::Base::ServoingModeInformation();
    servoing_mode.set_servoing_mode(
        Kinova::Api::Base::ServoingMode::LOW_LEVEL_SERVOING);
    base_->SetServoingMode(servoing_mode);

    const int actuator_count = base_->GetActuatorCount().count();
    *base_feedback_ = base_cyclic_->RefreshFeedback();

    previous_joint_positions_.resize(actuator_count);
    joint_positions_.resize(actuator_count);
    joint_velocities_.resize(actuator_count);
    joint_torques_.resize(actuator_count);
    joint_torques_cmd_.resize(actuator_count);
    base_command_->clear_actuators();

    drake::log()->info("Starting KinovaGen3Arm torque control with {} actuators.",
                       actuator_count);

    // Initialize command at current positions, fill local state.
    for (int i = 0; i < actuator_count; ++i) {
      const float position_degrees = base_feedback_->actuators(i).position();
      const float velocity_dps = base_feedback_->actuators(i).velocity();
      const float torque = base_feedback_->actuators(i).torque();

      double pos_rad = position_degrees * M_PI / 180.0;
      double vel_rad = velocity_dps * M_PI / 180.0;

      if (pos_rad > +M_PI) pos_rad -= 2 * M_PI;
      if (pos_rad < -M_PI) pos_rad += 2 * M_PI;

      joint_positions_[i] = pos_rad;
      joint_velocities_[i] = vel_rad;
      joint_torques_[i] = torque;
      previous_joint_positions_[i] = pos_rad;
      joint_torques_cmd_[i] = 0.0;

      base_command_->add_actuators()->set_position(position_degrees);
    }

    base_command_->mutable_interconnect()
        ->mutable_command_id()
        ->set_identifier(0);
    base_command_->mutable_interconnect()
        ->mutable_gripper_command()
        ->add_motor_cmd();

    // Switch each actuator to TORQUE control mode.
    Kinova::Api::ActuatorConfig::ControlModeInformation ctrl_mode;
    ctrl_mode.set_control_mode(Kinova::Api::ActuatorConfig::ControlMode::TORQUE);
    for (int device_id = 1; device_id <= actuator_count; ++device_id) {
      actuator_config_->SetControlMode(ctrl_mode, device_id);
    }
    (void)base_cyclic_->Refresh(*base_command_);
      *base_feedback_ = base_cyclic_->RefreshFeedback();

    torque_mode_enabled_ = true;
  } catch (Kinova::Api::KDetailedException& kinova_exception) {
    throw std::runtime_error(std::string("Kortex error in StartTorqueControl(): ") +
                             kinova_exception.what());
  } catch (std::runtime_error& runtime_exception) {
    throw std::runtime_error(std::string("Runtime error in StartTorqueControl(): ") +
                             runtime_exception.what());
  }
}

void KinovaGen3Arm::StopTorqueControl() {
  if (!torque_mode_enabled_) {
    drake::log()->info("StopTorqueControl() called but torque mode not enabled.");
    return;
  }

  try {
    const int actuator_count = static_cast<int>(joint_positions_.size());

    // Switch each actuator back to POSITION control mode.
    Kinova::Api::ActuatorConfig::ControlModeInformation ctrl_mode;
    ctrl_mode.set_control_mode(Kinova::Api::ActuatorConfig::ControlMode::POSITION);
    for (int device_id = 1; device_id <= actuator_count; ++device_id) {
      actuator_config_->SetControlMode(ctrl_mode, device_id);
    }

    // Back to SINGLE_LEVEL_SERVOING (same as Stop()).
    auto servoing_mode = Kinova::Api::Base::ServoingModeInformation();
    servoing_mode.set_servoing_mode(
        Kinova::Api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
    base_->SetServoingMode(servoing_mode);

    torque_mode_enabled_ = false;
  } catch (Kinova::Api::KDetailedException& kinova_exception) {
    throw std::runtime_error(std::string("Kortex error in StopTorqueControl(): ") +
                             kinova_exception.what());
  } catch (std::runtime_error& runtime_exception) {
    throw std::runtime_error(std::string("Runtime error in StopTorqueControl(): ") +
                             runtime_exception.what());
  }
}

void KinovaGen3Arm::ReadFt() {
  int num_chars = 0;
  while (GetSocketChar(ft_socket_,
                       &ft_rx_buffer_[ft_rx_buffer_write_index_])) {
    ++num_chars;
    ++ft_rx_buffer_write_index_;
    ++ft_rx_buffer_num_available_;
    if (ft_rx_buffer_write_index_ == kFtRxBufferCapacity) {
      ft_rx_buffer_write_index_ = 0;
    }
    if (ft_rx_buffer_num_available_ > kFtRxBufferCapacity) {
      throw std::runtime_error(
          "F/T RX buffer full (not reading out data fast enough).");
    }
  }
}

void KinovaGen3Arm::WriteFt(const char* tx_data, uint16_t num_bytes) {
  DRAKE_DEMAND(force_torque_interface_ != ForceTorqueInterfaceType::kNone);
  DRAKE_DEMAND(tx_data != nullptr);
  send(ft_socket_, tx_data, num_bytes, 0);
}

bool KinovaGen3Arm::GetFtChar(char* data) {
  DRAKE_DEMAND(force_torque_interface_ != ForceTorqueInterfaceType::kNone);
  DRAKE_DEMAND(data != nullptr);
  if (ft_rx_buffer_num_available_ == 0) {
    return false;
  }
  *data = ft_rx_buffer_[ft_rx_buffer_read_index_];
  ++ft_rx_buffer_read_index_;
  if (ft_rx_buffer_read_index_ == kFtRxBufferCapacity) {
    ft_rx_buffer_read_index_ = 0;
  }
  --ft_rx_buffer_num_available_;
  return true;
}

void KinovaGen3Arm::Stop() {
  auto servoing_mode = Kinova::Api::Base::ServoingModeInformation();
  servoing_mode.set_servoing_mode(
      Kinova::Api::Base::ServoingMode::SINGLE_LEVEL_SERVOING);
  base_->SetServoingMode(servoing_mode);

  if (force_torque_interface_ != ForceTorqueInterfaceType::kNone) {
    if (shutdown(ft_socket_, SHUT_RDWR) != 0) {
      drake::log()->warn("Failed to shut down F/T TCP socket.");
    }
    if (close(ft_socket_) < 0) {
      drake::log()->warn("Failed to close F/T TCP socket.");
    }

    if (force_torque_interface_ == ForceTorqueInterfaceType::kUart) {
      Kinova::Api::Base::BridgeIdentifier bridge_identifier;
      bridge_identifier.set_bridge_id(bridge_id_);
      base_->DisableBridge(bridge_identifier);

      Kinova::Api::Common::UARTConfiguration uart_config;
      const bool kEnabled = false;
      SetUartConfig(&uart_config, kEnabled);
      interconnect_->SetUARTConfiguration(uart_config,
                                          interconnect_device_id_);
    } else if (force_torque_interface_ ==
               ForceTorqueInterfaceType::kEthernetTcp) {
      Kinova::Api::InterconnectConfig::EthernetConfiguration
          ethernet_config;
      const bool kEnabled = false;
      SetEthernetConfig(&ethernet_config, kEnabled);
      interconnect_->SetEthernetConfiguration(ethernet_config,
                                              interconnect_device_id_);
    }
  }
}

void KinovaGen3Arm::SetJointPositions(const Eigen::VectorXd& joint_positions,
                                      double gripper_position) {
  DRAKE_DEMAND(joint_positions.size() == joint_positions_.size());

  for (int i = 0; i < joint_positions.size(); ++i) {
    float position_degrees = static_cast<float>(
        std::fmod(joint_positions[i] * 180.0 / M_PI, 360.0));
    base_command_->mutable_actuators(i)->set_position(position_degrees);
  }

  base_command_->mutable_interconnect()
      ->mutable_gripper_command()
      ->mutable_motor_cmd()
      ->Mutable(0)
      ->set_position(static_cast<float>(gripper_position));

  const double gripper_position_error = gripper_position - gripper_position_;
  double velocity =
      (std::fabs(gripper_position_error) < kGripperMinPositionError)
          ? 0.0
          : kGripperVelocityGain * std::fabs(gripper_position_error);
  if (velocity > 100.0) velocity = 100.0;

  base_command_->mutable_interconnect()
      ->mutable_gripper_command()
      ->mutable_motor_cmd()
      ->Mutable(0)
      ->set_velocity(static_cast<float>(velocity));
  base_command_->mutable_interconnect()
      ->mutable_gripper_command()
      ->mutable_motor_cmd()
      ->Mutable(0)
      ->set_force(100.0);

  if (force_torque_interface_ != ForceTorqueInterfaceType::kNone) {
    ReadFt();
  }

  try {
    const auto feedback = base_cyclic_->Refresh(*base_command_);

    const int m       = feedback.actuators_size();
    const int n_state = static_cast<int>(joint_positions_.size());
    if (m < n_state) {
      drake::log()->warn(
          "KinovaGen3Arm::SetJointPositions: feedback.actuators_size()={} < n={}",
          m, n_state);
      return;
    }

    for (int i = 0; i < n_state; ++i) {
      const float position_degrees = feedback.actuators(i).position();
      const float velocity_dps = feedback.actuators(i).velocity();
      const float torque = feedback.actuators(i).torque();

      double pos_rad = position_degrees * M_PI / 180.0;
      double vel_rad = velocity_dps * M_PI / 180.0;

      if (pos_rad < previous_joint_positions_[i] - M_PI) {
        pos_rad += 2 * M_PI;
      } else if (pos_rad > previous_joint_positions_[i] + M_PI) {
        pos_rad -= 2 * M_PI;
      }

      joint_positions_[i] = pos_rad;
      joint_velocities_[i] = vel_rad;
      joint_torques_[i] = torque;
      previous_joint_positions_[i] = pos_rad;
    }

    if (feedback.interconnect()
            .gripper_feedback()
            .motor_size() > 0) {
      gripper_position_ = feedback.interconnect()
                              .gripper_feedback()
                              .motor()[0]
                              .position();
      gripper_velocity_ = feedback.interconnect()
                              .gripper_feedback()
                              .motor()[0]
                              .velocity();
      gripper_current_ = feedback.interconnect()
                             .gripper_feedback()
                             .motor()[0]
                             .current_motor();
    }

    *base_feedback_ = feedback;
  } catch (...) {
    drake::log()->warn(
        "KinovaGen3Arm: Refresh timed out in SetJointPositions.");
  }
}

void KinovaGen3Arm::SetJointTorques(const Eigen::VectorXd& joint_torques,
                                    const Eigen::VectorXd& joint_positions,
                                    double gripper_position) {
  DRAKE_DEMAND(torque_mode_enabled_);
  DRAKE_DEMAND(joint_torques.size() == joint_positions_.size());

  const int n = static_cast<int>(joint_torques.size());
  DRAKE_DEMAND(base_feedback_ != nullptr);
  DRAKE_DEMAND(base_command_  != nullptr);

  for (int i = 0; i < n; ++i) {
    const auto& act_fb = base_feedback_->actuators(i);
    float position_degrees = static_cast<float>(
        std::fmod(joint_positions[i] * 180.0 / M_PI, 360.0));
    // *** Echo measured position AND velocity from last feedback ***
    base_command_->mutable_actuators(i)->set_position(position_degrees);
    base_command_->mutable_actuators(i)->set_velocity(act_fb.velocity());

    // Torque command from caller.
    base_command_->mutable_actuators(i)->set_torque_joint(
        static_cast<float>(joint_torques[i]));
    joint_torques_cmd_[i] = joint_torques[i];
  }

  // Gripper handling (unchanged) ...
  base_command_->mutable_interconnect()
      ->mutable_gripper_command()
      ->mutable_motor_cmd()
      ->Mutable(0)
      ->set_position(static_cast<float>(gripper_position));

  const double gripper_position_error = gripper_position - gripper_position_;
  double velocity =
      (std::fabs(gripper_position_error) < kGripperMinPositionError)
          ? 0.0
          : kGripperVelocityGain * std::fabs(gripper_position_error);
  if (velocity > 100.0) velocity = 100.0;

  base_command_->mutable_interconnect()
      ->mutable_gripper_command()
      ->mutable_motor_cmd()
      ->Mutable(0)
      ->set_velocity(static_cast<float>(velocity));
  base_command_->mutable_interconnect()
      ->mutable_gripper_command()
      ->mutable_motor_cmd()
      ->Mutable(0)
      ->set_force(100.0);

  if (force_torque_interface_ != ForceTorqueInterfaceType::kNone) {
    ReadFt();
  }

  try {
    const auto feedback = base_cyclic_->Refresh(*base_command_);

    const int m       = feedback.actuators_size();
    const int n_state = static_cast<int>(joint_positions_.size());
    if (m < n_state) {
      drake::log()->warn(
          "KinovaGen3Arm::SetJointTorques: feedback.actuators_size()={} < n={}",
          m, n_state);
      return;
    }

    for (int i = 0; i < n_state; ++i) {
      const float position_degrees_fb = feedback.actuators(i).position();
      const float velocity_dps        = feedback.actuators(i).velocity();
      const float torque_fb           = feedback.actuators(i).torque();

      double pos_rad = position_degrees_fb * M_PI / 180.0;
      double vel_rad = velocity_dps        * M_PI / 180.0;

      if (pos_rad < previous_joint_positions_[i] - M_PI) {
        pos_rad += 2 * M_PI;
      } else if (pos_rad > previous_joint_positions_[i] + M_PI) {
        pos_rad -= 2 * M_PI;
      }

      joint_positions_[i]          = pos_rad;
      joint_velocities_[i]         = vel_rad;
      joint_torques_[i]            = torque_fb;
      previous_joint_positions_[i] = pos_rad;
    }

    if (feedback.interconnect()
            .gripper_feedback()
            .motor_size() > 0) {
      gripper_position_ = feedback.interconnect()
                              .gripper_feedback()
                              .motor()[0]
                              .position();
      gripper_velocity_ = feedback.interconnect()
                              .gripper_feedback()
                              .motor()[0]
                              .velocity();
      gripper_current_ = feedback.interconnect()
                             .gripper_feedback()
                             .motor()[0]
                             .current_motor();
    }

    // Keep a copy for the next cycle's position/velocity echo.
    *base_feedback_ = feedback;
  } catch (...) {
    drake::log()->warn(
        "KinovaGen3Arm: Refresh timed out in SetJointTorques.");
  }
}


void KinovaGen3Arm::GetJointPositions(Eigen::VectorXd* joint_positions,
                                      double* gripper_position) const {
  DRAKE_DEMAND(joint_positions != nullptr);
  DRAKE_DEMAND(gripper_position != nullptr);
  DRAKE_DEMAND(joint_positions->size() == joint_positions_.size());

  *joint_positions = joint_positions_;
  *gripper_position = gripper_position_;
}

void KinovaGen3Arm::GetJointTorques(
    Eigen::VectorXd* joint_torques) const {
  DRAKE_DEMAND(joint_torques != nullptr);
  if (joint_torques_.size() == 0) {
    // Not initialized yet - return zeros
    joint_torques->setZero();
    return;
  }
  if (joint_torques->size() != joint_torques_.size()) {
    joint_torques->resize(joint_torques_.size());
  }
  *joint_torques = joint_torques_;
}

void KinovaGen3Arm::GetJointVelocities(
    Eigen::VectorXd* joint_velocities) const {
  DRAKE_DEMAND(joint_velocities != nullptr);
  DRAKE_DEMAND(joint_velocities->size() == joint_velocities_.size());
  *joint_velocities = joint_velocities_;
}

void KinovaGen3Arm::GetGripperState(double* gripper_position,
                                    double* gripper_velocity) const {
  DRAKE_DEMAND(gripper_position != nullptr);
  DRAKE_DEMAND(gripper_velocity != nullptr);
  *gripper_position = gripper_position_;
  *gripper_velocity = gripper_velocity_;
}

void KinovaGen3Arm::GetGripperCurrent(double* gripper_current) const {
  DRAKE_DEMAND(gripper_current != nullptr);
  *gripper_current = gripper_current_;
}

void KinovaGen3Arm::ReadInterconnectId() {
  constexpr uint32_t kInterconnectDeviceType =
      Kinova::Api::Common::INTERCONNECT;
  Kinova::Api::DeviceManager::DeviceHandles device_handles =
      device_manager_->ReadAllDevices();
  for (const Kinova::Api::Common::DeviceHandle& device_handle :
       device_handles.device_handle()) {
    if (device_handle.device_type() == kInterconnectDeviceType) {
      interconnect_device_id_ = device_handle.device_identifier();
    }
  }
}

int32_t KinovaGen3Arm::ConnectSocket(const char* ip_address, uint16_t port) {
  int socket_num = ::socket(AF_INET, SOCK_STREAM, 0);
  if (socket_num == -1) {
    drake::log()->warn("ConnectSocket: socket() failed.");
    return -1;
  }
  sockaddr_in server{};
  server.sin_addr.s_addr = ::inet_addr(ip_address);
  server.sin_family = AF_INET;
  server.sin_port = htons(port);
  if (::connect(socket_num, reinterpret_cast<sockaddr*>(&server),
                sizeof(server)) == -1) {
    drake::log()->warn("ConnectSocket: connect() failed.");
    ::close(socket_num);
    return -1;
  }
  return socket_num;
}

bool KinovaGen3Arm::GetSocketChar(int32_t sock, char* result_ptr) {
  DRAKE_DEMAND(result_ptr != nullptr);
  DRAKE_DEMAND(sock != 0);

  timeval ts{};
  ts.tv_sec = 0;
  ts.tv_usec = 0;

  fd_set fds;
  FD_ZERO(&fds);
  FD_SET(sock, &fds);

  const int32_t num_ready =
      ::select(sock + 1, &fds, nullptr, nullptr, &ts);
  if (num_ready <= 0) {
    return false;
  }
  if (FD_ISSET(sock, &fds)) {
    if (::recv(sock, result_ptr, 1, 0) > 0) {
      return true;
    }
  }
  return false;
}

}  // namespace hardware
}  // namespace kalki

#else  // !KALKI_KORTEX_ENABLED

namespace kalki {
namespace hardware {

KinovaGen3Arm::KinovaGen3Arm() = default;
KinovaGen3Arm::~KinovaGen3Arm() = default;

void KinovaGen3Arm::Connect(const std::string&, ForceTorqueInterfaceType,
                            const std::string&) {
  throw std::runtime_error("KALKI_KORTEX_ENABLED not defined.");
}
void KinovaGen3Arm::Disconnect() {}
void KinovaGen3Arm::Start() {}
void KinovaGen3Arm::Stop() {}
void KinovaGen3Arm::SetJointTorques(const Eigen::VectorXd&, const Eigen::VectorXd&, double) {}
void KinovaGen3Arm::GetJointTorques(Eigen::VectorXd*) const {}   
void KinovaGen3Arm::SetJointPositions(const Eigen::VectorXd&, double) {}
void KinovaGen3Arm::GetJointPositions(Eigen::VectorXd*, double*) const {}
void KinovaGen3Arm::StartTorqueControl() {}
void KinovaGen3Arm::StopTorqueControl() {} 
void KinovaGen3Arm::GetJointVelocities(Eigen::VectorXd*) const {}
void KinovaGen3Arm::GetGripperCurrent(double*) const {}
void KinovaGen3Arm::WriteFt(const char*, uint16_t) {}
bool KinovaGen3Arm::GetFtChar(char*) { return false; }
void KinovaGen3Arm::ConfigureExpansionBoard() {}
void KinovaGen3Arm::EnableExpansionEthernet() {}

}  // namespace hardware
}  // namespace kalki

#endif  // KALKI_KORTEX_ENABLED
