#ifndef KALKI_KORTEX_ENABLED
#include "kinova_gen3_arm.h"

#include "drake/common/drake_throw.h"

namespace kalki {
namespace hardware {

namespace {
void ThrowUnsupported() {
  DRAKE_THROW_UNLESS(
      false && "KinovaGen3Arm not supported on this platform (non-Linux).");
}
} // namespace

KinovaGen3Arm::KinovaGen3Arm() = default;
KinovaGen3Arm::~KinovaGen3Arm() = default;

void KinovaGen3Arm::Connect(const std::string &, ForceTorqueInterfaceType,
                            const std::string &) {
  ThrowUnsupported();
}

void KinovaGen3Arm::Disconnect() { ThrowUnsupported(); }

void KinovaGen3Arm::Start() { ThrowUnsupported(); }

void KinovaGen3Arm::Stop() { ThrowUnsupported(); }

void KinovaGen3Arm::SetJointPositions(const Eigen::VectorXd &, double) {
  ThrowUnsupported();
}

void KinovaGen3Arm::GetJointPositions(Eigen::VectorXd *, double *) const {
  ThrowUnsupported();
}

void KinovaGen3Arm::GetJointVelocities(Eigen::VectorXd *) const {
  ThrowUnsupported();
}

void KinovaGen3Arm::WriteFt(const char *, uint16_t) { ThrowUnsupported(); }

bool KinovaGen3Arm::GetFtChar(char *) { ThrowUnsupported(); }

void KinovaGen3Arm::ConfigureExpansionBoard() { ThrowUnsupported(); }

void KinovaGen3Arm::EnableExpansionEthernet() { ThrowUnsupported(); }

} // namespace hardware
} // namespace kalki
#endif  // !KALKI_KORTEX_ENABLED
