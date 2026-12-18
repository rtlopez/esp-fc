#include "EspFcSitlPlugin.hpp"

#include <arpa/inet.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gz/common/Console.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>

#include <Hal/Sitl/Protocol.hpp>

namespace espfc
{

namespace
{

constexpr double GRAVITY = 9.80665;
constexpr double SEA_LEVEL_PRESSURE = 101325.0;

// ISA barometric formula, altitude in m above sea level
double pressureAt(double altitude)
{
  return SEA_LEVEL_PRESSURE * std::pow(1.0 - 2.25577e-5 * altitude, 5.25588);
}

// Quad-X in firmware motor order (RR, FR, RL, FL), body frame FLU, spin: +1 CCW, -1 CW seen from above
struct MotorLayout
{
  double x, y, spin;
};

constexpr MotorLayout MOTORS[Hal::Sitl::MOTOR_COUNT] = {{-1, -1, -1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, -1}};

} // namespace

struct EspFcSitlPlugin::Impl
{
  gz::sim::Model model{gz::sim::kNullEntity};
  gz::sim::Link link{gz::sim::kNullEntity};
  int stateFd = -1;
  int motorFd = -1;
  sockaddr_in stateAddr{};
  Hal::Sitl::MotorPacket motors{};
  double output[Hal::Sitl::MOTOR_COUNT] = {};
  double maxThrust = 8.0;     // N per motor
  double torqueCoeff = 0.016; // yaw torque per thrust, m
  double armLength = 0.11;    // motor offset along x and y, m
  double timeConstant = 0.03; // motor response, s
  uint64_t motorCount = 0;
  uint64_t stateCount = 0;

  ~Impl()
  {
    if (stateFd >= 0) close(stateFd);
    if (motorFd >= 0) close(motorFd);
  }

  bool openSockets()
  {
    stateFd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    motorFd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (stateFd < 0 || motorFd < 0) return false;

    int one = 1;
    setsockopt(motorFd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons(Hal::Sitl::PORT_MOTOR);
    if (bind(motorFd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0) return false;

    stateAddr = local;
    stateAddr.sin_port = htons(Hal::Sitl::PORT_STATE);
    return true;
  }

  void receiveMotors()
  {
    Hal::Sitl::MotorPacket pkt;
    for (;;)
    {
      ssize_t n = recv(motorFd, &pkt, sizeof(pkt), 0);
      if (n < 0) return;
      if (n != sizeof(pkt)) continue;
      motors = pkt;
      motorCount++;
    }
  }

  void applyMotors(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm)
  {
    auto pose = link.WorldPose(ecm);
    if (!pose) return;

    const double dt = std::chrono::duration<double>(info.dt).count();
    const double alpha = dt / (timeConstant + dt);
    gz::math::Vector3d force, torque;
    for (size_t i = 0; i < Hal::Sitl::MOTOR_COUNT; i++)
    {
      const double cmd = std::clamp(static_cast<double>(motors.motor[i]), 0.0, 1.0);
      output[i] += alpha * (cmd - output[i]);
      const double thrust = maxThrust * output[i] * output[i];
      const gz::math::Vector3d f(0, 0, thrust);
      const gz::math::Vector3d pos(MOTORS[i].x * armLength, MOTORS[i].y * armLength, 0);
      force += f;
      torque += pos.Cross(f) + gz::math::Vector3d(0, 0, -MOTORS[i].spin * torqueCoeff * thrust);
    }
    link.AddWorldWrench(ecm, pose->Rot().RotateVector(force), pose->Rot().RotateVector(torque));
  }

  void sendState(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager& ecm)
  {
    auto pose = link.WorldPose(ecm);
    auto linVel = link.WorldLinearVelocity(ecm);
    auto angVel = link.WorldAngularVelocity(ecm);
    auto linAcc = link.WorldLinearAcceleration(ecm);
    if (!pose || !linVel || !angVel || !linAcc) return;

    const auto rotInv = pose->Rot().Inverse();
    const gz::math::Vector3d gyro = rotInv.RotateVector(*angVel);
    const gz::math::Vector3d accel = rotInv.RotateVector(*linAcc + gz::math::Vector3d(0, 0, GRAVITY));

    Hal::Sitl::StatePacket pkt{};
    pkt.timestamp = std::chrono::duration<double>(info.simTime).count();
    for (int i = 0; i < 3; i++)
    {
      pkt.gyro[i] = gyro[i];
      pkt.accel[i] = accel[i];
      pkt.velocity[i] = (*linVel)[i];
      pkt.position[i] = pose->Pos()[i];
    }
    pkt.orientation[0] = pose->Rot().W();
    pkt.orientation[1] = pose->Rot().X();
    pkt.orientation[2] = pose->Rot().Y();
    pkt.orientation[3] = pose->Rot().Z();
    pkt.pressure = pressureAt(pose->Pos().Z());

    sendto(stateFd, &pkt, sizeof(pkt), 0, reinterpret_cast<sockaddr*>(&stateAddr), sizeof(stateAddr));
    stateCount++;
  }
};

EspFcSitlPlugin::EspFcSitlPlugin() : _impl(std::make_unique<Impl>()) {}

EspFcSitlPlugin::~EspFcSitlPlugin() = default;

void EspFcSitlPlugin::Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                                gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&)
{
  _impl->model = gz::sim::Model(entity);
  if (!_impl->model.Valid(ecm))
  {
    gzerr << "EspFcSitlPlugin must be attached to a model" << std::endl;
    return;
  }

  gz::sim::Entity linkEntity = gz::sim::kNullEntity;
  if (sdf && sdf->HasElement("link_name"))
    linkEntity = _impl->model.LinkByName(ecm, sdf->Get<std::string>("link_name"));
  else
    linkEntity = _impl->model.CanonicalLink(ecm);
  if (linkEntity == gz::sim::kNullEntity)
  {
    gzerr << "EspFcSitlPlugin: link not found" << std::endl;
    return;
  }
  if (sdf)
  {
    _impl->maxThrust = sdf->Get<double>("max_thrust", _impl->maxThrust).first;
    _impl->torqueCoeff = sdf->Get<double>("torque_coeff", _impl->torqueCoeff).first;
    _impl->armLength = sdf->Get<double>("arm_length", _impl->armLength).first;
    _impl->timeConstant = sdf->Get<double>("time_constant", _impl->timeConstant).first;
  }
  _impl->link = gz::sim::Link(linkEntity);
  _impl->link.EnableVelocityChecks(ecm, true);
  _impl->link.EnableAccelerationChecks(ecm, true);

  if (!_impl->openSockets())
  {
    gzerr << "EspFcSitlPlugin: cannot open UDP sockets: " << std::strerror(errno) << std::endl;
    _impl->link = gz::sim::Link(gz::sim::kNullEntity);
    return;
  }
  gzmsg << "EspFcSitlPlugin attached to model '" << _impl->model.Name(ecm) << "' (state udp/"
        << Hal::Sitl::PORT_STATE << ", motor udp/" << Hal::Sitl::PORT_MOTOR << ")" << std::endl;
}

void EspFcSitlPlugin::PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm)
{
  if (info.paused || _impl->motorFd < 0) return;
  _impl->receiveMotors();
  _impl->applyMotors(info, ecm);
}

void EspFcSitlPlugin::PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager& ecm)
{
  if (info.paused || _impl->stateFd < 0) return;
  _impl->sendState(info, ecm);
}

} // namespace espfc

GZ_ADD_PLUGIN(espfc::EspFcSitlPlugin, gz::sim::System, espfc::EspFcSitlPlugin::ISystemConfigure,
              espfc::EspFcSitlPlugin::ISystemPreUpdate, espfc::EspFcSitlPlugin::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(espfc::EspFcSitlPlugin, "espfc::EspFcSitlPlugin")
