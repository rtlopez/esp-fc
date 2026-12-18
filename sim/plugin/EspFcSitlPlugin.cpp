#include "EspFcSitlPlugin.hpp"

#include <chrono>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>

#include <Hal/Sitl/Protocol.hpp>

namespace espfc
{

struct EspFcSitlPlugin::Impl
{
  gz::sim::Model model{gz::sim::kNullEntity};
  uint64_t updates = 0;
};

EspFcSitlPlugin::EspFcSitlPlugin() : _impl(std::make_unique<Impl>()) {}

EspFcSitlPlugin::~EspFcSitlPlugin() = default;

void EspFcSitlPlugin::Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>&,
                                gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&)
{
  _impl->model = gz::sim::Model(entity);
  if (!_impl->model.Valid(ecm))
  {
    gzerr << "EspFcSitlPlugin must be attached to a model" << std::endl;
    return;
  }
  gzmsg << "EspFcSitlPlugin attached to model '" << _impl->model.Name(ecm) << "' (state udp/" << Hal::Sitl::PORT_STATE
        << ", motor udp/" << Hal::Sitl::PORT_MOTOR << ")" << std::endl;
}

void EspFcSitlPlugin::PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager&)
{
  if (info.paused) return;
}

void EspFcSitlPlugin::PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager&)
{
  if (info.paused) return;
  _impl->updates++;
}

} // namespace espfc

GZ_ADD_PLUGIN(espfc::EspFcSitlPlugin, gz::sim::System, espfc::EspFcSitlPlugin::ISystemConfigure,
              espfc::EspFcSitlPlugin::ISystemPreUpdate, espfc::EspFcSitlPlugin::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(espfc::EspFcSitlPlugin, "espfc::EspFcSitlPlugin")
