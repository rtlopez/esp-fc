#pragma once

#include <memory>

#include <gz/sim/System.hh>

namespace espfc
{

class EspFcSitlPlugin : public gz::sim::System,
                        public gz::sim::ISystemConfigure,
                        public gz::sim::ISystemPreUpdate,
                        public gz::sim::ISystemPostUpdate
{
public:
  EspFcSitlPlugin();
  ~EspFcSitlPlugin() override;

  void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                 gz::sim::EntityComponentManager& ecm, gz::sim::EventManager& eventMgr) override;
  void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override;
  void PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager& ecm) override;

private:
  struct Impl;
  std::unique_ptr<Impl> _impl;
};

} // namespace espfc
