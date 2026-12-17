#include "Device/Input/InputSitl.hpp"
#include <algorithm>
#include <iterator>

namespace Espfc::Device::Input {

constexpr uint16_t RC_MIN = 1000;
constexpr uint16_t RC_MID = 1500;
constexpr size_t RC_THROTTLE = 2; // AETR order

int InputSitl::begin(const Source& source)
{
  _source = source;
  _count = _source.count ? _source.count() : 0;
  _lostSlot = 0;
  _received = false;
  for (size_t i = 0; i < Hal::Sitl::RC_CHANNEL_COUNT; i++)
  {
    _channels[i] = (i == RC_THROTTLE || i > RC_THROTTLE + 1) ? RC_MIN : RC_MID;
  }
  return _source.packet && _source.count && _source.ageMs;
}

InputStatus InputSitl::update()
{
  if (!_source.packet || !_source.count || !_source.ageMs) return INPUT_IDLE;

  const uint32_t count = _source.count();
  if (count != _count)
  {
    _count = count;
    _received = true;
    _lostSlot = 0;
    const auto& packet = _source.packet();
    std::copy(std::begin(packet.channels), std::end(packet.channels), _channels);
    return INPUT_RECEIVED;
  }

  if (!_received) return INPUT_IDLE;

  const uint32_t age = _source.ageMs();
  if (age < TIMEOUT_MS) return INPUT_IDLE;

  const uint32_t slot = age / LOST_PERIOD_MS;
  if (slot == _lostSlot) return INPUT_IDLE;
  _lostSlot = slot;
  return INPUT_LOST;
}

uint16_t InputSitl::get(uint8_t i) const
{
  return _channels[i];
}

void InputSitl::get(uint16_t* data, size_t len) const
{
  len = std::min(len, Hal::Sitl::RC_CHANNEL_COUNT);
  std::copy(_channels, _channels + len, data);
}

size_t InputSitl::getChannelCount() const
{
  return Hal::Sitl::RC_CHANNEL_COUNT;
}

bool InputSitl::needAverage() const
{
  return false;
}

} // namespace Espfc::Device::Input
