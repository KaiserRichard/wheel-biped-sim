#include "wbr_hal/delay_layer.hpp"

#include <limits>
#include <stdexcept>

namespace wbr_hal
{

DelayLayer::DelayLayer(const std::vector<DelayConfig> & configs)
{
  for (const auto & config : configs) {
    if (config.delay_ns < 0) {
      throw std::invalid_argument("command delay must be non-negative");
    }
    if (!delays_.emplace(config.joint, config.delay_ns).second) {
      throw std::invalid_argument("duplicate joint delay: " + config.joint);
    }
  }
}

void DelayLayer::reset() noexcept
{
  pending_.clear();
  next_sequence_ = 0;
}

void DelayLayer::submit(const std::string & joint, double value, Nanoseconds source_time_ns)
{
  const auto delay_ns = delays_.at(joint);
  if (source_time_ns < 0 || source_time_ns > std::numeric_limits<Nanoseconds>::max() - delay_ns) {
    throw std::invalid_argument("command source timestamp out of range");
  }
  pending_.push_back(PendingCommand{
      next_sequence_++, joint, value, source_time_ns, source_time_ns + delay_ns});
}

std::vector<CommandRecord> DelayLayer::apply(Nanoseconds now_ns)
{
  std::vector<CommandRecord> applied;
  auto it = pending_.begin();
  while (it != pending_.end()) {
    if (it->due_time_ns <= now_ns) {
      applied.push_back(CommandRecord{
        it->sequence, it->joint, it->value, it->source_time_ns, now_ns,
        now_ns - it->source_time_ns});
      it = pending_.erase(it);
    } else {
      ++it;
    }
  }
  return applied;
}

}  // namespace wbr_hal
