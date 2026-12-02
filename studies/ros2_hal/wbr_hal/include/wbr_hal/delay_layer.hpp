#ifndef WBR_HAL__DELAY_LAYER_HPP_
#define WBR_HAL__DELAY_LAYER_HPP_

#include <cstdint>
#include <deque>
#include <string>
#include <unordered_map>
#include <vector>

namespace wbr_hal
{

using Nanoseconds = std::int64_t;

struct DelayConfig
{
  std::string joint;
  Nanoseconds delay_ns{0};
};

struct CommandRecord
{
  std::uint64_t sequence{0};
  std::string joint;
  double value{0.0};
  Nanoseconds source_time_ns{0};
  Nanoseconds apply_time_ns{0};
  Nanoseconds age_ns{0};
};

class DelayLayer
{
public:
  explicit DelayLayer(const std::vector<DelayConfig> & configs);

  void submit(const std::string & joint, double value, Nanoseconds source_time_ns);
  std::vector<CommandRecord> apply(Nanoseconds now_ns);
  bool empty() const noexcept { return pending_.empty(); }
  void reset() noexcept;

private:
  struct PendingCommand
  {
    std::uint64_t sequence;
    std::string joint;
    double value;
    Nanoseconds source_time_ns;
    Nanoseconds due_time_ns;
  };

  std::unordered_map<std::string, Nanoseconds> delays_;
  std::deque<PendingCommand> pending_;
  std::uint64_t next_sequence_{0};
};

}  // namespace wbr_hal

#endif  // WBR_HAL__DELAY_LAYER_HPP_
