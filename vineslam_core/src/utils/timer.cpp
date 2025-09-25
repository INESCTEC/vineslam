#include <vineslam_core/utils/timer.h>

namespace vineslam_core
{

Timer::Timer(const std::string& header) : log_(""), prefix_(""), header_(header)
{
}

void Timer::tick(const std::string& prefix)
{
  start_time_ = std::chrono::high_resolution_clock::now();
  prefix_ = prefix;
}

void Timer::tock()
{
  auto end_time = std::chrono::high_resolution_clock::now();
  float duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time_).count();
  log_ += prefix_ + " took " + std::to_string(duration / 1000.0f) + " ms.\n";
}

void Timer::printLog() const
{
  std::cout << "\n***************** " << header_ << " ***********************\n";
  std::cout << log_;
  std::cout << "\n------------------------------------------------\n\n";
}

std::string Timer::getLog() const
{
  return log_;
}

void Timer::clearLog()
{
  log_.clear();
}

}  // namespace vineslam_core
