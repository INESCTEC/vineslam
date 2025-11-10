/**
 * @file timer.hp
 * @brief Simple high-resolution timer for profiling code sections.
 */

#pragma once

#include <iostream>
#include <string>
#include <chrono>

namespace vineslam_core
{

/**
 * @brief High-resolution timer for measuring execution durations.
 *
 * Provides methods to start/stop a timer (`tick`/`tock`), log durations,
 * and print or clear the log.
 */
class Timer
{
public:
  /**
   * @brief Construct a Timer with a header name.
   * @param header Header title for the log.
   */
  explicit Timer(const std::string& header);

  /**
   * @brief Start a timer with a prefix label.
   * @param prefix Prefix to describe the timed section.
   */
  void tick(const std::string& prefix);

  /**
   * @brief Stop the timer and record the duration.
   */
  void tock();

  /**
   * @brief Print the accumulated log to stdout.
   */
  void printLog() const;

  /**
   * @brief Get the accumulated log as a string.
   * @return Log string.
   */
  std::string getLog() const;

  /**
   * @brief Clear the accumulated log.
   */
  void clearLog();

private:
  std::string log_;
  std::string prefix_;
  std::string header_;
  std::chrono::high_resolution_clock::time_point start_time_;
};

}  // namespace vineslam_core
