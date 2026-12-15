// Copyright (c) 2025 BrainCo
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <cstdarg>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <cstdint>
#include <sstream>
#include <string>

namespace revo3_driver
{
namespace logging
{

inline std::string get_basename(const std::string & path)
{
  return std::filesystem::path(path).filename().string();
}

inline std::string format_location(const char * file, int line, const char * function)
{
  return get_basename(file) + ":" + std::to_string(line) + " " + std::string(function);
}

inline std::string format_string(const char * format, ...)
{
  char buffer[1024];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  return std::string(buffer);
}

inline std::string now_string()
{
  auto now      = std::chrono::system_clock::now();
  auto now_e8   = now + std::chrono::hours(8);
  auto ms       = std::chrono::duration_cast<std::chrono::milliseconds>(now_e8.time_since_epoch()) % 1000;
  auto time_t   = std::chrono::system_clock::to_time_t(now_e8);
  auto tm       = *std::gmtime(&time_t);
  std::ostringstream oss;
  oss << std::put_time(&tm, "%Y-%m-%d %H:%M:%S") << "." << std::setfill('0') << std::setw(3) << ms.count();
  return oss.str();
}

}  // namespace logging
}  // namespace revo3_driver

#define REVO3_LOG_DEBUG(format, ...)                                                              \
  do                                                                                              \
  {                                                                                               \
    std::cout << "[" << ::revo3_driver::logging::now_string() << " DEBUG] ["                     \
              << ::revo3_driver::logging::format_location(__FILE__, __LINE__, __FUNCTION__)       \
              << "] " << ::revo3_driver::logging::format_string(format, ##__VA_ARGS__)            \
              << std::endl;                                                                       \
  } while (0)

#define REVO3_LOG_INFO(format, ...)                                                               \
  do                                                                                              \
  {                                                                                               \
    std::cout << "[" << ::revo3_driver::logging::now_string() << " INFO] ["                      \
              << ::revo3_driver::logging::format_location(__FILE__, __LINE__, __FUNCTION__)       \
              << "] " << ::revo3_driver::logging::format_string(format, ##__VA_ARGS__)            \
              << std::endl;                                                                       \
  } while (0)

#define REVO3_LOG_WARN(format, ...)                                                               \
  do                                                                                              \
  {                                                                                               \
    std::cerr << "[" << ::revo3_driver::logging::now_string() << " WARN] ["                      \
              << ::revo3_driver::logging::format_location(__FILE__, __LINE__, __FUNCTION__)       \
              << "] " << ::revo3_driver::logging::format_string(format, ##__VA_ARGS__)            \
              << std::endl;                                                                       \
  } while (0)

#define REVO3_LOG_ERROR(format, ...)                                                              \
  do                                                                                              \
  {                                                                                               \
    std::cerr << "[" << ::revo3_driver::logging::now_string() << " ERROR] ["                     \
              << ::revo3_driver::logging::format_location(__FILE__, __LINE__, __FUNCTION__)       \
              << "] " << ::revo3_driver::logging::format_string(format, ##__VA_ARGS__)            \
              << std::endl;                                                                       \
  } while (0)

namespace revo3_driver::logging
{
// One state per instance/operation. Clock injection keeps interval tests deterministic.
struct RepeatedErrorState
{
  using Clock = std::chrono::steady_clock;
  std::string signature;
  std::uint64_t count{0};
  Clock::time_point started{}, last_report{};

  bool failure(const std::string & next, Clock::time_point now = Clock::now())
  {
    const bool changed = count == 0 || signature != next;
    if (changed) {signature = next; count = 0; started = now;}
    ++count;
    if (changed || now - last_report >= std::chrono::seconds{5})
    {
      last_report = now;
      return true;
    }
    return false;
  }
  std::uint64_t recover()
  {
    const auto failures = count;
    count = 0;
    return failures;
  }
};

// Only diagnostic output changes; callers still perform every safety check.
class RepeatedErrorLog
{
public:
  void failure(const std::string & operation, const std::string & signature,
               const std::string & detail, bool warning = false)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto & state = states_[operation];
    const auto now = RepeatedErrorState::Clock::now();
    if (!state.failure(signature, now)) {return;}
    const auto elapsed = std::chrono::duration<double>(now - state.started).count();
    if (warning)
    {
      REVO3_LOG_WARN("%s: %s (occurrences=%llu, duration=%.1fs; repeat interval=5s)",
        operation.c_str(), detail.c_str(), static_cast<unsigned long long>(state.count), elapsed);
    }
    else
    {
      REVO3_LOG_ERROR("%s: %s (occurrences=%llu, duration=%.1fs; repeat interval=5s)",
        operation.c_str(), detail.c_str(), static_cast<unsigned long long>(state.count), elapsed);
    }
  }
  void recovered(const std::string & operation)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = states_.find(operation);
    if (it == states_.end()) {return;}
    const auto count = it->second.recover();
    if (count)
    {
      REVO3_LOG_INFO("%s recovered after %llu failures", operation.c_str(),
        static_cast<unsigned long long>(count));
    }
  }
private:
  std::mutex mutex_;
  std::map<std::string, RepeatedErrorState> states_;
};
}  // namespace revo3_driver::logging
