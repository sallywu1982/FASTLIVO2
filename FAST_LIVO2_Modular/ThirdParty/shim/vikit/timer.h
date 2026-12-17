#ifndef TIMER_H
#define TIMER_H

#include <chrono>   // [winport] gettimeofday仅POSIX → std::chrono (接口语义不变)

namespace vk
{

class Timer
{
private:
  std::chrono::system_clock::time_point start_time_;
  double time_;
  double accumulated_;

  static double toEpoch(const std::chrono::system_clock::time_point& tp)
  {
    return std::chrono::duration<double>(tp.time_since_epoch()).count();
  }

public:

  /// The constructor directly starts the timer.
  Timer() :
    time_(0.0),
    accumulated_(0.0)
  {
    start();
  }

  ~Timer()
  {}

  inline void start()
  {
    accumulated_ = 0.0;
    start_time_ = std::chrono::system_clock::now();
  }

  inline void resume()
  {
    start_time_ = std::chrono::system_clock::now();
  }

  inline double stop()
  {
    time_ = (toEpoch(std::chrono::system_clock::now()) - toEpoch(start_time_)) + accumulated_;
    accumulated_ = time_;
    return time_;
  }

  inline double getTime() const
  {
    return time_;
  }

  inline void reset()
  {
    time_ = 0.0;
    accumulated_ = 0.0;
  }

  static double getCurrentTime()
  {
    return toEpoch(std::chrono::system_clock::now());
  }

  static double getCurrentSecond()
  {
    return static_cast<double>(static_cast<long long>(toEpoch(std::chrono::system_clock::now())));
  }

};

} // end namespace vk

#endif
