#include "kick_module.hpp"
#include <cstdlib>

static void check(bool condition, const char *message)
{
  if (!condition)
  {
    std::cerr << message << '\n';
    std::exit(EXIT_FAILURE);
  }
}

static bool near(double a, double b, double tolerance = 1e-6)
{
  return std::abs(a - b) < tolerance;
}

int main()
{
  stationary_kick_trajectory trajectory;
  // 서로 다른 양발 기본 높이 및 같은 객체의 재사용을 확인한다.
  for (double baseline : {-230.0, -240.0})
  {
    trajectory.generate(baseline);
    for (double time : {-1.0, 0.0, trajectory.get_duration(), 10.0})
    {
      const auto target = trajectory.result(time);
      check(near(target.x, 0.0) && near(target.z, baseline) &&
            near(target.roll_scale, 0.0), "Start/end must match standing pose");
    }
    const auto strike = trajectory.result(0.5);
    check(near(strike.x, 150.0) && near(strike.z, baseline + 25.0),
          "Strike must reach the existing kick target");

    for (double boundary : {0.3, 0.5, 0.9, 1.0, 1.1, 1.4})
    {
      const auto before = trajectory.result(boundary - 1e-7);
      const auto after = trajectory.result(boundary + 1e-7);
      check(near(before.x, after.x, 1e-4) && near(before.z, after.z, 1e-4) &&
            near(before.roll_scale, after.roll_scale, 1e-4),
            "Stage boundaries must be continuous");
    }
    kick_trajectory original_return;
    original_return.generate_kick_trajectory(baseline);
    for (int sample = 0; sample <= 140; ++sample)
    {
      const double time = sample * 0.01;
      const auto target = trajectory.result(time);
      check(std::isfinite(target.x) && std::isfinite(target.z) &&
            target.roll_scale >= -1e-9 && target.roll_scale <= 1.0 + 1e-9,
            "Every timer sample must produce a finite, bounded target");
      if (sample >= 50 && sample <= 110)
      {
        double x, z;
        original_return.result(std::min(time - 0.5, original_return.get_duration()), x, z);
        check(near(target.x, x) && near(target.z, z),
              "Stationary kick must reuse the existing return trajectory");
      }
    }
  }
  return EXIT_SUCCESS;
}
