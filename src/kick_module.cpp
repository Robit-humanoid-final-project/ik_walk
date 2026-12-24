#include "kick_module.hpp"
using namespace std;

void kick_trajectory::put_point(double time, double x, double z,
                                double vx, double vz,
                                double ax, double az)
{
  traj_x.put_point(time, x, vx, ax);
  traj_z.put_point(time, z, vz, az);
}

void kick_trajectory::result(double t, double &out_x, double &out_z)
{
  out_x = traj_x.result(t);
  out_z = traj_z.result(t);
}

void kick_trajectory::clear()
{
  traj_x = foot_trajectory();
  traj_z = foot_trajectory();
}

double kick_trajectory::get_duration() const
{
  return duration_;
}

// 일반 보행 상태에서 복귀 궤적 생성 함수
void kick_trajectory::generate_kick_trajectory(double z_start)
{
  clear();
  put_point(0.0,  150.0, z_start + 25.0);
  put_point(0.1,   90.0, z_start + 25.0);
  put_point(0.2,   70.0, z_start + 25.0);
  put_point(0.3,   50.0, z_start + 25.0);
  put_point(0.4,   50.0, z_start + 25.0);
  put_point(0.5,   10.0, z_start +  5.0);
  //put_point(0.6,  -10.0, z_start       );
  duration_ = 0.5;
}

// 정지 상태 킥 복귀 궤적 생성 함수
void stationary_kick_trajectory::generate(double default_z)
{
  default_z_ = default_z;
  return_trajectory_.generate_kick_trajectory(default_z);
}

stationary_kick_trajectory::target stationary_kick_trajectory::result(double elapsed)
{
  // 계산에 사용할 시간, 0.0 <= t <= get_duration()
  const double t = max(0.0, min(elapsed, get_duration()));

  const double ready_end_time = kick_ready_duration;
  const double kick_end_time = ready_end_time + kick_duration;
  const double kick_return_time = kick_end_time + kick_return_duration;

  const auto smooth = [](double u) {
    u = max(0.0, min(u, 1.0)); // 진행률, 0.0 ~ 1.0
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u)); // 5차 보간 함수
  };

  // 준비 0.3초: 기본 자세에서 기존 킥 준비 좌표와 발목 기울기로 전환.
  if (t < ready_end_time)
  {
    const double s = smooth(t / ready_end_time);
    return {0.0, default_z_ - 20.0 * s, s};
    //       X              Z          roll 
  }
  // 슈팅 0.2초: 앞으로 뻗는 목표까지 중간 좌표를 만들어 보낸다.
  if (t < kick_end_time)
  {
    const double s = smooth((t - ready_end_time) / kick_duration);
    return {150.0 * s, default_z_ - 20.0 + 45.0 * s, 1.0};
  }
  if (t < kick_return_time)
  {
    double x, z;
    return_trajectory_.result(min(t - kick_end_time, return_trajectory_.get_duration()), x, z);
    return {x, z, 1.0};
  }

  // 복귀 후 0.3초: X=-10을 기본 X=0으로 옮기고 양발의 킥용 roll을 해제.
  const double s = smooth((t - kick_return_time) / kick_return2init_duration);
  return {-10.0 * (1.0 - s), default_z_, 1.0 - s};
}


