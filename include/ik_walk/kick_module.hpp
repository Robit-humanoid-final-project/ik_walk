#ifndef KICK_MODULE_HPP
#define KICK_MODULE_HPP

#include "walk_pattern.hpp"

class kick_trajectory
{
public:
  // (x, z) 경유점 추가. vel/acc 기본값 0 (시작/끝점 정지)
  void put_point(double time, double x, double z,
                 double vx = 0.0, double vz = 0.0,
                 double ax = 0.0, double az = 0.0);

  // 시각 t에서의 EE 위치 (x, z) 반환
  void result(double t, double &out_x, double &out_z);

  // 경유점 전체 초기화
  void clear();

  // z_start = Default_Z_Right 를 외부에서 받아 경유점 생성
  void generate_kick_trajectory(double z_start);

  double get_duration() const;

private:
  foot_trajectory traj_x; // x 궤도
  foot_trajectory traj_z; // z 궤도
  double duration_ = 0.0;
};

// 정지 킥은 보행 위상 대신 독립적인 경과 시간으로 진행한다.
class stationary_kick_trajectory
{
public:
  // 
  struct target
  {
    double x;
    double z;
    double roll_scale;
  };

  void generate(double default_z);
  target result(double elapsed);
  double get_duration() const { return kick_ready_duration + kick_duration + kick_return_duration + kick_return2init_duration ; }

private:
  double default_z_ = 0.0;
  kick_trajectory return_trajectory_;

  double kick_ready_duration = 1.5;
  double kick_duration = 0.2;
  double kick_return_duration = 0.6;
  double kick_return2init_duration = 0.5;
};

#endif
