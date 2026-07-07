#ifndef CMDVEL_CONVERT_H
#define CMDVEL_CONVERT_H

#include <cstdint>
#include <cmath>
#include <algorithm>

// cmd_vel(m/s, rad/s) -> 좌우 궤도 모터 명령(int32) 순수 변환.
// joy 경로(x40000)와 완전히 독립. 상수 출처: docs/Interface-Contract.md
struct DriveParams {
  double  track_gauge_m      = 0.3672;    // 좌우 궤도 간격 (URDF tracks_separation)
  double  sprocket_radius_m  = 0.105;     // 구동 스프로킷 유효 반지름 (URDF)
  double  k_cmd_per_radps    = 1000.0;    // 스프로킷 rad/s -> 0xA2 정수. 미보정 placeholder
  bool    invert_right       = true;      // 기존 joy 경로의 우측 부호 반전과 동일 규약
  bool    invert_angular     = false;     // 실기 회전 방향 반대일 때 yaml로 반전
  bool    clamp_enabled      = false;     // 1단계 관찰 모드: 기본 off
  double  max_track_mps      = 2.0;       // clamp_enabled일 때 궤도 선속도 상한
  int32_t max_abs_cmd        = 10000000;  // int 오버플로 방지용 최종 가드(사실상 무제한)
};

struct TrackCmd { int32_t left; int32_t right; };

inline TrackCmd cmdvelToTrackCmd(double v_mps, double w_radps, const DriveParams &p) {
  if (p.invert_angular) w_radps = -w_radps;
  // 스키드 스티어 차동: REP-103 (w>0 = 좌회전 = 좌측 감속)
  double v_l = v_mps - w_radps * (p.track_gauge_m * 0.5);
  double v_r = v_mps + w_radps * (p.track_gauge_m * 0.5);
  if (p.clamp_enabled) {
    double m = std::max(std::fabs(v_l), std::fabs(v_r));
    if (m > p.max_track_mps && m > 0.0) {
      double s = p.max_track_mps / m;  // 좌우 비례 축소로 곡률 보존
      v_l *= s;
      v_r *= s;
    }
  }
  double c_l = (v_l / p.sprocket_radius_m) * p.k_cmd_per_radps;
  double c_r = (v_r / p.sprocket_radius_m) * p.k_cmd_per_radps;
  if (p.invert_right) c_r = -c_r;
  const double lim = static_cast<double>(p.max_abs_cmd);
  return { static_cast<int32_t>(std::llround(std::clamp(c_l, -lim, lim))),
           static_cast<int32_t>(std::llround(std::clamp(c_r, -lim, lim))) };
}

#endif // CMDVEL_CONVERT_H
