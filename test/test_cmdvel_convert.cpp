#include <gtest/gtest.h>
#include "CMDVEL_CONVERT.h"

static DriveParams testParams() {
  DriveParams p;  // 기본값 사용: gauge 0.3672, r 0.105, K 1000
  return p;
}

TEST(CmdvelConvert, StraightForward) {
  // v=0.105 m/s -> 스프로킷 1.0 rad/s -> cmd 1000. 우측은 부호 반전.
  auto c = cmdvelToTrackCmd(0.105, 0.0, testParams());
  EXPECT_EQ(c.left, 1000);
  EXPECT_EQ(c.right, -1000);
}

TEST(CmdvelConvert, PureRotationCCW) {
  // w=+1 rad/s(좌회전): v_l=-0.1836, v_r=+0.1836 -> ±1748.57 -> llround ±1749
  auto c = cmdvelToTrackCmd(0.0, 1.0, testParams());
  EXPECT_EQ(c.left, -1749);
  EXPECT_EQ(c.right, -1749);  // +1749가 invert_right로 -1749
}

TEST(CmdvelConvert, ZeroInZeroOut) {
  auto c = cmdvelToTrackCmd(0.0, 0.0, testParams());
  EXPECT_EQ(c.left, 0);
  EXPECT_EQ(c.right, 0);
}

TEST(CmdvelConvert, ClampDisabledByDefault) {
  // 관찰 모드: 상한 없음 - 큰 값 그대로 통과 (v=2.1 -> 20000)
  auto c = cmdvelToTrackCmd(2.1, 0.0, testParams());
  EXPECT_EQ(c.left, 20000);
}

TEST(CmdvelConvert, ClampProportional) {
  DriveParams p = testParams();
  p.clamp_enabled = true;
  p.max_track_mps = 0.2;
  // v=0.2,w=1.0: v_l=0.0164, v_r=0.3836 -> scale=0.2/0.3836
  // v_r->0.2 -> 1904.76 -> 1905(반전 -1905), v_l->0.008551 -> 81.43 -> 81
  auto c = cmdvelToTrackCmd(0.2, 1.0, p);
  EXPECT_EQ(c.left, 81);
  EXPECT_EQ(c.right, -1905);
}

TEST(CmdvelConvert, InvertAngular) {
  DriveParams p = testParams();
  p.invert_angular = true;
  auto c = cmdvelToTrackCmd(0.0, 1.0, p);
  EXPECT_EQ(c.left, 1749);   // 부호 뒤집힘
}
