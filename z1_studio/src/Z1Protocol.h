// UDP messages between an SDK client and z1_ctrl / sim_ctrl. Same bytes as
// z1_sdk/include/unitree_arm_sdk/message/arm_common.h, so the app speaks to the controller
// without linking Unitree's Linux-only libZ1_SDK.
//
// What libZ1_SDK puts in them (read from CtrlComponents::sendRecv in libZ1_SDK_x86_64.so):
//   head = {0xFE, 0xFF}; client port 8072 -> controller 8071.
//   JOINTCTRL + track: jointCmd[i].Pos = q[i], .W = dq[i] for i = 0..5 and the gripper (6).
//   LOWCMD:            jointCmd[i] = {T = tau, W = dq, Pos = q, K_P = kp, K_W = kd}, gripper Pos <= 0.
#pragma once

#include <cstdint>

namespace z1::proto {

enum class ArmFSMState : int32_t {
  INVALID, PASSIVE, JOINTCTRL, CARTESIAN, MOVEJ, MOVEL, MOVEC, TRAJECTORY, TOSTATE,
  SAVESTATE, TEACH, TEACHREPEAT, CALIBRATION, SETTRAJ, BACKTOSTART, NEXT, LOWCMD
};

enum class TrajType : int32_t { MoveJ, MoveL, MoveC, Stop };

#pragma pack(push, 1)
struct JointCmd { float T, W, Pos, K_P, K_W; };

struct MotorState { int8_t temperature; uint8_t error; uint8_t isConnected; };

struct JointState { float T, W, Acc, Pos; MotorState state[2]; };

struct Posture { double rx, ry, rz, x, y, z; };

struct TrajCmd {
  TrajType trajType;
  Posture posture[2];
  double gripperPos, maxSpeed, stopTime;
  int32_t trajOrder;
};

union ValueUnion {
  char name[10];
  JointCmd jointCmd[7];
  TrajCmd trajCmd;
};

struct SendCmd {
  uint8_t head[2];
  ArmFSMState state;
  uint8_t track;          // bool in the SDK
  ValueUnion valueUnion;
};

struct RecvState {
  uint8_t head[2];
  ArmFSMState state;
  JointState jointState[7];
  Posture cartesianState;
};
#pragma pack(pop)

static_assert(sizeof(JointCmd) == 20, "JointCmd layout");
static_assert(sizeof(JointState) == 22, "JointState layout");
static_assert(sizeof(SendCmd) == 147, "SendCmd must match the SDK (0x93 bytes)");
static_assert(sizeof(RecvState) == 208, "RecvState must match the SDK (0xd0 bytes)");

constexpr uint16_t CTRL_PORT = 8071;
constexpr uint16_t CLIENT_PORT = 8072;

inline const char *stateName(ArmFSMState s) {
  static const char *const n[] = {"INVALID", "PASSIVE", "JOINTCTRL", "CARTESIAN", "MOVEJ",
                                  "MOVEL", "MOVEC", "TRAJECTORY", "TOSTATE", "SAVESTATE",
                                  "TEACH", "TEACHREPEAT", "CALIBRATION", "SETTRAJ",
                                  "BACKTOSTART", "NEXT", "LOWCMD"};
  const int i = int(s);
  return (i >= 0 && i <= 16) ? n[i] : "?";
}

}  // namespace z1::proto
