/**
 ******************************************************************************
 * @file    control.cpp/h
 * @brief   Robot control design. 机器人控制设计（模式/键位）
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/control.h"

#include "battery_monitor.h"
#include "iwdg.h"
#include <random>
#include "app/chassis.h"
#include "app/imu_monitor.h"
#include "app/motor_monitor.h"
#include "base/bsp/bsp_buzzer.h"
#include "base/bsp/bsp_led.h"
#include "base/common/math.h"
#include "base/remote/remote.h"
#include "err/error_monitor.h"

void iwdgHandler(bool iwdg_refresh_flag);
void robotPowerStateFSM(bool stop_flag);
void robotReset(void);
bool robotStartup(void);
void robotControl(void);
void boardLedHandle(void);
void errorNotify(void);

extern RC rc;

WBRChassis chassis(&WML, &WMR, &JML1, &JML2, &JMR1, &JMR2, &board_imu);
BoardLed led;
BoardBuzzer buzzer;

// 上电状态
enum RobotPowerState_e {
  STOP = 0,
  STARTUP = 1,
  WORKING = 2,
} robot_state;

// 初始化标志
bool robot_init_flag = false;
uint32_t boot_tick = 0;
// 上电自动标定标志
bool auto_offset_done = false;

// 遥控器状态记录
RC::RCSwitch last_rc_switch;
RC::RCChannel last_rc_channel;
RCKey last_key;

// 遥控器控制参数
namespace rcctrl {
const float chassis_speed_rate = 6e-3f;
const float chassis_rotate_rate = 8e-5f;
const float leg_length_rate = 5e-7f;
const float chassis_gyro_speed = -3.0f * PI;
const float chassis_spin_rate = 4.5e-3f; // TES自转速度
const float gimbal_rate = 6e-4f;
const float chassis_yaw_speed_rate = 1e-5f; // origin: 5e-5f;
} // namespace rcctrl

// 控制初始化
void controlInit(void) {
  led.init();
  chassis.init();
  buzzer.init();
  robot_state = STOP;
  boot_tick = HAL_GetTick();
}

void boardBuzzerHandle();
// 控制主循环
void controlLoop(void) {
  //遥控器断联触发看门狗
  iwdgHandler(rc.connect_.check());
  robotPowerStateFSM(!rc.connect_.check() || rc.switch_.r == RC::DOWN ||
                     battery.isLow());
  if (robot_state == STOP) {
    allMotorsStopShutoff();
    robotReset();
  } else if (robot_state == STARTUP) {
    allMotorsOn(); // 电机上电
    robot_init_flag = robotStartup(); // 开机状态判断
  } else if (robot_state == WORKING) {
    allMotorsOn(); // 电机上电
    robotControl(); // 机器人控制
  }
  //设定目标值
  chassis.handle();
  // 上电 1000 ms 后自动标定一次
  if (!auto_offset_done && HAL_GetTick() - boot_tick >= 1000 &&
      JML1.connect_.check() && JML2.connect_.check() &&
      JMR1.connect_.check() && JMR2.connect_.check()) {
    chassis.offset();
    auto_offset_done = true;
  }
  boardLedHandle();
  boardBuzzerHandle();
  // 错误提示优先于电量/启动音乐
  errorNotify();
  chassis.clearError();

  // 记录遥控器状态
  last_rc_switch = rc.switch_;
  last_rc_channel = rc.channel_;
  last_key = rc.key_;
}

// IWDG处理，true持续刷新，false进入STOP状态并停止刷新
void iwdgHandler(bool iwdg_refresh_flag) {
  if (!iwdg_refresh_flag) {
    robot_state = STOP;
  } else {
    HAL_IWDG_Refresh(&hiwdg);
  }
}

// STOP(断电，安全模式)/开机/正常运行 状态机
void robotPowerStateFSM(bool stop_flag) {
  if (robot_state == STOP) {
    if (!stop_flag) {
      robot_state = STARTUP;
    }
  } else if (robot_state == STARTUP) {
    if (stop_flag) {
      robot_state = STOP;
    } else if (robot_init_flag) {
      // 初始化/复位完成
      robot_state = WORKING;
    }
  } else if (robot_state == WORKING) {
    if (stop_flag) {
      robot_state = STOP;
    }
  }
}

// 重置各功能状态
void robotReset(void) {
  robot_init_flag = false;
  chassis.mode_ = WBRChassis::STOP;
}

// 开机上电启动处理
bool robotStartup(void) {
  // 初始化底盘
  chassis.mode_ = WBRChassis::DIRECT;
  return true;
}

static int16_t rcDeadzone(int16_t v, int16_t band) {
  return (v > -band && v < band) ? 0 : v;
}

// 机器人控制
void robotControl(void) {
  //初始化随机数引擎
  // 有bug， 引入随机数这个并联腿就不动了
  // std::mt19937 gen(111);
  // std::uniform_real_distribution<> speed(0.0, 1.0);
  // std::uniform_real_distribution<> time(0.0, 1.0);
  // TODO 档位控制
  // 右下失能
  if (rc.switch_.r == RC::DOWN) {
    chassis.mode_ = WBRChassis::STOP;
    allMotorsStopShutoff();
  }
  // 遥控器挡位左上右上
  // charge！！！
  else if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
    chassis.mode_ = WBRChassis::DIRECT;
    chassis.targetS_D1() =
         - rcDeadzone(rc.channel_.r_col, 100) * rcctrl::chassis_speed_rate;
    chassis.targetPhi() -=
        rcDeadzone(rc.channel_.l_row, 100) * rcctrl::chassis_yaw_speed_rate;
    chassis.targetL() -= rc.channel_.dial_wheel * rcctrl::leg_length_rate;
  }
  // 遥控器挡位左中右上
  // jump
  else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
    chassis.mode_ = WBRChassis::JUMP;
    static float jump_sd_D1 = 0.f;
    if (chassis.jump_controller_.stage_ == WBRChassis::JumpController_t::JumpStage_e::FINISH) {
      chassis.targetS_D1() =
          - rcDeadzone(rc.channel_.r_col, 100) * rcctrl::chassis_speed_rate;
    } else {
      chassis.targetS_D1() = jump_sd_D1; // 行动跳的时候保持速度，这样jump就不需要ref的sdD1了
    }
    chassis.targetPhi() -=
        rcDeadzone(rc.channel_.r_row, 100) * rcctrl::chassis_yaw_speed_rate;
    chassis.targetL() -= rc.channel_.dial_wheel * rcctrl::leg_length_rate;

    if (rcDeadzone(rc.channel_.l_col, 300) > 0 && HAL_GetTick() - chassis.jump_controller_.tick >= 2000) {
      chassis.jump_controller_.repeat_ok = WBRChassis::JumpController_t::JumpRepeat_e::REPEAT;
    }
    if (chassis.jump_controller_.repeat_ok == WBRChassis::JumpController_t::JumpRepeat_e::REPEAT &&
        chassis.jump_controller_.stage_ == WBRChassis::JumpController_t::JumpStage_e::FINISH) {
      // 消耗repeat否则一直在跳
      chassis.jump_controller_.repeat_ok = WBRChassis::JumpController_t::JumpRepeat_e::NO_REPEAT;
      jump_sd_D1 = chassis.fdb_.s_D1;
      chassis.jump_controller_.stage_ = WBRChassis::JumpController_t::JumpStage_e::READY;
      chassis.jump_controller_.tick = HAL_GetTick();
    }
  }
  // 遥控器挡位左下右上
  // crawl
  else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
    chassis.mode_ = WBRChassis::CRAWL;
    chassis.targetL() = chassis.param_.l_min;
    chassis.targetS_D1() =
       - rcDeadzone(rc.channel_.r_col, 100) * rcctrl::chassis_speed_rate;
    chassis.targetPhi() -= rcDeadzone(rc.channel_.l_row, 100) * rcctrl::chassis_yaw_speed_rate;
  }
  // 遥控器挡位左上右中
  // tes
  else if (rc.switch_.l == RC::UP && rc.switch_.r == RC::MID ) {
    chassis.mode_ = WBRChassis::TES;
    //chassis.targetTesWz() += rcDeadzone(rc.channel_.l_row, 100) * rcctrl::chassis_spin_rate;
    chassis.targetL() -= rc.channel_.dial_wheel * rcctrl::leg_length_rate;
    chassis.targetS_D1() = rcDeadzone(rc.channel_.r_col, 100) * rcctrl::chassis_speed_rate;
    if (rc.channel_.l_col > rc.threshold && last_rc_channel.l_col <= rc.threshold) {
      chassis.targetTesWz() += 3.f;
    }
    else if (rc.channel_.l_col < - rc.threshold && last_rc_channel.l_col >= - rc.threshold) {
      chassis.targetTesWz() -= 3.f;
    }
    // 感觉现在看看就知道转速了，这个太吵了
    // switch (static_cast<int>(chassis.targetTesWz())) {
    //   case 0: buzzer.SetBuzzer(1, H1); break;
    //   case 3: buzzer.SetBuzzer(2, H2); break;
    //   case 6: buzzer.SetBuzzer(3, H3); break;
    //   case 9: buzzer.SetBuzzer(4,H4); break;
    //   default: buzzer.SetBuzzer(0, H5); break;
    // }
  }
  // random speed tes
  else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::MID) {
    chassis.mode_ = WBRChassis::TES;
    static uint32_t now = HAL_GetTick();
    chassis.targetL() -= rc.channel_.dial_wheel * rcctrl::leg_length_rate;
    chassis.targetS_D1() = rcDeadzone(rc.channel_.r_col, 100) * rcctrl::chassis_speed_rate;
    if (HAL_GetTick() - now >= 500) {
      float speed = (HAL_GetTick() / 100) % 114514;
      // 正弦谐波，最大值约等于1.039 映射到9.f
      chassis.targetTesWz() = fabs(static_cast<float>(sinf(speed) + 0.2 * sinf(2 * speed)) / 1.039 * 9.f);
      now = HAL_GetTick();
    }
  }
  // different leg tes
  else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
    chassis.mode_ = WBRChassis::TES_LEAN;
    // 做不出，没思路
    // chassis.targetPsi() = 10;
    chassis.targetL() -= rc.channel_.dial_wheel * rcctrl::leg_length_rate;
    chassis.targetTesLeanWz() += rcDeadzone(rc.channel_.l_row, 100) * rcctrl::chassis_spin_rate;
  }

  last_rc_channel = rc.channel_;
  last_rc_switch = rc.switch_;
}

// 板载LED指示灯效果
void boardLedHandle(void) {
#ifdef DBC
  if (robot_state == STOP) {
    led.setColor(255, 0, 0); // red
    led.setModeOn();
  } else if (robot_state == STARTUP) {
    led.setColor(150, 150, 0); // yellow
    led.setModeBreath();
  } else if (robot_state == WORKING) {
    led.setColor(0, 0, 255); // blue
    if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
      // 遥控器挡位左上右上
      led.setColor(255, 0, 0);
      led.setModeBlink(1);
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
      // 遥控器挡位左中右上
      led.setColor(0, 255, 0);
      led.setModeBlink(2);
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
      // 遥控器挡位左下右上
      led.setColor(0, 0, 255);
      led.setModeBlink(3);
    } else if (rc.switch_.l == RC::UP && rc.switch_.r == RC::MID) {
      // 遥控器挡位左上右中
      led.setColor(255, 255, 0);
      led.setModeBlink(4);
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::MID) {
      // 遥控器挡位左中右中
      led.setColor(255, 255, 255);
      led.setModeBlink(5);
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
      // 遥控器挡位左下右中
      led.setColor(0, 255, 255);
      led.setModeBlink(6);
    }
  }
  led.handle();
#elif defined DBA
  if (robot_state == STOP) {
    led.setLED(true, false, 0); // red
  } else if (robot_state == STARTUP) {
    led.setLED(true, true, 0); // red+green
  } else if (robot_state == WORKING) {
    if (rc.switch_.l == RC::UP && rc.switch_.r == RC::UP) {
      // 遥控器挡位左上右上
      led.setLED(false, true, 1); // green
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::UP) {
      // 遥控器挡位左中右上
      led.setLED(false, true, 2); // green
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::UP) {
      // 遥控器挡位左下右上
      led.setLED(false, true, 3); // green
    } else if (rc.switch_.l == RC::UP && rc.switch_.r == RC::MID) {
      // 遥控器挡位左上右中
      led.setLED(false, true, 4); // green
    } else if (rc.switch_.l == RC::MID && rc.switch_.r == RC::MID) {
      // 遥控器挡位左中右中
      led.setLED(false, true, 5); // green
    } else if (rc.switch_.l == RC::DOWN && rc.switch_.r == RC::MID) {
      // 遥控器挡位左下右中
      led.setLED(false, true, 6); // green
    }
  }
#endif
}

void playStartUpMusic() {
  // 太吵了
  // uint16_t beat_time = 500;
  // uint32_t t = HAL_GetTick() - boot_tick;
  // if (t < 1 * beat_time) {
  //   buzzer.SetMusicNote(M1);
  // } else if (t < 2 * beat_time) {
  //   buzzer.SetMusicNote(M2);
  // } else if (t < 3 * beat_time) {
  //   buzzer.SetMusicNote(M3);
  // } else if (t < 4 * beat_time) {
  //   buzzer.SetMusicNote(M1);
  // } else if (t < 5 * beat_time) {
  //   buzzer.SetMusicNote(M2);
  // } else if (t < 5.8 * beat_time) {
  //   buzzer.SetMusicNote(M5);
  // } else if (t < 6.0 * beat_time) {
  //   buzzer.Mute();
  // } else if (t < 7 * beat_time) {
  //   buzzer.SetMusicNote(M5);
  // } else if (t < 8 * beat_time) {
  //   buzzer.Mute();
  // } else if (t < 9 * beat_time) {
  //   buzzer.SetMusicNote(M3);
  // } else if (t < 9.5 * beat_time) {
  //   buzzer.SetMusicNote(M6);
  // } else if (t < 9.75 * beat_time) {
  //   buzzer.Mute();
  // } else if (t < 9.9 * beat_time) {
  //   buzzer.SetMusicNote(M6);
  // } else if (t < 10 * beat_time) {
  //   buzzer.Mute();
  // } else if (t < 10.9 * beat_time) {
  //   buzzer.SetMusicNote(M6);
  // } else if (t < 11 * beat_time) {
  //   buzzer.Mute();
  // } else if (t < 12 * beat_time) {
  //   buzzer.SetMusicNote(M6);
  // } else if (t < 12.9 * beat_time) {
  //   buzzer.SetMusicNote(M5);
  // } else if (t < 13 * beat_time) {
  //   buzzer.Mute();
  // } else if (t < 14 * beat_time) {
  //   buzzer.SetMusicNote(M5);
  // } else if (t < 15 * beat_time) {
  //   buzzer.SetMusicNote(M3);
  // } else {
  //   buzzer.Mute();
  // }
}

void boardBuzzerHandle() {
  if (HAL_GetTick() - boot_tick < 9000) {
    playStartUpMusic();
    buzzer.Handle();
    return;
  }
  if (battery.isLow()) {
    buzzer.SetBuzzer(8, H1);
  } else {
    buzzer.SetBuzzer(0, 0);
  }
  buzzer.Handle();
}

void errorNotify() {
  // 启动音乐期间不要覆盖
  if (HAL_GetTick() - boot_tick < 9000) return;
  const Error::Error_e error = chassis.getError();
  if (error == Error::NO_ERROR) return;
  switch (error) {
    case Error::RUNTIME_ERROR: buzzer.SetBuzzer(3, H7); break;
    case Error::COMMAND_ERROR: buzzer.SetBuzzer(3, HH4); break;
    default: break;
  }
}