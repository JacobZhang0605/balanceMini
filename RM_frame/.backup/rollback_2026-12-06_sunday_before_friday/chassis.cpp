/**
 ******************************************************************************
 * @file    chassis.cpp/h
 * @brief   WBR chassis control. 双足轮腿底盘控制
 * @author  Spoon Guan
 ******************************************************************************
 * Copyright (c) 2023 Team JiaoLong-SJTU
 * All rights reserved.
 ******************************************************************************
 */

#include "app/chassis.h"
#include "base/common/math.h"
#include "err/error_monitor.h"

#include <cmath>

WBRChassis::WBRChassis(Motor *wml, Motor *wmr, Motor *jml1, Motor *jml2,
                       Motor *jmr1, Motor *jmr2, IMU *chassis_imu)
    : wml_(wml),
      wmr_(wmr),
      jml1_(jml1),
      jml2_(jml2),
      jmr1_(jmr1),
      jmr2_(jmr2),
      imu_(chassis_imu) {
    jump_controller_.stage_ = JumpController_t::JumpStage_e::FINISH;
    error_ = Error::NO_ERROR;
}

// 底盘初始化
void WBRChassis::init(void) {
    mode_ = WBRChassis::STOP;
    error_ = Error::NO_ERROR;
    wml_->setFdbSrc(&wml_->kf_data_.x[0], &wml_->kf_data_.x[1]);
    wmr_->setFdbSrc(&wmr_->kf_data_.x[0], &wmr_->kf_data_.x[1]);
    jml1_->setFdbSrc(&jml1_->kf_data_.x[0], &jml1_->kf_data_.x[1]);
    jml2_->setFdbSrc(&jml2_->kf_data_.x[0], &jml2_->kf_data_.x[1]);
    jmr1_->setFdbSrc(&jmr1_->kf_data_.x[0], &jmr1_->kf_data_.x[1]);
    jmr2_->setFdbSrc(&jmr2_->kf_data_.x[0], &jmr2_->kf_data_.x[1]);
    TOF_IIC_Update_All_Data(&tof_.tof_data);
}

// 底盘控制总函数
void WBRChassis::handle(void) {
    // 读取传感器数据(编码器，imu)
    sensor();
    // 观测器(传感器数据->状态)(角度，jacobi矩阵解算)
    observer();
    // 陀螺模式：生成自转目标角速度，退出时清掉
    if (mode_ == WBRChassis::TES || mode_ == WBRChassis::TES_LEAN) {
        TESController();
        TESLeanController();
    } else {
        ref_.wz = 0.0f;
    }
    // 处理目标状态(设定目标X_d)
    handleRef();
    // 退出跳跃状态机重置
    if (mode_ != WBRChassis::JUMP) {
        jump_controller_.stage_ = JumpController_t::JumpStage_e::FINISH;
    }
    // 控制器
    if (mode_ == WBRChassis::STOP || HAL_GetTick() < 4e3 ||
        !wml_->connect_.check() || !wmr_->connect_.check() ||
        !jml1_->connect_.check() || !jml2_->connect_.check() ||
        !jmr1_->connect_.check() || !jmr2_->connect_.check()) {
        // 轮电机降速后断电，关节电机断电
        stopController();
    }
    // WBR控制(DIRECT/TES/JUMP)
    else if (mode_ == WBRChassis::DIRECT ||
             mode_ == WBRChassis::TES ||
             mode_ == WBRChassis::TES_LEAN ||
             mode_ == WBRChassis::CRAWL ||
             mode_ == WBRChassis::JUMP) {
        WBRController(); // 控制器
        predictor(); // 状态预测器
    }
    // 未知bug处理
    else {
        error_ = Error::RUNTIME_ERROR;
        stopController();
    }
}

// 跳跃指令
void WBRChassis::setJump(WBRChassis::JumpCmd_e cmd) {
    // if (cmd == WBRChassis::JumpCmd_e::START) {
    //   // 前一次跳跃完成后可执行下一次跳跃指令
    //   if (jump_controller_.stage == JumpController_t::JumpStage_e::FINISH) {
    //     jump_controller_.stage = JumpController_t::JumpStage_e::START;
    //     jump_controller_.tick = HAL_GetTick();
    //   }
    // } else if (cmd == WBRChassis::JumpCmd::ABORT) {
    //   // 中止跳跃动作，进入常规控制状态
    //   jump_controller_.stage = JumpController_t::JumpStage_e::FINISH;
    // }
}

// WBR控制器
void WBRChassis::WBRController(void) {
    // 运动控制器
    locomotionController();
    // 腿部控制器
    legController();
    if (mode_ == WBRChassis::JUMP) {
        jumpController();
    }

    // 腿部关节力矩控制(映射+关节限位)
    jointController();

    // 抬腿
    uplift();

    // 设置执行电机力矩
    wml_->method_ = Motor::TORQUE;
    wmr_->method_ = Motor::TORQUE;
    wml_->targetTorque() = u_.T_lwl;
    wmr_->targetTorque() = u_.T_lwr;
    jml1_->targetTorque() = u_.T_jl1;
    jml2_->targetTorque() = u_.T_jl2;
    jmr1_->targetTorque() = u_.T_jr1;
    jmr2_->targetTorque() = u_.T_jr2;
}

// 运动控制器
void WBRChassis::locomotionController(void) {
    // 状态反馈矩阵K(ll,lr)
    const float ll2 = fdb_.ll * fdb_.ll;
    const float lr2 = fdb_.lr * fdb_.lr;
    const float lllr = fdb_.ll * fdb_.lr;
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 10; j++) {
            float k = locomotion_controller_.KK1[i][j] +
                      locomotion_controller_.KK2[i][j] * fdb_.ll +
                      locomotion_controller_.KK3[i][j] * ll2 +
                      locomotion_controller_.KK4[i][j] * fdb_.lr +
                      locomotion_controller_.KK5[i][j] * lr2 +
                      locomotion_controller_.KK6[i][j] * lllr;
            if (i < 2 && j == 2) {
                k *= locomotion_controller_.wz_gain;
            }
            locomotion_controller_.K[i][j] = k;
        }
    }

    // u = K(xd-x)
    for (int i = 0; i < 4; i++) {
        float ui = 0;
        for (int j = 0; j < 10; j++) {
            ui += locomotion_controller_.K[i][j] * (ref_.xd[j] - fdb_.x[j]);
        }
        locomotion_controller_.u[i] = ui;
    }

    // 模型自适应力矩补偿
    if (jump_controller_.stage_ == JumpController_t::JumpStage_e::FINISH) {
        // 正常行驶
        locomotion_controller_.model_adapt.T_lwl =
                locomotion_controller_.model_adapt.k *
                (predictor_.theta_wl_D1_hat - sensor_.theta_wl_D1);
        locomotion_controller_.model_adapt.T_lwr =
                locomotion_controller_.model_adapt.k *
                (predictor_.theta_wr_D1_hat - sensor_.theta_wr_D1);
    } else {
        locomotion_controller_.model_adapt.T_lwl = 0.0f;
        locomotion_controller_.model_adapt.T_lwr = 0.0f;
    }

    // 腿部力矩：运动控制器 + 自适应
    u_.T_lwl = locomotion_controller_.u[0] +
               locomotion_controller_.model_adapt.T_lwl;
    u_.T_lwr = locomotion_controller_.u[1] +
               locomotion_controller_.model_adapt.T_lwr;
    u_.T_bll = locomotion_controller_.u[2];
    u_.T_blr = locomotion_controller_.u[3];
}

// 腿部控制器
void WBRChassis::legController(void) {
    // TODO 腿部控制器设计

    // pid 双环输出支持力
    ref_.psid_D1 = leg_controller_.psi_ppid.calc(ref_.psid, fdb_.psi);
    leg_controller_.F_psi = leg_controller_.psi_spid.calc(ref_.psid_D1, fdb_.psi_D1);

    // 平均腿长pid
    leg_controller_.F_l = leg_controller_.l_pid.calc(ref_.ld, fdb_.l);

    leg_controller_.F_g = (param_.m_b * 0.5f + 0.22 * param_.m_l) * 9.8f;
    leg_controller_.F_i = (param_.m_b * 0.5f + 0.22 * param_.m_l) * fdb_.l / param_.R_l * fdb_.s_D1 * fdb_.phi_D1;

    // 左右腿支持力
    u_.F_bll = leg_controller_.F_psi + leg_controller_.F_l +
               leg_controller_.F_g - leg_controller_.F_i;
    u_.F_blr = -leg_controller_.F_psi + leg_controller_.F_l +
               leg_controller_.F_g + leg_controller_.F_i;
}

// 关节控制器
void WBRChassis::jointController(void) {
    // 腿部关节力矩映射
    u_.T_jl1 =
            observer_.Jl.JT[0][0] * u_.F_bll + observer_.Jl.JT[0][1] * u_.T_bll;
    u_.T_jl2 =
            observer_.Jl.JT[1][0] * u_.F_bll + observer_.Jl.JT[1][1] * u_.T_bll;
    u_.T_jr1 =
            observer_.Jr.JT[0][0] * u_.F_blr + observer_.Jr.JT[0][1] * u_.T_blr;
    u_.T_jr2 =
            observer_.Jr.JT[1][0] * u_.F_blr + observer_.Jr.JT[1][1] * u_.T_blr;
}

// 获取传感器数据(单位: rad, rad/s)
void WBRChassis::sensor(void) {
    sensor_.theta_wl = math::deg2rad(wml_->realAngle());
    sensor_.theta_wl_D1 = math::dps2radps(wml_->realSpeed());
    sensor_.theta_wr = math::deg2rad(wmr_->realAngle());
    sensor_.theta_wr_D1 = math::dps2radps(wmr_->realSpeed());
    const float joint_angle_l1 =
            param_.joint_reference_angle_deg +
            (jml1_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[0]) /
            jml1_->ratio_;
    const float joint_angle_l2 =
            param_.joint_reference_angle_deg +
            (jml2_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[1]) /
            jml2_->ratio_;
    const float joint_angle_r1 =
            param_.joint_reference_angle_deg +
            (jmr1_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[2]) /
            jmr1_->ratio_;
    const float joint_angle_r2 =
            param_.joint_reference_angle_deg +
            (jmr2_->motor_data_.ecd_angle - param_.joint_encoder_offset_deg[3]) /
            jmr2_->ratio_;
    sensor_.theta_bjl1 = math::deg2rad(math::loopLimit(joint_angle_l1, 0.f, 360.f));
    sensor_.theta_bjl1_D1 = math::dps2radps(jml1_->realSpeed());
    sensor_.theta_bjl2 = math::deg2rad(math::loopLimit(joint_angle_l2, 0.f, 360.f));
    sensor_.theta_bjl2_D1 = math::dps2radps(jml2_->realSpeed());
    sensor_.theta_bjr1 = math::deg2rad(math::loopLimit(joint_angle_r1, 0.f, 360.f));
    sensor_.theta_bjr1_D1 = math::dps2radps(jmr1_->realSpeed());
    sensor_.theta_bjr2 = math::deg2rad(math::loopLimit(joint_angle_r2, 0.f, 360.f));
    sensor_.theta_bjr2_D1 = math::dps2radps(jmr2_->realSpeed());
    sensor_.theta_b = imu_->euler_rad_.pitch - param_.pitch_bias;
    sensor_.theta_b_D1 = imu_->gyro_sensor_[1];
    sensor_.phi += math::loopLimit(imu_->euler_rad_.yaw - sensor_.phi, -PI, PI);
    sensor_.phi_D1 = imu_->gyro_sensor_[2];
    sensor_.psi = imu_->euler_rad_.roll - param_.roll_bias;
    sensor_.psi_D1 = imu_->gyro_sensor_[0];
    if (mode_ == WBRChassis::STOP) {
        tof_.acquire_lap = 5;
    }
}

// 观测器
void WBRChassis::observer(void) {
    // 腿部状态
    LegState::q_t qll, qlr;
    qll.phi1 = sensor_.theta_bjl1;
    qll.phi2 = sensor_.theta_bjl2;
    qlr.phi1 = sensor_.theta_bjr1;
    qlr.phi2 = sensor_.theta_bjr2;
    observer_.ll =
            leg_model_.legFkine(qll, param_.l_1a, param_.l_1u, param_.l_2a,
                                param_.l_2u, leg_model_.k_xe, leg_model_.k_ye);
    observer_.lr =
            leg_model_.legFkine(qlr, param_.l_1a, param_.l_1u, param_.l_2a,
                                param_.l_2u, leg_model_.k_xe, leg_model_.k_ye);
    observer_.Jl = leg_model_.legJacob(observer_.ll, param_.l_1u, param_.l_2u);
    observer_.Jr = leg_model_.legJacob(observer_.lr, param_.l_1u, param_.l_2u);
    observer_.ll.p_D1.l_D1 = observer_.Jl.J[0][0] * sensor_.theta_bjl1_D1 +
                             observer_.Jl.J[0][1] * sensor_.theta_bjl2_D1;
    observer_.ll.p_D1.theta_D1 = observer_.Jl.J[1][0] * sensor_.theta_bjl1_D1 +
                                 observer_.Jl.J[1][1] * sensor_.theta_bjl2_D1;
    observer_.lr.p_D1.l_D1 = observer_.Jr.J[0][0] * sensor_.theta_bjr1_D1 +
                             observer_.Jr.J[0][1] * sensor_.theta_bjr2_D1;
    observer_.lr.p_D1.theta_D1 = observer_.Jr.J[1][0] * sensor_.theta_bjr1_D1 +
                                 observer_.Jr.J[1][1] * sensor_.theta_bjr2_D1;

    // 腿长二阶导 (m/s^2)，供拿起停轮的支持力估计使用；控制周期 1 kHz
    observer_.ll_D2 = observer_.ll_D2_filter.update(
        (observer_.ll.p_D1.l_D1 - observer_.last_ll_D1) / 1e-3f);
    observer_.lr_D2 = observer_.lr_D2_filter.update(
        (observer_.lr.p_D1.l_D1 - observer_.last_lr_D1) / 1e-3f);
    observer_.last_ll_D1 = observer_.ll.p_D1.l_D1;
    observer_.last_lr_D1 = observer_.lr.p_D1.l_D1;

    // 反馈状态
    fdb_.s = 0.5f * param_.R_w * (sensor_.theta_wl + sensor_.theta_wr);
    fdb_.s_D1 = 0.5f * param_.R_w * (sensor_.theta_wl_D1 + sensor_.theta_wr_D1);
    fdb_.phi = sensor_.phi;
    fdb_.phi_D1 = sensor_.phi_D1;
    fdb_.theta_ll = sensor_.theta_b + observer_.ll.p.theta;
    fdb_.theta_ll_D1 = sensor_.theta_b_D1 + observer_.ll.p_D1.theta_D1;
    fdb_.theta_lr = sensor_.theta_b + observer_.lr.p.theta;
    fdb_.theta_lr_D1 = sensor_.theta_b_D1 + observer_.lr.p_D1.theta_D1;
    fdb_.theta_b = sensor_.theta_b;
    fdb_.theta_b_D1 = sensor_.theta_b_D1;
    fdb_.psi = sensor_.psi;
    fdb_.psi_D1 = sensor_.psi_D1;
    fdb_.ll = observer_.ll.p.l;
    fdb_.lr = observer_.lr.p.l;
    fdb_.l = 0.5f * (fdb_.ll + fdb_.lr);
    fdb_.dl = fdb_.ll - fdb_.lr; // 腿差

    // 状态向量
    fdb_.x[0] = fdb_.s;
    fdb_.x[1] = fdb_.s_D1;
    fdb_.x[2] = fdb_.phi;
    fdb_.x[3] = fdb_.phi_D1;
    fdb_.x[4] = fdb_.theta_ll;
    fdb_.x[5] = fdb_.theta_ll_D1;
    fdb_.x[6] = fdb_.theta_lr;
    fdb_.x[7] = fdb_.theta_lr_D1;
    fdb_.x[8] = fdb_.theta_b;
    fdb_.x[9] = fdb_.theta_b_D1;
}

// 预测器
void WBRChassis::predictor(void) {
    // 上一周期预测误差
    for (int i = 0; i < 10; i++) {
        predictor_.error[i] = predictor_.xhat[i] - fdb_.x[i];
    }
    // 状态空间模型
    float ll = fdb_.ll;
    float lr = fdb_.lr;
    float ll2 = fdb_.ll * fdb_.ll;
    float lr2 = fdb_.lr * fdb_.lr;
    float lllr = fdb_.ll * fdb_.lr;
    for (int i = 0; i < 5; i++) {
        for (int j = 0; j < 3; j++) {
            model_.A[i * 2 + 1][j * 2 + 4] =
                    model_.KA1[i][j] + model_.KA2[i][j] * ll + model_.KA3[i][j] * ll2 +
                    model_.KA4[i][j] * lr + model_.KA5[i][j] * lr2 +
                    model_.KA6[i][j] * lllr;
        }
        for (int k = 0; k < 4; k++) {
            model_.B[i * 2 + 1][k] = model_.KB1[i][k] + model_.KB2[i][k] * ll +
                                     model_.KB3[i][k] * ll2 + model_.KB4[i][k] * lr +
                                     model_.KB5[i][k] * lr2 + model_.KB6[i][k] * lllr;
        }
    }
    // 状态预测
    // for (int i = 0; i < 10; i++) {
    //   float xhat_i = fdb_.x[i];
    //   for (int j = 0; j < 10; j++) {
    //     xhat_i += model_.A[i][j] * fdb_.x[j] * 1e-3f;
    //   }
    //   for (int k = 0; k < 4; k++) {
    //     xhat_i += model_.B[i][k] * locomotion_controller_.u[k] * 1e-3f;
    //   }
    //   predictor_.xhat[i] = xhat_i;
    // }
    for (int i = 1; i <= 3; i += 2) {
        // 仅预测轮速，降低计算消耗
        float xhat_i = fdb_.x[i];
        for (int j = 0; j < 10; j++) {
            xhat_i += model_.A[i][j] * fdb_.x[j] * 1e-3f;
        }
        for (int k = 0; k < 4; k++) {
            xhat_i += model_.B[i][k] * locomotion_controller_.u[k] * 1e-3f;
        }
        predictor_.xhat[i] = xhat_i;
    }
    // 轮速预测
    predictor_.s_D1_hat = predictor_.xhat[1];
    predictor_.phi_D1_hat = predictor_.xhat[3];
    predictor_.theta_wl_D1_hat =
            (predictor_.s_D1_hat - predictor_.phi_D1_hat * param_.R_l) / param_.R_w;
    predictor_.theta_wr_D1_hat =
            (predictor_.s_D1_hat + predictor_.phi_D1_hat * param_.R_l) / param_.R_w;
}

// 处理目标状态
void WBRChassis::handleRef(void) {
    ref_.psid = 0.0f;
    ref_.sd_D1 = math::limit(ref_.sd_D1, fdb_.s_D1 - 0.8f, fdb_.s_D1 + 0.8f);
    ref_.sd_D1 = math::limit(ref_.sd_D1, -ref_.sd_D1_max, ref_.sd_D1_max);
    ref_.sd += ref_.sd_D1 * 1e-3f;
    ref_.wz = math::limit(ref_.wz, -ref_.wz_max, ref_.wz_max);
    // 陀螺
    if (mode_ == WBRChassis::TES || mode_ == WBRChassis::TES_LEAN) {
        ref_.phid += ref_.wz * 1e-3f;
    }
    // ref_.phid = math::loopLimit(ref_.phid, fdb_.phi - PI, fdb_.phi + PI);
    ref_.phid_D1 = ref_.wz;

    // 腿长限幅
    ref_.l = math::limit(ref_.l, param_.l_min, param_.l_max);

    ref_.ld = ref_.l;

    // 目标状态向量更新
    ref_.xd[0] = ref_.sd;
    ref_.xd[1] = ref_.sd_D1;
    ref_.xd[2] = ref_.phid;
    ref_.xd[3] = ref_.phid_D1;
    for (int i = 4; i < 10; i++) {
        ref_.xd[i] = 0;
    }
}

void WBRChassis::crawlController(void) {
    // 这个函数没用，因为下面写的是不基于legcontroller的，也就是不会平衡
    // tof_.acquire_lap = 5;
    // ref_.l = param_.l_min;
    // ref_.ld = param_.l_min;
    //
    // float wheel_dps = math::radps2dps(ref_.sd_D1 / param_.R_w);
    //
    // float F_l = leg_controller_.l_pid.calc(param_.l_min, fdb_.l);
    // float F_hold;
    // if (fdb_.l > param_.l_min) {
    //     F_hold = F_l < 0.f ? F_l : 0.f;
    // } else {
    //     F_hold = (param_.m_b * 0.5f + 0.22f * param_.m_l) * 9.8f + F_l;
    // }
    // u_.F_bll = F_hold;
    // u_.F_blr = F_hold;
    // u_.T_bll = 0;
    // u_.T_blr = 0;
    // jointController();
    //
    // wml_->method_ = Motor::SPEED;
    // wmr_->method_ = Motor::SPEED;
    // jml1_->method_ = Motor::TORQUE;
    // jml2_->method_ = Motor::TORQUE;
    // jmr1_->method_ = Motor::TORQUE;
    // jmr2_->method_ = Motor::TORQUE;
    // wml_->targetSpeed() = wheel_dps;
    // wmr_->targetSpeed() = wheel_dps;
    // jml1_->targetTorque() = u_.T_jl1;
    // jml2_->targetTorque() = u_.T_jl2;
    // jmr1_->targetTorque() = u_.T_jr1;
    // jmr2_->targetTorque() = u_.T_jr2;
    //
    // ref_.sd = fdb_.s;
    // ref_.phid = fdb_.phi;
    // ref_.phid_D1 = 0;
    // ref_.l = param_.l_min;
}

// 停止状态控制
void WBRChassis::stopController(void) {
    // 重置传感器状态
    tof_.acquire_lap = 5;

    wml_->method_ = Motor::SPEED;
    wmr_->method_ = Motor::SPEED;
    jml1_->method_ = Motor::TORQUE;
    jml2_->method_ = Motor::TORQUE;
    jmr1_->method_ = Motor::TORQUE;
    jmr2_->method_ = Motor::TORQUE;

    wml_->targetTorque() = 0;
    wmr_->targetTorque() = 0;
    jml1_->targetTorque() = 0;
    jml2_->targetTorque() = 0;
    jmr1_->targetTorque() = 0;
    jmr2_->targetTorque() = 0;

    // 重置目标状态
    ref_.sd = fdb_.s;
    ref_.sd_D1 = 0;
    ref_.phid = fdb_.phi;
    ref_.phid_D1 = 0;
    ref_.l = 0.12f;
}

// 跳跃控制
void WBRChassis::jumpController(void) {
    const uint32_t now = HAL_GetTick();
    const float az = imu_->azWorld();

    if (jump_controller_.stage_ == JumpController_t::JumpStage_e::FINISH) {
        return;
    }

    const float l_D1 = 0.5f * (observer_.ll.p_D1.l_D1 + observer_.lr.p_D1.l_D1);
    static uint32_t cnt = 0;

    if (jump_controller_.stage_ == JumpController_t::JumpStage_e::READY) {
        ref_.wz = 0.0f;
        ref_.l = 0.1f;
        ref_.ld = ref_.l;
        if (now - jump_controller_.tick >= 300) {
            jump_controller_.stage_ = JumpController_t::JumpStage_e::START;
            jump_controller_.tick = now;
        }
    } else if (jump_controller_.stage_ == JumpController_t::JumpStage_e::START) {
        if (now - jump_controller_.tick >= 1000 || fabsf(ref_.ld - fdb_.l) <= 0.07f) {
            jump_controller_.stage_ = JumpController_t::JumpStage_e::SQUAT;
            jump_controller_.tick = now;
        }
    } else if (jump_controller_.stage_ == JumpController_t::JumpStage_e::SQUAT) {
        ref_.l = jump_controller_.jump_param_.l_squat;
        ref_.ld = ref_.l;
        if (now - jump_controller_.tick >= jump_controller_.jump_param_.t_squat * 1000) {
            jump_controller_.stage_ = JumpController_t::JumpStage_e::JUMP;
            jump_controller_.tick = now;
            cnt = 0;
        }
    } else if (jump_controller_.stage_ == JumpController_t::JumpStage_e::JUMP) {
        ref_.l = jump_controller_.jump_param_.l_jump;
        ref_.ld = ref_.l;
        u_.F_bll = leg_controller_.F_psi + leg_controller_.F_l + leg_controller_.F_g - leg_controller_.F_i +
                   jump_controller_.jump_param_.ext_F;
        u_.F_blr = -leg_controller_.F_psi + leg_controller_.F_l + leg_controller_.F_g + leg_controller_.F_i +
                   jump_controller_.jump_param_.ext_F;
        const float x_body[10] = {
            0.0f, fdb_.s_D1, fdb_.phi, fdb_.phi_D1,
            fdb_.theta_b, fdb_.theta_b_D1, fdb_.theta_b, fdb_.theta_b_D1,
            fdb_.theta_b, fdb_.theta_b_D1
        };
        const float xd_body[10] = {
            0.0f, fdb_.s_D1, fdb_.phi, fdb_.phi_D1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
        };
        for (int i = 2; i < 4; i++) {
            float ui = 0.f;
            for (int j = 0; j < 10; j++) {
                ui += locomotion_controller_.K[i][j] * (xd_body[j] - x_body[j]);
            }
            if (i == 2) {
                u_.T_bll = ui;
            } else {
                u_.T_blr = ui;
            }
        }
        cnt = (az < -3.f) ? cnt + 1 : 0; // 离地状态机转移
        if ((now - jump_controller_.tick >= 20 && cnt >= 3) || fdb_.l >= jump_controller_.jump_param_.l_jump || now -
            jump_controller_.tick >= jump_controller_.jump_param_.t_jump * 1000) {
            jump_controller_.stage_ = JumpController_t::JumpStage_e::HOLD;
            jump_controller_.tick = now;
            cnt = 0;
        }
    } else if (jump_controller_.stage_ == JumpController_t::JumpStage_e::HOLD) {
        ref_.l = jump_controller_.jump_param_.l_hold;
        ref_.ld = ref_.l;
        const float F_airr = jump_controller_.jump_param_.stiffness * (ref_.l - fdb_.lr) - jump_controller_.jump_param_.
                             damping * l_D1;
        const float F_airl = jump_controller_.jump_param_.stiffness * (ref_.l - fdb_.ll) - jump_controller_.jump_param_.
                             damping * l_D1;
        u_.F_bll = F_airl;
        u_.F_blr = F_airr;
        float tw = jump_controller_.l_pitch_balance.kp_ * fdb_.theta_b + jump_controller_.l_pitch_balance.kd_ * fdb_.
                   theta_b_D1;
        tw = math::limit(tw, -jump_controller_.jump_param_.w_T, jump_controller_.jump_param_.w_T);
        u_.T_lwl = tw;
        u_.T_lwr = tw;
        const float x_body[10] = {
            0.0f, fdb_.s_D1, fdb_.phi, fdb_.phi_D1,
            fdb_.theta_b, fdb_.theta_b_D1, fdb_.theta_b, fdb_.theta_b_D1,
            fdb_.theta_b, fdb_.theta_b_D1
        };
        const float xd_body[10] = {
            0.0f, fdb_.s_D1, fdb_.phi, fdb_.phi_D1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f
        };
        for (int i = 2; i < 4; i++) {
            float ui = 0.f;
            for (int j = 0; j < 10; j++) {
                ui += locomotion_controller_.K[i][j] * (xd_body[j] - x_body[j]);
            }
            if (i == 2) {
                u_.T_bll = ui;
            } else {
                u_.T_blr = ui;
            }
        }
        const float F_contact = jump_controller_.jump_param_.stiffness * (ref_.l - fdb_.l);
        cnt = (now - jump_controller_.tick >= 100 && (F_contact > jump_controller_.jump_param_.F_check || az >= 3.f))
                  ? cnt + 1
                  : 0; // 落地状态机转移条件
        if ((now - jump_controller_.tick >= 100 && cnt >= 3) ||
            now - jump_controller_.tick >= 1000) {
            jump_controller_.stage_ = JumpController_t::JumpStage_e::RECOVERY;
            jump_controller_.tick = now;
            // 落地同步
            wheelOn(); // ref_.sd = fdb_.s
            ref_.phid = fdb_.phi;
            ref_.phid_D1 = 0.0f;
            // 落地前不启用轮力矩
            // u_.T_lwl = 0.0f;
            // u_.T_lwr = 0.0f;
            leg_controller_.l_pid.reset();
            leg_controller_.psi_ppid.reset();
            leg_controller_.psi_spid.reset();
        }
    } else if (jump_controller_.stage_ == JumpController_t::JumpStage_e::RECOVERY) {
        ref_.l = jump_controller_.jump_param_.l_squat;
        ref_.ld = ref_.l;
        if (now - jump_controller_.tick >= jump_controller_.jump_param_.t_recover * 1000) {
            jump_controller_.stage_ = JumpController_t::JumpStage_e::STRETCH;
            jump_controller_.tick = now;
            wheelOn();
            ref_.phid = fdb_.phi;
        }
    } else if (jump_controller_.stage_ == JumpController_t::JumpStage_e::STRETCH) {
        ref_.l = 0.12f;
        ref_.ld = ref_.l;
        if ((fabsf(ref_.l - fdb_.l) < 0.002f && fabsf(az) < 3.0f) || now - jump_controller_.tick >= 1000) {
            jump_controller_.stage_ = JumpController_t::JumpStage_e::FINISH;
            jump_controller_.tick = now;
            ref_.sd = fdb_.s;
            ref_.phid = fdb_.phi;
        }
    }
}

// 陀螺模式：在保持平衡的前提下绕z轴原地自转
void WBRChassis::TESController(void) {
    if (mode_ != WBRChassis::TES) return;
    // 目标自转角速度由遥控器给定，但是一次过多会疯转
    const float wz_target = math::limit(tes_controller_.TES_speed, -ref_.wz_max, ref_.wz_max);
    ref_.wz += math::limit(wz_target - ref_.wz, -0.5f, 0.5f);
    ref_.wz = math::limit(ref_.wz, -ref_.wz_max, ref_.wz_max);
}

void WBRChassis::TESLeanController(void) {
    // if (mode_ != WBRChassis::TES_LEAN) return;
    // // 目标自转角速度由遥控器给定，但是一次过多会疯转
    // const float wz_target = math::limit(teslean_controller_.TESLean_speed, -ref_.wz_max, ref_.wz_max);
    // ref_.wz += math::limit(wz_target - ref_.wz, -0.5f, 0.5f);
    // ref_.wz = math::limit(ref_.wz, -ref_.wflashz_max, ref_.wz_max);
}

WBRChassis::LegState_t WBRChassis::LegModel_t::legFkine(
    LegState::q_t q, const float &l_1a, const float &l_1u, const float &l_2a,
    const float &l_2u, const float k_xe[6], const float k_ye[6]) {
    WBRChassis::LegState_t state;
    float phi1 = q.phi1;
    float phi2 = q.phi2;

    state.q.phi1 = phi1;
    state.q.phi2 = phi2;

    state.x1 = l_1a - l_1u * cosf(phi1);
    state.y1 = l_1u * sinf(phi1);
    state.x2 = l_2a - l_2u * cosf(phi2);
    state.y2 = l_2u * sinf(phi2);

    state.xe = k_xe[0] + k_xe[1] * phi1 + k_xe[2] * phi2 +
               k_xe[3] * phi1 * phi1 + k_xe[4] * phi2 * phi2 +
               k_xe[5] * phi1 * phi2;
    state.ye = k_ye[0] + k_ye[1] * phi1 + k_ye[2] * phi2 +
               k_ye[3] * phi1 * phi1 + k_ye[4] * phi2 * phi2 +
               k_ye[5] * phi1 * phi2;

    state.p.l = sqrtf(state.xe * state.xe + state.ye * state.ye);
    state.p.theta = atan2f(state.xe, state.ye);

    return state;
}

// 腿部逆运动学
WBRChassis::LegState::q_t WBRChassis::LegModel_t::legIkine(
    LegState::p_t p, const float &l_1a, const float &l_1u, const float &l_1d,
    const float &l_2a, const float &l_2u, const float &l_2d) {
    WBRChassis::LegState::q_t q;

    float l = p.l;
    float theta = p.theta;

    float l_1 = sqrtf(l_1a * l_1a + l * l + 2.f * l_1a * l * sinf(theta));
    float l_2 = sqrtf(l_2a * l_2a + l * l - 2.f * l_2a * l * sinf(theta));
    q.phi1 = acosf((l_1 * l_1 + l_1a * l_1a - l * l) / (2.f * l_1 * l_1a)) +
             acosf((l_1 * l_1 + l_1u * l_1u - l_1d * l_1d) / (2.f * l_1 * l_1u));
    q.phi2 = acosf((l_2 * l_2 + l_2a * l_2a - l * l) / (2.f * l_2 * l_2a)) +
             acosf((l_2 * l_2 + l_2u * l_2u - l_2d * l_2d) / (2.f * l_2 * l_2u));

    return q;
}

// 腿部雅可比矩阵
WBRChassis::LegJacob_t WBRChassis::LegModel_t::legJacob(LegState_t state,
                                                        const float &l_1u,
                                                        const float &l_2u) {
    WBRChassis::LegJacob_t jacob;

    float phi1 = state.q.phi1;
    float phi2 = state.q.phi2;
    float l = state.p.l;
    float theta = state.p.theta;
    float xe = state.xe;
    float ye = state.ye;
    float x1 = state.x1;
    float y1 = state.y1;
    float x2 = state.x2;
    float y2 = state.y2;

    //   % 由式 (4.2)(4.3) 可得
    // %
    // % $\frac{\partial\varphi_1}{\partial l}=\frac{1}{l_{1,u}}\frac{(x_e+x_1)sin\theta+(y_e-y_1)cos\theta}{-(x_e+x_1)sin\varphi_1+(y_e-y_1)cos\varphi_1}$
    // % (4.4)
    // %
    // % $\frac{\partial\varphi_1}{\partial\theta}=\frac{l}{l_{1,u}}\frac{(x_e+x_1)cos\theta-(y_e-y_1)sin\theta}{-(x_e+x_1)sin\varphi_1+(y_e-y_1)cos\varphi_1}$
    // % (4.5)
    // %
    // % $\frac{\partial\varphi_2}{\partial l}=\frac{1}{l_{2,u}}\frac{(x_e-x_2)sin\theta+(y_e-y_2)cos\theta}{(x_e-x_2)sin\varphi_2+(y_e-y_2)cos\varphi_2}$
    // % (4.6)
    // %
    // % $\frac{\partial\varphi_2}{\partial\theta}=\frac{l}{l_{2,u}}\frac{(x_e-x_2)cos\theta-(y_e-y_2)sin\theta}{(x_e-x_2)sin\varphi_2+(y_e-y_2)cos\varphi_2}$
    // % (4.7)
    // %

    // ^ 参考文献

    const float xe1 = xe + x1;
    const float ye1 = ye - y1;
    const float xe2 = xe - x2;
    const float ye2 = ye - y2;

    // 逆
    jacob.invJ[0][0] = 1 / l_1u * (xe1 * sinf(theta) + ye1 * cosf(theta)) / (-xe1 * sinf(phi1) + ye1 * cosf(phi1));
    jacob.invJ[0][1] = l / l_1u * (xe1 * cosf(theta) - ye1 * sinf(theta)) / (-xe1 * sinf(phi1) + ye1 * cosf(phi1));
    jacob.invJ[1][0] = 1 / l_2u * (xe2 * sinf(theta) + ye2 * cosf(theta)) / (xe2 * sinf(phi2) + ye2 * cosf(phi2));
    jacob.invJ[1][1] = l / l_2u * (xe2 * cosf(theta) - ye2 * sinf(theta)) / (xe2 * sinf(phi2) + ye2 * cosf(phi2));

    // jacob, 先求行列式
    float det = jacob.invJ[0][0] * jacob.invJ[1][1] - jacob.invJ[0][1] * jacob.invJ[1][0];

    jacob.J[0][0] = jacob.invJ[1][1] / det;
    jacob.J[0][1] = -jacob.invJ[0][1] / det;
    jacob.J[1][0] = -jacob.invJ[1][0] / det;
    jacob.J[1][1] = jacob.invJ[0][0] / det;


    jacob.JT[0][0] = jacob.J[0][0];
    jacob.JT[0][1] = jacob.J[1][0];
    jacob.JT[1][0] = jacob.J[0][1];
    jacob.JT[1][1] = jacob.J[1][1];

    return jacob;
}

// TOF处理
void WBRChassis::Tof_t::handle(void) {
    if (HAL_GetTick() % acquire_lap == 0) {
        if (TOF_IIC_Update_Distance(&tof_data)) {
            tof_connect.refresh();
            acquire_lap = 5;
        }
    }
    if (!tof_connect.check()) {
        tof_data.dis = 10;
        tof_data.dis_status = 0;
        acquire_lap = 6000e3; // 相当于不再读取
    }
}

void WBRChassis::offset() {
    float jrad = param_.joint_reference_angle_deg;
    param_.joint_encoder_offset_deg[0] += -sensor_.theta_bjl1 * 180 / PI - (360 - jrad);
    param_.joint_encoder_offset_deg[1] += sensor_.theta_bjl2 * 180 / PI - jrad;
    param_.joint_encoder_offset_deg[2] += sensor_.theta_bjr1 * 180 / PI - jrad;
    param_.joint_encoder_offset_deg[3] += -sensor_.theta_bjr2 * 180 / PI - (360 - jrad);
}

void WBRChassis::uplift() {
    if (mode_ == WBRChassis::CRAWL) return;
    if (fdb_.l <= 0.09f && ref_.l >= 0.198f && fabs(fdb_.s_D1) <= 0.1f) {
        u_.F_bll += leg_controller_.F_f;
        u_.F_blr += leg_controller_.F_f;
    }
}

void WBRChassis::wheelOn() {
    ref_.sd = fdb_.s;
}

void WBRChassis::disable(void) {
    mode_ = WBRChassis::STOP;
}
