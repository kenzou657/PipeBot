//
// Created by asus on 2026/3/17.
//

#include <stdint.h>
#include <stdio.h>

#include "bsp_motor.h"
#include "cmsis_os2.h"
#include "main.h"
#include "Types/LEDType.h"

/* 状态机枚举 */
typedef enum {
    STATE_FORWARD,
    STATE_STOP_1,
    STATE_BACKWARD,
    STATE_STOP_2,
    STATE_TURN_LEFT,
    STATE_STOP_3,
    STATE_TURN_RIGHT,
    STATE_STOP_4
} MotionState_t;

/* 每个状态的持续时间 (ms) */
#define FORWARD_DURATION    2000
#define BACKWARD_DURATION   2000
#define TURN_LEFT_DURATION  1000
#define TURN_RIGHT_DURATION 1000
#define STOP_DURATION       500

/* 运动速度 (mm/s) */
#define MOTION_SPEED        200

void StartMotorTask(void *argument) {
    /* 1. 获取当前系统节拍数作为基准 */
    uint32_t tick = osKernelGetTickCount();

    ProtocolFrame_t feedbackFrame;
    feedbackFrame.head = 0x55;
    feedbackFrame.id   = 0x02; // 速度反馈
    feedbackFrame.len  = 0x06;
    feedbackFrame.tail = 0xBB;

    /* 2. 设定控制周期 */
    const uint32_t frequency = (uint32_t)(SAMPLE_TIME * 1000.0f); // 20ms

    /* 3. 状态机变量 */
    MotionState_t state = STATE_FORWARD;
    uint32_t state_elapsed = 0; // 当前状态已持续时间 (ms)

    for (;;) {
        osStatus_t status = osDelayUntil(tick + frequency);

        if (status == osOK) {
            tick += frequency;
        }

        // 读取编码器
        Motor_Read_Encoder();

        // 状态机：根据当前状态执行对应运动
        switch (state) {
            case STATE_FORWARD:
                Move_Forward(MOTION_SPEED);
                state_elapsed += frequency;
                if (state_elapsed >= FORWARD_DURATION) {
                    state = STATE_STOP_1;
                    state_elapsed = 0;
                }
                break;

            case STATE_STOP_1:
                Motor_Stop();
                state_elapsed += frequency;
                if (state_elapsed >= STOP_DURATION) {
                    state = STATE_BACKWARD;
                    state_elapsed = 0;
                }
                break;

            case STATE_BACKWARD:
                Move_Backward(MOTION_SPEED);
                state_elapsed += frequency;
                if (state_elapsed >= BACKWARD_DURATION) {
                    state = STATE_STOP_2;
                    state_elapsed = 0;
                }
                break;

            case STATE_STOP_2:
                Motor_Stop();
                state_elapsed += frequency;
                if (state_elapsed >= STOP_DURATION) {
                    state = STATE_TURN_LEFT;
                    state_elapsed = 0;
                }
                break;

            case STATE_TURN_LEFT:
                Turn_Left(MOTION_SPEED);
                state_elapsed += frequency;
                if (state_elapsed >= TURN_LEFT_DURATION) {
                    state = STATE_STOP_3;
                    state_elapsed = 0;
                }
                break;

            case STATE_STOP_3:
                Motor_Stop();
                state_elapsed += frequency;
                if (state_elapsed >= STOP_DURATION) {
                    state = STATE_TURN_RIGHT;
                    state_elapsed = 0;
                }
                break;

            case STATE_TURN_RIGHT:
                Turn_Right(MOTION_SPEED);
                state_elapsed += frequency;
                if (state_elapsed >= TURN_RIGHT_DURATION) {
                    state = STATE_STOP_4;
                    state_elapsed = 0;
                }
                break;

            case STATE_STOP_4:
                Motor_Stop();
                state_elapsed += frequency;
                if (state_elapsed >= STOP_DURATION) {
                    // 循环回到起点
                    state = STATE_FORWARD;
                    state_elapsed = 0;
                }
                break;
        }

        // 运动学解算并打包上传
        Pack_Kinematics_To_Frame(&feedbackFrame, MotorL.velocity, MotorR.velocity);
        osMessageQueuePut(UART_TxQueueHandle, &feedbackFrame, 0, 0);
    }
}
