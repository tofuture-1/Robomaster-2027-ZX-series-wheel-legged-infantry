//
// Created by 24158 on 2026/8/8.
//

#ifndef H7_BOARD_CHASSIS_H
#define H7_BOARD_CHASSIS_H

#include "fsm_class.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "filter.h"
#include "LQR.h"
#include "VMC.h"
#include "fs_ia6b.h"


#define phi_relative_limit 0.52333f //进入自救和LQR常规的相对摆角分界 0.1744f对应10° 0.78498f对应45° 0.52333f对应30°

enum Enum_FSM_Chassis
{
    Chassis_STATE_IDLE = 0,
    Chassis_STATE_SELF_RESCUE,
    Chassis_STATE_NORMAL_LQR_BALANCE,
    Chassis_STATE_JUMPING,
    Chassis_STATE_OFF_GROUND,
    Chassis_STATE_UP_STAIRS,

};//添加新状态记得在初始化中新增

/**
 * @brief 自救状态下 VMC 参数配置来源
 * @note 原实现中“起摆”和“超限自救”使用两套不同参数，这里显式区分，避免重构改变整定结果
 */
enum Enum_VMC_Rescue_Profile
{
    VMC_Rescue_Profile_STARTUP = 0,
    VMC_Rescue_Profile_SAFETY,
};

/**
 * @brief 底盘 1ms 输入快照（采样层）
 * @note 决策层 FSM_Update 只读取本结构，不直接访问硬件/电机对象；
 *       有效性与时间戳为后续故障监督预留，本次不改变控制行为
 */
struct Struct_Chassis_Input
{
    // IMU
    float Pitch = 0.0f;        // deg
    float Pitch_dot = 0.0f;    // rad/s
    float Roll = 0.0f;         // rad
    float Roll_dot = 0.0f;     // rad/s
    float Yaw = 0.0f;          // rad
    float Yaw_dot = 0.0f;      // rad/s
    bool  IMU_Valid = false;
    uint32_t IMU_Tick = 0;

    // 遥控器
    int16_t RC_Ch[8] = {0};
    bool    RC_Valid = false;
    uint32_t RC_Tick = 0;

    // 电机反馈
    float Wheel_Omega_Left = 0.0f;
    float Wheel_Omega_Right = 0.0f;
    float Joint_Angle[4] = {0};
    float Joint_Omega[4] = {0};
    bool  Wheel_Valid_Left = false;
    bool  Wheel_Valid_Right = false;
    bool  Leg_Valid[4] = {false, false, false, false};
    uint32_t Motor_Tick = 0;

    // 由 VMC/LQR 解算后填充的派生量
    float Phi_Left = 0.0f;     // rad
    float Phi_Right = 0.0f;    // rad
    float Theta_Rad = 0.0f;    // rad
    float Theta_Deg = 0.0f;    // deg
};

/**
 * @brief Specialized, 轮毂电机, 加了滤波器
 *
 */
class Class_Chassis_Motor_DJI_C620 : public Class_Motor_DJI_C620
{
public:
    Class_Filter_Kalman Filter_Kalman_Omega;
    float after_filter_Omega = 0.0f;

    inline float Get_Now_Filter_Omega();

    virtual void RTOS_Calculate_Callback();
    void RTOS_Calculate_Callback_debug();

    void Set_Hub_Torque(float Torque){Hub_Torque = Torque;};
    void Set_Hub_Torque_LQR(float Torque_LQR){Hub_Torque_LQR = Torque_LQR;};
    void Set_Hub_Torque_fine(float Torque){Hub_Torque_fine = Torque;};

    float Get_Hub_Torque_LQR(){return Hub_Torque_LQR;};
    float Get_Hub_Torque_fine(){return Hub_Torque_fine;};
    float Get_Now_Hub_Torque(){return Get_Now_Current() * 0.24628236875f; };
    //HACK:实际似乎会因为反电动势导致读取到的电流为0？无负载时确实没有力矩输出？


protected:
    // 初始化相关常量

    // 常量

    // 内部变量
    float Hub_Torque = 0.0f;//轮毂电机的最终输出力矩
    float Hub_Torque_LQR = 0.0f;//LQR通道输出力矩
    float Hub_Torque_fine = 0.0f;//用于差速的补偿值TODO：也可用于保证不乱转向?
    const float torque_constant_reciprocal = 4.06037998f;//单位：安培/牛米
    //此为取倒数（节约浮点数除法运算算力消耗？），原值为：0.3牛米/安培(搭配原有减速比3591/187减速箱时的数据）
    //（0.3/（3591/187））*268/17 = 0.24628236875f牛米/安培(目前268/17减速箱下的转矩常数)
    //const float reduction_ratio_reciprocal = 0.0634328f;//此为取倒数，原值为268/17;

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数

    virtual  void PID_Calculate();//加入对力矩的控制

};

/**
 * @brief 获取当前滤波后的速度, rad/s
 *
 * @return float 当前滤波后的速度, rad/s
 */
inline float Class_Chassis_Motor_DJI_C620::Get_Now_Filter_Omega()
{
    return (Filter_Kalman_Omega.Get_Out());
}


class Class_FSM_Chassis : public Class_FSM
{

    public:



    void RTOS_Calculate_Callback();//重写状态转换逻辑


protected:


};

/**
 * @brief Specialized, 底盘类-用于轮腿步兵测试
 *
 */
class Class_Chassis
{
public:

    Class_Motor_DM_Normal M8009p_1;//对应杆零点为x负轴，逆时针为正//注意是看主动大腿杆的位置,正轴的方向定为前进（电池架）方向
    Class_Motor_DM_Normal M8009p_2;//对应杆零点为x正轴，逆时针为正
    Class_Motor_DM_Normal M8009p_3;//对应杆零点为x负轴，逆时针为正//注意是看主动大腿杆的位置
    Class_Motor_DM_Normal M8009p_4;//对应杆零点为x正轴，逆时针为正

    Class_Chassis_Motor_DJI_C620 Motor_Chassis_Left;

    Class_Chassis_Motor_DJI_C620 Motor_Chassis_Right;//HACK：3508默认正方向为电机输出轴的逆时针方向

    //状态机
    Class_FSM_Chassis Chassis_FSM;



    //控制相关
    Class_LQR Foot_LQR;//单LQR实例，假设双腿对称
    //Class_LQR Foot_LQR_Right;

    Class_VMC Foot_right_VMC;
    Class_VMC Foot_left_VMC;//HACK：规范化命名
    //VMC测试

    Class_FS_IA6B FS_I6X;//HACK:过渡写法,之后再剥离解耦到Robot层


    void Init();




    //外部数据传入用
    void Set_Chassis_Pitch(float __Pitch){Pitch = __Pitch;};
    void Set_Chassis_Pitch_dot(float __Pitch_dot){ Pitch_dot= __Pitch_dot;};
    void Set_Chassis_Roll(float __Roll){Roll = __Roll * 0.017444f;};//将传入数据转换成弧度
    void Set_Chassis_Roll_dot(float __Roll_dot){Roll_dot= -__Roll_dot;};//HACK：注意传入时因为Pitch轴倒置，此项需与Roll角度向符号相反
    void Set_Chassis_Yaw(float yaw){Yaw = yaw;}
    void Set_Chassis_Yaw_dot(float yaw_dot){Yaw_dot = - yaw_dot;};//HACK：注意传入时因为Pitch轴倒置，此项需与Yaw角度向符号相反
    void Set_Chassis_Yaw_dot_dot(float yaw_dotdot){Yaw_dot_dot = yaw_dotdot;};


    //外部数据传出
    float Get_Chassis_Yaw_dot_fine(){return Yaw_dot_fine;};

    //不同状态下的控制函数
    void IDLE_Control();
    void SELF_RESCUE_Control();
    void NORMAL_LQR_BALANCE_Control();
    void JUMPING_Control();
    void OFF_GROUND_Control();
    void UP_STAIRS_Control();

    void Chassis_State_Update();//HACK：临时用于处理FSM状态转移

    //采样层：采集 IMU/遥控器/电机反馈快照
    void Sample_Inputs();

    //输出层：统一完成 VMC 关节力矩映射与电机回调
    void Chassis_Output();


    void RTOS_100ms_Alive_Callback();

    void RTOS_1ms_Calculate_Callback();

protected:
    // 初始化相关常量

    Enum_FSM_Chassis Chassis_State = Chassis_STATE_IDLE;
    // 常量

//    float Chassis_Widght = 0.42f;//车体两轮间宽度，单位：米,原计划用于Roll补偿，


    //XXX：目前在偶然一次烧录后出现了如果三个轴（Pitch、Roll、Yaw）的IMU数据都出现了如此极端的异常——Roll是正弦波动，
    //Yaw是±180度阶跃，Pitch在-180到0之间阶跃——这说明不再是简单的控制环自激或积分漂移问题了，
    //而是底层的姿态解算算法（Attitude Estimation/Filter）彻底崩溃或发散。

    // 内部变量
    float Pitch = 0.0f;//Pitch轴角度,此处预期单位为度°，之后进入LQR前换算为rad，预期前倾（电池架下沉）角度增加
    float Pitch_dot = 0.0f;//Pitch轴角速度度,此处预期单位为弧度rad
    float Roll = 0.0f;//Roll轴角度,此处预期单位为rad，在传入函数中进行度-rad处理，预期右倾角度增加
    float Roll_dot = 0.0f;//Roll轴角速度,此处预期单位为rad，注意传入时因为Pitch轴倒置，原始数据此项与Roll角度向符号相反，在传入时处理

    //yaw轴PD相关控制
    float Yaw = 0.0f;//Yaw轴角度，此处预期单位为rad，在传入函数中进行度-rad处理,左转Yaw值增长
    float Yaw_dot = 0.0f;//Yaw轴角速度，此处预期单位为弧度，注意传入时因为Pitch轴倒置，原始数据此项与Yaw角度向符号相反，在传入时处理
    float Yaw_dot_dot = 0.0f;
    float Yaw_des = 0.0f;
    float Yaw_dot_des = 0.0f;
    float Yaw_dot_fine = 0.0f;
    float Yaw_dot_fine_kp = 1.0f;//Yaw轴补偿的P项
    float Yaw_dot_fine_kd = 0.15f;//Yaw轴补偿的D项，HACK：但是目前获取不到角加速度

//外部读取的数据HACK:是否可以再优化逻辑?
    int8_t state_change_flag = 0;//HACK：临时用于状态机特定切换是否开启的一个标志位

    //腿长设置
    float Chassis_Hight_des = 0.12f;
    float Chassis_Hight_des_right = 0.12f;
    float Chassis_Hight_des_left = 0.12f;

    //Roll轴PD补偿相关
    float Roll_fine = 0.0f;//用于Roll轴的角度腿部长度补偿
    float Roll_fine_kp = 0.65f;//Roll轴补偿的P项
    float Roll_fine_kd = 0.15f;//Roll轴补偿的D项

    uint8_t Init_flag = 0;//HACK：用于最初的起摆

    //输入快照与状态机内部状态（本次重构新增，原有 HACK 字段保留）
    Struct_Chassis_Input Input;
    Enum_VMC_Rescue_Profile Rescue_Profile = VMC_Rescue_Profile_STARTUP;
    bool Leg_Output_Enable = false;//腿部电机是否输出，false 时统一发送 Exit



    // 读变量



    // 写变量



    // 读写变量



    //目标转速
    float Chassis_Omega_Left = 0.0f;
    float Chassis_Omega_Right = 0.0f;







    // 内部函数
    void FSM_Update();//决策层：只读 Input，唯一修改状态的位置
    void On_Enter(uint8_t next_status);
    void On_Exit(uint8_t now_status);
    void VMC_Init_Rescue(Enum_VMC_Rescue_Profile profile);
//HACK：是否考虑转移到FSM对于类中？



    void Output();
};






#endif //H7_BOARD_CHASSIS_H
