//
// Created by 24158 on 2026/8/8.
//

#include "chassis.h"

//TIM6 1ms 控制节拍计数（定义在 rbt_class.cpp，在 TIM6 中断中自增）
extern volatile uint32_t robot_1ms_tick;



/**
 * @brief TIM定时器中断计算回调函数, 计算周期取决于电机反馈周期
 *
 */
void Class_Chassis_Motor_DJI_C620::RTOS_Calculate_Callback()
{
    Filter_Kalman_Omega.Set_Measurement(Rx_Data.Now_Omega);
    Filter_Kalman_Omega.Filter_Calculate();
    after_filter_Omega = Filter_Kalman_Omega.Get_Out();

    PID_Calculate();

    float tmp_value = Target_Current + Feedforward_Current;

    Out = tmp_value * Current_To_Out;
    Math_Constrain(&Out, -Current_Max, Current_Max);

    Output();
}

/**
 * @brief TIM定时器中断计算回调函数, 计算周期取决于电机反馈周期,不输出，debug用
 *
 */
void Class_Chassis_Motor_DJI_C620::RTOS_Calculate_Callback_debug()
{
    Filter_Kalman_Omega.Set_Measurement(Rx_Data.Now_Omega);
    Filter_Kalman_Omega.Filter_Calculate();
    after_filter_Omega = Filter_Kalman_Omega.Get_Out();

    PID_Calculate();

    float tmp_value = Target_Current + Feedforward_Current;
    // Math_Constrain(&tmp_value, -Current_Max, Current_Max);原来框架中的错误限幅
    //Out = tmp_value * Current_To_Out;
    Out = 0;//debug用
    Math_Constrain(&Out, -Current_Max, Current_Max);
    Output();
}



/**
 * @brief 计算PID
 *
 */
void Class_Chassis_Motor_DJI_C620::PID_Calculate()//HACK：实际上非PID的输出也走这里了？应当另外实现
{
    switch (Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_CURRENT):
        {
            break;
        }
    case (Motor_DJI_Control_Method_OMEGA):
        {
            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(after_filter_Omega);
            PID_Omega.PID_Process();

            Target_Current = PID_Omega.Get_Out();

            break;
        }
    case (Motor_DJI_Control_Method_ANGLE):
        {
            PID_Angle.Set_Target(Target_Angle);
            PID_Angle.Set_Now(Rx_Data.Now_Angle);
            PID_Angle.PID_Process();

            Target_Omega = PID_Angle.Get_Out();

            PID_Omega.Set_Target(Target_Omega + Feedforward_Omega);
            PID_Omega.Set_Now(after_filter_Omega);
            PID_Omega.PID_Process();

            Target_Current = PID_Omega.Get_Out();

            break;
        }
        case (Motor_DJI_Control_Method_TORQUE)://自实现的定力矩输出
        {

            Target_Current = Hub_Torque * torque_constant_reciprocal;

            break;
        }
    default:
        {
            Target_Current = 0.0f;

            break;
        }
    }
    Feedforward_Current = 0.0f;
    Feedforward_Omega = 0.0f;
}


void Class_FSM_Chassis::RTOS_Calculate_Callback()
{
    Status[Now_Status_Serial].Count_Time++;


    //以下应写状态转移函数



}


void Class_Chassis::Init()//HACK：本chassis.cpp貌似跟rbt_class中的chassis有点重合
{


    M8009p_1.Init(&hfdcan1,0x11,0x01);
    M8009p_2.Init(&hfdcan1,0x12,0x02);//HACK:是否确定在此封装？
    //TODO：理解上述电机控制逻辑
    //注意在callback中配置其FDCAN的回调
    M8009p_3.Init(&hfdcan1,0x13,0x03);
    M8009p_4.Init(&hfdcan1,0x14,0x04);//HACK：注意左右腿在同一杆旋转时关节电机旋转方向不一致

    // 滤波器初始化
    Motor_Chassis_Left.Filter_Kalman_Omega.Init(0.01f, 2.0f, 0.1f, 0.0f);
    // PID初始化
    Motor_Chassis_Left.PID_Omega.Init(0.2f, 0.25f, 0.0f, 0.0f, 0.0f , 15.0f, 19.0f);//原booster处的Output_Max是20.0f
    // 电机初始化

    //Motor_Chassis_Left.Init(&hfdcan2,Motor_DJI_ID_0x202, Motor_DJI_Control_Method_OMEGA);
    Motor_Chassis_Left.Init(&hfdcan2,Motor_DJI_ID_0x202, Motor_DJI_Control_Method_TORQUE);

    // 滤波器初始化
    Motor_Chassis_Right.Filter_Kalman_Omega.Init(0.01f, 2.0f, 0.1f, 0.0f);
    // PID初始化
    Motor_Chassis_Right.PID_Omega.Init(0.2f, 0.25f, 0.0f, 0.0f, 0.0f , 15.0f, 19.0f);

    //Motor_Chassis_Right.Init(&hfdcan2,Motor_DJI_ID_0x201, Motor_DJI_Control_Method_OMEGA);
    Motor_Chassis_Right.Init(&hfdcan2,Motor_DJI_ID_0x201, Motor_DJI_Control_Method_TORQUE);


    //状态机初始化
    Chassis_FSM.Init(6,Chassis_STATE_IDLE);

    //HACK:是否在这部分直接初始化？
    Foot_right_VMC.Init();
    Foot_left_VMC.Init();


}

/**
 * @brief 采样层：采集 IMU、遥控器、电机反馈快照
 * @note 决策层只读取 Input，不直接访问硬件/电机对象
 */
void Class_Chassis::Sample_Inputs()
{
    const uint32_t now_tick = robot_1ms_tick;

    //IMU：由 CLASS_ROBOT 通过 Set_Chassis_* 写入成员
    Input.Pitch = Pitch;
    Input.Pitch_dot = Pitch_dot;
    Input.Roll = Roll;
    Input.Roll_dot = Roll_dot;
    Input.Yaw = Yaw;
    Input.Yaw_dot = Yaw_dot;
    Input.IMU_Valid = isfinite(Pitch) && isfinite(Pitch_dot)
                   && isfinite(Roll) && isfinite(Roll_dot)
                   && isfinite(Yaw) && isfinite(Yaw_dot);
    Input.IMU_Tick = now_tick;

    //遥控器
    for (int i = 0; i < 8; i++)
    {
        Input.RC_Ch[i] = FS_I6X.Get_Ibus_msg(i);
    }
    Input.RC_Valid = (FS_I6X.Get_Status() == FS_IA6B_Status_ENABLE);
    Input.RC_Tick = now_tick;

    //电机反馈
    Input.Wheel_Omega_Left = Motor_Chassis_Left.Get_Now_Filter_Omega();
    Input.Wheel_Omega_Right = Motor_Chassis_Right.Get_Now_Filter_Omega();
    Input.Wheel_Valid_Left = (Motor_Chassis_Left.Get_Status() == Motor_DJI_Status_ENABLE);
    Input.Wheel_Valid_Right = (Motor_Chassis_Right.Get_Status() == Motor_DJI_Status_ENABLE);

    Input.Joint_Angle[0] = M8009p_1.Get_Now_Angle();
    Input.Joint_Angle[1] = M8009p_2.Get_Now_Angle();
    Input.Joint_Angle[2] = M8009p_3.Get_Now_Angle();
    Input.Joint_Angle[3] = M8009p_4.Get_Now_Angle();

    Input.Joint_Omega[0] = M8009p_1.Get_Now_Omega();
    Input.Joint_Omega[1] = M8009p_2.Get_Now_Omega();
    Input.Joint_Omega[2] = M8009p_3.Get_Now_Omega();
    Input.Joint_Omega[3] = M8009p_4.Get_Now_Omega();

    Input.Leg_Valid[0] = (M8009p_1.Get_Status() == Motor_DM_Status_ENABLE);
    Input.Leg_Valid[1] = (M8009p_2.Get_Status() == Motor_DM_Status_ENABLE);
    Input.Leg_Valid[2] = (M8009p_3.Get_Status() == Motor_DM_Status_ENABLE);
    Input.Leg_Valid[3] = (M8009p_4.Get_Status() == Motor_DM_Status_ENABLE);
    Input.Motor_Tick = now_tick;
}

/**
 * @brief 决策层：根据输入快照决定状态
 * @note 本函数是唯一调用 Chassis_FSM.Set_Status 的位置
 */
void Class_Chassis::FSM_Update()
{
    const uint8_t now = Chassis_FSM.Get_Now_Status_Serial();
    uint8_t next = now;

    const bool master = (Input.RC_Ch[6] >= 1751);//HACK：原 ch6 使能开关
    const bool balance_enable = (Input.RC_Ch[5] >= 1751);//HACK：原 ch5 平衡/腿长开关

    //HACK：临时debug用，超出LQR可控范围检测（暂时先检测腿部摆角与俯仰角）
    const bool phi_ok = (fabsf(Input.Phi_Left) < phi_relative_limit) &&
                        (fabsf(Input.Phi_Right) < phi_relative_limit);
    const bool theta_ok = (fabsf(Input.Theta_Deg) <= 15.0f);
    const bool safe = phi_ok && theta_ok;

    if (!master)
    {
        Init_flag = 0;
        next = Chassis_STATE_IDLE;
    }
    else if (Init_flag == 0)
    {
        //HACK：初始化时不论角度先归位，暂时解决上述死区问题
        next = Chassis_STATE_SELF_RESCUE;
        Rescue_Profile = VMC_Rescue_Profile_STARTUP;

        if (fabsf(Input.Phi_Left) < 0.17444f && fabsf(Input.Phi_Right) < 0.17444f)
        {
            Init_flag = 1;//可随state_chage_flag一起清0
        }
    }
    else
    {
        switch (now)
        {
        case (Chassis_STATE_IDLE):
            {
                if (balance_enable && safe)
                {
                    next = Chassis_STATE_NORMAL_LQR_BALANCE;
                }
                else if (!safe)
                {
                    next = Chassis_STATE_SELF_RESCUE;
                    Rescue_Profile = VMC_Rescue_Profile_SAFETY;
                }

                break;
            }
        case (Chassis_STATE_SELF_RESCUE):
            {
                if (balance_enable && safe)
                {
                    next = Chassis_STATE_NORMAL_LQR_BALANCE;
                }

                break;
            }
        case (Chassis_STATE_NORMAL_LQR_BALANCE):
            {
                if (!balance_enable)
                {
                    next = Chassis_STATE_IDLE;//HACK：修复 ch5 只能进不能出的单向门
                }
                else if (!safe)
                {
                    next = Chassis_STATE_SELF_RESCUE;//进入自救，自带对3508的关断
                    Rescue_Profile = VMC_Rescue_Profile_SAFETY;
                }

                break;
            }
        case (Chassis_STATE_UP_STAIRS):
            {
                //HACK:原逻辑写在 UP_STAIRS_Control 中，这里集中到决策层
                if (!(Input.Phi_Left >= -0.7f && Input.Phi_Right >= 0.7f)
                    && Chassis_FSM.Status[now].Count_Time > 2000)
                {
                    next = Chassis_STATE_NORMAL_LQR_BALANCE;
                }

                break;
            }
        case (Chassis_STATE_JUMPING):
        case (Chassis_STATE_OFF_GROUND):
        default:
            {
                break;
            }
        }
    }

    if (next != now)
    {
        On_Exit(now);
        Chassis_FSM.Set_Status(next);
        On_Enter(next);
    }
}

/**
 * @brief 状态退出钩子：统一清空输出通道，避免下一状态继承残余力矩
 */
void Class_Chassis::On_Exit(uint8_t now_status)
{
    (void)now_status;

    Motor_Chassis_Left.Set_Hub_Torque(0.0f);
    Motor_Chassis_Left.Set_Hub_Torque_LQR(0.0f);
    Motor_Chassis_Left.Set_Hub_Torque_fine(0.0f);
    Motor_Chassis_Right.Set_Hub_Torque(0.0f);
    Motor_Chassis_Right.Set_Hub_Torque_LQR(0.0f);
    Motor_Chassis_Right.Set_Hub_Torque_fine(0.0f);

    Foot_left_VMC.Set_leg_swing_torque_LQR(0.0f);
    Foot_right_VMC.Set_leg_swing_torque_LQR(0.0f);

    Leg_Output_Enable = false;
}

/**
 * @brief 状态进入钩子：集中完成该状态特有的参数/通道初始化
 */
void Class_Chassis::On_Enter(uint8_t next_status)
{
    switch (next_status)
    {
    case (Chassis_STATE_NORMAL_LQR_BALANCE):
        {
            //HACK：重置参数；离开自救时 VMC 仍处于 VMC_Mode，必须恢复 LQR_Mode
            Foot_right_VMC.Init();
            Foot_left_VMC.Init();

            //TODO:如何更好的清空转换状态前的数据？
            Foot_LQR.Set_wheel_S(0.0f);//清位置积分
            Foot_LQR.Set_p_dot_des(0.0f);//清目标速度，避免首拍使用旧目标

            Motor_Chassis_Left.Set_Hub_Torque_LQR(0.0f);
            Motor_Chassis_Left.Set_Hub_Torque_fine(0.0f);
            Motor_Chassis_Right.Set_Hub_Torque_LQR(0.0f);
            Motor_Chassis_Right.Set_Hub_Torque_fine(0.0f);

            break;
        }
    case (Chassis_STATE_SELF_RESCUE):
        {
            //HACK:相关参数初始化
            Foot_left_VMC.Set_leg_swing_torque_LQR(0.0f);
            Foot_right_VMC.Set_leg_swing_torque_LQR(0.0f);
            Motor_Chassis_Left.Set_Hub_Torque_LQR(0.0f);
            Motor_Chassis_Left.Set_Hub_Torque_fine(0.0f);
            Motor_Chassis_Right.Set_Hub_Torque_LQR(0.0f);
            Motor_Chassis_Right.Set_Hub_Torque_fine(0.0f);
            VMC_Init_Rescue(Rescue_Profile);

            break;
        }
    case (Chassis_STATE_IDLE):
    case (Chassis_STATE_JUMPING):
    case (Chassis_STATE_OFF_GROUND):
    case (Chassis_STATE_UP_STAIRS):
        {
            //HACK：非 LQR 状态统一清空通道
            Foot_left_VMC.Set_leg_swing_torque_LQR(0.0f);
            Foot_right_VMC.Set_leg_swing_torque_LQR(0.0f);
            Motor_Chassis_Left.Set_Hub_Torque(0.0f);
            Motor_Chassis_Left.Set_Hub_Torque_LQR(0.0f);
            Motor_Chassis_Left.Set_Hub_Torque_fine(0.0f);
            Motor_Chassis_Right.Set_Hub_Torque(0.0f);
            Motor_Chassis_Right.Set_Hub_Torque_LQR(0.0f);
            Motor_Chassis_Right.Set_Hub_Torque_fine(0.0f);

            break;
        }
    default:
        {
            break;
        }
    }
}

/**
 * @brief 自救 VMC 参数初始化
 * @note 保留原实现中起摆/超限自救的两套参数
 */
void Class_Chassis::VMC_Init_Rescue(Enum_VMC_Rescue_Profile profile)
{
    if (profile == VMC_Rescue_Profile_STARTUP)
    {
        Foot_right_VMC.Init(0.12f,130.0f,30.0f,-16.0f,10.0f,2.0f,VMC_Mode,25.15f,3.15f);
        Foot_left_VMC.Init(0.12f,130.0f,30.0f,-16.0f,10.0f,2.0f,VMC_Mode,25.15f,3.15f);
    }
    else
    {
        Foot_right_VMC.Init(0.12f,130.0f,30.0f,-23.0f,10.0f,2.0f,VMC_Mode,15.15f,2.15f);
        Foot_left_VMC.Init(0.12f,130.0f,30.0f,-23.0f,10.0f,2.0f,VMC_Mode,15.15f,2.15f);
    }
}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 *
 */
void Class_Chassis::RTOS_100ms_Alive_Callback()
{

    Motor_Chassis_Left.RTOS_100ms_Alive_Callback();//轮毂电机
    Motor_Chassis_Right.RTOS_100ms_Alive_Callback();
}


void Class_Chassis::IDLE_Control()
{
    Foot_LQR.Set_wheel_S(0);
    //HACK:优化这部分的实现
    //3508的关断
    Motor_Chassis_Left.Set_Hub_Torque( 0 );//HACK：此处的速度方向分配方式可以优化
    Motor_Chassis_Right.Set_Hub_Torque( 0);

    //HACK:滤波器的更新在此，位于 LQR 之后，导致天然晚一个周期？？
    //HACK：debug用，后续封装进入RTOS_1ms_Calculate_Callback()
    //注：电机回调已统一移至 Chassis_Output()


    //8009p的关断
    Foot_LQR.Set_wheel_S(0);//HACK：临时用于清0里程计

    Foot_left_VMC.Set_leg_swing_torque_LQR( 0 );
    Foot_right_VMC.Set_leg_swing_torque_LQR( 0 );

    //注：8009p 的 0 力矩与 Exit 已统一由 Chassis_Output() 处理
    Leg_Output_Enable = false;
}
void Class_Chassis::SELF_RESCUE_Control()
{
//HACK：相关数据初始化写在状态转移函数中


    Foot_LQR.Set_wheel_S(0);
    //先实现腿部的姿态自救

    //3508的关断
    Motor_Chassis_Left.Set_Hub_Torque( 0 );//HACK：此处的速度方向分配方式可以优化
    Motor_Chassis_Right.Set_Hub_Torque( 0);

    //HACK:滤波器的更新在此，位于 LQR 之后，导致天然晚一个周期？？
    //HACK：debug用，后续封装进入RTOS_1ms_Calculate_Callback()
    //注：电机回调已统一移至 Chassis_Output()

    //测试用
    // Foot_left_VMC.Set_phi_des_VMC_Mode( Math_Int_To_Float(FS_I6X.Get_Ibus_msg(3),1000,2000,-1.125f,1.125f) );
    // Foot_right_VMC.Set_phi_des_VMC_Mode( Math_Int_To_Float(FS_I6X.Get_Ibus_msg(3),1000,2000,-1.125f,1.125f) );

    Foot_left_VMC.Set_phi_des_VMC_Mode(0.0f);
    Foot_right_VMC.Set_phi_des_VMC_Mode(0.0f);//HACK：此项与状态机切换边界需和LQR起摆配合效果会好?


    //注：关节力矩映射与 8009p 发送已统一由 Chassis_Output() 处理
    Leg_Output_Enable = true;




    //再实现机体的自救



}


void Class_Chassis::NORMAL_LQR_BALANCE_Control()
{
    //HACK：相关数据初始化写在状态转移函数中






    // if (FS_I6X.Get_Ibus_msg(5) >= 1751)//下拨SWB拨杆启动腿长控制
    // {
    //     //theta_polar = Math_Int_To_Float(FS_I6X.Get_Ibus_msg(3),1000,2000,3.925f,5.495f);
    //
    //     //暂时注释掉，先测试定腿长LQR
    //     // Foot_left.Set_L_des(Math_Int_To_Float(FS_I6X.Get_Ibus_msg(2),1000,2000,0.125f,0.330f));
    //     // Foot_right.Set_L_des(Math_Int_To_Float(FS_I6X.Get_Ibus_msg(2),1000,2000,0.125f,0.330f));
    //
    //
    //
    //     // //HACK:测试VMC时用
    //     // Foot_left.Set_leg_swing_torque( Math_Int_To_Float(FS_I6X.Get_Ibus_msg(3),1000,2000,-5.125f,5.125f) );
    //     // Foot_right.Set_leg_swing_torque( Math_Int_To_Float(FS_I6X.Get_Ibus_msg(3),1000,2000,-5.125f,5.125f) );
    //
    //
    // }


    // //HACK：临时debug用
    // if ( fabs(Foot_left.Get_phi()) >1.15f || fabs(Foot_right.Get_phi()) >1.15f )
    // {
    //     safe_flag = 1;
    // }//安全保护
    // //HACK：未完整获取电机数据之前会直接被赋值为1？
    // //fabs(Motor_Chassis_Right.Get_Now_Omega()) > 40.0f || fabs(Motor_Chassis_Left.Get_Now_Omega()) > 40.0f
    //
    // if (FS_I6X.Get_Ibus_msg(6) >= 1751)
    // {
    //     safe_flag = 0;
    // }
    //复位按钮






        // if (FS_I6X.Get_Ibus_msg(4) >= 1751 && state_change_flag == 1)//下拨SWA启动轮毂电机力矩控制
        // {
            //HACK：对转向的控制实现可以优化一下，此外包括传参的参数常量化等
            // Motor_Chassis_Left.Set_Hub_Torque( - (Math_Int_To_Float(FS_I6X.Get_Ibus_msg(1),1000,2000,-10.0f,+10.0f) + Math_Int_To_Float(FS_I6X.Get_Ibus_msg(0),1000,2000,-10.0f,+10.0f)) );
            // Motor_Chassis_Right.Set_Hub_Torque( Math_Int_To_Float(FS_I6X.Get_Ibus_msg(1),1000,2000,-10.0f,+10.0f) - Math_Int_To_Float(FS_I6X.Get_Ibus_msg(0),1000,2000,-10.0f,+10.0f) );

    Chassis_Hight_des = Math_Int_To_Float(FS_I6X.Get_Ibus_msg(2),1000,2000,0.12f,0.33f);

    // if ( fabs(0-Roll)>0.00852f)//大约0.5°死区
    // {
        Roll_fine = Roll_fine_kp * (0-Roll) - Roll_fine_kd * Roll_dot;//稳定在0度,roll轴的PD补偿
    // }else
    // {
    //     Roll_fine = 0.0f;
    // }//死区设置

    //HACK：安全限幅
    Chassis_Hight_des_left = Chassis_Hight_des + Roll_fine;
    Chassis_Hight_des_right = Chassis_Hight_des - Roll_fine;
    Math_Constrain(&Chassis_Hight_des_left,0.12f,0.33f);
    Math_Constrain(&Chassis_Hight_des_right,0.12f,0.33f);

    Foot_left_VMC.Set_L_des(Chassis_Hight_des_left);
    Foot_right_VMC.Set_L_des(Chassis_Hight_des_right);
    Foot_LQR.Set_L_des_VMC(Chassis_Hight_des);//HACK：与roll轴控制时的解耦


    Yaw_dot_des = Math_Int_To_Float(FS_I6X.Get_Ibus_msg(0),1000,2000,+8.0f,-8.0f);//HACK：达不到这个目标值？
    //左转Yaw角度正增长

    Yaw_dot_fine =  Yaw_dot_fine_kp * (Yaw_dot_des - Yaw_dot);//HACK:纯P补偿

Math_Constrain(&Yaw_dot_fine,-4.0f,4.0f);//输出限幅
    if (fabs(Motor_Chassis_Left.Get_Now_Filter_Omega()) >30.0f || fabs(Motor_Chassis_Right.Get_Now_Filter_Omega()) >30.0f)
    {
        Yaw_dot_fine = 0.0f;
    }//HACK:临时限制

    //后续最好清0
            Motor_Chassis_Left.Set_Hub_Torque_fine( - (- Yaw_dot_fine) );
    //HACK：括号外第一个负号表示输出力矩的取反，左右轮转向统一
            Motor_Chassis_Right.Set_Hub_Torque_fine(  + Yaw_dot_fine );


            Foot_LQR.Set_p_dot_des(Math_Int_To_Float(FS_I6X.Get_Ibus_msg(1),1000,2000,-2.0f,+2.0f));//此处输入线速度速m/s

            // //HACK:摩擦前馈？
            // //HACK:速度限制？
            Motor_Chassis_Left.Set_Hub_Torque_LQR( -Foot_LQR.Get_tau_w() * 0.5f  );//HACK：此处的速度方向分配方式可以优化
            Motor_Chassis_Right.Set_Hub_Torque_LQR( Foot_LQR.Get_tau_w() * 0.5f );//HACK:此处的速度补偿在函数定义中实现了

    Motor_Chassis_Left.Set_Hub_Torque(Motor_Chassis_Left.Get_Hub_Torque_LQR() + Motor_Chassis_Left.Get_Hub_Torque_fine());
    Motor_Chassis_Right.Set_Hub_Torque(Motor_Chassis_Right.Get_Hub_Torque_LQR() + Motor_Chassis_Right.Get_Hub_Torque_fine());

            //RTOS_1ms_Calculate_Callback();
            // Motor_Chassis_Left.RTOS_Calculate_Callback_debug();//HACK:滤波器的更新在此，位于 LQR 之后，导致天然晚一个周期？？
            // Motor_Chassis_Right.RTOS_Calculate_Callback_debug();//HACK：debug用，后续封装进入RTOS_1ms_Calculate_Callback()
            //注：滤波/电机回调已统一移至 Chassis_Output()

        // }else
        // {
        //     //置0，安全保护
        //     Motor_Chassis_Left.Set_Hub_Torque( 0 );//HACK：此处的速度方向分配方式可以优化
        //     Motor_Chassis_Right.Set_Hub_Torque( 0);
        //
        //     Motor_Chassis_Left.RTOS_Calculate_Callback();//HACK:滤波器的更新在此，位于 LQR 之后，导致天然晚一个周期？？
        //     Motor_Chassis_Right.RTOS_Calculate_Callback();//HACK：debug用，后续封装进入RTOS_1ms_Calculate_Callback()
        //
        //
        // }


    // if (FS_I6X.Get_Ibus_msg(5) >= 1751 && state_change_flag == 1 )//下拨SWB拨杆启动腿长控制
    // {

        // // //HACK:测试VMC时用
        // Foot_left.Set_leg_swing_torque( Math_Int_To_Float(FS_I6X.Get_Ibus_msg(3),1000,2000,-5.125f,5.125f) );
        // Foot_right.Set_leg_swing_torque( Math_Int_To_Float(FS_I6X.Get_Ibus_msg(3),1000,2000,-5.125f,5.125f) );


        Foot_left_VMC.Set_leg_swing_torque_LQR(Foot_LQR.Get_tau_leg() * 0.5f);
        Foot_right_VMC.Set_leg_swing_torque_LQR(Foot_LQR.Get_tau_leg() * 0.5f);




        //注：关节力矩映射已统一由 Chassis_Output() 处理

        // M8009p_1.RTOS_Send_Callback_debug();
        // M8009p_2.RTOS_Send_Callback_debug();//TODO：为什么直接调用类原版的Callback函数一样会触发通信丢失错误(超时）,Enable里的output被禁用的话就会导致单片机获得的电机状态是enable但实际已经丢失通信？
        // //TODO::达妙电机的回传数据似乎在上位机中不失能也可以收到，但为何这里不行？
        // M8009p_3.RTOS_Send_Callback_debug();
        // M8009p_4.RTOS_Send_Callback_debug();
        //DONE：2610161321：VMC的解算基本跑通


        //TODO::达妙电机的回传数据似乎在上位机中不失能也可以收到，但为何这里不行？
        //注：8009p 发送已统一由 Chassis_Output() 处理
        //DONE：2610161321：VMC的解算基本跑通
        Leg_Output_Enable = true;
    // }else
    // {
    //     Foot_LQR.Set_wheel_S(0);//HACK：临时用于清0里程计
    //
    //     Foot_left.Set_leg_swing_torque( 0 );
    //     Foot_right.Set_leg_swing_torque( 0 );
    //
    //     M8009p_1.Set_Control_Torque(0);
    //     M8009p_2.Set_Control_Torque(0);
    //
    //     M8009p_3.Set_Control_Torque( 0);
    //     M8009p_4.Set_Control_Torque( 0);
    //
    //     // M8009p_1.RTOS_Send_Callback();
    //     // M8009p_2.RTOS_Send_Callback();
    //     // //TODO::达妙电机的回传数据似乎在上位机中不失能也可以收到，但为何这里不行？
    //     // M8009p_3.RTOS_Send_Callback();
    //     // M8009p_4.RTOS_Send_Callback();
    //
    //     M8009p_1.CAN_Send_Exit();
    //     M8009p_2.CAN_Send_Exit();
    //     M8009p_3.CAN_Send_Exit();
    //     M8009p_4.CAN_Send_Exit();
    //
    //
    // }
}




void Class_Chassis::JUMPING_Control()
{
    Foot_LQR.Set_wheel_S(0);

    //HACK：死状态也显式清输出，避免 CAN 继续发送旧力矩
    Motor_Chassis_Left.Set_Hub_Torque(0);
    Motor_Chassis_Right.Set_Hub_Torque(0);
    Leg_Output_Enable = false;
}
void Class_Chassis::OFF_GROUND_Control()
{
    Foot_LQR.Set_wheel_S(0);

    //HACK：死状态也显式清输出，避免 CAN 继续发送旧力矩
    Motor_Chassis_Left.Set_Hub_Torque(0);
    Motor_Chassis_Right.Set_Hub_Torque(0);
    Leg_Output_Enable = false;
}
void Class_Chassis::UP_STAIRS_Control()
{
    Foot_LQR.Set_wheel_S(0);

    if (Foot_left_VMC.Get_phi() >= -0.7f && Foot_right_VMC.Get_phi() >= 0.7f)
    {

        Foot_left_VMC.Set_phi_des_VMC_Mode(-0.9f);
        Foot_right_VMC.Set_phi_des_VMC_Mode(-0.9f);
    }else
    {
        Foot_left_VMC.Set_phi_des_VMC_Mode(0.0f);
        Foot_right_VMC.Set_phi_des_VMC_Mode(0.0f);

        //HACK：上台阶退出条件（Count_Time > 2000 后回到 NORMAL）已集中到 FSM_Update()
    }


    //HACK:要记得调用后续这部分发送
    //3508的关断
    Motor_Chassis_Left.Set_Hub_Torque( 0 );//HACK：此处的速度方向分配方式可以优化
    Motor_Chassis_Right.Set_Hub_Torque( 0);

    //HACK:滤波器的更新在此，位于 LQR 之后，导致天然晚一个周期？？
    //HACK：debug用，后续封装进入RTOS_1ms_Calculate_Callback()
    //注：电机回调/8009p 发送已统一移至 Chassis_Output()
    Leg_Output_Enable = true;


}


void Class_Chassis::Chassis_State_Update()
{


    //VMC数据传入，TODO：部分与LQR共用的运动学解析数据应该解耦
    Foot_right_VMC.Set_theta1(M8009p_1.Get_Now_Angle() - 0.16802f);//DONE：202610152130为什么上位机读数值为0.246时此函数Get到的值为12.7几-0.016802:此前的Data_Prgress中的角度解析有误
    Foot_right_VMC.Set_theta2(M8009p_2.Get_Now_Angle() + 0.16802f);

    Foot_left_VMC.Set_theta1(-(M8009p_3.Get_Now_Angle() + 0.16802f));
    Foot_left_VMC.Set_theta2(-(M8009p_4.Get_Now_Angle() - 0.16802f));//HACK:此处临时用补偿和取反,此函数名是否需要再优化以防止误解为设置目标角度（实际只是将回传角度传入）

    Foot_right_VMC.Set_theta1_dot(M8009p_1.Get_Now_Omega());
    Foot_right_VMC.Set_theta2_dot(M8009p_2.Get_Now_Omega());
    Foot_left_VMC.Set_theta1_dot( - (M8009p_3.Get_Now_Omega()) );
    Foot_left_VMC.Set_theta2_dot( - (M8009p_4.Get_Now_Omega()) );


    Foot_right_VMC.VMC_Calculate();
    Foot_left_VMC.VMC_Calculate();//计算相关值，但未计算力矩

    //左右腿对称补偿
    Foot_right_VMC.Set_delta_leg_rl_phi( -( Foot_left_VMC.Get_phi() - Foot_right_VMC.Get_phi() ) *0.5f);
    Foot_right_VMC.Set_delta_leg_rl_phi_dot( -(Foot_left_VMC.Get_phi_dot() - Foot_right_VMC.Get_phi_dot() ) * 0.5f);
    Foot_left_VMC.Set_delta_leg_rl_phi(  ( Foot_left_VMC.Get_phi() - Foot_right_VMC.Get_phi() ) *0.5f);
    Foot_left_VMC.Set_delta_leg_rl_phi_dot(  (Foot_left_VMC.Get_phi_dot() - Foot_right_VMC.Get_phi_dot() ) * 0.5f);
    //HACK：解决剪刀腿问题,此处的赋值、调用逻辑需要优化//该项因为phi_dot的噪声较多所以引用阻尼D项时会导致疯？


    //LQR数据传入
    Foot_LQR.Set_theta(Pitch);//HACK：减去180.0f在该函数内部进行——关于归一化的逻辑设计
    Foot_LQR.Set_theta_dot(Pitch_dot);//Get_Gyro_X单位是弧度
    //HACK:传入数据在外部进行?

    Foot_LQR.Set_phi_dot( (Foot_left_VMC.Get_phi_dot() + Foot_right_VMC.Get_phi_dot() ) * 0.5f ) ;
    Foot_LQR.Set_phi( ( Foot_left_VMC.Get_phi() + Foot_right_VMC.Get_phi() ) *0.5f );//对称处理，状态平均
    //Foot_LQR.Set_wheel_speed( 0.5f * ( Motor_Chassis_Right.Get_Now_Omega() - Motor_Chassis_Left.Get_Now_Omega() ) );
    Foot_LQR.Set_wheel_speed( 0.5f * ( Motor_Chassis_Right.Get_Now_Filter_Omega() - Motor_Chassis_Left.Get_Now_Filter_Omega() ) );//卡尔曼滤波后的,车体前进时右轮原始数据为正
    //HACK：3508默认正方向为电机输出轴的逆时针方向
    //DONE：之前传入的速度方向错了导致一直在发散(............?)
    //HACK：注意滤波器的更新在下面的RTOS_Calculate_Callback中，会晚一个周期，TODO：考虑解耦？
    //HACK：此处的速度方向分配方式可以优化


    //注：LQR 计算移至状态转移之后，确保 On_Enter 重置的目标速度在接管首拍生效
    //注：VMC 关节力矩映射已统一移至 Chassis_Output()，确保在控制层写入 L_des/leg_swing_torque_LQR 之后计算


    //填充决策层输入快照的派生量
    Input.Phi_Left = Foot_left_VMC.Get_phi();
    Input.Phi_Right = Foot_right_VMC.Get_phi();
    Input.Theta_Rad = Foot_LQR.Get_theta();
    Input.Theta_Deg = Input.Theta_Rad * 57.28623f;


    /*以上为数据更新及计算*///HACK:解耦





    /*以下为状态转移函数*/

    Chassis_FSM.RTOS_Calculate_Callback();//原状态转移函数应在处，HACK：现在暂时用于状态进入后的时间计时，实际状态转移在FSM_Updata

//HACK:目前的断控需要与FS_I6X 的失控保护配合

    //HACK：状态转移已集中到 FSM_Update()（唯一 Set_Status 入口）。
    //      原安全/起摆/人控分支按其语义拆分到决策层 switch：
    //      - 超限检测：|phi|>phi_relative_limit 或 |theta|>15°
    //      - 起摆：Init_flag==0 时先进入 SELF_RESCUE 归位
    //      - 人控：ch6 为总使能，ch5 为平衡/腿长使能
    FSM_Update();

    //状态转移完成后计算 LQR，确保 On_Enter 中重置的 p/p_dot_des 生效
    Foot_LQR.LQR_Calculate();


    // //HACK:优化状态机转移逻辑
    // if (fabs(Foot_LQR.Get_tau_leg() * 0.5f) > 3.5f && Foot_LQR.Get_phi_use() < -0.30f && fabs(Foot_LQR.Get_p_dot()) < 10.0f
    //     && Chassis_FSM.Get_Now_Status_Serial() != Chassis_STATE_UP_STAIRS && state_change_flag == 1)
    // {
    //     // //HACK:需要先清空一下所有状态
    //     // IDLE_Control();//HACK:解耦
    //
    //     Chassis_FSM.Set_Status(Chassis_STATE_UP_STAIRS);//
    //
    //     //HACK:相关参数初始化
    //     Foot_right_VMC.Init(0.13f,130.0f,30.0f,-33.0f,10.0f,2.0f,VMC_Mode,25.15f,2.15f);
    //     Foot_left_VMC.Init(0.13f,130.0f,30.0f,-33.0f,10.0f,2.0f,VMC_Mode,25.15f,2.15f);
    // }//上台阶状态机
}


/**
 * @brief 定时器计算函数
 *
 */
void Class_Chassis::RTOS_1ms_Calculate_Callback()//此为最终的函数外调用HACK:本函数目前未使用
{



    //Output();//HACK:



//此为最终的函数内部调用,HACK:本函数目前未使用，直接在其他函数中调用了下面的函数
    Motor_Chassis_Left.RTOS_Calculate_Callback();//轮毂电机
    Motor_Chassis_Right.RTOS_Calculate_Callback();
}
/**
 * @brief 输出层：统一完成 VMC 关节力矩映射与所有电机回调
 * @note 本次只做结构整合，不新增限幅/斜坡/混控/失联门控
 */
void Class_Chassis::Chassis_Output()
{
    //先将虚拟腿指令映射为关节力矩（必须在控制层写入 L_des/leg_swing_torque_LQR 之后）
    Foot_left_VMC.VMC_Motor_tau_map();
    Foot_right_VMC.VMC_Motor_tau_map();//计算实际力矩输出

    //轮毂电机：滤波器更新与电流输出
    Motor_Chassis_Left.RTOS_Calculate_Callback();//HACK:滤波器的更新在此，位于 LQR 之后，导致天然晚一个周期？？
    Motor_Chassis_Right.RTOS_Calculate_Callback();//HACK：debug用，后续封装进入RTOS_1ms_Calculate_Callback()

    if (Leg_Output_Enable)
    {
        M8009p_1.Set_Control_Torque(Foot_right_VMC.Get_Motor_tau1());
        M8009p_2.Set_Control_Torque(Foot_right_VMC.Get_Motor_tau2());

        M8009p_3.Set_Control_Torque( - Foot_left_VMC.Get_Motor_tau1());
        M8009p_4.Set_Control_Torque( - Foot_left_VMC.Get_Motor_tau2());

        M8009p_1.RTOS_Send_Callback();
        M8009p_2.RTOS_Send_Callback();
        //TODO::达妙电机的回传数据似乎在上位机中不失能也可以收到，但为何这里不行？
        M8009p_3.RTOS_Send_Callback();
        M8009p_4.RTOS_Send_Callback();
        //DONE：2610161321：VMC的解算基本跑通
    }
    else
    {
        M8009p_1.Set_Control_Torque(0);
        M8009p_2.Set_Control_Torque(0);

        M8009p_3.Set_Control_Torque( 0);
        M8009p_4.Set_Control_Torque( 0);

        M8009p_1.CAN_Send_Exit();
        M8009p_2.CAN_Send_Exit();
        M8009p_3.CAN_Send_Exit();
        M8009p_4.CAN_Send_Exit();
    }
}
void Class_Chassis::Output()//HACK:功能与原有Callback中的output混淆？
{

// //注意轮子的实际正转速方向
//     Motor_Chassis_Left.Set_Target_Omega(Chassis_Omega_Left);
//     Motor_Chassis_Right.Set_Target_Omega(Chassis_Omega_Right);
}
