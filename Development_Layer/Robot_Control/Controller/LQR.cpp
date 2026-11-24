//
// Created by 谭恩泽 on 2025/10/23.
//

#include "LQR.h"

#include "drv_math.h"

//控制律: u = -K * x
void Class_LQR::LQR_Calculate()
{

  Math_Constrain(&p_dot_des, -2.5f,+2.5f);//HACK:底层限制 x m/s，外层传入时也有限制

  if (fabsf(tau_w) < 3.4f)          // HACK：饱和时停止积分（简单抗饱和），慢一拍，是否会导致在失控临界边缘控制效果下降？
  {
    p += (p_dot - p_dot_des) * D_t;
  }


  // if (fabsf(p_dot_des) < 0.01f)
  // {
  //   p = 0.0f;//HACK：杆位回中时一直清0，位置控制就失效了
  // }
  //Math_Constrain(&p, -0.80f, 0.80f); //积分限幅




  WBR_K_from_L(L_des_VMC, K);
  //Math_Constrain(&phi_fine, -0.34889f- 0.17444f * 0.8f,+0.34889f- 0.17444f * 0.8f);//0.34889f对应20° 0.52333f对应30°


  // p =0.0f;
//TODO：打滑检测，离地检测

  //TODO：HACK:注意数据更新的延迟？

  //HACK:注意当前phi部分需要转换为世界坐标系？注意转换是否正确
  // 状态量预处理，K矩阵计算统一使用 *_use 变量，作为输入的LQR状态误差
  p_use = p;
  p_dot_use = (p_dot - p_dot_des);
  theta_use = (theta - theta_fine);//HACK:变量命名优化
  theta_dot_use = theta_dot;
  phi_use = (phi - ( theta - theta_fine) - phi_fine);
  phi_dot_use = (phi_dot - theta_dot);

  tau_w   = -K[0][0]*p_use - K[0][1]*p_dot_use - K[0][2]*theta_use - K[0][3]*theta_dot_use - K[0][4]*phi_use - K[0][5]*phi_dot_use;
  tau_leg = -K[1][0]*p_use - K[1][1]*p_dot_use - K[1][2]*theta_use - K[1][3]*theta_dot_use - K[1][4]*phi_use - K[1][5]*phi_dot_use;
//状态量单位全部按 SI 单位定义

  //HACK：3.5f左右是单轮的限制，双轮实际应该有6-7
  Math_Constrain(&tau_w,-7.0f,7.0f);
  Math_Constrain(&tau_leg,-35.0f,35.0f);
  //HACK限幅在这里统一做？

}

//XXX:注意输出值的方向和大小（平均分配到两条腿上？）
//TODO:LQR 假设 x=0 是平衡点。实车上：
// Get_Pitch() 直立时约为 180°（你现在的 double -180 说明它就在 180 附近），需要标定 theta_eq；
// 站立时 VMC 的 phi 不一定正好为 0，需要标定 phi_eq。
// 否则控制器在“静止”时会输出一个常值力矩。建议：