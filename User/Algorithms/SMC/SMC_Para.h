#ifndef SMC_PARA_H
#define SMC_PARA_H

/**
 * @brief 滑模控制器参数
 */
struct SMC_Para_t
{
    float c = 0.0f;               // 滑模面系数
    float k = 0.0f;               // 线性趋近项系数
    float q = 0.0f;               // 误差幂指数分子
    float p = 0.0f;               // 误差幂指数分母
    float u_max = 0.0f;           // 输出绝对值上限，0 表示不限幅
    float j = 0.0f;               // 被控对象等效惯量或输入增益倒数
    float epsilon = 0.0f;         // 切换趋近项系数
    float error_epsilon = 0.0f;   // 误差正则化阈值
    float d_t = 0.001f;           // 控制周期，单位 s
    float boundary_layer = 0.0f;  // 饱和函数边界层，0 表示使用符号函数
    float k_acc = 0.0f;           // 目标加速度增益
};

#endif  // SMC_PARA_H
