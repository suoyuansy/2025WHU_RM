#ifndef _QUAT_EKF_H
#define _QUAT_EKF_H

#ifndef TRUE
#define TRUE 1 /**< boolean true  */
#endif

#ifndef FALSE
#define FALSE 0 /**< boolean fails */
#endif

#include "string.h"
#include "main.h"
#include "math.h"
#include "arm_math.h"


#define mat arm_matrix_instance_f32
#define Matrix_Init arm_mat_init_f32
#define Matrix_Add arm_mat_add_f32
#define Matrix_Subtract arm_mat_sub_f32
#define Matrix_Multiply arm_mat_mult_f32
#define Matrix_Transpose arm_mat_trans_f32
#define Matrix_Inverse arm_mat_inverse_f32

#ifndef user_malloc
#ifdef _CMSIS_OS_H
#define user_malloc pvPortMalloc
#else
#define user_malloc malloc
#endif
#endif

//卡尔曼滤波结构体
typedef struct kf_t
{
    float *FilteredValue; //滤波后的值指针
    float *MeasuredVector; //量测向量指针
    float *ControlVector; //控制向量指针

    uint8_t xhatSize; //状态向量大小
    uint8_t uSize; //控制向量大小
    uint8_t zSize; //量测向量大小
 
    uint8_t UseAutoAdjustment;  //是否使用自动调节
    uint8_t MeasurementValidNum; //有效量测数量

    uint8_t *MeasurementMap;      //量测与状态的关系
    float *MeasurementDegree;     // 量测值对应H矩阵元素值 elements of each measurement in H
    float *MatR_DiagonalElements; // 量测方差 variance for each measurement
    float *StateMinVariance;      //  最小方差 避免方差过度收敛 suppress filter excessive convergence
    uint8_t *temp; //临时变量指针

    // 配合用户定义函数使用，作为标志位用于判断是否要跳过标准KF中五个环节中的任意一个环节
    uint8_t SkipEq1, SkipEq2, SkipEq3, SkipEq4, SkipEq5;

    // 定义矩阵结构体 mat 包含行、列及指针变量 definiion of struct mat: rows & cols & pointer to vars
    mat xhat;      // x(k|k)
    mat xhatminus; // x(k|k-1)
    mat u;         // control vector u
    mat z;         // measurement vector z
    mat P;         // covariance matrix P(k|k)
    mat Pminus;    // covariance matrix P(k|k-1)
    mat F, FT;     // state transition matrix F FT
    mat B;         // control matrix B
    mat H, HT;     // measurement matrix H
    mat Q;         // process noise covariance matrix Q
    mat R;         // measurement noise covariance matrix R
    mat K;         // kalman gain  K
    mat S, temp_matrix, temp_matrix1, temp_vector, temp_vector1;

    int8_t MatStatus; //矩阵状态

    // 用户定义函数指针，可以替换或扩展基准KF功能
    void (*User_Func0_f)(struct kf_t *kf);
    void (*User_Func1_f)(struct kf_t *kf);
    void (*User_Func2_f)(struct kf_t *kf);
    void (*User_Func3_f)(struct kf_t *kf);
    void (*User_Func4_f)(struct kf_t *kf);
    void (*User_Func5_f)(struct kf_t *kf);
    void (*User_Func6_f)(struct kf_t *kf);

    // 矩阵存储空间指针
    float *xhat_data, *xhatminus_data;
    float *u_data;
    float *z_data;
    float *P_data, *Pminus_data;
    float *F_data, *FT_data;
    float *B_data;
    float *H_data, *HT_data;
    float *Q_data;
    float *R_data;
    float *K_data;
    float *S_data, *temp_matrix_data, *temp_matrix_data1, *temp_vector_data, *temp_vector_data1;
} KalmanFilter_t;

//四元数扩展卡尔曼滤波惯性导航系统结构体
typedef struct
{
    uint8_t Initialized; //系统是否已经初始化
    KalmanFilter_t IMU_QuaternionEKF; //IMU四元数扩展卡尔曼滤波器
    uint8_t ConvergeFlag; //滤波器收敛标志
    uint8_t StableFlag; //系统稳定标志
    uint64_t ErrorCount; //错误计数
    uint64_t UpdateCount;  //更新计数

    float q[4];        // 四元数估计值
    float GyroBias[3]; // 陀螺仪零偏估计值

    float Gyro[3]; //陀螺仪原始数据
    float Accel[3]; //加速度计原始数据

    float OrientationCosine[3]; //方向余弦

    float accLPFcoef; //加速度低通滤波计数
    float gyro_norm; //陀螺仪数据范数
    float accl_norm; //加速度计数据范数
    float AdaptiveGainScale; //自适应增益缩放因子

    float Roll;
    float Pitch;
    float Yaw;

    float YawTotalAngle; //偏航总角度

    float Q1; // 四元数更新过程噪声
    float Q2; // 陀螺仪零偏过程噪声
    float R;  // 加速度计量测噪声

    float dt; // 姿态更新周期
    mat ChiSquare; //卡方分布矩阵
    float ChiSquare_Data[1];      // 卡方检验检测函数
    float ChiSquareTestThreshold; // 卡方检验阈值
    float lambda;                 // 渐消因子

    int16_t YawRoundCount;//偏航角度盘绕计数

    float YawAngleLast;//上一次偏航角度
} QEKF_INS_t;



#endif