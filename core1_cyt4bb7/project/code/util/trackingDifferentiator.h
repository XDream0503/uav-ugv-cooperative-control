#ifndef _TRACKING_DIFFERENTIATOR_H_
#define _TRACKING_DIFFERENTIATOR_H_

/*
 * trackingDifferentiator - 韩京清跟踪微分器（TD）最小子集
 *
 * 从 common-algorithm-library 的 LADRC 只移植 TrackingDifferentiator + fhan 两项，
 * 不移植 LADRC/ESO/LSEF/fal/powf。用作 beaconNavigator 输出整形末级平滑（替代原一阶低通）：
 * 对已 Max clamp+slew+Min 的命令做二阶跟踪，输出 x1 平滑收敛到目标、x2 为其微分（本用途只取 x1）。
 *
 * 与原 LADRC 差异（有意）：Init/Reset 锚定 x1=value、x2=0，去掉原 firstFlag“首帧直接贴输入”
 * 行为——输出整形须从当前输出连续起步（复位=0），首帧不得跳到输入值造成阶跃。
 *
 * 全前台调用（cm_7_1 whileProcess，非 ISR），静态无动态内存。R/N 由调用方 clamp 后传入。
 */

typedef struct
{
    float r;   /* 快速因子（越大跟踪越快） */
    float h;   /* 离散步长（节拍秒） */
    float h0;  /* 滤波因子 = n * h */
    float x1;  /* 跟踪输出 */
    float x2;  /* 微分输出 */
} trackingDifferentiatorStruct;

/* 初始化：设 r/h/h0(=n*h)，锚定 x1=value、x2=0。 */
void trackingDifferentiatorInit(trackingDifferentiatorStruct* obj, float r, float h, float n, float value);

/* 仅刷新参数 r/h/h0(=n*h)，不动状态 x1/x2（供每拍热重载运行时 R/N）。 */
void trackingDifferentiatorSetParams(trackingDifferentiatorStruct* obj, float r, float h, float n);

/* 仅复位状态：x1=value、x2=0（不改参数）。 */
void trackingDifferentiatorReset(trackingDifferentiatorStruct* obj, float value);

/* 输入目标 v，推进一拍，返回跟踪输出 x1。 */
float trackingDifferentiatorUpdate(trackingDifferentiatorStruct* obj, float v);

#endif /* _TRACKING_DIFFERENTIATOR_H_ */
