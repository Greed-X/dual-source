/* ================================================================================
File name:       PI.H
=================================================================================== */

#ifndef __PI_H__
#define __PI_H__

/* 如果工程里没有其他地方包含 IQmath 头文件，就打开这一行 */
/* #include "IQmathLib.h" */

typedef struct
{
    _iq Ref;      /* Input: reference set-point */
    _iq Fbk;      /* Input: feedback */
    _iq Out;      /* Output: controller output */
    _iq Kp;       /* Parameter: proportional loop gain */
    _iq Ki;       /* Parameter: integral gain */
    _iq Umax;     /* Parameter: upper saturation limit */
    _iq Umin;     /* Parameter: lower saturation limit */
    _iq up;       /* Data: proportional term */
    _iq ui;       /* Data: integral term */
    _iq v1;       /* Data: pre-saturated controller output */
    _iq i1;       /* Data: integrator storage: ui(k-1) */
    _iq w1;       /* Data: saturation record */
} PI_CONTROLLER;


/* 单行默认初始化宏：避免多行宏续行问题 */
#define PI_CONTROLLER_DEFAULTS {(_iq)0, (_iq)0, (_iq)0, _IQ(1.0), _IQ(0.0), _IQ(1.0), _IQ(-1.0), _IQ(0.0), _IQ(0.0), _IQ(0.0), _IQ(0.0), _IQ(1.0)}


/* 普通 PI 控制器 */
static void PI_Run(PI_CONTROLLER *v)
{
    /* proportional term */
    v->up = _IQmpy(v->Kp, (v->Ref - v->Fbk));

    /* integral term */
    if (v->Out == v->v1)
    {
        v->ui = _IQmpy(v->Ki, v->up) + v->i1;
    }
    else
    {
        v->ui = v->i1;
    }

    v->i1 = v->ui;

    /* control output */
    v->v1  = v->up + v->ui;
    v->Out = _IQsat(v->v1, v->Umax, v->Umin);

    /* 可选：记录是否饱和 */
    /* v->w1 = (v->Out == v->v1) ? _IQ(1.0) : _IQ(0.0); */
}


/* 位置/角度 PI 控制器：误差回绕到 [-0.5, 0.5] pu */
static void PI_POS_Run(PI_CONTROLLER *v)
{
    /* proportional term 最短路径判断，防止回绕*/
    v->up = v->Ref - v->Fbk;

    if (v->up >= _IQ(0.5))
    {
        v->up -= _IQ(1.0);
    }
    else if (v->up <= _IQ(-0.5))
    {
        v->up += _IQ(1.0);
    }

    /* integral term */
    v->up = _IQmpy(v->Kp, v->up);//两者相乘

    if (v->Out == v->v1)
    {
        v->ui = _IQmpy(v->Ki, v->up) + v->i1;
    }
    else
    {
        v->ui = v->i1;
    }

    v->i1 = v->ui;

    /* control output */
    v->v1  = v->up + v->ui;
    v->Out = _IQsat(v->v1, v->Umax, v->Umin);//限幅v1

    /* 可选：记录是否饱和 */
    /* v->w1 = (v->Out == v->v1) ? _IQ(1.0) : _IQ(0.0); */
}


/* 编码器角度误差回绕 */
static int Encoder_Angle_Error_Calc(int v1, int v2)
{
    int diff = v1 - v2;

    if (diff >= 1250)
    {
        diff -= 2500;
    }
    else if (diff <= -1250)
    {
        diff += 2500;
    }

    return diff;
}


/* 保留原调用方式 */
#define PI_MACRO(v) PI_Run(&(v))
#define PI_POS_MACRO(v) PI_POS_Run(&(v))
#define Encoder_Angle_Error_Macro(v1, v2) Encoder_Angle_Error_Calc((v1), (v2))

#endif /* __PI_H__ */
