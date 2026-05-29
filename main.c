/* ============================================================================
 * M新动力   DSP28377D 电机例程（基于TI官方例程改进，在开发板上可直接运行）
 * 硬件组成：DSP28377D开发板 + 电机驱动板 + 伺服电机
 * P203接电机1  P204接电机2  P205接电机3
 * P203可以用驱动板可调电阻调速，
 * 如果不接P203而接P204.P205的话，电机调试需要从控制板的可调电阻上调速
 *
 * 硬件配置（重点）：DSP28377控制板有上角的P6排针的右侧  3V3  DIS_245需要接上跳线帽（跳线帽方向为上下短接）
 *                   DSP28377控制板的左下角，J1的 CANB_RX跳线帽需要取下
 *                   DSP28377控制板的左上的J17， EN_U20  AIN15 共计2个跳线帽插上（跳线帽方向为上下短接）
 *                   J16 J15 上的跳线帽都不接（若需要，请仔细核对原理图是否与电机控制有冲突）
 *
 * ------------------------//双闭环程序测试方法------------------------------------------------------
1, C1函数，判断按键S1， 正转，反转，停止三个状态
2，可调电阻调速
 *
 * 注意：本例程未对母线电压判断，上电顺序建议如下
 *   如果DSP的5V不是通过JP2连接到驱动板：  驱动板24V--->经过隔离的220V---> DSP的5V
 *   如果DSP的通过JP2连接到驱动板取电5V：  驱动板24V--->复位DSP，2秒内通电----> 经过隔离的220V
 *
 *
 * 程序匹配修改：
 *      qep1.LineEncoder = 2500; 设定编码器线数
 *      #define POLES  	8        极数（极对数乘以2，一般工控电机极对数为4，所以极数为8）
 *      选择对应的位置环pi参数
 *
 * P203接电机驱动板，硬件分配：
 *    电流采样IfbU  D3
 *            IfbV  D1
*    可调电阻IR_AD  AIN15
*
 *


 ------------------------//位置闭环的PI给定，依据具体电机对应----------
//48V 200W PMSM 低压60电机的位置环PI参数
//    pi_pos.Kp =   _IQ(10.0);
//    pi_pos.Ki =   _IQ(0.0000003);
//    pi_pos.Umax = _IQ(1.0);
//    pi_pos.Umin = _IQ(-1.0);

//220V 200W PMSM 60电机的位置环PI参数
    pi_pos.Kp =   _IQ(2.0);
    pi_pos.Ki =   _IQ(0.0000003);
    pi_pos.Umax = _IQ(1.0);
    pi_pos.Umin = _IQ(-1.0);



//以下为官方注释，有所修改，仅参考看，不做程序依据
System Name:  	IDDK PMSM Servo Control

File Name:	  	IDDK_PM_Servo_F2837x.C

Target:			Rev 1.3 of the F2837x control card

Mother board :  Industrial Drive Development Kit - IDDK - R2.2.1

Author:			C2000 Systems Lab, 06th Novemeber 2015

Description:	Project uses the following ISRs
				1. Resolver ISR triggered by ADC INT, this is defined as the
				     high priority interrupt and runs at 160Khz
				2. Inverter ISR rate is 10Khz and is triggered by EPM11,
				     reason to choose EPWM11 is because of the SD reading
				     EPWM11 provides periodic sync resets to the SDFM module,
				     after each reset the SDFM data is ready after 3 OSRs and
				     needs to be read immediately.
				3. SPI ISR --> for EnDAT and BiSS position encoder interface

===========================================================================  */
//----------------------------------------------------------------------------------
//  Copyright Texas Instruments �2004-2015
//----------------------------------------------------------------------------------
//  Revision History:
//  v1.0 - Initial Release
//  v2.0 - Addition of EnDAT absolute encoder interface library and code
//       - Addition of BiSS-C encoder interfce library and code
//       - Bug fix in over current protection algorithm
//         - new variable 'curLimit' added, which the user can set up at actuals
//           set to 10.0 if protection needed at 10A
//       - Default code set for COLD control GND configuration
//           (SHUNT currents and voltages can be sensed in HOT config only)
//       - device support library changed from v150 to v170
//         - TrigRegs changed to SyncSocRegs
//
//----------------------------------------------------------------------------------
//  Date	  | Description / Status
//----------------------------------------------------------------------------------
// 4 Nov 2015  - Example project for PM BiSS-C Library Usage
//----------------------------------------------------------------------------------


/**********************************************************************************
 * Peripheral functions:
   EPWMs
		- EPWM1, EPWM2, EPWM3 ---> Inverter PWMs for phases A, B, C
		- EPWM5  ---> clk for Sigma Delta
		- EPWM6  ---> Resolver feedback sampling @ 160KHz
		- EPWM11 ---> sync SD filter windows with motor control PWMs
		- EPWM4  ---> Not available for users if EnDAT / BiSS interface is active

	SPIs
		- SPIB  ---> Not available for users if EnDAT / BiSS interface is active

	Analog to Digital Conversion channels
	  ADC A4/C+  --->  Ifb-SV
	  ADC B4/C+  ---> Ifb-SW
	  ADC A2/C+  ---> LEM V
	  ADC B2/C+  ---> LEM W
	  ADC D1     ---> R_SIN
	  ADC C1     ---> R_COS
	  ADC C3     ---> Vfb-U
	  ADC A3     ---> Vfb-V
	  ADC B3     ---> Vfb-W
	  ADC B0     ---> Vfb-Bus

	 Analog Signals brought in but not sampled
	  ADC C2/C+  ---> Ifb-SU
	  ADC A5     --->
	  ADC C0/C+  ---> SC-A2
	  ADC D0/C+  ---> SC-B2
	  ADC D2/C+  ---> SC-R

	  DAC-A  ---> Resolver carrier excitation
	  DAC-B  ---> General purpose display
	  DAC-C  ---> General purpose display

 ********************************************************************************
 */
// Include header files used in the main function
// define float maths and then include IQmath library

#include "IDDK_PM_Servo_F2837x-Settings.h"
#include "sci_base.h"
#include "AD5328.h"
#include "iic.h"


#ifdef _FLASH
#pragma CODE_SECTION(MotorControlISR,"ramfuncs");
#pragma CODE_SECTION(ResolverISR,"ramfuncs");
#endif

#define SCIA_FIFO_EN 1   //图形软件设置，串口FIFO模式
#define DRAWLINE_CHECK 1 // 和校验设置为1 ， CRC为0

#define  LOOP_2 2 //双闭环
#define  LOOP_3 3//三闭环
#define LOOP_TYPE LOOP_2    //选择双闭环 或者 三闭环


//###############################################################################
//三电机控制
#define MOTOR1 1
#define MOTOR2 2
#define MOTOR_DUAL 3
#define MOTOR_TYPE MOTOR_DUAL

//###############################################################################
//选择有传感器速度闭环 或者 无感运行
#define  SENSOR_ON   1
#define  SENSOR_OFF  2    //三菱IPM隔离驱动板暂不支持无感模式
#define SENSOR_TYPE SENSOR_ON //选择有感或者无感控制
char keyVal;
int16 ADC_speed = 600;          //ADC原始值换做设定速度值
int16 KEY_speed = 600;          //按键设定速度值
int16 Set_speed;               //设定速度值
char speedSorce =0;             //设定速度来源  0--可调电阻；  1--S1,S2,S3按键设定,
_iq  SpeedRefLast,SpeedRefTemp ;//上一次可调电阻设定速度值，临时设定值
_iq  SpeedRefLast2,SpeedRefTemp2 ;//上一次可调电阻设定速度值，临时设定值
_iq  SpeedRefLast3,SpeedRefTemp3 ;//上一次可调电阻设定速度值，临时设定值

_iq  EncoderError=0;
_iq  PU_EncoderError=0;

Uint16  sensorOnHighSpeed  =  3000;
Uint16  sensorOnLowSpeed  =   300;

void InitKEY(void);
void scanKey(void);
void DrawLine(void);  //输出波形设定
//S2--S6 在TM1650扫描下的返回键码值
#define S2_CODE 0x44
#define S3_CODE 0x4C
#define S4_CODE 0x54
#define S5_CODE 0x5C
#define S6_CODE 0x64

#define S1_CODE 0x00//S1为独立按键，按下为 0x00

//独立按键S1
#define S1GPIO GPIO61
#define S1MUX GpioCtrlRegs.GPBMUX2.bit.S1GPIO
#define S1DIR GpioCtrlRegs.GPBDIR.bit.S1GPIO
#define S1PUD GpioCtrlRegs.GPBPUD.bit.S1GPIO
#define S1QSEL GpioCtrlRegs.GPBQSEL2.bit.S1GPIO
#define rS1DAT()  GpioDataRegs.GPBDAT.bit.S1GPIO

//自定义变量和函数
typedef enum
{
  STOP=0,  //停止
  CCW=1,  //顺时针
  CW=2    //逆时针
}MOTOR_DIR;

char MotorDir = STOP;     //电机运行状态（顺时针转、逆时针转（仅有感支持）、停止）


#pragma INTERRUPT (ResolverISR, HPI)
#pragma INTERRUPT (MotorControlISR, LPI)

// Prototype statements for functions found within this file.
interrupt void MotorControlISR(void);
interrupt void ResolverISR(void);
void DeviceInit();
void MemCopy();
void InitFlash();
void HVDMC_Protection(void);
void PWM_1ch_UpDwnCnt_CNF(int16 n, Uint16 period, int16 db);
void PWM_1ch_UpCnt_CNF(int16 n, Uint16 period);
void ConfigureADC(void);

// **********************************************************
// ********************* Functions **************************
// **********************************************************
_iq refPosGen(_iq out);
_iq ramper(_iq in, _iq out, _iq rampDelta);

// State Machine function prototypes
//------------------------------------
// Alpha states
void A0(void);	//state A0
void B0(void);	//state B0
void C0(void);	//state C0

// A branch states
void A1(void);	//state A1
void A2(void);	//state A2
void A3(void);	//state A3

// B branch states
void B1(void);	//state B1
void B2(void);	//state B2
void B3(void);	//state B3

// C branch states
void C1(void);	//state C1
void C2(void);	//state C2
void C3(void);	//state C3

// Variable declarations
void (*Alpha_State_Ptr)(void);	// Base States pointer
void (*A_Task_Ptr)(void);		// State pointer A branch
void (*B_Task_Ptr)(void);		// State pointer B branch
void (*C_Task_Ptr)(void);		// State pointer C branch

// ****************************************************************************
// Variables for CPU control
// ****************************************************************************
// adc static cal
int *adc_cal;

// Used to indirectly access all EPWM modules
volatile struct EPWM_REGS *ePWM[] = {
		&EPwm1Regs,			//intentional: (ePWM[0] not used)
		&EPwm1Regs, &EPwm2Regs, &EPwm3Regs, &EPwm4Regs, &EPwm5Regs, &EPwm6Regs,
		&EPwm7Regs, &EPwm8Regs, &EPwm9Regs, &EPwm10Regs, &EPwm11Regs, &EPwm12Regs};


// Used to indirectly access eQEP module
volatile struct EQEP_REGS *eQEP[] =
 				  { &EQep1Regs,
 				  	&EQep1Regs,
					&EQep2Regs,
					&EQep3Regs,
				  };

int16	VTimer0[4];			// Virtual Timers slaved off CPU Timer 0 (A events)
int16	VTimer1[4]; 		// Virtual Timers slaved off CPU Timer 1 (B events)
int16	VTimer2[4]; 		// Virtual Timers slaved off CPU Timer 2 (C events)
int16	SerialCommsTimer;

// Default ADC initialization
int ChSel[16]   = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0};
int	TrigSel[16] = {5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5};
int ACQPS[16]   = {8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8};

//*********************** USER Variables *************************************
// Global variables used in this system
//****************************************************************************

// ****************************************************************************
// Variables for current measurement
// ****************************************************************************
// Offset calibration routine is run to calibrate for any offsets on the opamps
_iq offset_lemV,offset_lemV2,offset_lemV3,         // offset in LEM current V fbk channel @ 0A
    offset_lemW,offset_lemW2,offset_lemW3;         // offset in LEM current W fbk channel @ 0A

int16 OffsetCalCounter;


_iq K1 = _IQ(0.998),		  // Offset filter coefficient K1: 0.05/(T+0.05);偏移滤波器系数
    K2 = _IQ(0.001999);	      // Offset filter coefficient K2: T/(T+0.05);

typedef struct {
	float As;      // phase A
	float Bs;      // phase B
	float Cs;      // phase C
} CURRENT_SENSOR;

CURRENT_SENSOR current_sensor[3];

float curLimit = 8.0;

// CMPSS parameters for Over Current Protection
Uint16  clkPrescale = 20,
		sampwin     = 30,
		thresh      = 18,
		LEM_curHi   = LEM(8.0),
		LEM_curLo   = LEM(8.0),
		SHUNT_curHi = SHUNT(8.0),
		SHUNT_curLo = SHUNT(8.0);

// ****************************************************************************
// Flag variables
// ****************************************************************************
volatile Uint16 EnableFlag = FALSE;

Uint32 IsrTicker = 0;

Uint16 BackTicker = 0,
       lsw = 0,lsw2 = 0,lsw3 = 0,
       TripFlagDMC = 0,				//PWM trip status
       clearTripFlagDMC = 0,
       RunMotor = 0;

int    EnableResolverISR,  // not used
       Run_Delay,          // not used
       LedCnt1=0,
	   LedCnt2=0;

Uint16 SpeedLoopPrescaler = 10,      // Speed loop pre scalar
       SpeedLoopCount = 1;           // Speed loop counter
Uint16 SpeedLoopCount2 = 1;           // Speed loop counter
Uint16 SpeedLoopCount3 = 1;           // Speed loop counter

// ****************************************************************************
// Variables for Field Oriented Control
// ****************************************************************************
float32 T = 0.001/ISR_FREQUENCY;    // Samping period (sec), see parameter.h
_iq VdTesting = _IQ(0.0),			// Vd reference (pu)
    VqTesting = _IQ(0.10),			// Vq reference (pu)
    IdRef     = _IQ(0.0),			// Id reference (pu)
    IqRef     = _IQ(0.0),			// Iq reference (pu)
    SpeedRef  = _IQ(0.0);           // For Closed Loop tests

_iq VdTesting2 = _IQ(0.0),           // Vd reference (pu)
    VqTesting2 = _IQ(0.10),          // Vq reference (pu)
    IdRef2     = _IQ(0.0),           // Id reference (pu)
    IqRef2     = _IQ(0.0),           // Iq reference (pu)
    SpeedRef2  = _IQ(0.0);           // For Closed Loop tests

_iq VdTesting3 = _IQ(0.0),           // Vd reference (pu)
    VqTesting3 = _IQ(0.10),          // Vq reference (pu)
    IdRef3     = _IQ(0.0),           // Id reference (pu)
    IqRef3     = _IQ(0.0),           // Iq reference (pu)
    SpeedRef3  = _IQ(0.0);           // For Closed Loop tests

// Instance a few transform objects
CLARKE clarke1 = CLARKE_DEFAULTS;
PARK   park1   = PARK_DEFAULTS;
IPARK  ipark1  = IPARK_DEFAULTS;

CLARKE clarke2 = CLARKE_DEFAULTS;
PARK park2 = PARK_DEFAULTS;
IPARK ipark2 = IPARK_DEFAULTS;

CLARKE clarke3 = CLARKE_DEFAULTS;
PARK park3 = PARK_DEFAULTS;
IPARK ipark3 = IPARK_DEFAULTS;

// Instance PI(D) regulators to regulate the d and q  axis currents, speed and position
PIDREG3         pid_pos = PIDREG3_DEFAULTS;          // (optional - for eval)
PI_CONTROLLER   pi_pos  = PI_CONTROLLER_DEFAULTS;
PID_CONTROLLER	pid_spd = {PID_TERM_DEFAULTS, PID_PARAM_DEFAULTS, PID_DATA_DEFAULTS};
PI_CONTROLLER   pi_id   = PI_CONTROLLER_DEFAULTS;
PI_CONTROLLER   pi_iq   = PI_CONTROLLER_DEFAULTS;

PIDREG3         pid_pos2 = PIDREG3_DEFAULTS;          // (optional - for eval)
PI_CONTROLLER   pi_pos2  = PI_CONTROLLER_DEFAULTS;
PID_CONTROLLER  pid_spd2 = {PID_TERM_DEFAULTS, PID_PARAM_DEFAULTS, PID_DATA_DEFAULTS};
PI_CONTROLLER   pi_id2   = PI_CONTROLLER_DEFAULTS;
PI_CONTROLLER   pi_iq2   = PI_CONTROLLER_DEFAULTS;

PIDREG3         pid_pos3 = PIDREG3_DEFAULTS;          // (optional - for eval)
PI_CONTROLLER   pi_pos3  = PI_CONTROLLER_DEFAULTS;
PID_CONTROLLER  pid_spd3 = {PID_TERM_DEFAULTS, PID_PARAM_DEFAULTS, PID_DATA_DEFAULTS};
PI_CONTROLLER   pi_id3   = PI_CONTROLLER_DEFAULTS;
PI_CONTROLLER   pi_iq3   = PI_CONTROLLER_DEFAULTS;

//PID_CONTROLLER	pid_pos = {PID_TERM_DEFAULTS, PID_PARAM_DEFAULTS, PID_DATA_DEFAULTS};
//PI_CONTROLLER pi_spd = PI_CONTROLLER_DEFAULTS;

// Instance a PWM driver instance
//PWMGEN pwm1 = PWMGEN_DEFAULTS;

// Instance a Space Vector PWM modulator. This modulator generates a, b and c
// phases based on the d and q stationery reference frame inputs
SVGEN svgen1 = SVGEN_DEFAULTS;
SVGEN svgen2 = SVGEN_DEFAULTS;
SVGEN svgen3 = SVGEN_DEFAULTS;

// Instance a ramp controller to smoothly ramp the frequency
RMPCNTL rc1 = RMPCNTL_DEFAULTS;
RMPCNTL rc2 = RMPCNTL_DEFAULTS; // for speed
RMPCNTL rc3 = RMPCNTL_DEFAULTS; // for speed

//	Instance a ramp generator to simulate an Anglele
RAMPGEN rg1 = RAMPGEN_DEFAULTS;
RAMPGEN rg2 = RAMPGEN_DEFAULTS;
RAMPGEN rg3 = RAMPGEN_DEFAULTS;

//	Instance a phase voltage calculation
PHASEVOLTAGE volt1 = PHASEVOLTAGE_DEFAULTS;
PHASEVOLTAGE volt2 = PHASEVOLTAGE_DEFAULTS;
PHASEVOLTAGE volt3 = PHASEVOLTAGE_DEFAULTS;

// Instance a speed calculator based on Encoder position
SPEED_MEAS_QEP speed1 = SPEED_MEAS_QEP_DEFAULTS;
SPEED_MEAS_QEP speed1_2 = SPEED_MEAS_QEP_DEFAULTS;
SPEED_MEAS_QEP speed1_3 = SPEED_MEAS_QEP_DEFAULTS;

// Instance a QEP interface driver
QEP qep1 = QEP_DEFAULTS;  //电机1
QEP qep2 = QEP_DEFAULTS;  //电机2
QEP qep3 = QEP_DEFAULTS;  //电机3


// Variables for Position Sensor Suite
_iq posEncElecTheta[6],
    posEncMechTheta[6];

_iq posEncElecTheta2[6],
    posEncMechTheta2[6];

_iq posEncElecTheta3[6],
    posEncMechTheta3[6];

_iq  cntr=0,
	 alignCnt = 20000;
_iq  IdRef_start = _IQ(0.15),
	 IdRef_run   = _IQ(0.0);

_iq  cntr2=0,
     alignCnt2 = 20000;
_iq  IdRef_start2 = _IQ(0.15),
     IdRef_run2  = _IQ(0.0);

_iq  cntr3=0,
     alignCnt3 = 20000;
_iq  IdRef_start3 = _IQ(0.15),
     IdRef_run3  = _IQ(0.0);


// ============================================
// position reference generation test module
// ============================================
//设置位置闭环结构体定义
#define T_SCALE 1200            //10K 中断，1个单位为 0.0001秒
#define POS_NUM  7              //目标位置
typedef struct pos_Type{
    int16  cntr1;              //当前位置停留时间计数  （0.001秒为单位）
    int16  ptr1;               //目标位置切换计数
    int16  TimerCnt[POS_NUM];  //运行到目标位置后的停顿时间
    float Array[POS_NUM];      //目标位置设定
    float Speed[POS_NUM];     //改变 posArray[]数组里的位置变化，所需的速度设定，单位 RPM（转每分钟）
}
pos_info;

//位置的给定
pos_info posMotor={
        0,
        0,
        {2*T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,4*T_SCALE},//目标到达后电机停止的时间
        {0,        10,      -10,      30,      -10,     0,    -1},//位置，单位圈，正负代表正反转
        {60,      300,    300,    300,   300,   300,  300} //仅200W以下电机用； 速度，单位RPM（转每分钟）；注意速度和圈数的匹配;
};

pos_info posMotor2={
        0,
        0,
        {2*T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,4*T_SCALE},//目标到达后电机停止的时间
        {0,        10,      -10,      30,      -10,     0,    -1},//位置，单位圈，正负代表正反转
        {60,      300,    300,    300,   300,   300,  300} //仅200W以下电机用； 速度，单位RPM（转每分钟）；注意速度和圈数的匹配;
};

pos_info posMotor3={
        0,
        0,
        {2*T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,T_SCALE,4*T_SCALE},//目标到达后电机停止的时间
        {0,        10,      -10,      30,      -10,     0,    -1},//位置，单位圈，正负代表正反转
        {60,      300,    300,    300,   300,   300,  300} //仅200W以下电机用； 速度，单位RPM（转每分钟）；注意速度和圈数的匹配;
};

float Zpos=0.0,Zpos2=0.0,Zpos3=0.0;
// ============================================
// 位置信息生成
// ============================================
#define _usSamples 30
Uint32 posClaCnt=0;
float softStart=0.0,ftemp;
float refPosGen(float out)
{
//  float posSlewRate = 0.01;  //每次改变的位移量
    float in = posMotor.Array[posMotor.ptr1] - Zpos;

    //  out = ramper(in, out, posSlewRate); //直接改变位置方式

     //获取位置改变量（速度/60/1000）， 速度RPM/60 = 速度秒单位，再速度秒单位/1000次中断
    // 60的   解释：   将速度RPM（转每分钟转换为 秒单位）
    // 1000的 解释：   isr中中断频率10K,SpeedLoopPrescaler = 10次中断做一次位置闭环，故10K 除以 10 = 1000
    //out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667)); // 乘以 0.00001667 等同于 除以60除以1000； 以速度换算方式 改变位置

    if(fabs(out- softStart) < 0.7853)//缓启动
    {
        ftemp = (posMotor.Speed[posMotor.ptr1]*0.00001667)*sin(fabs(out- softStart)*2);
        if(ftemp < 0.001) ftemp = 0.001;
        out = ramper(in, out, ftemp);
    }
    else if(fabs(in-out)<0.39)  //缓停
    {
        if( (posMotor.Speed[posMotor.ptr1]*0.00001667) > fabs(in-out))
        {
            out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667));
        }
        else//sin缓停
        {
            out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667)*sin(fabs(in-out)*4));
        }
    }
    else
        out = ramper(in, out, (posMotor.Speed[posMotor.ptr1]*0.00001667));


    if (in == out)//如果设定位置运行完成
    {
        if (++posMotor.cntr1 > posMotor.TimerCnt[posMotor.ptr1])  //位置到达后电机停止，停止时间到达后进行下一个位置的切换
        {
    //      printf("\r\n停止角度 %ld",EQep1Regs.QPOSLAT);//QPOSCNT
            posMotor.cntr1 = 0;
            posMotor.ptr1++;
            if (posMotor.ptr1 >= POS_NUM) //切换新位置
                posMotor.ptr1 = 0;

            softStart = out;
        }
    }
    return (out);
}

// ****************************************************************************
// Extern functions and variables referred from resolver.c
// ****************************************************************************
extern void baseParamsInit(void);
extern void derivParamsCal(void);

extern RESOLVER_OUTPUT rslvrOut;

// ****************************************************************************
// Variables for Datalog module
// ****************************************************************************
float DBUFF_4CH1[200],
      DBUFF_4CH2[200],
      DBUFF_4CH3[200],
      DBUFF_4CH4[200],
      DlogCh1,
      DlogCh2,
      DlogCh3,
      DlogCh4;

// Create an instance of DATALOG Module
DLOG_4CH_F dlog_4ch1;

//*******************************************************************************

// ******************************************************************************
// CURRENT SENSOR SUITE
// - Reads motor current from inverter bottom leg SHUNT
// - Reads motor current from LEM flux gate current sensors connected to motor
//     phases V and W
// - Reads motor current from series shunt connected to motor using isolated
//     Sigma Delta Filter Module
// ******************************************************************************
#if BUILDLEVEL != LEVEL1
inline void currentSensorSuite()
{
	volatile int16 temp;  // temp variable used to avoid warning msgs

#if (CNGD == HOT)
	current_sensor[SHUNT_CURRENT_SENSE-1].As = (float)IFB_SV_PPB* ADC_PU_PPB_SCALE_FACTOR;
	current_sensor[SHUNT_CURRENT_SENSE-1].Bs = (float)IFB_SW_PPB* ADC_PU_PPB_SCALE_FACTOR;
	current_sensor[SHUNT_CURRENT_SENSE-1].Cs = -current_sensor[SHUNT_CURRENT_SENSE-1].As
			                                   -current_sensor[SHUNT_CURRENT_SENSE-1].Bs;
#endif

	current_sensor[LEM_CURRENT_SENSE-1].As   = (float)IFB_LEMV_PPB* ADC_PU_PPB_SCALE_FACTOR * LEM_TO_SHUNT;
	current_sensor[LEM_CURRENT_SENSE-1].Bs   = (float)IFB_LEMW_PPB* ADC_PU_PPB_SCALE_FACTOR * LEM_TO_SHUNT;
	current_sensor[LEM_CURRENT_SENSE-1].Cs   = -current_sensor[LEM_CURRENT_SENSE-1].As
			                                   -current_sensor[LEM_CURRENT_SENSE-1].Bs;

	return;
}
#endif

// ******************************************************************************
// POSITION ENCODER SUITE
// - Reads QEP
// - Decodes RESOLVER (core algo is available in resolver.lib)
// - Angles are normalised to the the range 0 to 0.99999 (1.0)
// ******************************************************************************
void posEncoderSuite(void)
{
// ----------------------------------
// lsw = 0 ---> Alignment Routine
// ----------------------------------
	if (lsw == 0)
	{
		// during alignment, assign the current shaft position as initial position
		EQep1Regs.QPOSCNT = 0;
		EQep1Regs.QCLR.bit.IEL = 1;  // Reset position cnt for QEP
	} // end if (lsw=0)

// ******************************************************************************
//    Detect calibration angle and call the QEP module
// ******************************************************************************
	// for once the QEP index pulse is found, go to lsw=2
	if(lsw==1)
	{

	}

	if (lsw!=0){
		QEP_MACRO(1,qep1);
	}

	// Reverse the sense of position if needed - comment / uncomment accordingly
	// Position Sense as is
	//posEncElecTheta[QEP_POS_ENCODER] = qep1.ElecTheta;
	//posEncMechTheta[QEP_POS_ENCODER] = qep1.MechTheta;

	// Position Sense Reversal
	posEncElecTheta[QEP_POS_ENCODER] = 1.0 - qep1.ElecTheta;
	posEncMechTheta[QEP_POS_ENCODER] = 1.0 - qep1.MechTheta;

	return;
}

void posEncoderSuite2(void)
{
// ----------------------------------
// lsw = 0 ---> Alignment Routine
// ----------------------------------
    if (lsw2 == 0)
    {
        // during alignment, assign the current shaft position as initial position
        EQep2Regs.QPOSCNT = 0;
        EQep2Regs.QCLR.bit.IEL = 1;  // Reset position cnt for QEP
    } // end if (lsw=0)

// ******************************************************************************
//    Detect calibration angle and call the QEP module
// ******************************************************************************
    // for once the QEP index pulse is found, go to lsw=2
    if(lsw2==1)
    {

    }

    if (lsw2!=0){
        QEP_MACRO(2,qep2);
    }

    // Reverse the sense of position if needed - comment / uncomment accordingly
    // Position Sense as is
    //posEncElecTheta[QEP_POS_ENCODER] = qep1.ElecTheta;
    //posEncMechTheta[QEP_POS_ENCODER] = qep1.MechTheta;

    // Position Sense Reversal
    posEncElecTheta2[QEP_POS_ENCODER] = 1.0 - qep2.ElecTheta;
    posEncMechTheta2[QEP_POS_ENCODER] = 1.0 - qep2.MechTheta;

    return;
}


void posEncoderSuite3(void)
{
// ----------------------------------
// lsw = 0 ---> Alignment Routine
// ----------------------------------
    if (lsw3 == 0)
    {
        // during alignment, assign the current shaft position as initial position
        EQep3Regs.QPOSCNT = 0;
        EQep3Regs.QCLR.bit.IEL = 1;  // Reset position cnt for QEP
    } // end if (lsw=0)

// ******************************************************************************
//    Detect calibration angle and call the QEP module
// ******************************************************************************
    // for once the QEP index pulse is found, go to lsw=2
    if(lsw3==1)
    {

    }

    if (lsw3!=0){
        QEP_MACRO(3,qep3);
    }

    // Reverse the sense of position if needed - comment / uncomment accordingly
    // Position Sense as is
    //posEncElecTheta[QEP_POS_ENCODER] = qep1.ElecTheta;
    //posEncMechTheta[QEP_POS_ENCODER] = qep1.MechTheta;

    // Position Sense Reversal
    posEncElecTheta3[QEP_POS_ENCODER] = 1.0 - qep3.ElecTheta;
    posEncMechTheta3[QEP_POS_ENCODER] = 1.0 - qep3.MechTheta;

    return;
}


//*****************************************************************************
//*****************************************************************************
//*****************************************************************************
//*****************************************************************************

void main(void)
{

	volatile int16 temp;

#ifdef _FLASH
// Copy time critical code and Flash setup code to RAM
// The  RamfuncsLoadStart, RamfuncsLoadEnd, and RamfuncsRunStart
// symbols are created by the linker. Refer to the linker files.
    memcpy(&RamfuncsRunStart, &RamfuncsLoadStart, (Uint32)&RamfuncsLoadSize);
#endif

	//  Initialize System Control:
	// PLL, WatchDog, enable Peripheral Clocks
	// This example function is found in the F28M3Xx_SysCtrl.c file.
	InitSysCtrl();

	// Only used if running from FLASH
	// Note that the variable FLASH is defined by the compiler

#ifdef _FLASH
// Call Flash Initialization to setup flash waitstates
// This function must reside in RAM
	InitFlash();	// Call the flash wrapper init function
#endif //(FLASH)

	// Clear all interrupts and initialize PIE vector table:

	// Disable CPU interrupts
	DINT;

	// Initialize the PIE control registers to their default state.
	// The default state is all PIE interrupts disabled and flags
	// are cleared.
	// This function is found in the F28M3Xx_PieCtrl.c file.
	InitPieCtrl();

	// Disable CPU interrupts and clear all CPU interrupt flags:
	IER = 0x0000;
	IFR = 0x0000;
	// Initialize the PIE vector table with pointers to the shell Interrupt
	// Service Routines (ISR).
	// This will populate the entire table, even if the interrupt
	// is not used in this example.  This is useful for debug purposes.
	// The shell ISR routines are found in F28M3Xx_DefaultIsr.c.
	// This function is found in F28M3Xx_PieVect.c.
	InitPieVectTable();

// Timing sync for background loops
// Timer period definitions found in device specific PeripheralHeaderIncludes.h
	CpuTimer0Regs.PRD.all =  10000;		// A tasks
	CpuTimer1Regs.PRD.all =  100000;		// B tasks
	CpuTimer2Regs.PRD.all =  500000;	// C tasks

// Tasks State-machine init
	Alpha_State_Ptr = &A0;
	A_Task_Ptr = &A1;
	B_Task_Ptr = &B1;
	C_Task_Ptr = &C1;


	//--------------M新动力------------
    InitKEY();
    MotorDir = 0;
    speedSorce =0;

// ****************************************************************************
// ****************************************************************************
// PWM Configuration
// ****************************************************************************
// ****************************************************************************

    // Initialize PWM module
	EALLOW;
	CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 0;

	// *****************************************
	// Inverter PWM configuration
	// ****************************************
	/* By default on soprano the PWM clock is divided by 2
	 * ClkCfgRegs.PERCLKDIVSEL.bit.EPWMCLKDIV=1
	 * Deadband needs to be 2.0us => 10ns*200=2us
	 */
	PWM_1ch_UpDwnCnt_CNF(1,INV_PWM_TICKS,200);
	PWM_1ch_UpDwnCnt_CNF(2,INV_PWM_TICKS,200);
	PWM_1ch_UpDwnCnt_CNF(3,INV_PWM_TICKS,200);

    PWM_1ch_UpDwnCnt_CNF(4,INV_PWM_TICKS,200);
    PWM_1ch_UpDwnCnt_CNF(5,INV_PWM_TICKS,200);
    PWM_1ch_UpDwnCnt_CNF(6,INV_PWM_TICKS,200);

    PWM_1ch_UpDwnCnt_CNF(7,INV_PWM_TICKS,200);
    PWM_1ch_UpDwnCnt_CNF(8,INV_PWM_TICKS,200);
    PWM_1ch_UpDwnCnt_CNF(9,INV_PWM_TICKS,200);

    // ********************************************************************
    //PWM 11 for syncing up the SD filter windows with motor control PWMs
    // ********************************************************************
    PWM_1ch_UpCnt_CNF(11,INV_PWM_TICKS);



	// configure 2 and 3 as slaves
	EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
	EPwm2Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
	EPwm2Regs.TBPHS.bit.TBPHS    = 2;
	EPwm2Regs.TBCTL.bit.PHSDIR   = TB_UP;

	EPwm3Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
	EPwm3Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
	EPwm3Regs.TBPHS.bit.TBPHS    = 2;
	EPwm3Regs.TBCTL.bit.PHSDIR   = TB_UP;

//	SyncSocRegs.SYNCSELECT.bit.EPWM4SYNCIN = 0; 	 //EPwm1SyncOut
	//Motor2
    EPwm4Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm4Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
    EPwm4Regs.TBPHS.bit.TBPHS    = 2;
    EPwm4Regs.TBCTL.bit.PHSDIR   = TB_UP;

    EPwm5Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm5Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
    EPwm5Regs.TBPHS.bit.TBPHS    = 2;
    EPwm5Regs.TBCTL.bit.PHSDIR   = TB_UP;

	EPwm6Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
	EPwm6Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
	EPwm6Regs.TBPHS.bit.TBPHS    = 2;
	EPwm6Regs.TBCTL.bit.PHSDIR   = TB_UP;

    //Motor3
    EPwm7Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm7Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
    EPwm7Regs.TBPHS.bit.TBPHS    = 2;
    EPwm7Regs.TBCTL.bit.PHSDIR   = TB_UP;

    EPwm8Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm8Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
    EPwm8Regs.TBPHS.bit.TBPHS    = 2;
    EPwm8Regs.TBCTL.bit.PHSDIR   = TB_UP;

    EPwm9Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;
    EPwm9Regs.TBCTL.bit.PHSEN    = TB_ENABLE;
    EPwm9Regs.TBPHS.bit.TBPHS    = 2;
    EPwm9Regs.TBCTL.bit.PHSDIR   = TB_UP;


    EPwm11Regs.TBCTL.bit.PHSEN  = TB_ENABLE;
    EPwm11Regs.TBPHS.bit.TBPHS  = 2;
    EPwm11Regs.TBCTL.bit.PHSDIR = TB_UP;
    EPwm11Regs.CMPC = EPwm11Regs.TBPRD - SDFM_TICKS*(OSR_RATE+1)*3/2;
    EPwm11Regs.CMPA.bit.CMPA = (SDFM_TICKS*(OSR_RATE+1)*3/2) + 500; // 500 is arbitrary
    EPwm11Regs.CMPD = 0;

//电机1 PWM
	InitEPwm1Gpio();
	InitEPwm2Gpio();
	InitEPwm3Gpio();

//Motor2
    InitEPwm4Gpio();
    InitEPwm5Gpio();
    InitEPwm6Gpio();

//Motor3
    InitEPwm7Gpio();
    InitEPwm8Gpio();
    InitEPwm9Gpio();

	EDIS;

// ****************************************************************************
// ****************************************************************************
//TODO ADC Configuration
// ****************************************************************************
// ****************************************************************************
    //Configure the ADC and power it up
	ConfigureADC();

	//Select the channels to convert and end of conversion flag
	//Current Measurements has multiple options

	EALLOW;

	// Analog signals that are sampled
	// Ifb-SV  ADC A4/C+
	// Ifb-SW  ADC B4/C+
	// LEM V   ADC A2/C+ -----更改为D1
	// LEM W   ADC B2/C+- ----更改为D4
	// R_SIN   ADC D1
	// R_COS   ADC C1
	// Vfb-U   ADC C3
	// Vfb-V   ADC A3
	// Vfb-W   ADC B3
	// Vfb-Bus ADC B0

	// Analog Signals brought in but not sampled
	// Ifb-SU  ADC C2/C+ (& A5 not used)
	// SC-A2   ADC C0/C+
	// SC-B2   ADC D0/C+
	// SC-R    ADC D2/C+
	// Bus Volt ADC B0

	// On piccolo 133ns for ACQPS
	// hencce ACQPS on soprano is 133/5~30

//M新动力ADC P203电机1接口重新分配修改
    //Ifv-U  -- D3
	AdcdRegs.ADCSOC0CTL.bit.CHSEL     = 3;    // SOC0 will convert pin D3
	AdcdRegs.ADCSOC0CTL.bit.ACQPS     = 30;   // sample window in SYSCLK cycles
	AdcdRegs.ADCSOC0CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
	// Configure PPB to eliminate subtraction related calculation
	AdcdRegs.ADCPPB1CONFIG.bit.CONFIG = 1;     // PPB is associated with SOC2
	AdcdRegs.ADCPPB1OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

    //Ifv-V  -- D1
	AdcdRegs.ADCSOC1CTL.bit.CHSEL     = 1;    // SOC1 will convert pin D1
	AdcdRegs.ADCSOC1CTL.bit.ACQPS     = 30;   // sample window in SYSCLK cycles
	AdcdRegs.ADCSOC1CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
	// Configure PPB to eliminate subtraction related calculation
	AdcdRegs.ADCPPB2CONFIG.bit.CONFIG = 1;     // PPB is associated with SOC2
	AdcdRegs.ADCPPB2OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

	//RG D15
	AdcdRegs.ADCSOC2CTL.bit.CHSEL     = 15;
	AdcdRegs.ADCSOC2CTL.bit.ACQPS     = 30;
	AdcdRegs.ADCSOC2CTL.bit.TRIGSEL   = 5;
	// Configure PPB to eliminate subtraction related calculation
	AdcdRegs.ADCPPB3CONFIG.bit.CONFIG = 0;
	AdcdRegs.ADCPPB3OFFCAL.bit.OFFCAL = 0;


//MOTOR2  M新动力ADC P204电机2接口重新分配修改
    //Ifv-U  -- C2 JZY修改PWM触发 PWM4?
    AdccRegs.ADCSOC0CTL.bit.CHSEL     = 2;//2;    // SOC0 will convert pin C2
    AdccRegs.ADCSOC0CTL.bit.ACQPS     = 30;   // sample window in SYSCLK cycles
    AdccRegs.ADCSOC0CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
    // Configure PPB to eliminate subtraction related calculation
    AdccRegs.ADCPPB1CONFIG.bit.CONFIG = 1;     // PPB is associated with SOC2
    AdccRegs.ADCPPB1OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

    //Ifv-V  -- C3
    AdccRegs.ADCSOC1CTL.bit.CHSEL     = 3;//3;    // SOC1 will convert pin C3
    AdccRegs.ADCSOC1CTL.bit.ACQPS     = 30;   // sample window in SYSCLK cycles
    AdccRegs.ADCSOC1CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
    // Configure PPB to eliminate subtraction related calculation
    AdccRegs.ADCPPB2CONFIG.bit.CONFIG = 1;     // PPB is associated with SOC2
    AdccRegs.ADCPPB2OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

//MOTOR3  M新动力ADC P205电机3接口重新分配修改
    //Ifv-U  -- A0
    AdcaRegs.ADCSOC0CTL.bit.CHSEL     = 0;    // SOC0 will convert pin
    AdcaRegs.ADCSOC0CTL.bit.ACQPS     = 30;   // sample window in SYSCLK cycles
    AdcaRegs.ADCSOC0CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
    // Configure PPB to eliminate subtraction related calculation
    AdcaRegs.ADCPPB1CONFIG.bit.CONFIG = 1;     // PPB is associated with SOC2
    AdcaRegs.ADCPPB1OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

    //Ifv-V  -- A1
    AdcaRegs.ADCSOC1CTL.bit.CHSEL     = 1;    // SOC1 will convert pin
    AdcaRegs.ADCSOC1CTL.bit.ACQPS     = 30;   // sample window in SYSCLK cycles
    AdcaRegs.ADCSOC1CTL.bit.TRIGSEL   = 5;    // trigger on ePWM1 SOCA/C
    // Configure PPB to eliminate subtraction related calculation
    AdcaRegs.ADCPPB2CONFIG.bit.CONFIG = 1;     // PPB is associated with SOC2
    AdcaRegs.ADCPPB2OFFCAL.bit.OFFCAL = 0;    // Write zero to this for now till offset ISR is run

	// ******************************************************
	// static analog trim for all ADCs (A, B, C and D)
	// *******************************************************
	adc_cal=(int*)0x0000743F;
	*adc_cal=0x7000;
	adc_cal=(int*)0x000074BF;
	*adc_cal=0x7000;
	adc_cal=(int*)0x0000753F;
	*adc_cal=0x7000;
	adc_cal=(int*)0x000075BF;
	*adc_cal=0x7000;

	// Setting up link from EPWM to ADC
	EPwm1Regs.ETSEL.bit.SOCASEL = ET_CTR_PRD; // Select SOC from counter at ctr = 0
	EPwm1Regs.ETPS.bit.SOCAPRD  = ET_1ST;     // Generate pulse on 1st even
	EPwm1Regs.ETSEL.bit.SOCAEN  = 1;          // Enable SOC on A group

	//JZY
//	EPwm4Regs.ETSEL.bit.SOCASEL = ET_CTR_PRD; // Select SOC from counter at ctr = 0
//	EPwm4Regs.ETPS.bit.SOCAPRD  = ET_1ST;     // Generate pulse on 1st even
//	EPwm4Regs.ETSEL.bit.SOCAEN  = 1;          // Enable SOC on A group

    EPwm11Regs.ETSEL.bit.INTSEL = ET_CTRU_CMPA;   // INT on PRD event
    EPwm11Regs.ETSEL.bit.INTEN  = 1;              // Enable INT
    EPwm11Regs.ETPS.bit.INTPRD  = ET_1ST;         // Generate INT on every event

	EDIS;

// ****************************************************************************


// ****************************************************************************
//电机1的QEP接口和 驱动板EN使能接口
// ****************************************************************************
    // Setup GPIO for QEP operation
	GPIO_SetupPinOptions(20, GPIO_INPUT, GPIO_SYNC);
	GPIO_SetupPinMux(20,0,1);

	GPIO_SetupPinOptions(21, GPIO_INPUT, GPIO_SYNC);
	GPIO_SetupPinMux(21,0,1);

	GPIO_SetupPinOptions(23, GPIO_INPUT, GPIO_SYNC);
	GPIO_SetupPinMux(23,0,1);

//	GPIO22/EN IPM
	GPIO_SetupPinOptions(22, GPIO_OUTPUT, GPIO_ASYNC);
	GPIO_SetupPinMux(22,0,0);

// ****************************************************************************
//电机2的QEP接口和 驱动板EN使能接口
// ****************************************************************************
    // Setup GPIO for QEP operation
    GPIO_SetupPinOptions(24, GPIO_INPUT, GPIO_SYNC);
    GPIO_SetupPinMux(24,0,2);

    GPIO_SetupPinOptions(25, GPIO_INPUT, GPIO_SYNC);
    GPIO_SetupPinMux(25,0,2);

    GPIO_SetupPinOptions(26, GPIO_INPUT, GPIO_SYNC);
    GPIO_SetupPinMux(26,0,2);

//  /EN IPM
    GPIO_SetupPinOptions(27, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(27,0,0);

// ****************************************************************************
//电机3的QEP接口和 驱动板EN使能接口
// ****************************************************************************
    // Setup GPIO for QEP operation
    GPIO_SetupPinOptions(62, GPIO_INPUT, GPIO_SYNC);
    GPIO_SetupPinMux(62,0,5);

    GPIO_SetupPinOptions(63, GPIO_INPUT, GPIO_SYNC);
    GPIO_SetupPinMux(63,0,5);

    GPIO_SetupPinOptions(65, GPIO_INPUT, GPIO_SYNC);
    GPIO_SetupPinMux(65,0,5);

//  7/EN IPM
    GPIO_SetupPinOptions(64, GPIO_OUTPUT, GPIO_ASYNC);
    GPIO_SetupPinMux(64,0,0);

// ****************************************************************************
// ****************************************************************************
// To profile use GPIO 42 and GPIO43 (gen purpose)
// ****************************************************************************
// ****************************************************************************
	//configure LED
//	GPIO_SetupPinOptions(16, GPIO_OUTPUT, GPIO_ASYNC);
//	GPIO_SetupPinMux(16,0,0);
//
//	GPIO_SetupPinOptions(17, GPIO_OUTPUT, GPIO_ASYNC);
//	GPIO_SetupPinMux(17,0,0);

	GPIO_SetupPinOptions(91, GPIO_OUTPUT, GPIO_ASYNC);
	GPIO_SetupPinMux(91,0,0);

// ****************************************************************************
// ****************************************************************************
// Paramaeter Initialisation
// ****************************************************************************
// ****************************************************************************

	// Init QEP parameters
    //qep1.LineEncoder = 2500; //增量编码器电机，需要和电机实际配置一致
    //qep1.LineEncoder = 1024; // 旋变
    qep1.LineEncoder = 2500; //24V 36V 100W 1250线编码器； 48V 220V 2500线
    qep1.MechScaler  = _IQ30(0.25/qep1.LineEncoder);
    qep1.PolePairs   = POLES/2;
    qep1.CalibratedAngle = 2654;
    QEP_INIT_MACRO(1,qep1)
    EQep1Regs.QEPCTL.bit.IEI = 0;        // disable POSCNT=POSINIT @ Index

    // 电机2  QEP参数初始化
    qep2.LineEncoder = 2500; //24V 36V 100W 1250线编码器； 48V 220V 2500线
    qep2.MechScaler  = _IQ30(0.25/qep2.LineEncoder);
    qep2.PolePairs   = POLES/2;
    qep2.CalibratedAngle = 2654;
    QEP_INIT_MACRO(2,qep2)
    EQep2Regs.QEPCTL.bit.IEI = 0;        // disable POSCNT=POSINIT @ Index

    // Motor3 电机3  QEP参数初始化
    qep3.LineEncoder = 2500; //24V 36V 100W 1250线编码器； 48V 220V 2500线
    qep3.MechScaler  = _IQ30(0.25/qep3.LineEncoder);
    qep3.PolePairs   = POLES/2;
    qep3.CalibratedAngle = 2654;
    QEP_INIT_MACRO(3,qep3)
    EQep3Regs.QEPCTL.bit.IEI = 0;        // disable POSCNT=POSINIT @ Index

    // Initialize the Speed module for speed calculation from QEP/RESOLVER
    speed1.K1 = _IQ21(1/(BASE_FREQ*T));
    speed1.K2 = _IQ(1/(1+T*2*PI*5));      // Low-pass cut-off frequency
    speed1.K3 = _IQ(1)-speed1.K2;
    speed1.BaseRpm = 120*(BASE_FREQ/POLES);//4500rpm

    speed1_2.K1 = _IQ21(1/(BASE_FREQ*T));
    speed1_2.K2 = _IQ(1/(1+T*2*PI*5));      // Low-pass cut-off frequency
    speed1_2.K3 = _IQ(1)-speed1_2.K2;
    speed1_2.BaseRpm = 120*(BASE_FREQ/POLES);

    speed1_3.K1 = _IQ21(1/(BASE_FREQ*T));
    speed1_3.K2 = _IQ(1/(1+T*2*PI*5));      // Low-pass cut-off frequency
    speed1_3.K3 = _IQ(1)-speed1_3.K2;
    speed1_3.BaseRpm = 120*(BASE_FREQ/POLES);

    // Initialize the RAMPGEN module
    rg1.StepAngleMax = _IQ(BASE_FREQ*T);
    rg2.StepAngleMax = _IQ(BASE_FREQ*T);
    rg3.StepAngleMax = _IQ(BASE_FREQ*T);

//24V 100W PMSM 60电机的位置环PI参数
//        pi_pos.Kp =   _IQ(8.0);
//        pi_pos.Ki =   _IQ(0.0000003);
//        pi_pos.Umax = _IQ(1.0);
//        pi_pos.Umin = _IQ(-1.0);

//48V 200W PMSM 低压60电机的位置环PI参数
    pi_pos.Kp =   _IQ(5.0);
    pi_pos.Ki =   _IQ(0.002);
    pi_pos.Umax = _IQ(6.0);
    pi_pos.Umin = _IQ(-6.0);//交叉耦合参数部分


    pi_pos2.Kp =   _IQ(10.0);
    pi_pos2.Ki =   _IQ(0.0000003);
    pi_pos2.Umax = _IQ(1.0);
    pi_pos2.Umin = _IQ(-1.0);//未使用位置控制

    pi_pos3.Kp =   _IQ(10.0);
    pi_pos3.Ki =   _IQ(0.0000003);
    pi_pos3.Umax = _IQ(1.0);
    pi_pos3.Umin = _IQ(-1.0);//未使用位置控制

//220V 200W PMSM 60电机的位置环PI参数
//    pi_pos.Kp =   _IQ(2.0);
//    pi_pos.Ki =   _IQ(0.0000003);
//    pi_pos.Umax = _IQ(1.0);
//    pi_pos.Umin = _IQ(-1.0);

    // Initialize the PID module for position (alternative option for eval)
    //MOTOR1
    pid_pos.Ref = 0;
    pid_pos.Fdb = 0;
    pid_pos.OutMin = _IQ(-0.5);
    pid_pos.OutMax = _IQ(0.5);
    pid_pos.Out = 0;

    pid_pos.Kp = 1.0;
    pid_pos.Ki = 0;
    pid_pos.Kd = 0;
    pid_pos.Kc = 0.9;

    pid_pos.Up1 = 0;
	pid_pos.Up  = 0;
	pid_pos.Ui  = 0;
	pid_pos.Ud  = 0;
	pid_pos.SatErr    = 0;
	pid_pos.OutPreSat = 0;

	//MOTOR2
	pid_pos2.Ref = 0;
	pid_pos2.Fdb = 0;
	pid_pos2.OutMin = _IQ(-0.5);
    pid_pos2.OutMax = _IQ(0.5);
    pid_pos2.Out = 0;

    pid_pos2.Kp = 1.0;
    pid_pos2.Ki = 0;
    pid_pos2.Kd = 0;
    pid_pos2.Kc = 0.9;

    pid_pos2.Up1 = 0;
    pid_pos2.Up  = 0;
    pid_pos2.Ui  = 0;
    pid_pos2.Ud  = 0;
    pid_pos2.SatErr    = 0;
    pid_pos2.OutPreSat = 0;

    //MOTOR3
    pid_pos3.Ref = 0;
    pid_pos3.Fdb = 0;
    pid_pos3.OutMin = _IQ(-0.5);
    pid_pos3.OutMax = _IQ(0.5);
    pid_pos3.Out = 0;

    pid_pos3.Kp = 1.0;
    pid_pos3.Ki = 0;
    pid_pos3.Kd = 0;
    pid_pos3.Kc = 0.9;

    pid_pos3.Up1 = 0;
    pid_pos3.Up  = 0;
    pid_pos3.Ui  = 0;
    pid_pos3.Ud  = 0;
    pid_pos3.SatErr    = 0;
    pid_pos3.OutPreSat = 0;

	//Initialization routine for endat operation - defined in endat.c
	//Configures the peripherals and enables clocks for required modules
	//Configures GPIO and XBar as needed for EnDat operation
	//Sets up the SPI peripheral in endat data structure and enables interrupt
#if POSITION_ENCODER==ENDAT_POS_ENCODER
	EnDat_Init();
	//Peforms cable propagation delay calculation.
	//This is required for long cable lengths and higher EnDat Clock frequencies
	//Function defined in endat.c

	EnDat_initDelayComp();

	//Switch to high frequency - 8.3MHz	(=200/4*ENDAT_RUNTIME_FREQ_DIVIDER)
	PM_endat22_setFreq(ENDAT_RUNTIME_FREQ_DIVIDER);
	DELAY_US(800L); 	//Delay 800us
	endat22Data.dataReady = 1;

#endif

#if POSITION_ENCODER==BISS_POS_ENCODER
	bissc_init();
	DELAY_US(800L); 	//Delay 800us
	bissc_data_struct.dataReady = 1;

#endif

// Initialize the PID module for speed
//	pid_spd.param.Kp=_IQ(1.0);
//	pid_spd.param.Ki=_IQ(0.001);
//	pid_spd.param.Kd=_IQ(0.0);
//	pid_spd.param.Kr=_IQ(1.0);
//	pid_spd.param.Umax=_IQ(0.95);
//	pid_spd.param.Umin=_IQ(-0.95);

	//M新动力
	pid_spd.param.Kp=_IQ(1.2);
	pid_spd.param.Ki= _IQ(T*SpeedLoopPrescaler/0.2);
	pid_spd.param.Kd=_IQ(0.5); //0.0
	pid_spd.param.Kr=_IQ(1.0);
	pid_spd.param.Umax=_IQ(0.95);
	pid_spd.param.Umin=_IQ(-0.95);

	pid_spd2.param.Kp=_IQ(1.2);
	pid_spd2.param.Ki= _IQ(T*SpeedLoopPrescaler/0.2);
	pid_spd2.param.Kd=_IQ(0.5); //0.0
	pid_spd2.param.Kr=_IQ(1.0);
	pid_spd2.param.Umax=_IQ(0.95);
	pid_spd2.param.Umin=_IQ(-0.95);

    pid_spd3.param.Kp=_IQ(1.2);
    pid_spd3.param.Ki= _IQ(T*SpeedLoopPrescaler/0.2);
    pid_spd3.param.Kd=_IQ(0.5); //0.0
    pid_spd3.param.Kr=_IQ(1.0);
    pid_spd3.param.Umax=_IQ(0.95);
    pid_spd3.param.Umin=_IQ(-0.95);

	// Init PI module for ID loop
//	pi_id.Kp   = _IQ(1.0);//_IQ(3.0);
//	pi_id.Ki   = _IQ(T/0.04);//0.0075);
//	pi_id.Umax = _IQ(0.5);
//	pi_id.Umin = _IQ(-0.5);
//
//	// Init PI module for IQ loop
//	pi_iq.Kp   = _IQ(1.0);//_IQ(4.0);
//	pi_iq.Ki   = _IQ(T/0.04);//_IQ(0.015);
//	pi_iq.Umax = _IQ(0.7);//0.8
//	pi_iq.Umin = _IQ(-0.7);//0.8

//--------M新动力------------------
// ID参数初始化
// Initialize the PI module for Id
	//MOTOR1
	pi_id.Kp=_IQ(1.0);  //             |2.0
	pi_id.Ki=_IQ(T/0.04);//     0.01   |0.0055
	pi_id.Umax =_IQ(0.5);
	pi_id.Umin =_IQ(-0.5);

// IQ参数初始化
// Initialize the PI module for iq
	pi_iq.Kp=_IQ(1.0);//              |2.0
	pi_iq.Ki=_IQ(T/0.04);//           |0.04
	pi_iq.Umax =_IQ(0.8);
	pi_iq.Umin =_IQ(-0.8);

	//MOTOR2
    pi_id2.Kp=_IQ(1.0);  //             |2.0
    pi_id2.Ki=_IQ(T/0.04);//     0.01   |0.0055
    pi_id2.Umax =_IQ(0.5);
    pi_id2.Umin =_IQ(-0.5);

// IQ参数初始化
// Initialize the PI module for iq
    pi_iq2.Kp=_IQ(1.0);//              |2.0
    pi_iq2.Ki=_IQ(T/0.04);//           |0.04
    pi_iq2.Umax =_IQ(0.8);
    pi_iq2.Umin =_IQ(-0.8);

    //MOTOR3
    pi_id3.Kp=_IQ(1.0);  //             |2.0
    pi_id3.Ki=_IQ(T/0.04);//     0.01   |0.0055
    pi_id3.Umax =_IQ(0.5);
    pi_id3.Umin =_IQ(-0.5);

// IQ参数初始化
// Initialize the PI module for iq
    pi_iq3.Kp=_IQ(1.0);//              |2.0
    pi_iq3.Ki=_IQ(T/0.04);//           |0.04
    pi_iq3.Umax =_IQ(0.8);
    pi_iq3.Umin =_IQ(-0.8);

	// Set mock REFERENCES for Speed and Iq loops
	SpeedRef = 0.1;
	SpeedRef2 = 0.1;
	SpeedRef3 = 0.1;

#if BUILDLEVEL == LEVEL3
	IqRef    = 0.0;
#else
	IqRef = _IQ(0.05);
	IqRef2 = _IQ(0.05);
	IqRef3 = _IQ(0.05);
#endif

	// Init FLAGS
	RunMotor = 1;
	LedCnt1  = 0;
	LedCnt2  = 0;
	EnableResolverISR = 1;

#if (BUILDLEVEL==LEVEL2)
	Run_Delay = 10;
#else
	Run_Delay = 100;
#endif

//  Note that the vectorial sum of d-q PI outputs should be less than 1.0 which
//  refers to maximum duty cycle for SVGEN. Another duty cycle limiting factor
//	is current sense through shunt resistors which depends on hardware/software
//  implementation. Depending on the application requirements 3,2 or a single
//	shunt resistor can be used for current waveform reconstruction. The higher
//  number of shunt resistors allow the higher duty cycle operation and better
//	dc bus utilization. The users should adjust the PI saturation levels
//  carefully during open loop tests (i.e pi_id.Umax, pi_iq.Umax and Umins) as
//	in project manuals. Violation of this procedure yields distorted  current
// waveforms and unstable closed loop operations which may damage the inverter.

// ****************************************************************************
// ****************************************************************************
// Call HVDMC Protection function
// ****************************************************************************
// ****************************************************************************
	//HVDMC_Protection();
	//TZ2定义  JZY 1

// TODO
// ****************************************************************************
// ****************************************************************************
// Feedbacks OFFSET Calibration Routine
// ****************************************************************************
// ****************************************************************************
	EALLOW;
	  CpuSysRegs.PCLKCR0.bit.TBCLKSYNC = 1;
	EDIS;


	offset_lemW  = 0;
	offset_lemV  = 0;
    offset_lemW2  = 0;
    offset_lemV2  = 0;
    offset_lemW3  = 0;
    offset_lemV3  = 0;

	for (OffsetCalCounter=0; OffsetCalCounter<20000; )
	{
		if(EPwm11Regs.ETFLG.bit.INT==1)
		{
			if(OffsetCalCounter>1000)
			{
				//MOTOR1
				offset_lemV= K1*offset_lemV + K2*(AdcdResultRegs.ADCRESULT0)*0.00024414; 	//Phase A offset 1/4096=0.00024414
				offset_lemW= K1*offset_lemW + K2*(AdcdResultRegs.ADCRESULT1)*0.00024414;    //Phase B offset

				//MOTOR2 JZY
                offset_lemV2= K1*offset_lemV2 + K2*(AdccResultRegs.ADCRESULT0)*0.00024414;    //Phase A offset
                offset_lemW2= K1*offset_lemW2 + K2*(AdccResultRegs.ADCRESULT1)*0.00024414;    //Phase B offset

                //MOTOR3 JZY
                offset_lemV3= K1*offset_lemV3 + K2*(AdcaResultRegs.ADCRESULT0)*0.00024414;    //Phase A offset
                offset_lemW3= K1*offset_lemW3 + K2*(AdcaResultRegs.ADCRESULT1)*0.00024414;    //Phase B offset
			}
			EPwm11Regs.ETCLR.bit.INT=1;
			OffsetCalCounter++;
		}
	}

	// ********************************************
	// Init OFFSET regs with identified values
	// ********************************************
	//JZY ? 片上基准偏差设置
//	EALLOW;
//	AdccRegs.ADCPPB1OFFREF = (offset_Rcos*4096.0);      // setting resolver cos in offset
//	AdcdRegs.ADCPPB1OFFREF = (offset_Rsin*4096.0);      // setting resolver sin in offset

//	AdcaRegs.ADCPPB2OFFREF = (offset_lemV*4096.0);      // setting LEM Iv offset
//	AdcbRegs.ADCPPB2OFFREF = (offset_lemW*4096.0);      // setting LEM Iw offset
//	EDIS;

// ****************************************************************************
// ****************************************************************************
//TODO ISR Mapping
// ****************************************************************************
// ****************************************************************************
	EALLOW;
	//PWM11 INT is used to trigger Motor Control ISR
	EPwm11Regs.ETSEL.bit.INTSEL = ET_CTRU_CMPA;   // INT on PRD event
	EPwm11Regs.ETSEL.bit.INTEN  = 1;              // Enable INT
	EPwm11Regs.ETPS.bit.INTPRD  = ET_1ST;         // Generate INT on every event

	PieVectTable.ADCC1_INT = &ResolverISR;
	PieVectTable.EPWM11_INT = &MotorControlISR;

	PieCtrlRegs.PIEIER3.bit.INTx11 = 1;  // Enable PWM11INT in PIE group 3

#if POSITION_ENCODER == RESOLVER_POS_ENCODER
	PieCtrlRegs.PIEIER1.bit.INTx3  = 1;  // Enable ADCC1INT in PIE group 1
#endif

	EPwm11Regs.ETCLR.bit.INT=1;


    SCI_Init();
    open_uart_debug();          //串口助手采用  ASCII 格式显示
    printf("\r\nDSP is Ready"); //注意，printf函数在RAM模式下，暂未支持浮点数输出，否则引起程序跑飞


	IER |= M_INT3; // Enable group 3 interrupts
	IER |= M_INT1; // Enable group 1 interrupts
	EINT;          // Enable Global interrupt INTM
	ERTM;          // Enable Global realtime interrupt DBGM
	EDIS;

// ***************************************************************************
//  Initialisations COMPLETE
//  - IDLE loop. Just loop forever
// ***************************************************************************
	for(;;)  //infinite loop
	{
		// State machine entry & exit point
		//===========================================================
		(*Alpha_State_Ptr)();	// jump to an Alpha state (A0,B0,...)
		//===========================================================
	}
} //END MAIN CODE

/******************************************************************************
 * ****************************************************************************
 * ****************************************************************************
 * ****************************************************************************
 */

//=================================================================================
//	STATE-MACHINE SEQUENCING AND SYNCRONIZATION FOR SLOW BACKGROUND TASKS
//=================================================================================
Uint16 lswWaitStart=0,lswWaitStart2=0,lswWaitStart3=0; //设置开环运行减速标志
int32 OldRawTheta = 0,OldRawTheta2 = 0,OldRawTheta3 = 0;   //上一次位置
Uint16 RawTheraCnt = 0,RawTheraCnt2 = 0,RawTheraCnt3 = 0;  //位置不动之后的计数，用来判断速度为0
//--------------------------------- FRAMEWORK -------------------------------------
void A0(void)
{
	// loop rate synchronizer for A-tasks
	if(CpuTimer0Regs.TCR.bit.TIF == 1)
	{
		CpuTimer0Regs.TCR.bit.TIF = 1;	// clear flag
		DrawLine();
		//Motor1
//        if((lsw==1)&&(lswWaitStart==1))
        {
            if(qep1.RawTheta == OldRawTheta)
            {
                RawTheraCnt++;
                if(RawTheraCnt > 32) //检测速度为0
                {
                    RawTheraCnt = 0;
                    speed1.Speed = _IQ(0.0);
                }
            }
            else
            {
                RawTheraCnt = 0;
                OldRawTheta = qep1.RawTheta;
            }
        }

        //Motor2
       // if((lsw==1)&&(lswWaitStart==1)) //JZY
        {
            if(qep2.RawTheta == OldRawTheta2)
            {
                RawTheraCnt2++;
                if(RawTheraCnt2 > 32) //检测速度为0
                {
                    RawTheraCnt2 = 0;
                    speed1_2.Speed = _IQ(0.0);
                }
            }
            else
            {
                RawTheraCnt2 = 0;
                OldRawTheta2 = qep2.RawTheta;
            }
        }

        //Motor3
       // if((lsw==1)&&(lswWaitStart==1)) //JZY
        {
            if(qep3.RawTheta == OldRawTheta3)
            {
                RawTheraCnt3++;
                if(RawTheraCnt3 > 32) //检测速度为0
                {
                    RawTheraCnt3 = 0;
                    speed1_3.Speed = _IQ(0.0);
                }
            }
            else
            {
                RawTheraCnt3 = 0;
                OldRawTheta3 = qep3.RawTheta;
            }
        }


		//-----------------------------------------------------------
		(*A_Task_Ptr)();		// jump to an A Task (A1,A2,A3,...)
		//-----------------------------------------------------------

		VTimer0[0]++;			// virtual timer 0, instance 0 (spare)
		SerialCommsTimer++;
	}

	Alpha_State_Ptr = &B0;		// Comment out to allow only A tasks
}

void B0(void)
{
	// loop rate synchronizer for B-tasks
	if(CpuTimer1Regs.TCR.bit.TIF == 1)
	{
		CpuTimer1Regs.TCR.bit.TIF = 1;				// clear flag

		//-----------------------------------------------------------
		(*B_Task_Ptr)();		// jump to a B Task (B1,B2,B3,...)
		//-----------------------------------------------------------
		VTimer1[0]++;			// virtual timer 1, instance 0 (spare)
	}

	Alpha_State_Ptr = &C0;		// Allow C state tasks
}

void C0(void)
{
	// loop rate synchronizer for C-tasks
	if(CpuTimer2Regs.TCR.bit.TIF == 1)
	{
		CpuTimer2Regs.TCR.bit.TIF = 1;				// clear flag

		//-----------------------------------------------------------
		(*C_Task_Ptr)();		// jump to a C Task (C1,C2,C3,...)
		//-----------------------------------------------------------
		VTimer2[0]++;			//virtual timer 2, instance 0 (spare)


	}

	Alpha_State_Ptr = &A0;	// Back to State A0
}


//=================================================================================
//	A - TASKS (executed in every 50 usec) T={（PRD+1）/X}*e-6s，其中CPU定时寄存器0的PRD=10000，SYSCLKOUT=X=200MHz
//=================================================================================

// Setup OCP limits and digital filter parameters of CMPSS
void  CMPSS_DIG_FILTER(volatile struct CMPSS_REGS *v, Uint16 curHi, Uint16 curLo)
{
	// comparator references
	v->DACHVALS.bit.DACVAL = curHi;   // positive max current limit
	v->DACLVALS.bit.DACVAL = curLo;   // negative max current limit

	// digital filter settings - HIGH side
	v->CTRIPHFILCLKCTL.bit.CLKPRESCALE = clkPrescale;    // set time between samples, max : 1023
	v->CTRIPHFILCTL.bit.SAMPWIN        = sampwin;        // # of samples in window, max : 31
	v->CTRIPHFILCTL.bit.THRESH         = thresh;         // recommended : thresh > sampwin/2

	// digital filter settings - LOW side
	v->CTRIPLFILCLKCTL.bit.CLKPRESCALE = clkPrescale;    // Max count of 1023 */
	v->CTRIPLFILCTL.bit.SAMPWIN        = sampwin;        // # of samples in window, max : 31
	v->CTRIPLFILCTL.bit.THRESH         = thresh;         // recommended : thresh > sampwin/2

	return;
}

//--------------------------------------------------------
void A1(void) // SPARE (not used)
//--------------------------------------------------------
{
	// *******************************************************
	// Current limit setting / tuning in Debug environment
	// *******************************************************
	EALLOW;
	  LEM_curHi = 2048 + LEM(curLimit);
	  LEM_curLo = 2048 - LEM(curLimit);
	  SHUNT_curHi = 2048 + SHUNT(curLimit);
	  SHUNT_curLo = 2048 - SHUNT(curLimit);

	  CMPSS_DIG_FILTER(&Cmpss1Regs, LEM_curHi, LEM_curLo);      // LEM - V
	  CMPSS_DIG_FILTER(&Cmpss3Regs, LEM_curHi, LEM_curLo);      // LEM - W
#if (CGND == HOT)
	  CMPSS_DIG_FILTER(&Cmpss2Regs, SHUNT_curHi, SHUNT_curLo);  // SHUNT - V
	  CMPSS_DIG_FILTER(&Cmpss6Regs, SHUNT_curHi, SHUNT_curLo);  // SHUNT - U
#endif
	EDIS;

	// Check for PWM trip due to over current
	if (EPwm1Regs.TZFLG.bit.OST ||
		EPwm2Regs.TZFLG.bit.OST ||
		EPwm3Regs.TZFLG.bit.OST
	   )
	{
		// if any EPwm's OST is set, force OST on all three to DISABLE inverter
		EALLOW;
		  EPwm1Regs.TZFRC.bit.OST = 1;
		  EPwm2Regs.TZFRC.bit.OST = 1;
		  EPwm3Regs.TZFRC.bit.OST = 1;
		EDIS;
	    TripFlagDMC = 1;      // Trip on DMC (halt and IPM fault trip )
	    RunMotor = 0;
	}

	// If clear cmd received, reset PWM trip
	if (clearTripFlagDMC)
	{
		TripFlagDMC = 0;
		clearTripFlagDMC = 0;

		// clear EPWM trip flags
		DELAY_US(1L);
		EALLOW;
		  // clear OST flags
		  EPwm1Regs.TZCLR.bit.OST = 1;
		  EPwm2Regs.TZCLR.bit.OST = 1;
		  EPwm3Regs.TZCLR.bit.OST = 1;

		  // clear DCAEVT1 flags
		  EPwm1Regs.TZCLR.bit.DCAEVT1 = 1;
		  EPwm2Regs.TZCLR.bit.DCAEVT1 = 1;
		  EPwm3Regs.TZCLR.bit.DCAEVT1 = 1;

		  // clear HLATCH - (not in TRIP gen path)
		  Cmpss1Regs.COMPSTSCLR.bit.HLATCHCLR = 1;
		  Cmpss3Regs.COMPSTSCLR.bit.HLATCHCLR = 1;
		  Cmpss2Regs.COMPSTSCLR.bit.HLATCHCLR = 1;
		  Cmpss6Regs.COMPSTSCLR.bit.HLATCHCLR = 1;

		  // clear LLATCH - (not in TRIP gen path)
		  Cmpss1Regs.COMPSTSCLR.bit.LLATCHCLR = 1;
		  Cmpss3Regs.COMPSTSCLR.bit.LLATCHCLR = 1;
		  Cmpss2Regs.COMPSTSCLR.bit.LLATCHCLR = 1;
		  Cmpss6Regs.COMPSTSCLR.bit.LLATCHCLR = 1;
		EDIS;
	}

	//-------------------
	//the next time CpuTimer0 'counter' reaches Period value go to A1
	A_Task_Ptr = &A1;
	//-------------------
}

//=================================================================================
//	B - TASKS (executed in every 100 usec)680行左右
//=================================================================================
void B1(void) //
//----------------------------------------
{
	 if(TripFlagDMC == 1)
	 {
		if(LedCnt2==0)
		{
			//GpioDataRegs.GPATOGGLE.bit.GPIO17 = 1;  // D401
			LedCnt2 = 20;
		}
		else
			LedCnt2--;
	 }
	//-----------------
	//the next time CpuTimer1 'counter' reaches Period value go to B2
	B_Task_Ptr = &B1;
	//-----------------
}


//=================================================================================
//	C - TASKS (executed in every 150 usec)
//=================================================================================
void C1(void) 	// Toggle GPIO-16 D400
//----------------------------------------
{

	if(LedCnt1==0)
	{
		//GpioDataRegs.GPATOGGLE.bit.GPIO16 = 1;  //D400
		GpioDataRegs.GPCTOGGLE.bit.GPIO91 = 1;  //D402
		LedCnt1 = 100;
	}
	else
		LedCnt1--;

	/*按键  数码管内容  含义
	 * S1   B100        设定速度1，600RPM
	 * S2   B200        设定速度2，1000RPM
	 * S2   B300        设定速度3，1500RPM
	 * S4   A100        驱动板可调电阻设定速度，顺时针
	 * S5   A200        驱动板可调电阻设定速度，逆时针转（仅有感支持2个方向运行）
	 * S6   F000        停机（或者母线断电）
	 * */

        scanKey();          //按键控制电机运行，设定速度 和方向

        //数码管显示正确的旋变位置信息
//      TM1650_Send(DIG4,SEG7Table[resCode/1000]);
//      TM1650_Send(DIG3,SEG7Table[resCode/100%10]);
//      TM1650_Send(DIG2,SEG7Table[(resCode/10)%10]);
//      TM1650_Send(DIG1,SEG7Table[resCode%10]);

        switch(speedSorce)
        {
            case 0:
                //从RPM转换为标定量
                SpeedRefTemp = _IQdiv(ADC_speed,speed1.BaseRpm); //由 v.SpeedRpm = _IQmpy(v.BaseRpm,v.Speed); 公式推出
                SpeedRefTemp2 = SpeedRefTemp;
                SpeedRefTemp3 = SpeedRefTemp;
                Set_speed = ADC_speed;  //赋值Set_speed 可进行串口图形软件监测
                break;

            case 1:
                //从RPM转换为标定量
                SpeedRefTemp = _IQdiv(KEY_speed,speed1.BaseRpm); //由 v.SpeedRpm = _IQmpy(v.BaseRpm,v.Speed); 公式推出
                SpeedRefTemp2 = SpeedRefTemp;
                SpeedRefTemp3 = SpeedRefTemp;
                Set_speed = KEY_speed;//赋值Set_speed 可进行串口图形软件监测
                break;
            default:
                break;

        }

//          volt1.DcBusVolt = ((AdcMirror.ADCRESULT7)*0.00024414)*0.909; // DC Bus voltage meas.
//          //当单独控制MOTOR1时，可进行母线电压的检测
//          //当检测驱动板右上角的P601供电小于一定电压时，进入等待中断服务函数，同时改变C0函数的执行时间进而改变D400的闪烁速度
//          if(volt1.DcBusVolt < POWER_DROW_LEV)
//          {
//              SpeedRef = _IQ(0.0);
//              Set_speed = 0;//赋值Set_speed 可进行串口图形软件监测
//              //设置电机停机状态
//              MotorDir = 0;
//              // F000 ---停机
//              TM1650_Send(DIG4,SEG7Table[0x0F]);
//              TM1650_Send(DIG3,SEG7Table[0]);
//              TM1650_Send(DIG2,SEG7Table[0]);
//              TM1650_Send(DIG1,SEG7Table[0]);
//          }
//          else
        {

        	   pi_pos.Ref = (float)(EQep1Regs.QPOSCNT)/(float)(qep1.LineEncoder*4);//电机1机械角度标幺值(0-1)
			   pi_pos.Fbk = (float)(EQep2Regs.QPOSCNT)/(float)(qep2.LineEncoder*4);//电机2机械角度标幺值
			   PI_POS_MACRO(pi_pos);
			   EncoderError= pi_pos.Out;//相位差经过CCC后反馈到速度环的补偿值pi_pos.Out定义为EncoderError
			   PU_EncoderError = _IQdiv(EncoderError,speed1.BaseRpm);//转速补偿值标幺化



#if (SENSOR_TYPE ==  SENSOR_ON)
            //Motor1
            if(lsw==2)
            {
                if(MotorDir==STOP)
                {
                    SpeedRef = _IQ(0.0);
                    Set_speed = 0;//赋值Set_speed 可进行串口图形软件监测
                    if(abs(speed1.SpeedRpm) < 50 )
                    {
                        //oCLEARIPM();  //禁能驱动板
                        pid_spd.data.ui=0;  pid_spd.data.i1 = 0;
                        pi_iq.ui=0; pi_iq.i1=0;
                        pi_id.ui=0; pi_id.i1=0;
                    }
                }
                else if(MotorDir==CW)
                {

                    //oENIPM();       //使能驱动板
                    #if (SENSOR_TYPE ==  SENSOR_ON)
                           SpeedRef = _IQmpy(SpeedRefTemp-PU_EncoderError,_IQ(-1));//可调电阻-ccc补偿值
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef = _IQmpy(SpeedRefTemp,_IQ(1));// SMO无感控制，仅朝一个方向运行,并且限制速度
                    #endif
                }
                else
                {
                    //oENIPM();       //使能驱动板

                    #if (SENSOR_TYPE ==  SENSOR_ON)
                        SpeedRef = _IQmpy(SpeedRefTemp-PU_EncoderError,_IQ(-1));//高速不能反转故方向-1同上
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef = _IQmpy(SpeedRefTemp,_IQ(1));// SMO无感控制，仅朝一个方向运行并且限制速度
                    #endif
                }
            }

            //MOTOR2
            if(lsw2==2)  //JZY
            {
                if(MotorDir==STOP)
                {
                    SpeedRef2 = _IQ(0.0);
                    if(abs(speed1_2.SpeedRpm) < 50 )
                    {
                        pid_spd2.data.ui=0;  pid_spd2.data.i1 = 0;
                        pi_iq2.ui=0; pi_iq2.i1=0;
                        pi_id2.ui=0; pi_id2.i1=0;
                    }
                }
                else if(MotorDir==CW)
                {
                    #if (SENSOR_TYPE ==  SENSOR_ON)
                           SpeedRef2 = _IQmpy(SpeedRefTemp2+PU_EncoderError,_IQ(-1));
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef2 = _IQmpy(SpeedRefTemp2,_IQ(1));// SMO无感控制，仅朝一个方向运行,并且限制速度
                    #endif
                }
                else
                {
                    #if (SENSOR_TYPE ==  SENSOR_ON)
                        SpeedRef2 = _IQmpy(SpeedRefTemp2+PU_EncoderError,_IQ(-1));
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef2 = _IQmpy(SpeedRefTemp2,_IQ(1));// SMO无感控制，仅朝一个方向运行并且限制速度
                    #endif
                }
            }

            //MOTOR3
            if(lsw3==2)  //JZY
            {
                if(MotorDir==STOP)
                {
                    SpeedRef3 = _IQ(0.0);
                    if(abs(speed1_3.SpeedRpm) < 50 )
                    {
                        pid_spd3.data.ui=0;  pid_spd3.data.i1 = 0;
                        pi_iq3.ui=0; pi_iq3.i1=0;
                        pi_id3.ui=0; pi_id3.i1=0;
                    }
                }
                else if(MotorDir==CW)
                {
                    #if (SENSOR_TYPE ==  SENSOR_ON)
                           SpeedRef3 = _IQmpy(SpeedRefTemp3,_IQ(-1));
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef3 = _IQmpy(SpeedRefTemp3,_IQ(1));// SMO无感控制，仅朝一个方向运行,并且限制速度
                    #endif
                }
                else
                {
                    #if (SENSOR_TYPE ==  SENSOR_ON)
                        SpeedRef3 = _IQmpy(SpeedRefTemp3,_IQ(1));
                    #elif(SENSOR_TYPE ==  SENSOR_OFF)
                            SpeedRef3 = _IQmpy(SpeedRefTemp3,_IQ(1));// SMO无感控制，仅朝一个方向运行并且限制速度
                    #endif
                }
            }
#else   //JZY 3 无感速度设置
            if(MotorDir==STOP)
                {
                    SpeedRef = _IQ(0.0);
                    Set_speed = 0;//赋值Set_speed 可进行串口图形软件监测
                }
                else
                {
                    SpeedRef = _IQmpy(SpeedRefTemp,_IQ(1));// SMO无感控制，仅朝一个方向运行,并且限制速度
                }
#endif
        }
	//-----------------
	//the next time CpuTimer2 'counter' reaches Period value go to C2
	C_Task_Ptr = &C1;
	//-----------------

}

// ****************************************************************************
// ****************************************************************************
//TODO Motor Control ISR
// ****************************************************************************
// ****************************************************************************
interrupt void MotorControlISR(void)
{
	EINT;

    IsrTicker++;

    //Motor1
    if (lsw == 0)//抱轴/对齐
	{
		// alignment curretnt
		IdRef = IdRef_start;  //IQ(0.1);抱轴 给d轴一个对齐电流 IdRef_start

		// for restarting from (RunMotor = 0)
		rc1.TargetValue = 0; //不给速度命令
        qep1.ElecTheta = 0; //电角度先清零
        EQep1Regs.QPOSCNT=0; //编码器位置计数器清零
        EQep1Regs.QCLR.bit.IEL = 1;// Reset position cnt清Z相/index事件标志

		// set up an alignment and hold time for shaft to settle down
		if (pi_id.Ref >= IdRef) //等 d 轴电流参考真正爬到目标值
		{
			if (cntr < alignCnt)//保持一段时间进入lsw=1
				cntr++;
			else
			{
				cntr  = 0;
				IdRef = IdRef_run;
				// for QEP because it is an incremental encoder spin the motor to find the index pulse
				lsw=1;
				IqRef= _IQ(-0.2); // make the motor spin to get an index pulse反转找Z点
			}
		}
	}
    else if(lsw == 1)//开环旋转找Z相
    {
        if(lswWaitStart==1)
        {
            rc1.TargetValue = 0;//找到z相，目标速度=0
        }
        else
        {
            rc1.TargetValue = _IQ(0.2);  //lsw为1时，开环运行给定大小
        }
        rc1.RampDelayMax=1;//开环旋转时，斜坡函数的斜率，数值越大，斜率越小，电机加速越慢
    }
    else //lsw = 2 正常闭环运行
    {
        rc1.TargetValue = SpeedRef;
    }

    RC_MACRO(rc1)          //速度设定的斜坡函数，缓启停
    rg1.Freq = rc1.SetpointValue;
    RG_MACRO(rg1)

    if(lsw==1)
    {
        if((EQep1Regs.QFLG.bit.IEL==1 )&&(lswWaitStart==0))  //代表Z信号的下降沿（或者上升沿）刚刚触发了且未找到Z相
        {
            if(EQep1Regs.QEPSTS.bit.QDF==0)
            {
                //lswWaitStart = 1;
                qep1.CalibratedAngle= EQep1Regs.QPOSILAT;   //自动获取电气角度与机械角度角度的偏差
                Zpos = (float)(qep1.CalibratedAngle)/(float)(qep1.LineEncoder*4) ;//一圈作为基准标幺，记录编码器零点偏差
                printf("\r\n\r\nCal Angle -->%d\r\n",(int)qep1.CalibratedAngle);
            }
        }
        if(Zpos!=0) //索引事件发生
        {
            lswWaitStart = 1;
            if(abs(speed1.SpeedRpm) < 5)//小于五转，判定找零完成
            {
                posMotor.cntr1 = 0; //位置环积分计数器清零
                lsw = 2;            //切换至lsw为2，运行
                rc1.TargetValue =   (float)(EQep1Regs.QPOSCNT)/(float)(qep1.LineEncoder*4) + Zpos;  //当前位置记录
                Zpos+= 0.5;//定位到0.5圈位置作为初始位置
            }
        }
    }
// ------------------------------------------------------------------------------
//  Measure phase currents, subtract the offset and normalize from (-0.5,+0.5) to (-1,+1).
//	Connect inputs of the CLARKE module and call the clarke transformation macro
// ------------------------------------------------------------------------------
	//对应P203口的ADC 和 初始化SOC
	clarke1.As=((AdcdResultRegs.ADCRESULT0)*0.00024414 -offset_lemV)*2; // Phase A curr.
	clarke1.Bs=((AdcdResultRegs.ADCRESULT1)*0.00024414 -offset_lemW)*2; // Phase B curr.
    //【FOC步骤1】 进行clarke变换-------------------------------------------------------------------------------
	CLARKE_MACRO(clarke1)//用一个宏把clarke变换的计算过程封装起来，调用时只需要把输入输出结构体传进去就行了
// ------------------------------------------------------------------------------
//   Position encoder suite module
// ------------------------------------------------------------------------------
	posEncoderSuite();  // 获取编码器角度

// ------------------------------------------------------------------------------
//  Connect inputs of the SPEED_FR module and call the speed calculation macro
// ------------------------------------------------------------------------------
	speed1.ElecTheta = posEncElecTheta[POSITION_ENCODER];//电角度
	SPEED_FR_MACRO(speed1)//根据电角度估算速度

// ------------------------------------------------------------------------------
//  Connect inputs of the PARK module and call the park trans. macro
// ------------------------------------------------------------------------------
	park1.Alpha = clarke1.Alpha;
	park1.Beta  = clarke1.Beta;

	if(lsw==0) park1.Angle = 0;//角度固定 0，用来抱轴
	else if (lsw==1)  park1.Angle =  rg1.Out; // this state exists only for QEP 角度来自 rg1.Out，即开环角度
	else park1.Angle = posEncElecTheta[POSITION_ENCODER];//编码器获取的实时角度 角度来自编码器 posEncElecTheta[...]

	park1.Sine   = __sinpuf32(park1.Angle);
	park1.Cosine = __cospuf32(park1.Angle);
    //【FOC步骤2】 进行park变换------------------------------------------------------------------
	PARK_MACRO(park1)

// ------------------------------------------------------------------------------
//    Connect inputs of the PID module and call the PID speed controller macro
// ------------------------------------------------------------------------------
	if (++SpeedLoopCount >= SpeedLoopPrescaler)//速度环是降频执行的，每 SpeedLoopPrescaler 次 ISR 跑一次
	{
		SpeedLoopCount=0;
		if (lsw ==0  )
		{
			//rc1.SetpointValue = 0;  // position = 0 deg
			pid_spd.data.d1 = 0; pid_spd.data.d2 = 0; pid_spd.data.i1 = 0;
			pid_spd.data.ud = 0; pid_spd.data.ui = 0; pid_spd.data.up = 0;
			pi_pos.ui = 0;
		}
		else if(lsw == 2)
		{

		// ========== reference position setting =========

#if (LOOP_TYPE ==  LOOP_3)

		rc1.TargetValue = refPosGen(rc1.TargetValue);  //获取需要闭环的位置
		rc1.SetpointValue = _IQfrac(rc1.TargetValue); // 提取iq的小数部分
		// Rolling in angle within 0 to 1pu
		if (rc1.SetpointValue < 0)
			rc1.SetpointValue += _IQ(1.0);

		pi_pos.Ref = rc1.SetpointValue; //位置给定参考值
		pi_pos.Fbk = posEncMechTheta[POSITION_ENCODER];  //实际位置反馈值
		PI_POS_MACRO(pi_pos);          //位置闭环运算

	    pid_spd.term.Ref = pi_pos.Out;     //    位置闭环的输出，作为速度的给定参考值
#elif(LOOP_TYPE ==  LOOP_2)
	    pid_spd.term.Ref = rc1.SetpointValue;     //    双闭环，速度参考值来自rc1缓冲
#endif

		// speed PI regulator
		pid_spd.term.Fbk = speed1.Speed;  //     实际速度反馈标幺值 ，反馈来自 采用编码器ABZ计算的速度
		PID_MACRO(pid_spd);               //     求出ASR的输入值，即参考速度-反馈速度
		}
	}

// ------------------------------------------------------------------------------
//    Connect inputs of the PID module and call the PID IQ controller macro
// ------------------------------------------------------------------------------
	if(lsw==0)
	{
		pi_iq.Ref = 0;
		pi_iq.ui  = 0;
	}
	else if(lsw==1) pi_iq.Ref = IqRef;//_IQ(-0.2)
	else pi_iq.Ref =  pid_spd.term.Out;//来自速度环输出
	pi_iq.Fbk = park1.Qs;
	PI_MACRO(pi_iq);

// ------------------------------------------------------------------------------
//    Connect inputs of the PID module and call the PID ID controller macro
// ------------------------------------------------------------------------------
	pi_id.Ref = ramper(IdRef, pi_id.Ref, _IQ(0.00001));  //ramprate = 1pu/s 避免励磁电流突变
	pi_id.Fbk = park1.Ds;
	PI_MACRO(pi_id);

// ------------------------------------------------------------------------------
//  Connect inputs of the INV_PARK module and call the inverse park trans. macro
// ------------------------------------------------------------------------------
	ipark1.Qs = pi_iq.Out;
	ipark1.Ds = pi_id.Out;
	ipark1.Sine   = park1.Sine;
	ipark1.Cosine = park1.Cosine;
	IPARK_MACRO(ipark1);

// ------------------------------------------------------------------------------
//  Connect inputs of the SVGEN_DQ module and call the space-vector gen. macro
// ------------------------------------------------------------------------------
	svgen1.Ualpha = ipark1.Alpha;
	svgen1.Ubeta  = ipark1.Beta;
	SVGENDQ_MACRO(svgen1)

	//M新动力电子 IR2136 U3 和 IPM V3版本 Ta/Tb/Tc写入三相 PWM 占空比
	EPwm1Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen1.Ta)+INV_PWM_HALF_TBPRD;//把 svgen1.Ta 这种标幺占空比，映射成实际比较寄存器值
	EPwm2Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen1.Tb)+INV_PWM_HALF_TBPRD;
	EPwm3Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen1.Tc)+INV_PWM_HALF_TBPRD;



	//------Motor2----------------------------------------
    if (lsw2 == 0)
    {
        // alignment curretnt
        IdRef2 = IdRef_start2;  //IQ(0.1);

        // for restarting from (RunMotor = 0)
        rc2.TargetValue = 0;
        qep2.ElecTheta = 0;
        EQep2Regs.QPOSCNT=0;
        EQep2Regs.QCLR.bit.IEL = 1;// Reset position cnt

        // set up an alignment and hold time for shaft to settle down
        if (pi_id2.Ref >= IdRef2)
        {
            if (cntr2 < alignCnt2)
                cntr2++;
            else
            {
                cntr2  = 0;
                IdRef2 = IdRef_run2;
                // for QEP because it is an incremental encoder spin the motor to find the index pulse
                lsw2=1;
                IqRef2= _IQ(-0.2); // make the motor spin to get an index pulse
            }
        }
    }
    else if(lsw2 == 1)
    {
        if(lswWaitStart2==1)
        {
            rc2.TargetValue = 0;
        }
        else
        {
            rc2.TargetValue = _IQ(0.2);  //lsw为1时，开环运行给定大小
        }
        rc2.RampDelayMax=1;
    }
    else //lsw = 2
    {
        rc2.TargetValue = SpeedRef2;
    }

    RC_MACRO(rc2)          //速度设定的斜坡函数，缓启停
    rg2.Freq = rc2.SetpointValue;
    RG_MACRO(rg2)

    if(lsw2==1)
    {
        if((EQep2Regs.QFLG.bit.IEL==1 )&&(lswWaitStart2==0))     // 抱轴完成后，第一个Z信号触发时，将电气偏差写入校准变量 CalibratedAngle
        {
            if(EQep2Regs.QEPSTS.bit.QDF==0)
            {
                //lswWaitStart = 1;
                qep2.CalibratedAngle= EQep2Regs.QPOSILAT;   //自动获取电气角度与机械角度角度的偏差
                Zpos2 = (float)(qep2.CalibratedAngle)/(float)(qep2.LineEncoder*4) ;
                printf("\r\n\r\nCal Angle -->%d\r\n",(int)qep2.CalibratedAngle);
            }
        }
        if(Zpos2!=0)
        {
            lswWaitStart2 = 1;
            if(abs(speed1_2.SpeedRpm) < 5)
            {
                posMotor2.cntr1 = 0;//
                lsw2 = 2;            //切换至lsw为2，运行
                rc2.TargetValue =   (float)(EQep2Regs.QPOSCNT)/(float)(qep2.LineEncoder*4) + Zpos2;  //当前位置记录
                Zpos2+= 0.5;//定位到0.5圈位置作为初始位置
            }
        }
    }
// ------------------------------------------------------------------------------
//  Measure phase currents, subtract the offset and normalize from (-0.5,+0.5) to (-1,+1).
//  Connect inputs of the CLARKE module and call the clarke transformation macro
// ------------------------------------------------------------------------------
    //对应P203口的ADC 和 初始化SOC
    clarke2.As=((AdccResultRegs.ADCRESULT0)*0.00024414 -offset_lemV2)*2; // Phase A curr.
    clarke2.Bs=((AdccResultRegs.ADCRESULT1)*0.00024414 -offset_lemW2)*2; // Phase B curr.
    //【FOC步骤1】 进行clarke变换-------------------------------------------------------------------------------
    CLARKE_MACRO(clarke2)
// ------------------------------------------------------------------------------
//   Position encoder suite module
// ------------------------------------------------------------------------------
    posEncoderSuite2();  // 获取编码器角度

// ------------------------------------------------------------------------------
//  Connect inputs of the SPEED_FR module and call the speed calculation macro
// ------------------------------------------------------------------------------
    speed1_2.ElecTheta = posEncElecTheta2[POSITION_ENCODER];
    SPEED_FR_MACRO(speed1_2)

// ------------------------------------------------------------------------------
//  Connect inputs of the PARK module and call the park trans. macro
// ------------------------------------------------------------------------------
    park2.Alpha = clarke2.Alpha;
    park2.Beta  = clarke2.Beta;

    if(lsw2==0) park2.Angle = 0;
    else if (lsw2==1)  park2.Angle =  rg2.Out; // this state exists only for QEP
    else park2.Angle = posEncElecTheta2[POSITION_ENCODER];//编码器获取的实时角度

    park2.Sine   = __sinpuf32(park2.Angle);
    park2.Cosine = __cospuf32(park2.Angle);
    //【FOC步骤2】 进行park变换------------------------------------------------------------------
    PARK_MACRO(park2)

// ------------------------------------------------------------------------------
//    Connect inputs of the PID module and call the PID speed controller macro
// ------------------------------------------------------------------------------
    if (++SpeedLoopCount2 >= SpeedLoopPrescaler)
    {
        SpeedLoopCount2=0;
        if (lsw2 ==0  )
        {
            //rc1.SetpointValue = 0;  // position = 0 deg
            pid_spd2.data.d1 = 0; pid_spd2.data.d2 = 0; pid_spd2.data.i1 = 0;
            pid_spd2.data.ud = 0; pid_spd2.data.ui = 0; pid_spd2.data.up = 0;
            pi_pos2.ui = 0;
        }
        else if(lsw2 == 2)
        {

        // ========== reference position setting =========

#if (LOOP_TYPE ==  LOOP_3)

        rc1.TargetValue = refPosGen(rc1.TargetValue);  //获取需要闭环的位置
        rc1.SetpointValue = _IQfrac(rc1.TargetValue); // 提取iq的小数部分
        // Rolling in angle within 0 to 1pu
        if (rc1.SetpointValue < 0)
            rc1.SetpointValue += _IQ(1.0);

        pi_pos.Ref = rc1.SetpointValue; //位置给定参考值
        pi_pos.Fbk = posEncMechTheta[POSITION_ENCODER];  //实际位置反馈值
        PI_POS_MACRO(pi_pos);          //位置闭环运算

        pid_spd.term.Ref = pi_pos.Out;     //    位置闭环的输出，作为速度的给定参考值
#elif(LOOP_TYPE ==  LOOP_2)
        pid_spd2.term.Ref = rc2.SetpointValue;     //    双闭环，速度值来自rc1缓冲
#endif

        // speed PI regulator
        pid_spd2.term.Fbk = speed1_2.Speed;  //     实际速度反馈 ， 采用编码器ABZ计算的速度
        PID_MACRO(pid_spd2);               //     速度闭环运算
        }
    }

// ------------------------------------------------------------------------------
//    Connect inputs of the PID module and call the PID IQ controller macro
// ------------------------------------------------------------------------------
    if(lsw2==0)
    {
        pi_iq2.Ref = 0;
        pi_iq2.ui  = 0;
    }
    else if(lsw2==1) pi_iq2.Ref = IqRef2;
    else pi_iq2.Ref =  pid_spd2.term.Out;
    pi_iq2.Fbk = park2.Qs;
    PI_MACRO(pi_iq2);

// ------------------------------------------------------------------------------
//    Connect inputs of the PID module and call the PID ID controller macro
// ------------------------------------------------------------------------------
    pi_id2.Ref = ramper(IdRef2, pi_id2.Ref, _IQ(0.00001));  //ramprate = 1pu/s
    pi_id2.Fbk = park2.Ds;
    PI_MACRO(pi_id2);

// ------------------------------------------------------------------------------
//  Connect inputs of the INV_PARK module and call the inverse park trans. macro
// ------------------------------------------------------------------------------
    ipark2.Qs = pi_iq2.Out;
    ipark2.Ds = pi_id2.Out;
    ipark2.Sine   = park2.Sine;
    ipark2.Cosine = park2.Cosine;
    IPARK_MACRO(ipark2);

// ------------------------------------------------------------------------------
//  Connect inputs of the SVGEN_DQ module and call the space-vector gen. macro
// ------------------------------------------------------------------------------
    svgen2.Ualpha = ipark2.Alpha;
    svgen2.Ubeta  = ipark2.Beta;
    SVGENDQ_MACRO(svgen2)

    //M新动力电子 IR2136 U3 和 IPM V3版本
    EPwm4Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen2.Ta)+INV_PWM_HALF_TBPRD;
    EPwm5Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen2.Tb)+INV_PWM_HALF_TBPRD;
    EPwm6Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen2.Tc)+INV_PWM_HALF_TBPRD;


    //------Motor3----------------------------------------
        if (lsw3 == 0)
        {
            // alignment curretnt
            IdRef3 = IdRef_start3;  //IQ(0.1);

            // for restarting from (RunMotor = 0)
            rc3.TargetValue = 0;
            qep3.ElecTheta = 0;
            EQep3Regs.QPOSCNT=0;
            EQep3Regs.QCLR.bit.IEL = 1;// Reset position cnt

            // set up an alignment and hold time for shaft to settle down
            if (pi_id3.Ref >= IdRef3)
            {
                if (cntr3 < alignCnt3)
                    cntr3++;
                else
                {
                    cntr3  = 0;
                    IdRef3 = IdRef_run3;
                    // for QEP because it is an incremental encoder spin the motor to find the index pulse
                    lsw3=1;
                    IqRef3= _IQ(-0.2); // make the motor spin to get an index pulse
                }
            }
        }
        else if(lsw3 == 1)
        {
            if(lswWaitStart3==1)
            {
                rc3.TargetValue = 0;
            }
            else
            {
                rc3.TargetValue = _IQ(0.2);  //lsw为1时，开环运行给定大小
            }
            rc3.RampDelayMax=1;
        }
        else //lsw = 2
        {
            rc3.TargetValue = SpeedRef3;
        }

        RC_MACRO(rc3)          //速度设定的斜坡函数，缓启停
        rg3.Freq = rc3.SetpointValue;
        RG_MACRO(rg3)

        if(lsw3==1)
        {
            if((EQep3Regs.QFLG.bit.IEL==1 )&&(lswWaitStart3==0))     // 抱轴完成后，第一个Z信号触发时，将电气偏差写入校准变量 CalibratedAngle
            {
                if(EQep3Regs.QEPSTS.bit.QDF==0)
                {
                    //lswWaitStart = 1;
                    qep3.CalibratedAngle= EQep3Regs.QPOSILAT;   //自动获取电气角度与机械角度角度的偏差
                    Zpos3 = (float)(qep3.CalibratedAngle)/(float)(qep3.LineEncoder*4) ;
                    printf("\r\n\r\nCal Angle -->%d\r\n",(int)qep3.CalibratedAngle);
                }
            }
            if(Zpos3!=0)
            {
                lswWaitStart3 = 1;
                if(abs(speed1_3.SpeedRpm) < 5)
                {
                    posMotor3.cntr1 = 0;//
                    lsw3 = 2;            //切换至lsw为2，运行
                    rc3.TargetValue =   (float)(EQep3Regs.QPOSCNT)/(float)(qep3.LineEncoder*4) + Zpos3;  //当前位置记录
                    Zpos3+= 0.5;//定位到0.5圈位置作为初始位置
                }
            }
        }
    // ------------------------------------------------------------------------------
    //  Measure phase currents, subtract the offset and normalize from (-0.5,+0.5) to (-1,+1).
    //  Connect inputs of the CLARKE module and call the clarke transformation macro
    // ------------------------------------------------------------------------------
        //对应P203口的ADC 和 初始化SOC
        clarke3.As=((AdcaResultRegs.ADCRESULT0)*0.00024414 -offset_lemV3)*2; // Phase A curr.
        clarke3.Bs=((AdcaResultRegs.ADCRESULT1)*0.00024414 -offset_lemW3)*2; // Phase B curr.
        //【FOC步骤1】 进行clarke变换-------------------------------------------------------------------------------
        CLARKE_MACRO(clarke3)
    // ------------------------------------------------------------------------------
    //   Position encoder suite module
    // ------------------------------------------------------------------------------
        posEncoderSuite3();  // 获取编码器角度

    // ------------------------------------------------------------------------------
    //  Connect inputs of the SPEED_FR module and call the speed calculation macro
    // ------------------------------------------------------------------------------
        speed1_3.ElecTheta = posEncElecTheta3[POSITION_ENCODER];
        SPEED_FR_MACRO(speed1_3)

    // ------------------------------------------------------------------------------
    //  Connect inputs of the PARK module and call the park trans. macro
    // ------------------------------------------------------------------------------
        park3.Alpha = clarke3.Alpha;
        park3.Beta  = clarke3.Beta;

        if(lsw3==0) park3.Angle = 0;
        else if (lsw3==1)  park3.Angle =  rg3.Out; // this state exists only for QEP
        else park3.Angle = posEncElecTheta3[POSITION_ENCODER];//编码器获取的实时角度

        park3.Sine   = __sinpuf32(park3.Angle);
        park3.Cosine = __cospuf32(park3.Angle);
        //【FOC步骤2】 进行park变换------------------------------------------------------------------
        PARK_MACRO(park3)

    // ------------------------------------------------------------------------------
    //    Connect inputs of the PID module and call the PID speed controller macro
    // ------------------------------------------------------------------------------
        if (++SpeedLoopCount3 >= SpeedLoopPrescaler)
        {
            SpeedLoopCount3=0;
            if (lsw3 ==0  )
            {
                //rc1.SetpointValue = 0;  // position = 0 deg
                pid_spd3.data.d1 = 0; pid_spd3.data.d2 = 0; pid_spd3.data.i1 = 0;
                pid_spd3.data.ud = 0; pid_spd3.data.ui = 0; pid_spd3.data.up = 0;
                pi_pos3.ui = 0;
            }
            else if(lsw3 == 2)
            {

            // ========== reference position setting =========

    #if (LOOP_TYPE ==  LOOP_3)

            rc1.TargetValue = refPosGen(rc1.TargetValue);  //获取需要闭环的位置
            rc1.SetpointValue = _IQfrac(rc1.TargetValue); // 提取iq的小数部分
            // Rolling in angle within 0 to 1pu
            if (rc1.SetpointValue < 0)
                rc1.SetpointValue += _IQ(1.0);

            pi_pos.Ref = rc1.SetpointValue; //位置给定参考值
            pi_pos.Fbk = posEncMechTheta[POSITION_ENCODER];  //实际位置反馈值
            PI_POS_MACRO(pi_pos);          //位置闭环运算

            pid_spd.term.Ref = pi_pos.Out;     //    位置闭环的输出，作为速度的给定参考值
    #elif(LOOP_TYPE ==  LOOP_2)
            pid_spd3.term.Ref = rc3.SetpointValue;     //  斜坡生成参考速度  双闭环，速度值来自rc1缓冲
    #endif

            // speed PI regulator
            pid_spd3.term.Fbk = speed1_3.Speed;  //   反馈速度标幺值   实际速度反馈 ， 采用编码器ABZ计算的速度
            PID_MACRO(pid_spd3);               //     计算 给定-反馈值=ASR输入值
            }
        }

    // ------------------------------------------------------------------------------
    //    Connect inputs of the PID module and call the PID IQ controller macro
    // ------------------------------------------------------------------------------
        if(lsw3==0)
        {
            pi_iq3.Ref = 0;
            pi_iq3.ui  = 0;
        }
        else if(lsw3==1) pi_iq3.Ref = IqRef3;
        else pi_iq3.Ref =  pid_spd3.term.Out;
        pi_iq3.Fbk = park3.Qs;
        PI_MACRO(pi_iq3);

    // ------------------------------------------------------------------------------
    //    Connect inputs of the PID module and call the PID ID controller macro
    // ------------------------------------------------------------------------------
        pi_id3.Ref = ramper(IdRef3, pi_id3.Ref, _IQ(0.00001));  //ramprate = 1pu/s
        pi_id3.Fbk = park3.Ds;
        PI_MACRO(pi_id3);

    // ------------------------------------------------------------------------------
    //  Connect inputs of the INV_PARK module and call the inverse park trans. macro
    // ------------------------------------------------------------------------------
        ipark3.Qs = pi_iq3.Out;
        ipark3.Ds = pi_id3.Out;
        ipark3.Sine   = park3.Sine;
        ipark3.Cosine = park3.Cosine;
        IPARK_MACRO(ipark3);

    // ------------------------------------------------------------------------------
    //  Connect inputs of the SVGEN_DQ module and call the space-vector gen. macro
    // ------------------------------------------------------------------------------
        svgen3.Ualpha = ipark3.Alpha;
        svgen3.Ubeta  = ipark3.Beta;
        SVGENDQ_MACRO(svgen3)

        //M新动力电子 IR2136 U3 和 IPM V3版本
        EPwm7Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen3.Ta)+INV_PWM_HALF_TBPRD;
        EPwm8Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen3.Tb)+INV_PWM_HALF_TBPRD;
        EPwm9Regs.CMPA.bit.CMPA = (INV_PWM_HALF_TBPRD*svgen3.Tc)+INV_PWM_HALF_TBPRD;


    EPwm11Regs.ETCLR.bit.INT = 1;  //清 EPWM11 自己的中断标志，告诉 PIE第 3 组中断处理完了，可以接收下一次了
    PieCtrlRegs.PIEACK.all   = PIEACK_GROUP3;

}// MainISR Ends Here


// ****************************************************************************
// ****************************************************************************
//TODO  DMC Protection Against Over Current Protection
// ****************************************************************************
// ****************************************************************************

//definitions for selecting DACH reference
#define REFERENCE_VDDA     0

//definitions for COMPH input selection
#define NEGIN_DAC          0
#define NEGIN_PIN          1

//definitions for CTRIPH/CTRIPOUTH output selection
#define CTRIP_ASYNCH       0
#define CTRIP_SYNCH        1
#define CTRIP_FILTER       2
#define CTRIP_LATCH        3

void cmpssConfig(volatile struct CMPSS_REGS *v, int16 Hi, int16 Lo)
{
	// Set up COMPCTL register
	v->COMPCTL.bit.COMPDACE    = 1;             // Enable CMPSS
	v->COMPCTL.bit.COMPLSOURCE = NEGIN_DAC;     // NEG signal from DAC for COMP-L
	v->COMPCTL.bit.COMPHSOURCE = NEGIN_DAC;     // NEG signal from DAC for COMP-H
	v->COMPCTL.bit.COMPHINV    = 0;             // COMP-H output is NOT inverted
	v->COMPCTL.bit.COMPLINV    = 1;             // COMP-L output is inverted
	v->COMPCTL.bit.ASYNCHEN    = 0;             // Disable aynch COMP-H ouput
	v->COMPCTL.bit.ASYNCLEN    = 0;             // Disable aynch COMP-L ouput
	v->COMPCTL.bit.CTRIPHSEL    = CTRIP_FILTER; // Dig filter output ==> CTRIPH
	v->COMPCTL.bit.CTRIPOUTHSEL = CTRIP_FILTER; // Dig filter output ==> CTRIPOUTH
	v->COMPCTL.bit.CTRIPLSEL    = CTRIP_FILTER; // Dig filter output ==> CTRIPL
	v->COMPCTL.bit.CTRIPOUTLSEL = CTRIP_FILTER; // Dig filter output ==> CTRIPOUTL

	// Set up COMPHYSCTL register
	v->COMPHYSCTL.bit.COMPHYS   = 2; // COMP hysteresis set to 2x typical value

	// set up COMPDACCTL register
	v->COMPDACCTL.bit.SELREF    = 0; // VDDA is REF for CMPSS DACs
	v->COMPDACCTL.bit.SWLOADSEL = 0; // DAC updated on sysclock
	v->COMPDACCTL.bit.DACSOURCE = 0; // Ramp bypassed

	// Load DACs - High and Low
	v->DACHVALS.bit.DACVAL = Hi;     // Set DAC-H to allowed MAX +ve current
	v->DACLVALS.bit.DACVAL = Lo;     // Set DAC-L to allowed MAX -ve current

	// digital filter settings - HIGH side
	v->CTRIPHFILCLKCTL.bit.CLKPRESCALE = clkPrescale; // set time between samples, max : 1023
	v->CTRIPHFILCTL.bit.SAMPWIN        = sampwin;     // # of samples in window, max : 31
	v->CTRIPHFILCTL.bit.THRESH         = thresh;      // recommended : thresh > sampwin/2
	v->CTRIPHFILCTL.bit.FILINIT        = 1;           // Init samples to filter input value

	// digital filter settings - LOW side
	v->CTRIPLFILCLKCTL.bit.CLKPRESCALE = clkPrescale; // set time between samples, max : 1023
	v->CTRIPLFILCTL.bit.SAMPWIN        = sampwin;     // # of samples in window, max : 31
	v->CTRIPLFILCTL.bit.THRESH         = thresh;      // recommended : thresh > sampwin/2
	v->CTRIPLFILCTL.bit.FILINIT        = 1;           // Init samples to filter input value

	// Clear the status register for latched comparator events
	v->COMPSTSCLR.bit.HLATCHCLR = 1;
	v->COMPSTSCLR.bit.LLATCHCLR = 1;

	return;
}


void HVDMC_Protection(void)
{
	EALLOW;

	// Configure GPIO used for Trip Mechanism

	//GPIO input for reading the status of the LEM-overcurrent macro block (active low), GPIO40
	//could trip PWM based on this, if desired
	// Configure as Input
//	GpioCtrlRegs.GPBPUD.bit.GPIO40  = 1; // disable pull ups
//	GpioCtrlRegs.GPBMUX1.bit.GPIO40 = 0; // choose GPIO for mux option
//	GpioCtrlRegs.GPBDIR.bit.GPIO40  = 0; // set as input
//	GpioCtrlRegs.GPBINV.bit.GPIO40  = 1; //invert the input such that '0' is good and '1' is bad after inversion
//
//	InputXbarRegs.INPUT2SELECT = 40;     //Select GPIO40 as INPUTXBAR2

	//GPIO99/TZ1
	GpioCtrlRegs.GPDPUD.bit.GPIO99  = 1; // disable pull ups
	GpioCtrlRegs.GPDMUX1.bit.GPIO99 = 0; // choose GPIO for mux option
	GpioCtrlRegs.GPDDIR.bit.GPIO99  = 0; // set as input
	GpioCtrlRegs.GPDINV.bit.GPIO99  = 0; //NO invert the input ,such that '1' is good and '0' is bad after inversion

	InputXbarRegs.INPUT1SELECT = 99;     //Select GPIO99 as INPUTXBAR2


	//Clearing the Fault(active low), GPIO41,
	// Configure as Output
//	GpioCtrlRegs.GPBPUD.bit.GPIO41  = 1; // disable pull ups
//	GpioCtrlRegs.GPBMUX1.bit.GPIO41 = 0; // choose GPIO for mux option
//	GpioCtrlRegs.GPBDIR.bit.GPIO41  = 1; // set as output
//	GpioDataRegs.GPBSET.bit.GPIO41  = 1;

	//Forcing IPM Shutdown (Trip) using GPIO58 (Active high)
	// Configure as Output
//	GpioCtrlRegs.GPBPUD.bit.GPIO58   = 1; // disable pull ups
//	GpioCtrlRegs.GPBMUX2.bit.GPIO58  = 0; // choose GPIO for mux option
//	GpioCtrlRegs.GPBDIR.bit.GPIO58   = 1; // set as output
//	GpioDataRegs.GPBCLEAR.bit.GPIO58 = 1;

	// LEM Current phase V(ADC A2, COMP1) and W(ADC B2, COMP3), High Low Compare event trips
//	LEM_curHi = 2048 + LEM(curLimit);
//	LEM_curLo = 2048 - LEM(curLimit);
//	cmpssConfig(&Cmpss1Regs, LEM_curHi, LEM_curLo);  //Enable CMPSS1 - LEM V
//	cmpssConfig(&Cmpss3Regs, LEM_curHi, LEM_curLo);  //Enable CMPSS3 - LEM W

#if (CNGD == HOT)
	// Shunt Current phase V(ADC A4, COMP2) and W(ADC C2, COMP6), High Low Compare event trips
	SHUNT_curHi = 2048 + SHUNT(curLimit);
	SHUNT_curLo = 2048 - SHUNT(curLimit);
	cmpssConfig(&Cmpss2Regs, SHUNT_curHi, SHUNT_curLo);  //Enable CMPSS2 - Shunt V
	cmpssConfig(&Cmpss6Regs, SHUNT_curHi, SHUNT_curLo);  //Enable CMPSS6 - Shunt U
#endif
/*
	// Configure TRIP 4 to OR the High and Low trips from both comparator 1 & 3
	// Clear everything first
	EPwmXbarRegs.TRIP4MUX0TO15CFG.all  = 0x0000;
	EPwmXbarRegs.TRIP4MUX16TO31CFG.all = 0x0000;
	// Enable Muxes for ored input of CMPSS1H and 1L, i.e. .1 mux for Mux0
	EPwmXbarRegs.TRIP4MUX0TO15CFG.bit.MUX0  = 1;  //cmpss1 - tripH or tripL
	EPwmXbarRegs.TRIP4MUX0TO15CFG.bit.MUX4  = 1;  //cmpss3 - tripH or tripL
	EPwmXbarRegs.TRIP4MUX0TO15CFG.bit.MUX2  = 1;  //cmpss2 - tripH or tripL
	EPwmXbarRegs.TRIP4MUX0TO15CFG.bit.MUX10 = 1;  //cmpss6 - tripH or tripL
	EPwmXbarRegs.TRIP4MUX0TO15CFG.bit.MUX3  = 1;  //inputxbar2 trip

	// Disable all the muxes first
	EPwmXbarRegs.TRIP4MUXENABLE.all = 0x0000;
	// Enable Mux 0  OR Mux 4 to generate TRIP4
	EPwmXbarRegs.TRIP4MUXENABLE.bit.MUX0  = 1;
	EPwmXbarRegs.TRIP4MUXENABLE.bit.MUX4  = 1;
	EPwmXbarRegs.TRIP4MUXENABLE.bit.MUX2  = 1;
	EPwmXbarRegs.TRIP4MUXENABLE.bit.MUX10 = 1;
	EPwmXbarRegs.TRIP4MUXENABLE.bit.MUX1  = 1;

	EPwm1Regs.DCTRIPSEL.bit.DCAHCOMPSEL = 3; //Trip 4 is the input to the DCAHCOMPSEL
	EPwm1Regs.TZDCSEL.bit.DCAEVT1       = TZ_DCAH_HI;
	EPwm1Regs.DCACTL.bit.EVT1SRCSEL     = DC_EVT1;
	EPwm1Regs.DCACTL.bit.EVT1FRCSYNCSEL = DC_EVT_ASYNC;
	EPwm1Regs.TZSEL.bit.DCAEVT1         = 1;           // 1/0 - Enable/Disable One Shot Mode

	EPwm2Regs.DCTRIPSEL.bit.DCAHCOMPSEL = 3; //Trip 4 is the input to the DCAHCOMPSEL
	EPwm2Regs.TZDCSEL.bit.DCAEVT1       = TZ_DCAH_HI;
	EPwm2Regs.DCACTL.bit.EVT1SRCSEL     = DC_EVT1;
	EPwm2Regs.DCACTL.bit.EVT1FRCSYNCSEL = DC_EVT_ASYNC;
	EPwm2Regs.TZSEL.bit.DCAEVT1         = 1;

	EPwm3Regs.DCTRIPSEL.bit.DCAHCOMPSEL = 3; //Trip 4 is the input to the DCAHCOMPSEL
	EPwm3Regs.TZDCSEL.bit.DCAEVT1       = TZ_DCAH_HI;
	EPwm3Regs.DCACTL.bit.EVT1SRCSEL     = DC_EVT1;
	EPwm3Regs.DCACTL.bit.EVT1FRCSYNCSEL = DC_EVT_ASYNC;
	EPwm3Regs.TZSEL.bit.DCAEVT1         = 1;
*/

	EPwm1Regs.TZSEL.bit.CBC6 = 0x1; // Emulator Stop
	EPwm2Regs.TZSEL.bit.CBC6 = 0x1; // Emulator Stop
	EPwm3Regs.TZSEL.bit.CBC6 = 0x1; // Emulator Stop

    EPwm1Regs.TZSEL.bit.OSHT1   = 1;  //enable TZ1 for OSHT
    EPwm2Regs.TZSEL.bit.OSHT1   = 1;  //enable TZ1 for OSHT
    EPwm3Regs.TZSEL.bit.OSHT1   = 1;  //enable TZ1 for OSHT

	// What do we want the OST/CBC events to do?
	// TZA events can force EPWMxA
	// TZB events can force EPWMxB

	EPwm1Regs.TZCTL.bit.TZA = TZ_FORCE_LO; // EPWMxA will go low
	EPwm1Regs.TZCTL.bit.TZB = TZ_FORCE_LO; // EPWMxB will go low

	EPwm2Regs.TZCTL.bit.TZA = TZ_FORCE_LO; // EPWMxA will go low
	EPwm2Regs.TZCTL.bit.TZB = TZ_FORCE_LO; // EPWMxB will go low

	EPwm3Regs.TZCTL.bit.TZA = TZ_FORCE_LO; // EPWMxA will go low
	EPwm3Regs.TZCTL.bit.TZB = TZ_FORCE_LO; // EPWMxB will go low

	// Clear any spurious OV trip
//	EPwm1Regs.TZCLR.bit.DCAEVT1 = 1;
//	EPwm2Regs.TZCLR.bit.DCAEVT1 = 1;
//	EPwm3Regs.TZCLR.bit.DCAEVT1 = 1;

	EPwm1Regs.TZCLR.bit.OST = 1;
	EPwm2Regs.TZCLR.bit.OST = 1;
	EPwm3Regs.TZCLR.bit.OST = 1;

	EDIS;

//************************** End of Prot. Conf. ***************************//
}

// ****************************************************************************
// ****************************************************************************
//TODO PWM Configuration
// ****************************************************************************
// ****************************************************************************
void PWM_1ch_UpDwnCnt_CNF(int16 n, Uint16 period, int16 db) {
	EALLOW;
	// Time Base SubModule Registers
	(*ePWM[n]).TBCTL.bit.PRDLD = TB_IMMEDIATE; // set Immediate load
	(*ePWM[n]).TBPRD = period / 2; // PWM frequency = 1 / period
	(*ePWM[n]).TBPHS.bit.TBPHS = 0;
	(*ePWM[n]).TBCTR = 0;
	(*ePWM[n]).TBCTL.bit.CTRMODE   = TB_COUNT_UPDOWN;
	(*ePWM[n]).TBCTL.bit.HSPCLKDIV = TB_DIV1;
	(*ePWM[n]).TBCTL.bit.CLKDIV    = TB_DIV1;

	(*ePWM[n]).TBCTL.bit.PHSEN    = TB_DISABLE;
	(*ePWM[n]).TBCTL.bit.SYNCOSEL = TB_CTR_ZERO; // sync "down-stream"

	// Counter Compare Submodule Registers
	(*ePWM[n]).CMPA.bit.CMPA = 0; // set duty 0% initially
	(*ePWM[n]).CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	(*ePWM[n]).CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;

	// Action Qualifier SubModule Registers
	(*ePWM[n]).AQCTLA.bit.CAU = AQ_CLEAR;
	(*ePWM[n]).AQCTLA.bit.CAD = AQ_SET;

	// Active high complementary PWMs - Set up the deadband
	(*ePWM[n]).DBCTL.bit.IN_MODE  = DBA_ALL;
	(*ePWM[n]).DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
	(*ePWM[n]).DBCTL.bit.POLSEL   = DB_ACTV_HIC;
	(*ePWM[n]).DBRED = db;
	(*ePWM[n]).DBFED = db;
	EDIS;
}

void PWM_1ch_UpCnt_CNF(int16 n, Uint16 period) {
	EALLOW;
	// Time Base SubModule Registers
	(*ePWM[n]).TBCTL.bit.PRDLD = TB_IMMEDIATE; // set Immediate load
	(*ePWM[n]).TBPRD = period-1; // PWM frequency = 1 / period
	(*ePWM[n]).TBPHS.bit.TBPHS = 0;
	(*ePWM[n]).TBCTR = 0;
	(*ePWM[n]).TBCTL.bit.CTRMODE   = TB_COUNT_UP;
	(*ePWM[n]).TBCTL.bit.HSPCLKDIV = TB_DIV1;
	(*ePWM[n]).TBCTL.bit.CLKDIV    = TB_DIV1;

	(*ePWM[n]).TBCTL.bit.PHSEN    = TB_DISABLE;
	(*ePWM[n]).TBCTL.bit.SYNCOSEL = TB_CTR_ZERO; // sync "down-stream"

	// Counter Compare Submodule Registers
	(*ePWM[n]).CMPA.bit.CMPA        = 0; // set duty 0% initially
	(*ePWM[n]).CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	(*ePWM[n]).CMPCTL.bit.LOADAMODE = CC_CTR_ZERO;

	// Action Qualifier SubModule Registers
	(*ePWM[n]).AQCTLA.bit.CAU = AQ_CLEAR;
	(*ePWM[n]).AQCTLA.bit.ZRO = AQ_SET;

	// Active high complementary PWMs - Set up the deadband
	(*ePWM[n]).DBCTL.bit.IN_MODE  = DBA_ALL;
	(*ePWM[n]).DBCTL.bit.OUT_MODE = DB_FULL_ENABLE;
	(*ePWM[n]).DBCTL.bit.POLSEL   = DB_ACTV_HIC;
	(*ePWM[n]).DBRED = 0;
	(*ePWM[n]).DBFED = 0;
	EDIS;
}

// ****************************************************************************
// ****************************************************************************
//TODO ADC Configuration
// ****************************************************************************
// ****************************************************************************
void ConfigureADC(void)
{
	//Write ADC configurations and power up the ADC for both ADC A
	Uint16 i;

	EALLOW;

	//write configurations for ADC-A
	// External REFERENCE must be provided
	AdcaRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
	AdcaRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
	AdcaRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

	//Set pulse positions to late
	AdcaRegs.ADCCTL1.bit.INTPULSEPOS = 1;

	//power up the ADC
	AdcaRegs.ADCCTL1.bit.ADCPWDNZ = 1;

	//write configurations for ADC-B
	// External REFERENCE must be provided
	AdcbRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
	AdcbRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
	AdcbRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

	//Set pulse positions to late
	AdcbRegs.ADCCTL1.bit.INTPULSEPOS = 1;

	//power up the ADC
	AdcbRegs.ADCCTL1.bit.ADCPWDNZ = 1;

//	//write configurations for ADC-C
	// External REFERENCE must be provided
	AdccRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
	AdccRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
	AdccRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

	//Set pulse positions to late
	AdccRegs.ADCCTL1.bit.INTPULSEPOS = 1;

	//power up the ADC
	AdccRegs.ADCCTL1.bit.ADCPWDNZ = 1;
//
//	//write configurations for ADC-D
	// External REFERENCE must be provided
	AdcdRegs.ADCCTL2.bit.PRESCALE   = 6; //set ADCCLK divider to /4
	AdcdRegs.ADCCTL2.bit.RESOLUTION = RESOLUTION_12BIT;
	AdcdRegs.ADCCTL2.bit.SIGNALMODE = SIGNAL_SINGLE;

	//Set pulse positions to late
	AdcdRegs.ADCCTL1.bit.INTPULSEPOS = 1;

	//power up the ADC
	AdcdRegs.ADCCTL1.bit.ADCPWDNZ = 1;

	//delay for > 1ms to allow ADC time to power up
	for(i = 0; i < 1000; i++){
		asm("   RPT#255 || NOP");
	}

	EDIS;
}

// ****************************************************************************
// ****************************************************************************
// POSITION LOOP UTILITY FUNCTIONS
// ****************************************************************************
// ****************************************************************************

// slew programmable ramper
_iq ramper(_iq in, _iq out, _iq rampDelta) {
	_iq err;

	err = in - out;
	if (err > rampDelta)
		return(out + rampDelta);
  	else if (err < -rampDelta)
  		return(out - rampDelta);
    else
    	return(in);
}

// Ramp Controller for speed reference (Not currently used)
_iq ramper_speed(_iq in, _iq out, _iq rampDelta) {
	_iq err;

	err = in - out;
	if (err > rampDelta)
	{
		if((out+rampDelta)>1.0)
			return(1.0);
		else
			return (out+rampDelta);
	}
  	else if (err < -rampDelta)
  	{
  		if(out-rampDelta<=0.0)
  			return(0.0);
  		else
  			return(out - rampDelta);
  	}
    else
    	return(in);
}



//#################################################
//初始化独立按键 S1
//连接到GPIO61
//-----------------------------------------------
void InitKEY()
{
    EALLOW;
    S1MUX = 0;//GPIO功能
    S1DIR = 0;//输入
    S1PUD = 1;//由于开发板外置了上拉电阻，禁用DSP内部上拉
    EDIS;
}


/************************************************************************/
//扫描读取按键操作函数
//独立IO按键 S1     GPIO27
//扫描按键S2-S6 采用TM1650编码
//用户可以在这里处理按键的内容
/************************************************************************/

//有感可以2个方向运行，无感只能一个方向
/*按键  数码管内容  含义
 * S1   B100        设定速度1，600RPM
 * S2   B200        设定速度2，1000RPM
 * S2   B300        设定速度3，1500RPM
 * S4   A100        驱动板可调电阻设定速度，顺时针
 * S5   A200        驱动板可调电阻设定速度，逆时针转（仅有感支持2个方向运行）
 * S6   F000        停机（或者母线断电）
 * */
Uint16 keyDelay = 300;
void scanKey(void)
{
    //驱动板可调电阻RG的输出，作为速度RPM的给定
    #if (SENSOR_TYPE ==  SENSOR_ON)
        ADC_speed = AdcdResultRegs.ADCRESULT2;
        //有感速度RPM限幅
        if(ADC_speed > sensorOnHighSpeed)
                ADC_speed = sensorOnHighSpeed;
        else if(ADC_speed < sensorOnLowSpeed )
            ADC_speed = sensorOnLowSpeed;

        #ifdef OPEN_LOOP_TEST      //开环设定限幅
        if(ADC_speed > 1000)
                ADC_speed = 1000;
        #endif

    #elif(SENSOR_TYPE ==  SENSOR_OFF)
        //smo无感算法速度RPM限幅
        if(ADC_speed > sensorOffHighSpeed)
                ADC_speed = sensorOffHighSpeed;
        else if(ADC_speed < sensorOffLowSpeed )
            ADC_speed = sensorOffLowSpeed;
    #endif

    if(keyDelay) keyDelay--;
    else if(rS1DAT() == 0x00 )//S1按下
    {

        if(MotorDir == STOP)
            MotorDir = CW;
        else  if(MotorDir == CW)
            MotorDir = CCW;
        else
            MotorDir = STOP;

        //B100
//        TM1650_Send(DIG4,SEG7Table[0x0B]);
//        TM1650_Send(DIG3,SEG7Table[1]);
//        TM1650_Send(DIG2,SEG7Table[0]);
//        TM1650_Send(DIG1,SEG7Table[0]);
    }
    //---------------TM1650获取扫描按键S101 S102---------------------
    //TM1650_Read(CMD_KEY,&keyVal);

    if(keyVal == S2_CODE)
    {
        KEY_speed = 1000;          //按键设定速度值
        speedSorce =1;
        MotorDir = 1;

        //B200
//        TM1650_Send(DIG4,SEG7Table[0x0B]);
//        TM1650_Send(DIG3,SEG7Table[2]);
//        TM1650_Send(DIG2,SEG7Table[0]);
//        TM1650_Send(DIG1,SEG7Table[0]);
    }
    //S3接到SEGB和DIG1上
    if(keyVal == S3_CODE)
    {
        KEY_speed = 1500;          //按键设定速度值
        speedSorce =1;
        MotorDir = 1;

        //B300
//        TM1650_Send(DIG4,SEG7Table[0x0B]);
//        TM1650_Send(DIG3,SEG7Table[3]);
//        TM1650_Send(DIG2,SEG7Table[0]);
//        TM1650_Send(DIG1,SEG7Table[0]);
    }
    //S4接到SEGC和DIG1上
    if(keyVal == S4_CODE)
    {
        // A100
//        TM1650_Send(DIG4,SEG7Table[0x0A]);
//        TM1650_Send(DIG3,SEG7Table[1]);
//        TM1650_Send(DIG2,SEG7Table[0]);
//        TM1650_Send(DIG1,SEG7Table[0]);

        speedSorce =0;
        MotorDir = 1;
    }
    //S5接到SEGD和DIG1上
    if(keyVal == S5_CODE)
    {
#if (SENSOR_TYPE ==  SENSOR_ON)
        // A200
//        TM1650_Send(DIG4,SEG7Table[0x0A]);
//        TM1650_Send(DIG3,SEG7Table[2]);
//        TM1650_Send(DIG2,SEG7Table[0]);
//        TM1650_Send(DIG1,SEG7Table[0]);
#elif(SENSOR_TYPE ==  SENSOR_OFF)
        //A100
        TM1650_Send(DIG4,SEG7Table[0x0A]);
        TM1650_Send(DIG3,SEG7Table[1]);
        TM1650_Send(DIG2,SEG7Table[0]);
        TM1650_Send(DIG1,SEG7Table[0]);
#endif
        speedSorce =0;
        MotorDir = 2;
    }
    //S6接到SEGE和DIG1上
    if(keyVal == S6_CODE)
    {
        // F000
//        TM1650_Send(DIG4,SEG7Table[0x0F]);
//        TM1650_Send(DIG3,SEG7Table[0]);
//        TM1650_Send(DIG2,SEG7Table[0]);
//        TM1650_Send(DIG1,SEG7Table[0]);

        MotorDir = 0;
        speedSorce =0;
    }
}


unsigned int CRCcode;
char CmdT[20];
int GetCRC16(char *inPtr, unsigned int len);
char SUMcheck(char *dataBuf,Uint16 len);
//串口上传数据，进行图形曲线的绘制
//波特率1450000bps
//上传通道数 设定到 CmdT[0]
// 如果需要上传更密集的曲线以便观测图形的连续性，则请自行修改为观测1条曲线�?
void DrawLine()
{
    unsigned int CRCcode;
    char CmdT[20];
    int16 temp ;
        //上传参数，配合电机软件观测
        //上传格式  ： 参数数量 + （2个byte为一个参数，高位在前） 参数1 参数2 。。。。。 + 和校验
       CmdT[0]= 4;// 设置通道数

#if SCIA_FIFO_EN
       while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
       SciaRegs.SCITXBUF.all = CmdT[0];
#else
       scia_xmit(CmdT[0]);//n个参数
#endif

//
//     /*  可以查看的参数，如果是IQ格式，需要转换为浮点数，乘以1000放大为整数，�?加上1000 （因为串口图形软件只能显示正数，�?000相当于抬�?000个单位）
//      *  除了以下参数之外，任何参数均可上传进行实时观�?
//      * _IQtoF(svgen1.Ta),_IQtoF(svgen1.Tb),_IQtoF(svgen1.Tc)
//      * _IQtoF(clarke1.Alpha )，_IQtoF(clarke1.Beta ) �?_IQtoF(park1.Qs),_IQtoF(park1.Qs)
//      * _IQtoF(qep1.ElecTheta), _IQtoF(qep1.MechTheta)
//      * _IQtoF(pi_iq.Ref)，_IQtoF(pi_iq.Fbk)，_IQtoF(pi_iq.Out)
//      * _IQtoF(pi_id.Ref)，_IQtoF(pi_id.Fbk)，_IQtoF(pi_id.Out)
//      *
//      * 如果是正整数，直接赋值查看即�?
//      *  EQep1Regs.QPOSCNT,qep1.QepCountIndex
//      * */
//

//#if AD7606EN
//       temp = AD7606_Buf[IU_7606];
//#else
//       temp = AdcdResultRegs.ADCRESULT0;    //U相电流原始�?
//#endif

#if AD7606EN
       temp = AD7606_Buf[UU_7606];
#else
       temp = AdcaResultRegs.ADCRESULT1;;  //U电压
#endif

       if(speed1.SpeedRpm < 0)//电机1显示正数
                 temp =  -speed1.SpeedRpm;//电机1反馈速度RPM   //IQ格式  RPM1000+1000*_IQtoF(speed1.Speed);
             else
                 temp =  speed1.SpeedRpm;// 电机1反馈速度RPM

       CmdT[1] = (temp)>>8;
       CmdT[2] = (temp)&0XFF;
#if SCIA_FIFO_EN
       while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
       SciaRegs.SCITXBUF.all = CmdT[1];
       SciaRegs.SCITXBUF.all = CmdT[2];
#else
       HexPrintf(temp);
#endif



//#if AD7606EN
//       temp = AD7606_Buf[IV_7606];
//#else
//       temp =  AdcdResultRegs.ADCRESULT1;;//V相电流原始�?
//#endif

#if AD7606EN
       temp = AD7606_Buf[IW_7606];
#else
       temp = AdcdResultRegs.ADCRESULT1;//编码器角度0-2500
#endif

       if(speed1_2.SpeedRpm < 0)//电机2显示正数
                 temp =  -speed1_2.SpeedRpm;// 电机2反馈速度RPM
             else
                 temp =  speed1_2.SpeedRpm;// 电机2反馈速度RPM
       CmdT[3] = (temp)>>8;
       CmdT[4] = (temp)&0XFF;

#if SCIA_FIFO_EN
       while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
       SciaRegs.SCITXBUF.all = CmdT[3];
       SciaRegs.SCITXBUF.all = CmdT[4];
#else
       HexPrintf(temp);
#endif


#if AD7606EN
       temp = AD7606_Buf[IW_7606];
#else
       temp = AdcdResultRegs.ADCRESULT2;
#endif
       temp = EQep1Regs.QPOSCNT>>2; //编码器1角度0-2500

       CmdT[5] = (temp)>>8;
       CmdT[6] = (temp)&0XFF;
#if SCIA_FIFO_EN
       while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
       SciaRegs.SCITXBUF.all = CmdT[5];
       SciaRegs.SCITXBUF.all = CmdT[6];
#else
       HexPrintf(temp);
#endif


#if AD7606EN
       temp = AD7606_Buf[UU_7606];
#else
       temp = AdcaResultRegs.ADCRESULT0;;  //U电压
#endif
       temp = EQep2Regs.QPOSCNT>>2;// 编码器2角度0-2500

       CmdT[7] = (temp)>>8;
       CmdT[8] = (temp)&0XFF;
#if SCIA_FIFO_EN
       while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
       SciaRegs.SCITXBUF.all = CmdT[7];
       SciaRegs.SCITXBUF.all = CmdT[8];
#else
       HexPrintf(temp);
#endif

//#if AD7606EN
//       temp = AD7606_Buf[UV_7606];
//#else
//       temp = AdcMirror.ADCRESULT5; //V电压
//#endif

//     CmdT[9] = (temp)>>8;
//     CmdT[10] = (temp)&0XFF;
//#if SCIA_FIFO_EN
//       while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
//       SciaRegs.SCITXBUF.all = CmdT[9];
//       SciaRegs.SCITXBUF.all = CmdT[10];
//#else
//       HexPrintf(temp);
//#endif



//
//     CmdT[11] = (temp)>>8;
//     CmdT[12] = (temp)&0XFF;
//#if SCIA_FIFO_EN
//       while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
//       SciaRegs.SCITXBUF.all = CmdT[11];
//       SciaRegs.SCITXBUF.all = CmdT[12];
//#else
//       HexPrintf(temp);
//#endif

#if DRAWLINE_CHECK
           CRCcode = SUMcheck(&CmdT[0],(CmdT[0]<<1)+1);//上传和校验
    #if SCIA_FIFO_EN
           while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
           SciaRegs.SCITXBUF.all = CRCcode&0xff;
    #else
           scia_xmit(CRCcode&0xff);
    #endif

#else
           CRCcode = GetCRC16(&CmdT[0],(CmdT[0]<<1)+1);//上传CRC校验

    #if SCIA_FIFO_EN
           while(SciaRegs.SCIFFTX.bit.TXFFST >= 14);
           SciaRegs.SCITXBUF = CRCcode>>8;
           SciaRegs.SCITXBUF = CRCcode&0xff;
    #else
           HexPrintf(CRCcode);
    #endif

#endif
		}
//#################################################
//CRC 校验
//-----------------------------------------------
int GetCRC16(char *inPtr, unsigned int len) {
    unsigned int crc = 0xffff;
    unsigned char index;

    while (len > 0) {
        crc ^= (*inPtr)&0xff;
        for (index = 0; index < 8; index++) {
            if ((crc & 0x0001) == 0)
                crc = crc >> 1;
            else {
                crc = crc >> 1;
                crc ^= 0xa001;
            }
        }
        len -= 1;
        inPtr++;
    }
    return (((crc & 0x00ff) << 8) | ((crc & 0xff00) >> 8));
}


//和校验； 注意返回是8bit数
char SUMcheck(char *dataBuf,Uint16 len)
{
    Uint16 sumData,i;

    sumData=0;
    for(i=0;i<len;i++)
    {
        sumData +=dataBuf[i];
    }
    return sumData&0xff;
}

/****************************************************************************
 * End of Code *
 * ***************************************************************************
 */
