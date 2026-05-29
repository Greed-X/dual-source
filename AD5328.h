#ifndef __AD5328_H
#define __AD5328_H


//-----------AD5328--------------------
//更新数据输出
#define AD5328_LDAC_GPIO GPIO86
#define AD5328_LDAC_MUX GpioCtrlRegs.GPCMUX2.bit.AD5328_LDAC_GPIO
#define AD5328_LDAC_DIR GpioCtrlRegs.GPCDIR.bit.AD5328_LDAC_GPIO
#define AD5328_LDAC_H() GpioDataRegs.GPCSET.bit.AD5328_LDAC_GPIO =1
#define AD5328_LDAC_L() GpioDataRegs.GPCCLEAR.bit.AD5328_LDAC_GPIO =1

//使能片选----
#define AD5328_SYNC_GPIO GPIO84
#define AD5328_SYNC_MUX GpioCtrlRegs.GPCMUX2.bit.AD5328_SYNC_GPIO
#define AD5328_SYNC_DIR GpioCtrlRegs.GPCDIR.bit.AD5328_SYNC_GPIO
#define AD5328_SYNC_H() GpioDataRegs.GPCSET.bit.AD5328_SYNC_GPIO =1
#define AD5328_SYNC_L() GpioDataRegs.GPCCLEAR.bit.AD5328_SYNC_GPIO =1

#define AD5328_SCLK_GPIO GPIO58
#define AD5328_SCLK_MUX GpioCtrlRegs.GPBMUX2.bit.AD5328_SCLK_GPIO
#define AD5328_SCLK_DIR GpioCtrlRegs.GPBDIR.bit.AD5328_SCLK_GPIO
#define AD5328_SCLK_H() GpioDataRegs.GPBSET.bit.AD5328_SCLK_GPIO =1
#define AD5328_SCLK_L() GpioDataRegs.GPBCLEAR.bit.AD5328_SCLK_GPIO =1

//数据输出给DAC模块
#define AD5328_DIN_GPIO GPIO85
#define AD5328_DIN_MUX GpioCtrlRegs.GPCMUX2.bit.AD5328_DIN_GPIO
#define AD5328_DIN_DIR GpioCtrlRegs.GPCDIR.bit.AD5328_DIN_GPIO
#define AD5328_DIN_H() GpioDataRegs.GPCSET.bit.AD5328_DIN_GPIO =1
#define AD5328_DIN_L() GpioDataRegs.GPCCLEAR.bit.AD5328_DIN_GPIO =1


#define AD5328_LOAD_SIG  0xA2//LOAD引脚设置更新

#define AD5238_GAIN1_REFEXT_BUF 0X800A //外置基准源2.5V，放大倍数1 （范围0-2.5V）
#define AD5238_GAIN2_REFEXT_BUF 0X803A //外置基准源2.5V，放大倍数2 （范围0-5V）

#define DA1 0X0000
#define DA2 0X1000
#define DA3 0X2000
#define DA4 0X3000
#define DA5 0X4000
#define DA6 0X5000
#define DA7 0X6000
#define DA8 0X7000

void initAD5328(void);
void AD5238_Write(Uint16 _cmd);
void AD5238_Volt(Uint16 chx, float fval);


#endif //__MOTOR_EXINT_H

