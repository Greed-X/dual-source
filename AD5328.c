#include "F28x_Project.h"     // Device Headerfile and Examples Include File
#include "AD5328.h"


//-----------AD5328 初始化--------------------
void initAD5328()
{

    EALLOW;
    AD5328_SYNC_MUX = 0;
    AD5328_SYNC_DIR = 1;

    AD5328_LDAC_MUX = 0;
    AD5328_LDAC_DIR = 1;

    AD5328_SCLK_MUX = 0;
    AD5328_SCLK_DIR = 1;

    AD5328_DIN_MUX = 0;
    AD5328_DIN_DIR = 1;
    EDIS;

    AD5328_LDAC_H();
    AD5328_SCLK_L();
    AD5328_DIN_L();
    AD5328_SYNC_H();


    DELAY_US(1000000);

    AD5238_Write(AD5328_LOAD_SIG);
    AD5238_Write(AD5238_GAIN2_REFEXT_BUF);

    AD5238_Write(DA1|0x200);
    AD5238_Write(DA2|0x400);
    AD5238_Write(DA3|0x600);
    AD5238_Write(DA4|0x800);
    AD5238_Write(DA5|0xa00);
    AD5238_Write(DA6|0xc00);
    AD5238_Write(DA7|0xe00);
    AD5238_Write(DA8|0xfff);

    AD5328_LDAC_L();
    asm(" RPT #25 || NOP"); //注意延时
    AD5328_LDAC_H();
}


/*
*********************************************************************************************************
*   功能说明: 发送16个bit数据。
*   形    参: _cmd : 数据
*   返 回 值: 无
*********************************************************************************************************
*/
void AD5238_Write(Uint16 _cmd)
{
    char i;
    AD5328_SYNC_L();
    asm(" RPT #5 || NOP"); //注意延时 CLK频率
    for(i = 0; i < 16; i++)
    {
        if (_cmd & 0x8000) //先发高bit
        {
            AD5328_DIN_H();
        }
        else
        {
            AD5328_DIN_L();
        }

//        GpioDataRegs.GPADAT.bit.AD5328_DIN_GPIO = _cmd & 0x8000?1:0;

        AD5328_SCLK_L();
        _cmd <<= 1;
        asm(" RPT #5 || NOP"); //注意延时 CLK频率
        AD5328_SCLK_H();
    }
    AD5328_SYNC_H();
}


Uint16 chxBuf[]={0X0000,0X1000,0X2000,0X3000,0X4000,0X5000,0X6000,0X7000}; //通道编码

//设置DAC输出电压值, chx范围通道1~8 ， fval范围0.0 ~ 5.0
void AD5238_Volt(Uint16 chx, float fval)
{
    Uint16 code1;

    if( (chx <= 8 ) && (chx!=0) )
    {
        if((fval<=5.0) && (fval>=0.0) )
        {
            code1 = 4095*(fval/5.0);
            AD5238_Write( chxBuf[chx-1] | code1 );
        }

    }

}

