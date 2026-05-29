#ifndef __MOTOR_IIC_H
#define __MOTOR_IIC_H

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//IIC
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// I2C Message Structure
typedef struct I2CSlaveMSG{
  Uint16 IntSRC[10];            //中断源            测试用
  Uint16 IntSRCCnt;             //中断源记录  测试用
  Uint16 MasterStatus;          //自行软件定义的IIC状态
  Uint16 SlavePHYAddress;       //IIC物理地址（硬件地址）
  Uint16 LogicAddr;             //类似于EEPROM，需要提供逻辑地址
  Uint16 Len;                   //操作数据的长度（不含物理地址）
  Uint16 MsgInBuffer[4]; //发送数组，最大4个深度
  Uint16 MsgOutBuffer[4];//接收数组，最大4个深度
  Uint16 IIC_TimerOUT;   //软件定义的超时变量，在1ms定时器中计数
}I2CSlaveMSG;

extern I2CSlaveMSG TM1650;

extern int Tmp;
extern char keyVal,LigntVal;
extern char SEG7Table[];

void Init_I2C(void);
void Init_TM1650(void);
void TM1650_Send(char addr,char data);
void I2CA_Tx_STOP(struct I2CSlaveMSG *msg);
void I2CA_Txdata_NoSTOP(struct I2CSlaveMSG *msg);
Uint16 I2CA_Rxdata_STOP(struct I2CSlaveMSG *msg);
void TM1650_Read(char addr, char *data);
void I2CMaster_Init(void);
void I2CWrite(uint16_t slaveAddr, uint16_t byteCount, bool sendStopCondition);
uint16_t I2CRead(uint16_t slaveAddr, uint16_t byteCount, bool sendStopCondition);
void TM1650_Send(char addr,char data);

void Init_EEPROM(void);
void EEPROM_Read(char addr,char len);
void EEPROM_Send(char addr,char data);


#define EE_PAGE_SIZE   8 //AT24C02 每页8个字节
#define EE_PAGE_NUM    32//AT24C02 一共有32页
#define EE_MEM_BYTE    256//总的容量，单位byte

#define AT24CO2_TIMER_OUT 3 //ms为单位
#define IIC_RST_BIT 0X0020      //IIC 复位

// Status Flags
#define I2C_AL_BIT          0x0001
#define I2C_NACK_BIT        0x0002
#define I2C_ARDY_BIT        0x0004
#define I2C_RRDY_BIT        0x0008
#define I2C_SCD_BIT         0x0020

// I2C State defines
#define IIC_IDLE               0
#define IIC_WRITE              1
#define IIC_READ_STEP1         2
#define IIC_READ_STEP2         3
#define IIC_READ_STEP3         4
#define IIC_BUS_BUSY           5
#define IIC_BUS_ERROR          6

#define EE_COMM_ID     0xA2 //宏定义EEPROM串口操作的地址




//与TM1650有关的物理地址（需要右移动1位进行标准的IIC操作；标准IIC 的 LSB为读写位，高7位为物理地址位）
#define CMD_KEY  (0X49)>>1  //按键模式 ADDR

#define CMD_SEG  (0X48)>>1  //显示模式 ADDR
//数码管右边第一个定义为DIG1
//#define DIG1  (0X68)>>1   //DIG1 ADDR
//#define DIG2  (0X6A)>>1 //DIG2 ADDR
//#define DIG3  (0X6C)>>1 //DIG3 ADDR
//#define DIG4  (0X6E)>>1 //DIG4 ADDR

//数码管左边第一个定义为DIG1
#define DIG1  (0X6E)>>1 //DIG1 ADDR
#define DIG2  (0X6C)>>1 //DIG2 ADDR
#define DIG3  (0X6A)>>1 //DIG3 ADDR
#define DIG4  (0X68)>>1 //DIG4 ADDR

#define I2C_SLAVE_ADDRESS 0x6AU
#define I2C_OWN_ADDRESS 0x30U
//
// I2C GPIO pins
//
#define GPIO_PIN_SDAA        32U  // GPIO number for I2C SDAA
#define GPIO_PIN_SCLA        33U  // GPIO number for I2C SCLA

extern char I2C_NUMBYTES ; // 0x2U
extern uint16_t I2C_TXdata[];
extern uint16_t I2C_RXdata[];

#endif //__MOTOR_EXINT_H

