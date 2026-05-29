#include "F28x_Project.h"     // Device Headerfile and Examples Include File
#include "sci_base.h"

interrupt void uartRx_isr(void);

//-----------------------------------------------
//串口初始化
// 波特率 baud = LSPCLK/8/((BRR+1)
// 1450000bps   8N1
// FIFO使用
//-----------------------------------------------
void SCI_Init()
{
    //
    //LSPCLK 时钟配置  RM手册P345
    //LSPCLK = 200MHz
    //
      EALLOW;
      ClkCfgRegs.LOSPCP.bit.LSPCLKDIV= 0;  // SYSCLK/1
      EDIS;


    // For this example, only init the pins for the SCI-A port.
    //  GPIO_SetupPinMux() - Sets the GPxMUX1/2 and GPyMUX1/2 register bits
    //  GPIO_SetupPinOptions() - Sets the direction and configuration of the GPIOS
    // These functions are found in the F2837xD_Gpio.c file.
    //
   GPIO_SetupPinMux(28, GPIO_MUX_CPU1, 1);
   GPIO_SetupPinOptions(28, GPIO_INPUT, GPIO_PUSHPULL);
   GPIO_SetupPinMux(29, GPIO_MUX_CPU1, 1);
   GPIO_SetupPinOptions(29, GPIO_OUTPUT, GPIO_ASYNC);

    SciaRegs.SCICTL1.bit.SWRESET = 0;

    SciaRegs.SCICCR.all =0x0007;   // 1 stop bit,  No loopback
                                   // No parity,8 char bits,
    //RM手册 P2110 波特率计算
    // async mode, idle-line protocol
    // baud = LSPCLK/8/((BRR+1)

        //当 LSPCLK = 200MHz
        //当 SCIHBAUD = 0       波特率bps                当 SCIHBAUD = 10
        //   SCILBAUD =   216--> 115200 ;                   SCILBAUD = 43--> 9600 ;
        //            =   97--> 256000
        //            =   26  -->921600
        //            = 16 ==>1450000
    SciaRegs.SCIHBAUD.all = 0;
    SciaRegs.SCILBAUD.all = 16;

    SciaRegs.SCICTL1.bit.SWRESET = 1; // Relinquish SCI from Reset
    SciaRegs.SCIFFTX.bit.SCIRST=1;

    SciaRegs.SCIFFRX.bit.RXFFIL = 1;      //设置FIFO深度
    SciaRegs.SCICTL1.bit.TXENA = 1;       //使能发送
    SciaRegs.SCICTL1.bit.RXENA = 1;       //使能接收

//  SciaRegs.SCICTL2.bit.TXINTENA =1;
//  SciaRegs.SCICTL2.bit.RXBKINTENA =1;
//  SciaRegs.SCIFFTX.bit.TXFFIENA = 0; //禁止发送中断使能

    //中断配置步骤-----1
    SciaRegs.SCIFFTX.bit.TXFFIL = 16;       //发送FIFO深度
    SciaRegs.SCIFFTX.bit.SCIFFENA = 1;      //使能FIFO中断
    SciaRegs.SCIFFRX.bit.RXFFIENA=1;
    EALLOW;
    PieVectTable.SCIA_RX_INT = &uartRx_isr;    //中断配置步骤-----2
    EDIS;
    PieCtrlRegs.PIEIER9.bit.INTx1 = 1;         //中断配置步骤-----3
    IER |= M_INT9;                             //中断配置步骤-----4

    SciaRegs.SCIFFCT.all=0x00;
    SciaRegs.SCIFFTX.bit.TXFFIL=1;
    SciaRegs.SCIFFRX.bit.RXFIFORESET=1;
}

//#################################################
//-----------------------------------------------
//发送一个字节/字符
//-----------------------------------------------
void scia_xmit(int a)
{
    Uint32 WaitTimer = 0;

    //while (SciaRegs.SCIFFTX.bit.TXFFST != 0)
    while(SciaRegs.SCICTL2.bit.TXEMPTY != 1)
    {
        WaitTimer++;
        if(WaitTimer > TIMEROUTSCI)break;
    }
    if(WaitTimer <= TIMEROUTSCI)
        SciaRegs.SCITXBUF.all = a;
}

void HexPrintf(int d)
{
//  if(d<=0xff)
//  {
//      scia_xmit(0);
//      scia_xmit(d);
//  }
//  else
//  {
        scia_xmit(d>>8);
        scia_xmit(d);
//  }
}


//#################################################
//-----------------------------------------------
//发送字符串
//Enter1 字符串前的回车换行次数   Enter2 字符串后的回车换行次数
//-----------------------------------------------
void sciPutString(char Enter1,char *s, char Enter2)
{
    char i;

    for(i=0;i<Enter1;i++)
    {
        scia_xmit(0x0D);
        scia_xmit(0x0A);
    }

    while(*s!=0)
    {
        scia_xmit(*(s++));
    }

    for(i=0;i<Enter2;i++)
    {
        scia_xmit(0x0D);
        scia_xmit(0x0A);
    }
}

//#################################################
//串口接收中断函数
//-----------------------------------------------
interrupt void uartRx_isr(void)
{
    Uint16 revData;

    SciaRegs.SCIFFRX.bit.RXFFINTCLR=1;      // Clear Interrupt flag
    PieCtrlRegs.PIEACK.all = PIEACK_GROUP9;

    if(SciaRegs.SCIFFRX.bit.RXFFOVF == 0)//接收FIFO未溢出
    {
        //接收串口数据
        while(SciaRegs.SCIFFRX.bit.RXFFST)
        {
            revData = SciaRegs.SCIRXBUF.all;//从接收寄存器中取出数据

            scia_xmit(revData);//将接收到的数据原封不动发送回串口助手，进行收发测试

        }
    }
    else
    {
        //用户这里做串口硬件溢出的处理,可以完全读取出FIFO里的数据或者清空FIFO
        //这里清空FIFO操作
        SciaRegs.SCIFFRX.bit.RXFFOVRCLR=1;   // Clear HW Overflow flag
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 0;  //Write 0 to reset the FIFO pointer to zero, and hold in reset.
        SciaRegs.SCIFFRX.bit.RXFIFORESET = 1 ; //Re-enable receive FIFO operation
    }
}


//-------------------------------以下都为 标准 printf函数连接--------------------------------------------------------------
//#################################################
//-----------------------------------------------
//printf 函数连接
//-----------------------------------------------
void open_uart_debug (void)
{
    int status=0;
    status = add_device("uart", _MSA, my_open, my_close, my_read, my_write, my_lseek, my_unlink, my_rename);
    if (status == 0) {
        freopen("uart:", "w", stdout);      // open uart and redirect stdout to UART
        setvbuf(stdout, NULL, _IONBF, 0);   // disable buffering for stdout
    }
}

int my_open(const char *path, unsigned flags, int fno)
{
    //scia_fifo_init();
    //scia_echoback_init();
    path = path;
    flags = flags;
    fno = fno;
    return 0;
}

int my_close(int fno)
{
    fno =fno;
    return 0;
}

int my_read(int fno, char *buffer, unsigned count)
{
    fno = fno;
    buffer = buffer;
    count = count;
    return 0;
}

int my_write(int fno, const char *buffer, unsigned count)
{
    int i=0;
    fno = fno;

    while(count-- > 0) {
        scia_xmit(buffer[i++]);
    }
    return count;
}

off_t my_lseek(int fno, off_t offset, int origin)
{
    fno = fno; offset = offset; origin = origin;
    return 0;
}

int my_unlink(const char *path)
{
    path = path;
    return 0;
}

int my_rename(const char *old_name, const char *new_name)
{
    old_name = old_name;
    new_name = new_name;
    return 0;
}





