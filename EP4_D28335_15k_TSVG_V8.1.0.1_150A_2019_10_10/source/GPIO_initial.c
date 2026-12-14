#include "DSP2833x_Device.h"     // DSP2833x Headerfile Include File
#include "DSP2833x_Examples.h"   // DSP2833x Examples Include File
#include "function.h"
#include "IQmathLib.h"

#define PWM1_INT_ENABLE  1
#define PWM2_INT_ENABLE  1
#define PWM3_INT_ENABLE  1
#define PWM4_INT_ENABLE  1
#define PWM5_INT_ENABLE  1
#define PWM6_INT_ENABLE  1
#define DBT  200
 
void scib_fifo_init(void);
void scic_fifo_init(void);
void InitEPwmTimer(void);
void ADC_init(void);
#pragma CODE_SECTION(scib_fifo_init,"ramfuncs");  
#pragma CODE_SECTION(scic_fifo_init,"ramfuncs");  
#pragma CODE_SECTION(InitEPwmTimer,"ramfuncs");  
#pragma CODE_SECTION(ADC_init,"ramfuncs");  

void InitEPwmTimer()
{

   EALLOW;
   SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 0;      // Stop all the TB clocks
   EDIS;

   // Setup Sync
   EPwm1Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;  // Pass through
   EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;  // Pass through
   EPwm3Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;  // Pass through
   EPwm4Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;  // Pass through
   EPwm5Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;  // Pass through
   EPwm6Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;  // Pass through

   // Allow each timer to be sync'ed
   EPwm1Regs.TBCTR = 0x0000;                      // Clear counter
   EPwm2Regs.TBCTR = 0x0000;
   EPwm3Regs.TBCTR = 0x0000;
   EPwm4Regs.TBCTR = 0x0000;
   EPwm5Regs.TBCTR = 0x0000;
   EPwm6Regs.TBCTR = 0x0000;

	// Initialization Time
	//========================
	// EPWM Module 1 config
	EPwm1Regs.TBPRD = PWM_PERIOD1;
	EPwm1Regs.TBPHS.all = 0; // Set Phase register to zero
	EPwm1Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Symmetrical mode
	EPwm1Regs.TBCTL.bit.PHSEN = TB_DISABLE; // Master module
	EPwm1Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	EPwm1Regs.TBCTL.bit.SYNCOSEL = TB_CTR_ZERO;  // Sync down-stream module
	EPwm1Regs.TBCTL.bit.HSPCLKDIV = TB_DIV2;     // HIGH SPEED TIME BASE PRESCALE BITS /2 BY FAULT ON RESET
	EPwm1Regs.TBCTL.bit.CLKDIV = TB_DIV1;        // TIME BASE PRESCALE BITS /1 BY FAULT ON RESET
	EPwm1Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	EPwm1Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	EPwm1Regs.CMPCTL.bit.LOADAMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm1Regs.CMPCTL.bit.LOADBMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm1Regs.AQCTLA.bit.CAU = AQ_CLEAR; // set actions for EPWM1A
	EPwm1Regs.AQCTLA.bit.CAD = AQ_SET;
	EPwm1Regs.AQCTLB.bit.CBU = AQ_CLEAR; // set actions for EPWM1B
	EPwm1Regs.AQCTLB.bit.CBD = AQ_SET;    //EPwm1Regs.AQCTLA.bit.ZRO = AQ_SET; // set actions for EPWM1A


	//EPwm1Regs.DBCTL.bit.IN_MODE = 0x1;
	EPwm1Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE; 	// enable Dead-band module
	EPwm1Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC; 		// Active Hi complementary
	EPwm1Regs.DBFED = DBT; // 下降沿延时时间187*6.67L*2
	EPwm1Regs.DBRED = DBT; // 上升沿延时时间187*6.67L*2

	// EPWM Module 2 config
	EPwm2Regs.TBPRD = PWM_PERIOD1;// Period = 5859*2*2*6.67L=156.240us
	EPwm2Regs.TBPHS.all = 0; // Set Phase register to zero
	EPwm2Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;// Symmetrical mode
	EPwm2Regs.TBCTL.bit.PHSEN = TB_ENABLE;      // Slave module
	EPwm2Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	EPwm2Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN;  // sync flow-through
	EPwm2Regs.TBCTL.bit.HSPCLKDIV = TB_DIV2;    // HIGH SPEED TIME BASE PRESCALE BITS /2 BY FAULT ON RESET
	EPwm2Regs.TBCTL.bit.CLKDIV = TB_DIV1;       // TIME BASE PRESCALE BITS /1 BY FAULT ON RESET
	EPwm2Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	EPwm2Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	EPwm2Regs.CMPCTL.bit.LOADAMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm2Regs.CMPCTL.bit.LOADBMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm2Regs.AQCTLA.bit.CAU = AQ_CLEAR; // set actions for EPWM1A
	EPwm2Regs.AQCTLA.bit.CAD = AQ_SET;
	EPwm2Regs.AQCTLB.bit.CBU = AQ_CLEAR; // set actions for EPWM1B
	EPwm2Regs.AQCTLB.bit.CBD = AQ_SET;    //EPwm1Regs.AQCTLA.bit.ZRO = AQ_SET; // set actions for EPWM1A

	//1、3信号相同，2、4信号相同，死区设置
	EPwm2Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE; // enable Dead-band module
	EPwm2Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC; // Active Hi complementary
	EPwm2Regs.DBFED = DBT; 		// 下降沿延时时间187*6.67L*2
	EPwm2Regs.DBRED = DBT; 		// 上升沿延时时间187*6.67L*2
	//============================================================

	// EPWM Module 3 config
	EPwm3Regs.TBPRD = PWM_PERIOD1;// Period = 5859*2*2*6.67L=156.240us
	EPwm3Regs.TBPHS.all = 0; // Set Phase register to zero
	EPwm3Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Symmetrical mode
	EPwm3Regs.TBCTL.bit.PHSEN = TB_DISABLE; // Master module
	EPwm3Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	EPwm3Regs.TBCTL.bit.SYNCOSEL = TB_CTR_ZERO; // Sync down-stream module
	EPwm3Regs.TBCTL.bit.HSPCLKDIV = TB_DIV2; // HIGH SPEED TIME BASE PRESCALE BITS /2 BY FAULT ON RESET
	EPwm3Regs.TBCTL.bit.CLKDIV = TB_DIV1; // TIME BASE PRESCALE BITS /1 BY FAULT ON RESET
	EPwm3Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	EPwm3Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	EPwm3Regs.CMPCTL.bit.LOADAMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm3Regs.CMPCTL.bit.LOADBMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm3Regs.AQCTLA.bit.CAU = AQ_CLEAR; // set actions for EPWM1A
	EPwm3Regs.AQCTLA.bit.CAD = AQ_SET;
	EPwm3Regs.AQCTLB.bit.CBU = AQ_CLEAR; // set actions for EPWM1B
	EPwm3Regs.AQCTLB.bit.CBD = AQ_SET;    //EPwm1Regs.AQCTLA.bit.ZRO = AQ_SET; // set actions for EPWM1A

	EPwm3Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE; 	// enable Dead-band module
	EPwm3Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC; 		// Active Hi complementary
	EPwm3Regs.DBFED = DBT; // 下降沿延时时间187*6.67L*2
	EPwm3Regs.DBRED = DBT; // 上升沿延时时间187*6.67L*2


	// EPWM Module 4 config
	EPwm4Regs.TBPRD = PWM_PERIOD1;// Period = 5859*2*2*6.67L=156.240us
	EPwm4Regs.TBPHS.all = 0; // Set Phase register to zero
	EPwm4Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;// Symmetrical mode
	EPwm4Regs.TBCTL.bit.PHSEN = TB_ENABLE; // Slave module
	EPwm4Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	EPwm4Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN; // sync flow-through
	EPwm4Regs.TBCTL.bit.HSPCLKDIV = TB_DIV2; // HIGH SPEED TIME BASE PRESCALE BITS /2 BY FAULT ON RESET
	EPwm4Regs.TBCTL.bit.CLKDIV = TB_DIV1; // TIME BASE PRESCALE BITS /1 BY FAULT ON RESET
	EPwm4Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	EPwm4Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	EPwm4Regs.CMPCTL.bit.LOADAMODE = 2; // load on CTR=Zero
	EPwm4Regs.CMPCTL.bit.LOADBMODE = 2; // load on CTR=Zero
	EPwm4Regs.AQCTLA.bit.CAU = AQ_CLEAR; // set actions for EPWM1A
	EPwm4Regs.AQCTLA.bit.CAD = AQ_SET;
	EPwm4Regs.AQCTLB.bit.CBU = AQ_CLEAR; // set actions for EPWM1B
	EPwm4Regs.AQCTLB.bit.CBD = AQ_SET;    //EPwm1Regs.AQCTLA.bit.ZRO = AQ_SET; // set actions for EPWM1A

	//1、3信号相同，2、4同，死区设置
	EPwm4Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE; // enable Dead-band module
	EPwm4Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC; // Active Hi complementary
	EPwm4Regs.DBFED = DBT; 		// 下降沿延时时间187*6.67L*2
	EPwm4Regs.DBRED = DBT; 		// 上升沿延时时间187*6.67L*2
	//============================================================

	// EPWM Module 5 config
	EPwm5Regs.TBPRD = PWM_PERIOD1;// Period = （5859*2）*2*6.67L=156.240us
	EPwm5Regs.TBPHS.all = 0; // Set Phase register to zero
	EPwm5Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN; // Symmetrical mode
	EPwm5Regs.TBCTL.bit.PHSEN = TB_DISABLE; // Master module
	EPwm5Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	EPwm5Regs.TBCTL.bit.SYNCOSEL = TB_CTR_ZERO; // Sync down-stream module
	EPwm5Regs.TBCTL.bit.HSPCLKDIV = TB_DIV2; // HIGH SPEED TIME BASE PRESCALE BITS /2 BY FAULT ON RESET
	EPwm5Regs.TBCTL.bit.CLKDIV = TB_DIV1; // TIME BASE PRESCALE BITS /1 BY FAULT ON RESET
	EPwm5Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	EPwm5Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	EPwm5Regs.CMPCTL.bit.LOADAMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm5Regs.CMPCTL.bit.LOADBMODE = 2;//CC_CTR_ZERO; // load on CTR=Zero
	EPwm5Regs.AQCTLA.bit.CAU = AQ_CLEAR; // set actions for EPWM1A
	EPwm5Regs.AQCTLA.bit.CAD = AQ_SET;
	EPwm5Regs.AQCTLB.bit.CBU = AQ_CLEAR; // set actions for EPWM1B
	EPwm5Regs.AQCTLB.bit.CBD = AQ_SET;    //EPwm1Regs.AQCTLA.bit.ZRO = AQ_SET; // set actions for EPWM1A

	EPwm5Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE; 	// enable Dead-band module
	EPwm5Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC; 		// Active Hi complementary
	EPwm5Regs.DBFED = DBT; // 下笛匮邮笔奔?00*6.67L*2
	EPwm5Regs.DBRED = DBT; // 上升沿延时时间187*6.67L*2

	// EPWM Module 6 config
	EPwm6Regs.TBPRD = PWM_PERIOD1;// Period = 5859*2*2*6.67L=156.240us
	EPwm6Regs.TBPHS.all = 0; // Set Phase register to zero
	EPwm6Regs.TBCTL.bit.CTRMODE = TB_COUNT_UPDOWN;// Symmetrical mode
	EPwm6Regs.TBCTL.bit.PHSEN = TB_ENABLE; // Slave module
	EPwm6Regs.TBCTL.bit.PRDLD = TB_SHADOW;
	EPwm6Regs.TBCTL.bit.SYNCOSEL = TB_SYNC_IN; // sync flow-through
	EPwm6Regs.TBCTL.bit.HSPCLKDIV = TB_DIV2; // HIGH SPEED TIME BASE PRESCALE BITS /2 BY FAULT ON RESET
	EPwm6Regs.TBCTL.bit.CLKDIV = TB_DIV1; // TIME BASE PRESCALE BITS /1 BY FAULT ON RESET
	EPwm6Regs.CMPCTL.bit.SHDWAMODE = CC_SHADOW;
	EPwm6Regs.CMPCTL.bit.SHDWBMODE = CC_SHADOW;
	EPwm6Regs.CMPCTL.bit.LOADAMODE = 2; // load on CTR=Zero
	EPwm6Regs.CMPCTL.bit.LOADBMODE = 2; // load on CTR=Zero
	EPwm6Regs.AQCTLA.bit.CAU = AQ_CLEAR; // set actions for EPWM1A
	EPwm6Regs.AQCTLA.bit.CAD = AQ_SET;
	EPwm6Regs.AQCTLB.bit.CBU = AQ_CLEAR; // set actions for EPWM1B
	EPwm6Regs.AQCTLB.bit.CBD = AQ_SET;    //EPwm1Regs.AQCTLA.bit.ZRO = AQ_SET; // set actions for EPWM1A

	//1、3信号相同，2、4信号相同，死区设置
	EPwm6Regs.DBCTL.bit.OUT_MODE = DB_FULL_ENABLE; // enable Dead-band module
	EPwm6Regs.DBCTL.bit.POLSEL = DB_ACTV_HIC; // Active Hi complementary
	EPwm6Regs.DBFED = DBT; 		// 下降沿延时时间187*6.67L*2
	EPwm6Regs.DBRED = DBT; 		// 时间187*6.67L*2
	//============================================================

   EPwm1Regs.ETSEL.bit.SOCASEL=ET_CTR_PRD;           
   EPwm1Regs.ETSEL.bit.SOCAEN =PWM1_INT_ENABLE;  
   EPwm1Regs.ETPS.bit.SOCAPRD =ET_1ST;         

   EALLOW;
   SysCtrlRegs.PCLKCR0.bit.TBCLKSYNC = 1;         // Start all the timers synced
   EDIS;
}

void scib_fifo_init()										
{
	/* 对SCI通信控制寄存器(SCICCR)进行配置 */
//   	ScibRegs.SCICCR.all =0x0007;   		// 这条指令与下面6条指令等价
	ScibRegs.SCICCR.bit.SCICHAR=7;			// 8位字符
	ScibRegs.SCICCR.bit.ADDRIDLE_MODE=0;	// 选择空闲线模式
	ScibRegs.SCICCR.bit.LOOPBKENA=0;		// 禁止回送测试功能
	ScibRegs.SCICCR.bit.PARITYENA=0;		// 禁止极性功能
	ScibRegs.SCICCR.bit.PARITY=0;			// 奇校验
	ScibRegs.SCICCR.bit.STOPBITS=0;			// 一位结束位
	/* 对SCI控制寄存器1(SCICTL1)进行配置 */
//   	ScibRegs.SCICTL1.all =0x0003;  		// 这条指令与下面6条指令等价
	ScibRegs.SCICTL1.bit.RXENA=1;			// 使能接收
	ScibRegs.SCICTL1.bit.TXENA=1;			// 使能发送
	ScibRegs.SCICTL1.bit.SLEEP=0;			// 禁止睡眠
	ScibRegs.SCICTL1.bit.TXWAKE=0;			// 禁止TXWAKE
	ScibRegs.SCICTL1.bit.SWRESET=0;			
		// SCI软件复位。仅将状态寄存器的7个标志位及TXRDY(SCICTR2[7])、
		// TX EMPTY(SCICTR2[6])	复位到默认状态。对其它控制寄存器配置没有影响。
		// 此时，TXRDY(SCICTR2[7])=1，即 SCITXBUF 准备接收下一个字符；
		// TX EMPTY(SCICTR2[6])=1，发送缓冲器和移位寄存器都空。
	ScibRegs.SCICTL1.bit.RXERRINTENA=0;		// 禁止接收错误中断

    ScibRegs.SCICTL2.bit.TXINTENA =0;
   		// SCITXBUF中断使能，表示SCITXBUF寄存器准备接收下一个字符。
   	ScibRegs.SCICTL2.bit.RXBKINTENA =1;
   		// 启动接收缓冲器/中断。该位对SCI接收状态寄存器(SCIRXST)的RXRDY和
   		// BRKDT标志(SCIRXST.6及.5位)位进行控制
   	ScibRegs.SCIHBAUD    =0x0000;  			// 691200 baud 	@LSPCLK = 37.5MHz.	
   	ScibRegs.SCILBAUD    =0x0050;
   	// BRR = [LSPCLK / (SCI异步波特率*8)]-1
   	// BRR = [37 500 000	/ ( 57600*8)]-1 = 80

	/* 对SCI FIFO 发送控制寄存器进行配置 */		
//   	ScicRegs.SCIFFTX.all=0xC028;		// 这条指令与下面8条指令等价
 	ScibRegs.SCIFFTX.bit.TXFFIL=1;			// 发送中断级位为8。即发送状态位等于8时，产生发送匹配中断
	ScibRegs.SCIFFTX.bit.SCIFFENA=1;		// 使能增强功能FIFA匹配
	ScibRegs.SCIFFTX.bit.SCIRST=1;			// SCI FIFO重新开始发送和接收
  													
	/* 对SCI FIFO 接收控制寄存器进行配置 */		
//   	ScicRegs.SCIFFRX.all=0x0028;		// 这条指令与下面8条指令等价
	ScibRegs.SCIFFRX.bit.RXFFIL=1;			// 接收中断级位为9。即接收状态位等于9时，产生接收匹配中断
	ScibRegs.SCIFFRX.bit.RXFFIENA=1;		// 使能接收匹配中断
	ScibRegs.SCIFFRX.bit.RXFFINTCLR=0;		// 不清除接收中断标志位
	ScibRegs.SCIFFRX.bit.RXFFINT=0;			// 保留接收中断标志位的默认值
	ScibRegs.SCIFFRX.bit.RXFFST=0;			// 保留接收状态位的初始值，这一位在接收时递增
	ScibRegs.SCIFFRX.bit.RXFIFORESET=0;		// 复位接收FIFO指针为0
	ScibRegs.SCIFFRX.bit.RXFFOVRCLR=0;		// 不清除接收FIFO溢出标志位
	ScibRegs.SCIFFRX.bit.RXFFOVF=0;			// 保留接收FIFO溢出标志位的默认值

	/* 将SCI FIFO 控制寄存器配置成默认状态  */
	ScibRegs.SCIFFCT.all=0x00;				
	ScibRegs.SCICTL1.bit.SWRESET=1;
	ScibRegs.SCIFFTX.bit.TXFIFOXRESET=1;	// 重新使能发送FIFO的操作   	
	ScibRegs.SCIFFRX.bit.RXFIFORESET=1;	 	// 重新使能接收FIFO的操作
}  

void scic_fifo_init()										
{
	/* 对SCI通信控制寄存器(SCICCR)进行配置 */
//   	ScicRegs.SCICCR.all =0x0007;   		// 这条指令与下面6条指令等价
	ScicRegs.SCICCR.bit.SCICHAR=7;			// 8位字符
	ScicRegs.SCICCR.bit.ADDRIDLE_MODE=0;	// 选择空闲线模式
	ScicRegs.SCICCR.bit.LOOPBKENA=0;		// 禁止回送测试功能
	ScicRegs.SCICCR.bit.PARITYENA=0;		// 禁止极性功能
	ScicRegs.SCICCR.bit.PARITY=0;			// 奇校验
	ScicRegs.SCICCR.bit.STOPBITS=0;			// 一位结束位
	/* 对SCI控制寄存器1(SCICTL1)进行配置 */
//   	ScicRegs.SCICTL1.all =0x0003;  		// 这条指令与下面6条指令等价
	ScicRegs.SCICTL1.bit.RXENA=1;			// 使能接收
	ScicRegs.SCICTL1.bit.TXENA=1;			// 使能发送
	ScicRegs.SCICTL1.bit.SLEEP=0;			// 禁止睡眠
	ScicRegs.SCICTL1.bit.TXWAKE=0;			// 禁止TXWAKE
	ScicRegs.SCICTL1.bit.SWRESET=0;			
		// SCI软件复位。仅将状态寄存器的7个标志位及TXRDY(SCICTR2[7])、
		// TX EMPTY(SCICTR2[6])	复位到默认状态。对其它控制寄存器配置没有影响。
		// 此时，TXRDY(SCICTR2[7])=1，即 SCITXBUF 准备接收下一个字符；
		// TX EMPTY(SCICTR2[6])=1，发送缓冲器和移位寄存器都空。
	ScicRegs.SCICTL1.bit.RXERRINTENA=0;		// 禁止接收错误中断

    ScicRegs.SCICTL2.bit.TXINTENA =0;
   		// SCITXBUF中断使能，表示SCITXBUF寄存器准备接收下一个字符。
   	ScicRegs.SCICTL2.bit.RXBKINTENA =1;
   		// 启动接收缓冲器/中断。该位对SCI接收状态寄存器(SCIRXST)的RXRDY和
   		// BRKDT标志(SCIRXST.6及.5位)位进行控制
   	ScicRegs.SCIHBAUD    =0x0000;  			// 57600 baud 	@LSPCLK = 37.5MHz.	 DWIN 通
   	ScicRegs.SCILBAUD    =0x0050;
	/* 对SCI FIFO 发送控制寄存器进行配置 */		
//   	ScicRegs.SCIFFTX.all=0xC028;		// 这条指令与下面8条指令等价
 	ScicRegs.SCIFFTX.bit.TXFFIL=1;			// 发送中断级位为8。即发送状态位等于8时，产生发送匹配中断
	ScicRegs.SCIFFTX.bit.SCIFFENA=1;		// 使能增强功能FIFA匹配
	ScicRegs.SCIFFTX.bit.SCIRST=1;			// SCI FIFO重新开始发送和接收
  													
	/* 对SCI FIFO 接收控制寄存器进行配置 */		
//   	ScicRegs.SCIFFRX.all=0x0028;		// 这条指令与下面8条指令等价
	ScicRegs.SCIFFRX.bit.RXFFIL=8;			// 接收中断级位为9。即接收状态位等于9时，产生接收匹配中断
	ScicRegs.SCIFFRX.bit.RXFFIENA=1;		// 使能接收匹配中断
	ScicRegs.SCIFFRX.bit.RXFFINTCLR=0;		// 不清除接收中断标志位
	ScicRegs.SCIFFRX.bit.RXFFINT=0;			// 保留接收中断标志位的默认值
	ScicRegs.SCIFFRX.bit.RXFFST=0;			// 保留接收状态位的初始值，这一位在接收时递增
	ScicRegs.SCIFFRX.bit.RXFIFORESET=0;		// 复位接收FIFO指针为0
	ScicRegs.SCIFFRX.bit.RXFFOVRCLR=0;		// 不清除接收FIFO溢出标志位
	ScicRegs.SCIFFRX.bit.RXFFOVF=0;			// 保留接收FIFO溢出标志位的默认值

	/* 将SCI FIFO 控制寄存器配置成默认状态  */
	ScicRegs.SCIFFCT.all=0x00;				
	ScicRegs.SCICTL1.bit.SWRESET=1;
	ScicRegs.SCIFFTX.bit.TXFIFOXRESET=1;	// 重新使能发送FIFO的操作   	
	ScicRegs.SCIFFRX.bit.RXFIFORESET=1;	 	// 重新使能接收FIFO的操作
} 


void ADC_init(void)
{
	AdcRegs.ADCTRL1.bit.ACQ_PS=1;
	AdcRegs.ADCTRL3.bit.ADCCLKPS=15;
	AdcRegs.ADCTRL1.bit.SUSMOD=3;
	AdcRegs.ADCTRL1.bit.CONT_RUN=1;
	AdcRegs.ADCTRL2.bit.EPWM_SOCA_SEQ1=1;
	AdcRegs.ADCMAXCONV.bit.MAX_CONV1=7;
	AdcRegs.ADCCHSELSEQ1.all=0x7777;
	AdcRegs.ADCCHSELSEQ2.all=0x7777;	
}


//=========================================================================================================
// No more.
//=========================================================================================================
