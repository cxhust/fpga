#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "function.h"
#include "IQmathLib.h"
#include "DSP2833x_Device.h"     
#include "DSP2833x_Examples.h"  
#include "DWin.h"

extern char OffToOn[8];
extern char OnToOff[8]; 
extern void SendToDGUS(char * SendFrame); 

extern unsigned int Command_key;
extern unsigned int Command_old;
extern unsigned int Start_sys;
extern unsigned int CNT_Flag;
extern unsigned int WDR_Flag;
extern unsigned int Command_allowed;	
extern unsigned int Status_Flag;
extern unsigned int *FPGA_address;
extern unsigned int Relay_Control;
extern unsigned int soft_flag;
extern unsigned int Auto_Start;
extern unsigned int PDP_response_Flag;
extern unsigned int fault_data;
extern unsigned int Module_set_finish;

extern PI_Struct PI_Struct_Vdc;
extern PI_Struct PI_Struct_Vpn;
extern PI_Struct PI_Struct_Ica;
extern PI_Struct PI_Struct_Icb;
extern PI_Struct PI_Struct_Icc;

void Command_deal(void);
void case_deal(void);					
#pragma CODE_SECTION(Command_deal, "ramfuncs");
#pragma CODE_SECTION(case_deal, "ramfuncs");


void Command_deal(void)
{	
	if(Command_key!=Command_old)
  	{
		switch (Command_key)
		{
	 		case 1: 	//系统复位 
			{
		        GpioDataRegs.GPACLEAR.bit.GPIO14=1;
		        GpioDataRegs.GPACLEAR.bit.GPIO16=1;
				FPGA_address=(unsigned int *)0x4000;
				//*FPGA_address=0;
				*FPGA_address=0x2020;

				*(FPGA_address+1)=0;
				Start_sys=0;
				Auto_Start=0;
				CNT_Flag=0;
				Status_Flag=0;
				Command_old=Command_key;
				SendToDGUS(OnToOff);
			 	WDR_Flag=1;
			 	break;
			}
		 	case 0: //系统停止命令
			{
			 	if(Start_sys&Command_allowed)
				{								
		        	GpioDataRegs.GPACLEAR.bit.GPIO14=1;
		        	GpioDataRegs.GPACLEAR.bit.GPIO16=1;
					FPGA_address=(unsigned int *)0x4000;
					//*FPGA_address=0;
					*FPGA_address=0x2020;
					Start_sys=0;
					Auto_Start=0;
					CNT_Flag=0;
					Command_old=Command_key;
	 				Status_Flag=0;
					soft_flag=0;
					//////////积分复位///////////
					PI_Struct_Vdc.ki_sum=0;
					PI_Struct_Vpn.ki_sum=0;
					PI_Struct_Ica.ki_sum=0;
					PI_Struct_Icb.ki_sum=0;
					PI_Struct_Icc.ki_sum=0;
					//////////积分复位///////////	
					SendToDGUS(OnToOff);			
				}
			  	break;
			}
		 	case 2:  //系统启动命令
			{
			 	if((Start_sys==0)&Command_allowed)
			 	{
		        	GpioDataRegs.GPASET.bit.GPIO16=1;
					Start_sys=1;
					Status_Flag=1;
					Module_set_finish=1;
					Command_old=Command_key;
					SendToDGUS(OffToOn);
				}
			 	break;
			}
			default: break;	
		}
	}
}


void case_deal(void)
{        
	//////////////////////底板故障判断/////////////////////
	if((PDP_response_Flag==1)&&(fault_data!=0xF000))
	{
		switch(fault_data)
		{
			case 0x7000: Status_Flag=34;break;	//看门狗故障
			case 0xB000: Status_Flag=35;break;	//驱动板故障
			default:	 Status_Flag=36;break;	//多种故障
		}		                
	}
	//////////////////////底板故障判断/////////////////////
}



//=========================================================================================================
// No more.
//=========================================================================================================
