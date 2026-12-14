#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "DSP2833x_Device.h"     
#include "DSP2833x_Examples.h"   
#include "function.h"
#include "Dwin.h" 
#include "lib_flash_sst39lf800a.h"
 
float Us_A_rms1,Us_B_rms1,Us_C_rms1;					
float Ic_A_rms1,Ic_B_rms1,Ic_C_rms1;			
float Is_A_rms1,Is_B_rms1,Is_C_rms1;
float Id_A_rms1,Id_B_rms1,Id_C_rms1; 
float Il_A_rms1,Il_B_rms1,Il_C_rms1; 

extern unsigned int RefreshCount;
extern unsigned int TEM_MODE;
extern unsigned int Status_Flag;
extern unsigned int	UART0_Txbuf[256];
extern unsigned int TSC_NEED_NUM_OLD;
extern unsigned int TSC_WORK_Q;
extern unsigned int TSC_LED; 
extern unsigned int FPGA_Version;

extern float TEM_IGBT;						
extern float SA,SB,SC;						
extern float PA,PB,PC;						
extern float QA,QB,QC;						 
extern float Us_A_rms,Us_B_rms,Us_C_rms;					
extern float Ic_A_rms,Ic_B_rms,Ic_C_rms;			
extern float Is_A_rms,Is_B_rms,Is_C_rms;
extern float Id_A_rms,Id_B_rms,Id_C_rms;
extern float Il_A_rms,Il_B_rms,Il_C_rms;							
extern float PFc_Isa,PFc_Isb,PFc_Isc;				
extern float THD_Is_A,THD_Is_B,THD_Is_C;
extern float THD_Us_A,THD_Us_B,THD_Us_C;					
extern float Us_U_rms,Us_V_rms,Us_W_rms;					
extern float Is_U_rms,Is_V_rms,Is_W_rms;			
extern float V_dc,V_p0,V_0n; 
						
extern char StaCode[8];
extern char DwinRTC[6];
extern char Tem_SYS[8];
extern char Tem_PIN[8];
extern char RMS_UsA[8];
extern char RMS_UsB[8];
extern char RMS_UsC[8];
extern char RMS_IsA[8];
extern char RMS_IsB[8];
extern char RMS_IsC[8];
extern char RMS_IdA[8];
extern char RMS_IdB[8];
extern char RMS_IdC[8];
extern char THD_IsA[8];
extern char THD_IsB[8];
extern char THD_IsC[8];
extern char PFc_IsA[8];
extern char PFc_IsB[8];
extern char PFc_IsC[8];
extern char Rms_IsA[8];
extern char Rms_IsB[8];
extern char Rms_IsC[8]; 

extern char RMS_IlA[8]; 
extern char RMS_IlB[8];
extern char RMS_IlC[8];  
extern char RMS_SA[8]; 
extern char RMS_SB[8];
extern char RMS_SC[8]; 
extern char RMS_PA[8];
extern char RMS_PB[8];
extern char RMS_PC[8];
extern char RMS_QA[8]; 
extern char RMS_QB[8];
extern char RMS_QC[8];
extern char THD_UsA[8];
extern char THD_UsB[8];
extern char THD_UsC[8]; 
extern char RMS_IcA[8]; 
extern char RMS_IcB[8]; 
extern char RMS_IcC[8]; 
extern char RMS_Vpo[8];
extern char RMS_Von[8]; 
extern char TSC_RUN_NUM[8]; 
extern char TSC_RUN_CAP[8]; 
extern char TSC_RUN_LED[8];

extern void scic_xmit(unsigned int);
void Txd_Dwin(void);
void SendToDGUS(char * SendFrame);
void NewSendToDGUS(char* sendBuf,unsigned int cnt);
void delay(unsigned int dly);

#pragma CODE_SECTION(Txd_Dwin, "ramfuncs");
#pragma CODE_SECTION(SendToDGUS, "ramfuncs");
#pragma CODE_SECTION(NewSendToDGUS, "ramfuncs");
#pragma CODE_SECTION(delay, "ramfuncs");

void Txd_Dwin(void)
{
	unsigned int D_h,D_l;

	RefreshCount++;

    switch(RefreshCount)
	{
		case 10://电网电压显示
		{		  
			Us_A_rms1=Us_A_rms* 10;
			Us_B_rms1=Us_B_rms* 10;
			Us_C_rms1=Us_C_rms* 10;

			D_h=((int)Us_A_rms1&0xFF00)>>8;
			D_l=(int)Us_A_rms1&0x00FF;
            UART0_Txbuf[0]=D_h;
			UART0_Txbuf[1]=D_l;
			RMS_UsA[6]=D_h;
			RMS_UsA[7]=D_l;			
			SendToDGUS(RMS_UsA);		
			D_h=((int)Us_B_rms1&0xFF00)>>8;
			D_l=(int)Us_B_rms1&0x00FF;
			UART0_Txbuf[2]=D_h;
			UART0_Txbuf[3]=D_l;
			RMS_UsB[6]=D_h;
			RMS_UsB[7]=D_l;			
			SendToDGUS(RMS_UsB);		
			D_h=((int)Us_C_rms1&0xFF00)>>8;
			D_l=(int)Us_C_rms1&0x00FF;
			UART0_Txbuf[4]=D_h;
			UART0_Txbuf[5]=D_l;
			RMS_UsC[6]=D_h;
			RMS_UsC[7]=D_l;			
			SendToDGUS(RMS_UsC);	
			break;
		}
		case 20://电网电流显示
		{		  
			Is_A_rms1=Is_A_rms* 10;
			Is_B_rms1=Is_B_rms* 10;
			Is_C_rms1=Is_C_rms* 10;

			D_h=((int)Is_A_rms1&0xFF00)>>8;
			D_l=(int)Is_A_rms1&0x00FF;
			UART0_Txbuf[6]=D_h;
			UART0_Txbuf[7]=D_l;
			RMS_IsA[6]=D_h;
			RMS_IsA[7]=D_l;			
			SendToDGUS(RMS_IsA);		
			D_h=((int)Is_B_rms1&0xFF00)>>8;
			D_l=(int)Is_B_rms1&0x00FF;
			UART0_Txbuf[8]=D_h;
			UART0_Txbuf[9]=D_l;
			RMS_IsB[6]=D_h;
			RMS_IsB[7]=D_l;			
			SendToDGUS(RMS_IsB);		
			D_h=((int)Is_C_rms1&0xFF00)>>8;
			D_l=(int)Is_C_rms1&0x00FF;
			UART0_Txbuf[10]=D_h;
			UART0_Txbuf[11]=D_l;
			RMS_IsC[6]=D_h;
			RMS_IsC[7]=D_l;			
			SendToDGUS(RMS_IsC);		
			break;
		}
		case 30://设备电流显示
		{		  
			Id_A_rms1=Id_A_rms* 10;
			Id_B_rms1=Id_B_rms* 10;
			Id_C_rms1=Id_C_rms* 10;

			D_h=((int)Id_A_rms1&0xFF00)>>8;
			D_l=(int)Id_A_rms1&0x00FF;
			UART0_Txbuf[12]=D_h;
			UART0_Txbuf[13]=D_l;
			RMS_IdA[6]=D_h;
			RMS_IdA[7]=D_l;			
			SendToDGUS(RMS_IdA);		
			D_h=((int)Id_B_rms1&0xFF00)>>8;
			D_l=(int)Id_B_rms1&0x00FF;
			UART0_Txbuf[14]=D_h;
			UART0_Txbuf[15]=D_l;
			RMS_IdB[6]=D_h;
			RMS_IdB[7]=D_l;			
			SendToDGUS(RMS_IdB);		
			D_h=((int)Id_C_rms1&0xFF00)>>8;
			D_l=(int)Id_C_rms1&0x00FF;
			UART0_Txbuf[16]=D_h;
			UART0_Txbuf[17]=D_l;
			RMS_IdC[6]=D_h;
			RMS_IdC[7]=D_l;			
			SendToDGUS(RMS_IdC);		
			break;
		}
		case 40://负载电流显示
		{		  
			Il_A_rms1=Il_A_rms* 10;
			Il_B_rms1=Il_B_rms* 10;
			Il_C_rms1=Il_C_rms* 10;

			D_h=((int)Il_A_rms1&0xFF00)>>8;
			D_l=(int)Il_A_rms1&0x00FF;
			UART0_Txbuf[18]=D_h;
			UART0_Txbuf[19]=D_l;
			RMS_IlA[6]=D_h;
			RMS_IlA[7]=D_l;			
			SendToDGUS(RMS_IlA);		
			D_h=((int)Il_B_rms1&0xFF00)>>8;
			D_l=(int)Il_B_rms1&0x00FF;
			UART0_Txbuf[20]=D_h;
			UART0_Txbuf[21]=D_l;
			RMS_IlB[6]=D_h;
			RMS_IlB[7]=D_l;			
			SendToDGUS(RMS_IlB);		
			D_h=((int)Il_C_rms1&0xFF00)>>8;
			D_l=(int)Il_C_rms1&0x00FF;
			UART0_Txbuf[22]=D_h;
			UART0_Txbuf[23]=D_l;
			RMS_IlC[6]=D_h;
			RMS_IlC[7]=D_l;			
			SendToDGUS(RMS_IlC);		
			break;
		}
		case 50://电流畸变率显示
		{		  
			D_h=((int)THD_Is_A&0xFF00)>>8;
			D_l=(int)THD_Is_A&0x00FF;
			UART0_Txbuf[24]=D_h;
			UART0_Txbuf[25]=D_l;
			THD_IsA[6]=D_h;
			THD_IsA[7]=D_l;			
			SendToDGUS(THD_IsA);		
			D_h=((int)THD_Is_B&0xFF00)>>8;
			D_l=(int)THD_Is_B&0x00FF;
			UART0_Txbuf[26]=D_h;
			UART0_Txbuf[27]=D_l;
			THD_IsB[6]=D_h;
			THD_IsB[7]=D_l;			
			SendToDGUS(THD_IsB);		
			D_h=((int)THD_Is_C&0xFF00)>>8;
			D_l=(int)THD_Is_C&0x00FF;
			UART0_Txbuf[28]=D_h;
			UART0_Txbuf[29]=D_l;
			THD_IsC[6]=D_h;
			THD_IsC[7]=D_l;			
			SendToDGUS(THD_IsC);		
			break;
		}
		case 60://三相电流不平衡显示
		{		  
			D_h=((int)Is_U_rms&0xFF00)>>8;
			D_l=(int)Is_U_rms&0x00FF;
			UART0_Txbuf[30]=D_h;
			UART0_Txbuf[31]=D_l;
			Rms_IsA[6]=D_h;
			Rms_IsA[7]=D_l;			
			SendToDGUS(Rms_IsA);		
			D_h=((int)Is_V_rms&0xFF00)>>8;
			D_l=(int)Is_V_rms&0x00FF;
			UART0_Txbuf[32]=D_h;
			UART0_Txbuf[33]=D_l;
			Rms_IsB[6]=D_h;
			Rms_IsB[7]=D_l;			
			SendToDGUS(Rms_IsB);		
			D_h=((int)Is_W_rms&0xFF00)>>8;
			D_l=(int)Is_W_rms&0x00FF;
			UART0_Txbuf[34]=D_h;
			UART0_Txbuf[35]=D_l;
			Rms_IsC[6]=D_h;
			Rms_IsC[7]=D_l;			
			SendToDGUS(Rms_IsC);		
			break;
		}
		case 70://功率因数显示
		{		  
			D_h=((int)PFc_Isa&0xFF00)>>8;
			D_l=(int)PFc_Isa&0x00FF;
			UART0_Txbuf[36]=D_h;
			UART0_Txbuf[37]=D_l;
			PFc_IsA[6]=D_h;
			PFc_IsA[7]=D_l;			
			SendToDGUS(PFc_IsA);		
			D_h=((int)PFc_Isb&0xFF00)>>8;
			D_l=(int)PFc_Isb&0x00FF;
		    UART0_Txbuf[38]=D_h;
			UART0_Txbuf[39]=D_l;
			PFc_IsB[6]=D_h;
			PFc_IsB[7]=D_l;			
			SendToDGUS(PFc_IsB);		
			D_h=((int)PFc_Isc&0xFF00)>>8;
			D_l=(int)PFc_Isc&0x00FF;
			UART0_Txbuf[40]=D_h;
			UART0_Txbuf[41]=D_l;
			PFc_IsC[6]=D_h;
			PFc_IsC[7]=D_l;			
			SendToDGUS(PFc_IsC);		
			break;
		}
		case 80://视在功率显示
		{		  
			D_h=((int)SA&0xFF00)>>8;
			D_l=(int)SA&0x00FF;
			UART0_Txbuf[42]=D_h;
			UART0_Txbuf[43]=D_l;
			RMS_SA[6]=D_h;
			RMS_SA[7]=D_l;			
			SendToDGUS(RMS_SA);		
			D_h=((int)SB&0xFF00)>>8;
			D_l=(int)SB&0x00FF;
			UART0_Txbuf[44]=D_h;
			UART0_Txbuf[45]=D_l;
			RMS_SB[6]=D_h;
			RMS_SB[7]=D_l;			
			SendToDGUS(RMS_SB);		
			D_h=((int)SC&0xFF00)>>8;
			D_l=(int)SC&0x00FF;
			UART0_Txbuf[46]=D_h;
			UART0_Txbuf[47]=D_l;
			RMS_SC[6]=D_h;
			RMS_SC[7]=D_l;			
			SendToDGUS(RMS_SC);		
			break;
		}
		case 90://有功功率显示
		{		  
			D_h=((int)PA&0xFF00)>>8;
			D_l=(int)PA&0x00FF;
			UART0_Txbuf[48]=D_h;
			UART0_Txbuf[49]=D_l;
			RMS_PA[6]=D_h;
			RMS_PA[7]=D_l;			
			SendToDGUS(RMS_PA);		
			D_h=((int)PB&0xFF00)>>8;
			D_l=(int)PB&0x00FF;
			UART0_Txbuf[50]=D_h;
			UART0_Txbuf[51]=D_l;
			RMS_PB[6]=D_h;
			RMS_PB[7]=D_l;			
			SendToDGUS(RMS_PB);		
			D_h=((int)PC&0xFF00)>>8;
			D_l=(int)PC&0x00FF;
			UART0_Txbuf[52]=D_h;
			UART0_Txbuf[53]=D_l;
			RMS_PC[6]=D_h;
			RMS_PC[7]=D_l;			
			SendToDGUS(RMS_PC);		
			break;
		}
		case 100://无功功率显示
		{		  
			D_h=((int)QA&0xFF00)>>8;
			D_l=(int)QA&0x00FF;
			UART0_Txbuf[54]=D_h;
			UART0_Txbuf[55]=D_l;
			RMS_QA[6]=D_h;
			RMS_QA[7]=D_l;			
			SendToDGUS(RMS_QA);		
			D_h=((int)QB&0xFF00)>>8;
			D_l=(int)QB&0x00FF;
			UART0_Txbuf[56]=D_h;
			UART0_Txbuf[57]=D_l;
			RMS_QB[6]=D_h;
			RMS_QB[7]=D_l;			
			SendToDGUS(RMS_QB);		
			D_h=((int)QC&0xFF00)>>8;
			D_l=(int)QC&0x00FF;
			UART0_Txbuf[58]=D_h;
			UART0_Txbuf[59]=D_l;
			RMS_QC[6]=D_h;
			RMS_QC[7]=D_l;			
			SendToDGUS(RMS_QC);		
			break;
		}
		case 110://电压畸变率显示
		{		  
			D_h=((int)THD_Us_A&0xFF00)>>8;
			D_l=(int)THD_Us_A&0x00FF;	
			UART0_Txbuf[60]=D_h;
			UART0_Txbuf[61]=D_l;	
			THD_UsA[6]=D_h;
			THD_UsA[7]=D_l;			
			SendToDGUS(THD_UsA);	
			D_h=((int)THD_Us_B&0xFF00)>>8;
			D_l=(int)THD_Us_B&0x00FF;
			UART0_Txbuf[62]=D_h;
			UART0_Txbuf[63]=D_l;
			THD_UsB[6]=D_h;
			THD_UsB[7]=D_l;			
			SendToDGUS(THD_UsB);		
			D_h=((int)THD_Us_C&0xFF00)>>8;
			D_l=(int)THD_Us_C&0x00FF;
			UART0_Txbuf[64]=D_h;
			UART0_Txbuf[65]=D_l;	
			THD_UsC[6]=D_h;
			THD_UsC[7]=D_l;			
			SendToDGUS(THD_UsC);	
			break;
		}
		case 120://状态显示
		{		  
			D_h=(Status_Flag&0xFF00)>>8;
		   	D_l=Status_Flag&0x00FF;
			UART0_Txbuf[66]=D_h;
			UART0_Txbuf[67]=D_l;
			StaCode[6]=D_h;
		   	StaCode[7]=D_l;
		   	SendToDGUS(StaCode);
			D_h=(TEM_MODE&0xFF00)>>8;
			D_l=TEM_MODE&0x00FF;
			UART0_Txbuf[68]=D_h;
			UART0_Txbuf[69]=D_l;
			Tem_SYS[6]=D_h;
			Tem_SYS[7]=D_l;			
			SendToDGUS(Tem_SYS);		
			D_h=((int)TEM_IGBT&0xFF00)>>8;
			D_l=(int)TEM_IGBT&0x00FF;
			UART0_Txbuf[70]=D_h;
			UART0_Txbuf[71]=D_l;
			Tem_PIN[6]=D_h;
			Tem_PIN[7]=D_l;			
			SendToDGUS(Tem_PIN);					
			break;
		}
		case 130://模块电流显示
		{		  
			Ic_A_rms1=Ic_A_rms* 10;
			Ic_B_rms1=Ic_B_rms* 10;
			Ic_C_rms1=Ic_C_rms* 10;

			D_h=((int)Ic_A_rms1&0xFF00)>>8;
			D_l=(int)Ic_A_rms1&0x00FF;
			UART0_Txbuf[72]=D_h;
			UART0_Txbuf[73]=D_l;
			RMS_IcA[6]=D_h;
			RMS_IcA[7]=D_l;			
			SendToDGUS(RMS_IcA);		
			D_h=((int)Ic_B_rms1&0xFF00)>>8;
			D_l=(int)Ic_B_rms1&0x00FF;
			UART0_Txbuf[74]=D_h;
			UART0_Txbuf[75]=D_l;
			RMS_IcB[6]=D_h;
			RMS_IcB[7]=D_l;			
			SendToDGUS(RMS_IcB);		
			D_h=((int)Ic_C_rms1&0xFF00)>>8;
			D_l=(int)Ic_C_rms1&0x00FF;
			UART0_Txbuf[76]=D_h;
			UART0_Txbuf[77]=D_l;
			RMS_IcC[6]=D_h;
			RMS_IcC[7]=D_l;			
			SendToDGUS(RMS_IcC);		
			break;
		}
		case 140://直流电压，电容投切显示
		{		  
			D_h=((int)V_p0&0xFF00)>>8;
			D_l=(int)V_p0&0x00FF;
			UART0_Txbuf[78]=D_h;
			UART0_Txbuf[79]=D_l;
			RMS_Vpo[6]=D_h;
			RMS_Vpo[7]=D_l;			
			SendToDGUS(RMS_Vpo);
			D_h=((int)V_0n&0xFF00)>>8;
			D_l=(int)V_0n&0x00FF;
			UART0_Txbuf[80]=D_h;
			UART0_Txbuf[81]=D_l;
			RMS_Von[6]=D_h;
			RMS_Von[7]=D_l;			
			SendToDGUS(RMS_Von);		
		
			D_h=(TSC_NEED_NUM_OLD&0xFF00)>>8;
			D_l=TSC_NEED_NUM_OLD&0x00FF;
			UART0_Txbuf[82]=D_h;
			UART0_Txbuf[83]=D_l;
			TSC_RUN_NUM[6]=D_h;
			TSC_RUN_NUM[7]=D_l;			
			SendToDGUS(TSC_RUN_NUM);
		    D_h=(TSC_WORK_Q&0xFF00)>>8;
		   	D_l=TSC_WORK_Q&0x00FF;
			UART0_Txbuf[84]=D_h;
			UART0_Txbuf[85]=D_l;
			TSC_RUN_CAP[6]=D_h;
		   	TSC_RUN_CAP[7]=D_l;
		   	SendToDGUS(TSC_RUN_CAP);			
			D_h=((int)TSC_LED&0xFF00)>>8;
			D_l=(int)TSC_LED&0x00FF;
			UART0_Txbuf[86]=D_h;
			UART0_Txbuf[87]=D_l;
			TSC_RUN_LED[6]=D_h;
			TSC_RUN_LED[7]=D_l;			
			SendToDGUS(TSC_RUN_LED);

			UART0_Txbuf[88]=((int)DSP_Version&0xFF00)>>8;
			UART0_Txbuf[89]=(int)DSP_Version&0x00FF;
			UART0_Txbuf[90]=((int)FPGA_Version&0xFF00)>>8;
			UART0_Txbuf[91]=(int)FPGA_Version&0x00FF;
			RefreshCount=0;						
			break;
		}		
	}
}

void NewSendToDGUS(char* sendBuf,unsigned int cnt)
{
   	while(cnt--)
	{
		scic_xmit(*sendBuf++);
		delay(2);
	}
}

void SendToDGUS(char * SendFrame)
{
   	int i;
   	char temp;
   	for(i=0;i<8;i++)
   	{   
		temp = * (SendFrame + i);
	   // scic_xmit(temp);				
	    delay(2);
    }
}  

void delay(unsigned int dly)
{
	unsigned int i;
	for(;dly>0;dly--)
	{
		for(i=0;i<200;i++);
	}
}


//=========================================================================================================
// No more.
//=========================================================================================================
