#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "DSP2833x_Device.h"     
#include "DSP2833x_Examples.h"   
#include "function.h"
#include "IQmathLib.h"
#include "Dwin.h" 
#include "lib_flash_sst39lf800a.h"

void Rxd_Dwin(void);
void Judge_HarmNum(void);
void Read_SYS(void);
#pragma CODE_SECTION(Rxd_Dwin, "ramfuncs");
#pragma CODE_SECTION(Judge_HarmNum, "ramfuncs");
#pragma CODE_SECTION(Read_SYS, "ramfuncs"); 

extern DWIN_Struct Dwin;
extern RamData Harm_select,Harm_selection; 
extern Harmonic_thx Harmonic;
extern union TSC_Select TSC_Select;
extern void SendToDGUS(char * SendFrame); 

extern PI_Struct PI_Struct_Vdc;
extern PI_Struct PI_Struct_Vpn;
extern PI_Struct PI_Struct_Ica;
extern PI_Struct PI_Struct_Icb;
extern PI_Struct PI_Struct_Icc; 

extern int PI_Ic_Kp,PI_Vpn_Kp; 

extern float Us_A_rms,Us_B_rms,Us_C_rms;

extern unsigned int SEL_P;
extern unsigned int SEL_Q; 
extern unsigned int Auto_Start;
extern unsigned int Moudle_All;
extern unsigned int CT_mode;					
extern unsigned int Command_key;
extern unsigned int Harmonic_flag;
extern unsigned int Dwin_receive[9];
extern unsigned int g_CurTime[6];
extern unsigned int	UART0_Txbuf[256];

extern unsigned long int TSC_TIME1;
extern unsigned int TSC_MAN_RUN;
extern unsigned int RUN_Ratio;
extern unsigned int TSC_Ush;
extern unsigned int TSC_G_NUM;
extern unsigned int TSC_G_CAP;
extern unsigned int TSC_F_NUM;
extern unsigned int TSC_F_CAP;
extern unsigned int TSC_TIME;
extern unsigned int TSC_Umax;
extern unsigned int TSC_Umin;  
extern unsigned int TSC_ALL_VAL;
extern unsigned int A[50];
extern unsigned int B[30];

extern float I_TSC_Module; 

extern int DEVICE_CT;
extern int CT_A,CT_B,CT_C;
extern float PFc_ref;
extern float IQ_PFC;
extern float React_ref;
extern float inv_module,module_Gain;
extern float Percentage;

extern float RMS_limit1;
extern float peak_limit_1th_p;						//电流有功限值
extern float peak_limit_1th_q;						//电流无功限值
extern float peak_limit_3th;   					//电流3次限值
extern float peak_limit_5th; 						//电流5次限值
extern float peak_limit_7th;  						//电流7次限值
extern float peak_limit_9th;  						//电流9次限值
extern float peak_limit_11th;						//电流11次限值
extern float peak_limit_13th;    					//电流13次限值 
extern float peak_limit_17th;  						//电流17次限值
extern float peak_limit_19th;  						//电流19次限值 

extern float RMS_limit1_Ratio;
extern float peak_limit_1th_p_Ratio;						//电流有功限值
extern float peak_limit_1th_q_Ratio;						//电流无功限值
extern float peak_limit_3th_Ratio;   					//电流3次限值
extern float peak_limit_5th_Ratio; 						//电流5次限值
extern float peak_limit_7th_Ratio;  						//电流7次限值
extern float peak_limit_9th_Ratio;  						//电流9次限值
extern float peak_limit_11th_Ratio;						//电流11次限值
extern float peak_limit_13th_Ratio;    					//电流13次限值  
extern float peak_limit_17th_Ratio;  						//电流17次限值
extern float peak_limit_19th_Ratio;  						//电流19次限值 

extern unsigned int IGBT_ref;
extern unsigned int PEAK_limit2_K;
extern unsigned int IC_kp_ref;
extern unsigned int kr_ref;
extern unsigned int PR_ENABLE;

extern float PEAK_limit2_REF;
extern float PEAK_limit2;
extern float kr;  

void Rxd_Dwin(void)
{
	
}

void Judge_HarmNum(void)
{
    
}

void Read_SYS(void)
{
    CT_mode=flash_sst39_read(SectorNum_CTM,0);
    CT_A=(int)(flash_sst39_read(SectorNum_CTA,0));
	CT_B=(int)(flash_sst39_read(SectorNum_CTB,0));
	CT_C=(int)(flash_sst39_read(SectorNum_CTC,0));

	DEVICE_CT=(int)(flash_sst39_read(SectorNum_DEVICE_CT,0));
	Auto_Start=(int)(flash_sst39_read(SectorNum_Auto_Start,0));
	
	Moudle_All=flash_sst39_read(SectorNum_All,0);
	inv_module=RMS_limit1/Moudle_All;
	if(inv_module>1)inv_module=1;
	module_Gain=Moudle_All/RMS_limit1;

	Harm_selection.all=(int)(flash_sst39_read(SectorNum_Harm,0));

	Harmonic.thx3=(int)(flash_sst39_read(SectorNum_thx3,0));
	Harmonic.thx5=(int)(flash_sst39_read(SectorNum_thx5,0));
	Harmonic.thx7=(int)(flash_sst39_read(SectorNum_thx7,0));
	Harmonic.thx9=(int)(flash_sst39_read(SectorNum_thx9,0));
	Harmonic.thx11=(int)(flash_sst39_read(SectorNum_thx11,0));
	Harmonic.thx13=(int)(flash_sst39_read(SectorNum_thx13,0));
	Harmonic.thx15=(int)(flash_sst39_read(SectorNum_thx15,0));
	Harmonic.thx17=(int)(flash_sst39_read(SectorNum_thx17,0));
	Harmonic.thx19=(int)(flash_sst39_read(SectorNum_thx19,0));
	Harmonic.thx21=(int)(flash_sst39_read(SectorNum_thx21,0));
	Harmonic.thx23=(int)(flash_sst39_read(SectorNum_thx23,0));
	Harmonic.thx25=(int)(flash_sst39_read(SectorNum_thx25,0));

	Harmonic_flag=flash_sst39_read(SectorNum_RUN,0);
	switch(Harmonic_flag)
	{
      case 1://固定无功
	         SEL_P=0;
			 SEL_Q=0;
			 Percentage=0;
			 break;
	  case 2://补偿谐波
	         SEL_P=0;
			 SEL_Q=0;
			 Percentage=0.01;
			 break;
	  case 3://补偿无功
	         SEL_P=0;
			 SEL_Q=1;
			 Percentage=0;
			 break;
	  case 4://补偿不平衡
	         SEL_P=1;
			 SEL_Q=0;
			 Percentage=0;
			 break;
	  case 5://谐波+无功
	         SEL_P=0;
			 SEL_Q=1;
			 Percentage=0.01;
			 break;
	  case 6://谐波+不平衡
	         SEL_P=1;
			 SEL_Q=0;
			 Percentage=0.01;
			 break;
	  case 7://无功+谐波
	         SEL_P=0;
			 SEL_Q=1;
			 Percentage=0.01;
			 break;
	  case 8://无功+不平衡
	         SEL_P=1;
			 SEL_Q=1;
			 Percentage=0;
			 break;
	  case 9://不平衡+谐波
	         SEL_P=1;
			 SEL_Q=0;
			 Percentage=0.01;
			 break;
	  case 10://不平衡+无功
	         SEL_P=1;
			 SEL_Q=1;
			 Percentage=0;
			 break;
	  case 11://谐波+无功+不平衡
	         SEL_P=1;
			 SEL_Q=1;
			 Percentage=0.01;
			 break;
	  case 12://无功+谐波+不平衡
	         SEL_P=1;
			 SEL_Q=1;
			 Percentage=0.01;
			 break;
	  case 13://不平衡+谐波+无功
	         SEL_P=1;
			 SEL_Q=1;
			 Percentage=0.01;
			 break;
	  default:
	         SEL_P=0;
			 SEL_Q=0;
			 Percentage=0;
			 break;
	} 

	React_ref=(int)(flash_sst39_read(SectorNum_Ref,0));
	
	PFc_ref=(int)(flash_sst39_read(SectorNum_PF,0));
	if(PFc_ref>=100)	{PFc_ref=100;}
	if(PFc_ref<=-100)	{PFc_ref=-100;}
	if(PFc_ref!=0)
	{IQ_PFC=-sqrt(10000-PFc_ref*PFc_ref)/PFc_ref;}
	else{IQ_PFC=0;}

	TSC_Ush=(int)flash_sst39_read(SectorNum_TSC_Ush,0);
	TSC_G_NUM=(int)flash_sst39_read(SectorNum_TSC_G_NUM,0);
	TSC_G_CAP=(int)flash_sst39_read(SectorNum_TSC_G_CAP,0);
	TSC_F_NUM=(int)flash_sst39_read(SectorNum_TSC_F_NUM,0);
	TSC_F_CAP=(int)flash_sst39_read(SectorNum_TSC_F_CAP,0);
	TSC_TIME=(int)flash_sst39_read(SectorNum_TSC_TIME,0);
	TSC_Umax=(int)flash_sst39_read(SectorNum_TSC_Umax,0);
	TSC_Umin=(int)flash_sst39_read(SectorNum_TSC_Umin,0);
	TSC_MAN_RUN=(int)flash_sst39_read(SectorNum_TSC_MAN,0);

	if(TSC_Ush>=50)	{TSC_Ush=50;}
	if(TSC_Ush<=20)	{TSC_Ush=20;}

	if(TSC_G_NUM>10)	{TSC_G_NUM=0;}
	if(TSC_G_NUM<=0)	{TSC_G_NUM=0;}

	if(TSC_G_CAP>=200)	{TSC_G_CAP=200;}
	if(TSC_G_CAP<=0)	{TSC_G_CAP=0;}

	if(TSC_F_NUM>10)	{TSC_F_NUM=0;}
	if(TSC_F_NUM<=0)	{TSC_F_NUM=0;}

	if(TSC_F_CAP>=2000)	{TSC_F_CAP=2000;}
	if(TSC_F_CAP<=0)	{TSC_F_CAP=0;}

	if(TSC_TIME>=10000)	{TSC_TIME=10000;}
	if(TSC_TIME<=0)	{TSC_TIME=0;}
	TSC_TIME1=(long int)TSC_TIME*15;

	if(TSC_Umax<=245)	{TSC_Umax=245;}
	if(TSC_Umax>=265)	{TSC_Umax=265;}

	if(TSC_Umin<=176)	{TSC_Umin=176;} 
	if(TSC_Umin>=210)	{TSC_Umin=210;}    

	RUN_Ratio=(int)flash_sst39_read(SectorNum_RUN_Ratio,0);
	if(RUN_Ratio<=0)	{RUN_Ratio=0;}
	if(RUN_Ratio>=100)	{RUN_Ratio=100;}
	peak_limit_1th_p_Ratio=peak_limit_1th_p* RUN_Ratio* 0.01;						
	peak_limit_1th_q_Ratio=peak_limit_1th_q* RUN_Ratio* 0.01;						
	peak_limit_3th_Ratio=peak_limit_3th* RUN_Ratio* 0.01;
	peak_limit_5th_Ratio=peak_limit_5th* RUN_Ratio* 0.01;
	peak_limit_7th_Ratio=peak_limit_7th* RUN_Ratio* 0.01; 
	peak_limit_9th_Ratio=peak_limit_9th* RUN_Ratio* 0.01; 
	peak_limit_11th_Ratio=peak_limit_11th* RUN_Ratio* 0.01;
	peak_limit_13th_Ratio=peak_limit_13th* RUN_Ratio* 0.01; 
	peak_limit_17th_Ratio=peak_limit_17th* RUN_Ratio* 0.01; 
	peak_limit_19th_Ratio=peak_limit_19th* RUN_Ratio* 0.01; 
	RMS_limit1_Ratio=RMS_limit1* RUN_Ratio* 0.01; 

	IGBT_ref=(int)(flash_sst39_read(SectorNum_IGBT_REF,0));
	if((IGBT_ref>120)|(IGBT_ref<80))
	{ IGBT_ref=100;}
		
	PEAK_limit2_K=(int)(flash_sst39_read(SectorNum_IC_peak,0));
	if((PEAK_limit2_K>100)|(PEAK_limit2_K<80))
	{ PEAK_limit2_K=100;}
	PEAK_limit2_REF=PEAK_limit2_K*0.01*PEAK_limit2;
		
	IC_kp_ref=(int)(flash_sst39_read(SectorNum_Ic_kp,0));
	if((IC_kp_ref>150)|(IC_kp_ref<40))
	{ IC_kp_ref=60;}		
    PI_Struct_Ica.kp=IC_kp_ref*0.01;
	PI_Struct_Icb.kp=PI_Struct_Ica.kp;
	PI_Struct_Icc.kp=PI_Struct_Ica.kp;
	
	kr_ref=(int)(flash_sst39_read(SectorNum_Kr,0));
	if((kr_ref>100)|(kr_ref<80))
	{ kr_ref=90;}
	kr=kr_ref*0.01;
	
	PR_ENABLE=(int)(flash_sst39_read(SectorNum_PR,0));
	if(PR_ENABLE!=1)
	{ PR_ENABLE=0;}
}

//=========================================================================================================
// No more.
//=========================================================================================================

