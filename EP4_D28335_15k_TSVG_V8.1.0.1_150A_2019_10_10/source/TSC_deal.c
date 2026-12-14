#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "DSP2833x_Device.h"     
#include "DSP2833x_Examples.h"   
#include "function.h"
#include "IQmathLib.h"
#include "Dwin.h" 

void TSC_deal(void);
void TSC_LOOP_RUN(void);				
#pragma CODE_SECTION(TSC_deal, "ramfuncs");				
#pragma CODE_SECTION(TSC_LOOP_RUN, "ramfuncs");

extern float Us_A_rms,Us_B_rms,Us_C_rms;
extern float THD_Us_A,THD_Us_B,THD_Us_C;
extern float inv_module,module_Gain;		

extern unsigned int Status_Flag;
extern unsigned int *FPGA_Address;

extern union TSC_Select TSC_Select;

extern unsigned long int TSC_count;
extern unsigned long int TSC_TIME1; 

extern unsigned int TSC_MAN_RUN;
extern unsigned int TSC_G_CAP;
extern unsigned int TSC_G_NUM;
extern unsigned int TSC_NEED_NUM;
extern unsigned int TSC_NUM_OLD;
extern unsigned int A[50];
extern unsigned int B[30];
extern unsigned int TSC_INPUT;
extern unsigned int TSC_OUTPUT; 
extern unsigned int TSC_ADD_NUM;
extern unsigned int TSC_ALL_VAL;
extern unsigned int TSC_DISABLE_NUM_OLD;
extern unsigned int TSC_DISABLE_NUM_NOW; 

extern unsigned int TSC_Num_NEED;
extern unsigned int ALL_TSC_Num;
extern unsigned int TSC_Num_WORK;
extern unsigned int I_Q_WORK;
extern unsigned int TSC_WORK_Q;
extern unsigned int TSC_LED;
extern unsigned int TSC_Umax;
extern unsigned int TSC_Umin; 
extern unsigned int TSC_Ush; 	
extern unsigned int loop_run_flag;
extern unsigned int TSC_NEED_NUM_OLD;
extern unsigned int TSC_count_flag; 

extern float IlA_mag_1th_q;
extern float IlB_mag_1th_q;
extern float IlC_mag_1th_q;	
extern float IlA_mag_1th_Q;
extern float IlB_mag_1th_Q;
extern float IlC_mag_1th_Q;
extern float I_Q_MIN;
extern float I_TSC_Module; 


void TSC_deal(void)
{	
   if(Status_Flag<5)
   {
     GpioDataRegs.GPASET.bit.GPIO15=1;

	 I_TSC_Module=_IQtoF(_IQdiv(TSC_G_CAP,Us_A_rms+Us_B_rms+Us_C_rms))*1414.2135;//TSC模组峰值电流

     if(TSC_MAN_RUN==0)
	 {
		 TSC_NEED_NUM=(int)(TSC_Select.all&0x01)+(int)((TSC_Select.all&0x02)>>1)+(int)((TSC_Select.all&0x04)>>2)+(int)((TSC_Select.all&0x08)>>3)+\
	                  (int)((TSC_Select.all&0x10)>>4)+(int)((TSC_Select.all&0x20)>>5)+(int)((TSC_Select.all&0x40)>>6)+(int)((TSC_Select.all&0x80)>>7)+\
	                  (int)((TSC_Select.all&0x100)>>8)+(int)((TSC_Select.all&0x200)>>9)+(int)((TSC_Select.all&0x400)>>10)+(int)((TSC_Select.all&0x800)>>11)+\
	                  (int)((TSC_Select.all&0x1000)>>12)+(int)((TSC_Select.all&0x2000)>>13)+(int)((TSC_Select.all&0x4000)>>14)+(int)((TSC_Select.all&0x8000)>>15);

		if(TSC_NEED_NUM!=TSC_NEED_NUM_OLD)
		{  TSC_count_flag=1;}
		else
        {  
           TSC_count=0;
           TSC_count_flag=0;
        }

		if(TSC_count>TSC_TIME1)
		{   		 
		   TSC_count=0;     		     
           TSC_count_flag=0;
		   TSC_NEED_NUM_OLD=TSC_NEED_NUM;

		   TSC_OUTPUT=TSC_Select.all;
		   FPGA_Address=(unsigned int*)0x4002;
      	   *FPGA_Address=TSC_OUTPUT;
		}

		I_Q_WORK=TSC_NEED_NUM* I_TSC_Module;//TSC运行无功电流峰值
	    IlA_mag_1th_q=(IlA_mag_1th_Q + I_Q_WORK)* inv_module;
	    IlB_mag_1th_q=(IlB_mag_1th_Q + I_Q_WORK)* inv_module;
		IlC_mag_1th_q=(IlC_mag_1th_Q + I_Q_WORK)* inv_module;    
	 }
	 else
     {  
        if((IlA_mag_1th_Q<0)&&(IlB_mag_1th_Q<0)&&(IlC_mag_1th_Q<0))//系统为感性无功时才处理
	    {
	       if(abs(IlA_mag_1th_Q)<abs(IlB_mag_1th_Q))//共补选择最小无功电流峰值
	       { I_Q_MIN=abs(IlA_mag_1th_Q);}
	       else
	       { I_Q_MIN=abs(IlB_mag_1th_Q);}
	       if(I_Q_MIN>abs(IlC_mag_1th_Q))
	       { I_Q_MIN=abs(IlC_mag_1th_Q);}  	   
	   
	       TSC_NEED_NUM=(int)(I_Q_MIN/I_TSC_Module);

		   if(TSC_NEED_NUM>=TSC_G_NUM)
		   {  TSC_NEED_NUM=TSC_G_NUM;}

		   if(TSC_NEED_NUM!=TSC_NEED_NUM_OLD)
		   {  TSC_count_flag=1;}
		   else
           {  
              TSC_count=0;
              TSC_count_flag=0;
           }

		   if(TSC_count>TSC_TIME1)
		   {   		 
		       TSC_count=0;     		     
               TSC_count_flag=0;
			   TSC_NEED_NUM_OLD=TSC_NEED_NUM;

		       TSC_LOOP_RUN(); 
		       loop_run_flag=1;  
		       TSC_OUTPUT=TSC_INPUT;
			   FPGA_Address=(unsigned int*)0x4002;
	           *FPGA_Address=TSC_OUTPUT;
		   }
		   I_Q_WORK=TSC_NEED_NUM* I_TSC_Module;//TSC运行无功电流峰值
		   IlA_mag_1th_q=(IlA_mag_1th_Q + I_Q_WORK)* inv_module;
		   IlB_mag_1th_q=(IlB_mag_1th_Q + I_Q_WORK)* inv_module;
		   IlC_mag_1th_q=(IlC_mag_1th_Q + I_Q_WORK)* inv_module;
		}
	    else
	    {
		   TSC_count=0;
		   TSC_count_flag=0;
		   TSC_NEED_NUM_OLD=0;

		   TSC_NEED_NUM=0;
		   if(loop_run_flag==1)
		   {  
		      TSC_LOOP_RUN();
			  loop_run_flag=0;		      
		   }

		   TSC_OUTPUT=0;
		   FPGA_Address=(unsigned int*)0x4002;
      	   *FPGA_Address=TSC_OUTPUT;   

		   I_Q_WORK=0;
      	   IlA_mag_1th_q=IlA_mag_1th_Q* inv_module;
		   IlB_mag_1th_q=IlB_mag_1th_Q* inv_module;
		   IlC_mag_1th_q=IlC_mag_1th_Q* inv_module;
		}
	 }
   }
   else
   {
      GpioDataRegs.GPACLEAR.bit.GPIO15=1;

      TSC_count=0;
	  TSC_count_flag=0;
	  TSC_NEED_NUM_OLD=0;

      TSC_NEED_NUM=0;
      TSC_OUTPUT=0;
	  FPGA_Address=(unsigned int*)0x4002;
      *FPGA_Address=TSC_OUTPUT; 

	  I_Q_WORK=0;
      IlA_mag_1th_q=IlA_mag_1th_Q* inv_module;
	  IlB_mag_1th_q=IlB_mag_1th_Q* inv_module;
	  IlC_mag_1th_q=IlC_mag_1th_Q* inv_module;
   }

    TSC_WORK_Q=TSC_G_CAP* TSC_NEED_NUM_OLD;
	TSC_LED=TSC_OUTPUT;
}

void TSC_LOOP_RUN()
{
    int i,j;
     //////////////////TSC模组投切begin////////////////////////////
	if(TSC_NEED_NUM>TSC_NUM_OLD)//投入
    {
	  TSC_ADD_NUM=TSC_NEED_NUM-TSC_NUM_OLD;
	  for(j=0;j<TSC_ADD_NUM;j++)
	  {
		if(A[0]!=0)
		{ TSC_NEED_NUM=TSC_G_NUM;}
		else
		{
			for(i=0;i<TSC_ALL_VAL;i++)
			{ A[i]=A[i+1];}
			A[TSC_ALL_VAL]=0;
		}
	  }
    }
    else       //切除
    {
		TSC_DISABLE_NUM_OLD=TSC_G_NUM-TSC_NUM_OLD;
        TSC_DISABLE_NUM_NOW=TSC_G_NUM-TSC_NEED_NUM;
		if(A[TSC_G_NUM-1]==0)
		{ TSC_NEED_NUM=0;}
		else
		{
			for(i=TSC_DISABLE_NUM_OLD;i<TSC_DISABLE_NUM_NOW;i++)
			{ 
			  if(A[i]!=0)
				{
				  A[i+TSC_G_NUM]=A[i];
				  A[i]=0;
				}
		    }
	    }	    
    }
    TSC_NUM_OLD=TSC_NEED_NUM;
	//////////////////TSC模组投切over////////////////////////////

	///////////////////转换成位控制////////////////////////
    for(i=0;i<TSC_G_NUM;i++)
    { 
      if(A[i]==0){ B[i]=0;}
	  else { B[i]=1<<(A[i]-1);}
	} 
	TSC_INPUT=0;
	for(i=0;i<TSC_G_NUM;i++)
	{ TSC_INPUT+=B[i];}	
	///////////////////转换成位控制////////////////////////
}

/////////////////////////////////////////////////
/////NO MORE
////////////////////////////////////////////////
