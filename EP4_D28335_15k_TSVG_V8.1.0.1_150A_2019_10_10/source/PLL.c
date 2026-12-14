#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "function.h"

/*  
//////////锁相环功能函数////////////
    
    输入变量:三相交流输入量spll_str.xa,spll_str.xb,spll_str.xc
    输出变量:合成矢量相位弧度量spll_str.Theta
              合成矢量相位单位量spll_str.temptheta
    函数参数:速度积分初值spll_str.omiga_0   
              Q轴分量滤波器参数spll_str.lpf_str 
              PI调节器参数spll_str.pi_str
//////////锁相环功能函数////////////
*/ 
float K_max=1000,K_min=-1000;
extern float Sin[36000],Cos[36000];

extern unsigned int len3A,len3B,len3C;
extern int fft_cal_flag;
extern float IlA_3th_DS_temp, IlB_3th_DS_temp , IlC_3th_DS_temp;
extern float IlA_3th_QS_temp, IlB_3th_QS_temp, IlC_3th_QS_temp;
extern float IlA_3th_DS, IlB_3th_DS, IlC_3th_DS;
extern float IlA_3th_QS, IlB_3th_QS, IlC_3th_QS;

void Three_Phase_SPLL(SPLL_Struct *spll_str)
{   
   	float pi_sum_A,pi_sum_B,pi_sum_C;
   	float I_sum_A,I_sum_B,I_sum_C;
   	float u_q_A,u_q_B,u_q_C;
	float u_qq_A,u_qq_B,u_qq_C;
//	unsigned int length_A,length_B,length_C;

   	spll_str->ThetaA+=0.000066667* (spll_str->spll_omiga_A);
   	spll_str->ThetaB+=0.000066667* (spll_str->spll_omiga_B);
   	spll_str->ThetaC+=0.000066667* (spll_str->spll_omiga_C);

  	while(spll_str->ThetaA>=6.2831853)
   	{spll_str->ThetaA=spll_str->ThetaA-6.2831853;
   	//if (fft_cal_flag==1)  fft_cal_flag=0;
		IlA_3th_DS = IlA_3th_DS_temp;
		IlA_3th_QS = IlA_3th_QS_temp;
		IlA_3th_DS_temp = 0;
		IlA_3th_QS_temp = 0;
   		len3A=0;}
   	while(spll_str->ThetaA<0)
  	{spll_str->ThetaA=spll_str->ThetaA+6.2831853;}

  	while(spll_str->ThetaB>=6.2831853)
   	{spll_str->ThetaB=spll_str->ThetaB-6.2831853;
		IlB_3th_DS = IlB_3th_DS_temp;
		IlB_3th_QS = IlB_3th_QS_temp;
		IlB_3th_DS_temp = 0;
		IlB_3th_QS_temp = 0;
   	  	len3B=0;} 
   	while(spll_str->ThetaB<0)
  	{spll_str->ThetaB=spll_str->ThetaB+6.2831853;}

  	while(spll_str->ThetaC>=6.2831853)
   	{spll_str->ThetaC=spll_str->ThetaC-6.2831853;
		IlC_3th_DS = IlC_3th_DS_temp;
		IlC_3th_QS = IlC_3th_QS_temp;
		IlC_3th_DS_temp = 0;
		IlC_3th_QS_temp = 0;
   	  	len3C=0;} 
   	while(spll_str->ThetaC<0)
  	{spll_str->ThetaC=spll_str->ThetaC+6.2831853;}

   	u_q_A=(spll_str->xa)* cos(spll_str->ThetaA);
   	u_q_B=(spll_str->xb)* cos(spll_str->ThetaB);
   	u_q_C=(spll_str->xc)* cos(spll_str->ThetaC);
//
//	length_A=(unsigned int)(spll_str->ThetaA* 190.9859);
//	length_B=(unsigned int)(spll_str->ThetaB* 190.9859);
//	length_C=(unsigned int)(spll_str->ThetaC* 190.9859);
//
//  	u_q_A=(spll_str->xa)* Cos[length_A];
//   	u_q_B=(spll_str->xb)* Cos[length_B];
//   	u_q_C=(spll_str->xc)* Cos[length_C];
 
   	u_qq_A=u_q_A* 0.001+ spll_str->spll_LPF_inlast_A* 0.001+ 0.998*  spll_str->spll_LPF_outlast_A; 
   	u_qq_B=u_q_B* 0.001+ spll_str->spll_LPF_inlast_B* 0.001+ 0.998*  spll_str->spll_LPF_outlast_B; 
   	u_qq_C=u_q_C* 0.001+ spll_str->spll_LPF_inlast_C* 0.001+ 0.998*  spll_str->spll_LPF_outlast_C; 
      
   	spll_str->spll_LPF_inlast_A=u_q_A;
   	spll_str->spll_LPF_outlast_A=u_qq_A;  
   	spll_str->spll_LPF_inlast_B=u_q_B;
   	spll_str->spll_LPF_outlast_B=u_qq_B;  
   	spll_str->spll_LPF_inlast_C=u_q_C;
   	spll_str->spll_LPF_outlast_C=u_qq_C;  
                         
	//////////////////phase A PI////////////////////////////
   	I_sum_A=spll_str->PI_ki_sum_A+ u_qq_A* 5* 0.000066667;              	
   	if(I_sum_A>=K_max)	I_sum_A=K_max;        
    if(I_sum_A<=K_min) 	I_sum_A=K_min;             
   
    pi_sum_A=I_sum_A+1* u_qq_A;                             
    if(pi_sum_A>=K_max)	pi_sum_A=K_max;          
    if(pi_sum_A<=K_min)	pi_sum_A=K_min;         

	spll_str->PI_ki_sum_A=I_sum_A;  
	//////////////////phase A PI////////////////////////////

	//////////////////phase B PI////////////////////////////
   	I_sum_B=spll_str->PI_ki_sum_B+ u_qq_B* 5* 0.000066667;              	
   	if(I_sum_B>=K_max)	I_sum_B=K_max;        
    if(I_sum_B<=K_min) 	I_sum_B=K_min;             
   
    pi_sum_B=I_sum_B+1* u_qq_B;                             
    if(pi_sum_B>=K_max)	pi_sum_B=K_max;          
    if(pi_sum_B<=K_min)	pi_sum_B=K_min;         

	spll_str->PI_ki_sum_B=I_sum_B;  
	//////////////////phase B PI////////////////////////////

	//////////////////phase C PI////////////////////////////
   	I_sum_C=spll_str->PI_ki_sum_C+ u_qq_C* 5* 0.000066667;              	
   	if(I_sum_C>=K_max)	I_sum_C=K_max;        
    if(I_sum_C<=K_min) 	I_sum_C=K_min;             
   
    pi_sum_C=I_sum_C+1* u_qq_C;                             
    if(pi_sum_C>=K_max)	pi_sum_C=K_max;          
    if(pi_sum_C<=K_min)	pi_sum_C=K_min;         

	spll_str->PI_ki_sum_C=I_sum_C;  
	//////////////////phase C PI////////////////////////////
 
	spll_str->spll_omiga_A=pi_sum_A+spll_str->omiga_0;                   
	spll_str->spll_omiga_B=pi_sum_B+spll_str->omiga_0;                   
	spll_str->spll_omiga_C=pi_sum_C+spll_str->omiga_0;                   
 
}



//=========================================================================================================
// No more.
//=========================================================================================================

