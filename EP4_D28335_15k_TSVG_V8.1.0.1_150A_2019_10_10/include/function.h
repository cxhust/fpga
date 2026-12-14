#define DSP_Version   8101 

#define PWM_PERIOD1   0x09C4     
#define Time_step	  0.000066667	  	  	  
#define pi 3.14159         
#define N  300
#define Frequency_inv_N  0.0033333
#define Frequency_inv_N2 0.0066667
#define Frequency_inv_N4 0.0133334

#define Uin_MAX 265
#define Uin_MIN 176
#define Vdc_ref 800
#define inv_Vdc_ref 0.00125
#define Vdc_max1 450
#define Vdc_max2 850
#define Vdc_min1 300

#define omiga   314.159                  	   
#define L_RL   	0.00025             
#define R_RL   	0.006                  
#define Kc		1.41	 

#define theta_correction_3th  5
#define theta_correction_5th  15
#define theta_correction_7th  20
#define theta_correction_9th  25
#define theta_correction_11th 35
#define theta_correction_13th 45
#define theta_correction_15th 55
#define theta_correction_17th 65
#define theta_correction_19th 70
#define theta_correction_23th 85
#define theta_correction_25th 105 


typedef struct
{
	unsigned int 	thx3;			
	unsigned int	thx5;			
	unsigned int	thx7;		
	unsigned int	thx9;		
	unsigned int	thx11;
	unsigned int	thx13;		
	unsigned int	thx15;									 
	unsigned int	thx17;			
	unsigned int	thx19;
	unsigned int	thx21;
	unsigned int	thx23;
	unsigned int	thx25;
} Harmonic_thx; 

struct RamData_BIT 
{                            
   unsigned int thx3:1;                 
   unsigned int thx5:1;                  
   unsigned int thx7:1;        
   unsigned int thx9:1; 
   unsigned int thx11:1;         
   unsigned int thx13:1;        
   unsigned int thx15:1;         
   unsigned int thx17:1;        
   unsigned int thx19:1; 
   unsigned int thx21:1;
   unsigned int thx23:1;        
   unsigned int thx25:1;         
};

typedef union 
{
   unsigned int   all;
   struct 	RamData_BIT  bit;
}RamData; 

///////PI结构体/////////////
typedef struct
   {
     float    kp;
     float    ki;
	 float    Ts;
     float    up;
     float    down;
     float    ki_sum;
     float    input;
     float	  output;
	 void  (*calc)();
   }PI_Struct;   
///////PI结构体/////////////

//szy PR结构体///
typedef struct PR_Module
   {
   	float Input;
   	float PreInput;

   	float Output;
   	float PreOutput;

    float Y;
    float PreY;
    float U;
    float PreU;
    float V;
    float PreV;
    float W;
    float PreW;

   	float Kp;
   	float Ki;
   	float Kd;
    float Ts;
    float MaxOutput;
   	float MinOutput;
   	void  (*calc)();
   }PR_Struct;

typedef PR_Struct *PR_Struct_handle;
//szy end PR结构体///

///////低通滤波器结构体////
typedef struct
   {
     float    B0;
     float    B1;
     float    A1;
     float    input_last;
     float	  output_last;
     float    input;
     float	  output;
	 void  (*calc)();
   }LPF_Struct; 
///////低通滤波器结构体////
  
///////锁相环结构体////////
typedef struct
   {
     float    ThetaA;
     float    ThetaB;
	 float    ThetaC;
     float    omiga_0;
     float    xa;
     float    xb;
     float    xc; 	
     float 	  spll_LPF_inlast_A; 
     float 	  spll_LPF_inlast_B; 
     float 	  spll_LPF_inlast_C; 
	 float 	  spll_LPF_outlast_A;
	 float 	  spll_LPF_outlast_B;
	 float 	  spll_LPF_outlast_C;
	 float    spll_omiga_A;
	 float    spll_omiga_B;
	 float    spll_omiga_C;
	 float 	  PI_ki_sum_A;
	 float 	  PI_ki_sum_B;
	 float 	  PI_ki_sum_C;
	 void  (*calc)();
   }SPLL_Struct; 
///////锁相环结构体////////

////////abctodq0算法////////	
typedef struct {  float  As;  		
				  float  Bs;
				  float  Cs;		
				  float  CosA;	
				  float  SinA;
				  float  Theta;
				  float  SinB;
				  float  SinC;
				  float  CosB;
				  float  CosC;
				  float  Ds;	
				  float  Qs;		
				  float  Os;
		 	 	  void  (*calc)();	 
				 } abctodq0;
////////abctodq0算法////////

////////dq0toabc算法////////
typedef struct {  float  As;  	
				  float  Bs;	
				  float  Cs;	
				  float  CosA;	
				  float  SinA;
				  float  Theta;
				  float  SinB;
				  float  SinC;
				  float  CosB;
				  float  CosC;
				  float  Ds;		
				  float  Qs;		
				  float  Os;
		 	 	  void  (*calc)();	
				 } dq0toabc;
////////dq0toabc算法////////


////////有效值算法////////
typedef struct {  float  As;  	
				  float  Bs;
				  float  Cs;		
				  float  RMS_out;	
		 	 	  void  (*calc)();
				 } RMS_U;
////////有效值算法////////

////////PWM结构体///////////
typedef struct {  float  As;  	
				  float  Bs;
				  float  Cs;		
				  float  MOD;		
				  float  PWM_PERIOD;
		 	 	  void  (*calc)();
				 } PWM_OUT;
////////PWM结构体///////////

typedef abctodq0 *abctodq0_handle;
typedef dq0toabc *dq0toabc_handle;
typedef PI_Struct *PI_Struct_handle;
typedef LPF_Struct *LPF_Struct_handle;
typedef SPLL_Struct *SPLL_Struct_handle;
typedef RMS_U *RMS_U_handle;
typedef PWM_OUT *PWM_OUT_handle;
/*-----------------------------------------------------------------------------
Default initalizer for  object.
-----------------------------------------------------------------------------*/  
#define abctodq0_DEFAULTS { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,\
              			  (void (*)(Uint32))abctodq0_calc }  
#define dq0toabc_DEFAULTS { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,\
              			  (void (*)(Uint32))dq0toabc_calc } 
#define PI_Struct_Ica_DEFAULTS {0.6,5,0.000066667,200,-200,0,0,0,\
							(void (*)(Uint32))PI_regulater}
#define PI_Struct_Icb_DEFAULTS {0.6,5,0.000066667,200,-200,0,0,0,\
							(void (*)(Uint32))PI_regulater}
#define PI_Struct_Icc_DEFAULTS {0.6,5,0.000066667,200,-200,0,0,0,\
							(void (*)(Uint32))PI_regulater}
#define PI_Struct_VDC_DEFAULTS {0.4,5,0.000066667,50,-50,0,0,0,\
							(void (*)(Uint32))PI_regulater}//kp=0.8,ki=5
#define PI_Struct_Vpn_DEFAULTS {0.4,5,0.000066667,30,-30,0,0,0,\
							(void (*)(Uint32))PI_regulater}//kp=0.8,ki=5
#define PI_Struct_delta_DEFAULTS {0.1,0.5,0.000066667,70,-70,0,0,0,\
							(void (*)(Uint32))PI_regulater}
#define LPF_Struct_DEFAULTS {0.005,0.005,-0.99,0,0,0,0,\
							(void (*)(Uint32))Low_Pass_Filter}
#define LPF_Struct_DEFAULTSS {0.001,0.001,-0.998,0,0,0,0,\
							(void (*)(Uint32))Low_Pass_Filter}
#define SPLL_Struct_DEFAULTS {0,0,0,314.159,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,\
							(void (*)(Uint32))Three_Phase_SPLL}
#define PWM_OUT_DEFAULTS { 0, 0, 0, 0, 0,\
              			  (void (*)(Uint32))PWM_out }
//szy PR
#define PR_Struct_DEFAULTS {0,0,0,0,0,0,0,0,0,0,0,0,0.1,200,0,0.000066667,70,-70,\
							(void (*)(Uint32))PR_1thCalculation}

/*------------------------------------------------------------------------------
Prototypes for the functions
------------------------------------------------------------------------------*/
void abctodq0_calc(abctodq0_handle);
void dq0toabc_calc(dq0toabc_handle);
void Low_Pass_Filter(LPF_Struct_handle);
void Three_Phase_SPLL(SPLL_Struct_handle);
void PI_regulater(PI_Struct_handle);
void PWM_out(PWM_OUT_handle);

//szy PR
void PR_1thCalculation(PR_Struct_handle);

#pragma CODE_SECTION(abctodq0_calc,"ramfuncs");  
#pragma CODE_SECTION(dq0toabc_calc,"ramfuncs");  
#pragma CODE_SECTION(Low_Pass_Filter,"ramfuncs");  
#pragma CODE_SECTION(Three_Phase_SPLL,"ramfuncs");  
#pragma CODE_SECTION(PI_regulater,"ramfuncs");  
#pragma CODE_SECTION(PWM_out,"ramfuncs"); 
#pragma CODE_SECTION(PR_1thCalculation,"ramfuncs");
