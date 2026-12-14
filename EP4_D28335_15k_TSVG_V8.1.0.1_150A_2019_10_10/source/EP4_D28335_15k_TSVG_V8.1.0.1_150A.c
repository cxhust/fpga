#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "DSP2833x_Device.h"     
#include "DSP2833x_Examples.h" 
#include "function.h"
#include "IQmathLib.h"
#include "Dwin.h" 
#include "lib_flash_sst39lf800a.h"

/* ===================== 新增：GPIO18 / GPIO19 输出 400 ms 周期方波 =====================
   实现方式：在 15 kHz 主中断 xint_isr 里计数，每 3000 次翻转一次 → 半周期 200 ms、周期 400 ms
             (15000 Hz × 0.2 s = 3000，占空比 50%，两路严格同相同步)

   注意：28335 的 GPIO18/GPIO19 默认是 SCI-B 的 SCITXDB / SCIRXDB（本工程用于 RS485-Modbus）。
        本开关置 1 后这两脚被改成普通 GPIO，SCI-B 的 485 通信将失效；置 0 即恢复原功能。
   ================================================================================== */
#define RUN_PULSE_GPIO18_19   1
#define RUN_PULSE_HALF_TICKS  3000          /* 半周期计数：15 kHz × 0.2 s */

#if RUN_PULSE_GPIO18_19
    void Init_RunPulse_Gpio18_19(void);
    unsigned int RunPulse_Cnt = 0;
#endif

extern unsigned int ramfuncs_RunStart,ramfuncs_LoadStart,ramfuncs_LoadEnd;
extern unsigned int Ex_Ram_RunStart,Ex_Ram_LoadStart,Ex_Ram_LoadEnd;
extern unsigned int IQmath_RunStart,IQmath_LoadStart,IQmath_LoadEnd;
extern unsigned int text1_LoadStart,text1_LoadEnd,text1_RunStart;
extern void delay(unsigned int dly);

unsigned int *FPGA_address,*FPGA_Address,*off_send;
unsigned int ADC_test[24],AD_offset[24];
unsigned int AD_Read[72],Test_Read[16];   	
float Gain_AD[24];

unsigned int SEL_P;
unsigned int SEL_Q; 
unsigned int ADDRES_S;
unsigned int Moudle_SS;
unsigned int Index_N;
unsigned int CT_mode;	
int CT_A,CT_B,CT_C;	
int DEVICE_CT;					

///////////////////////////////装置参数//////////////////////////////////////
float SA,SB,SC;						//系统视在功率
float PA,PB,PC;						//系统有功功率
float QA,QB,QC;						//系统无功功率
float V_dc_ref;        									//直流电压参考值
float inv_pu_Vdc; 										//直流电压参考倒数
float U_s_A,U_s_B,U_s_C;		 						//网侧电压
float I_t_A,I_t_B,I_t_C;								//CT采样电流
float I_TSC_A,I_TSC_B,I_TSC_C;
float I_d_A,I_d_B,I_d_C;							   //装置采样电流
float I_s_A,I_s_B,I_s_C;								//电网电流
float I_LL_A,I_LL_B,I_LL_C;								//负载总电流
float I_L_A,I_L_B,I_L_C;								//负载电流
float I_c_A,I_c_B,I_c_C,I_c_O;		 					//补偿电流
float V_dc,V_p0,V_0n;   								//直流侧电压
float I_ref_A,I_ref_B,I_ref_C;							//补偿参考电流
float Icd_ref,Icq_ref,Ic0_ref;      					//参考电流
float Uca_ref,Ucb_ref,Ucc_ref; 							//调制信号
float Us_A_total,Us_B_total,Us_C_total;					//电网电压周期值
float Ic_A_total,Ic_B_total,Ic_C_total,Ic_O_total;		//补偿电流周期值
float Is_A_total,Is_B_total,Is_C_total;					//电网电流周期值
float Il_A_total,Il_B_total,Il_C_total;					//负载电流周期值
float Id_A_total,Id_B_total,Id_C_total;					//电网电流周期值
float Us_A_rms,Us_B_rms,Us_C_rms;						//电网电压有效值
float Ic_A_rms,Ic_B_rms,Ic_C_rms,Ic_O_rms;				//补偿电流有效值
float Is_A_rms,Is_B_rms,Is_C_rms;						//电网电流有效值
float Il_A_rms,Il_B_rms,Il_C_rms;						//负载电流有效值
float Id_A_rms,Id_B_rms,Id_C_rms;						//设备电流有效值
float Us_AA_total,Us_BB_total,Us_CC_total;
float Is_AA_total,Is_BB_total,Is_CC_total;
float Il_AA_total,Il_BB_total,Il_CC_total;
float Id_AA_total,Id_BB_total,Id_CC_total;
float Ic_AA_total,Ic_BB_total,Ic_CC_total,Ic_OO_total;	//补偿电流周期值
float Us_A_DS,Us_B_DS,Us_C_DS;							//电网电压有功周期值
float Us_A_QS,Us_B_QS,Us_C_QS;							//电网电压无功周期值
float Us_A_P,Us_B_P,Us_C_P;								//电网电压有功
float Us_A_Q,Us_B_Q,Us_C_Q;								//电网电压无功
float Us_A_Ds[N],Us_B_Ds[N],Us_C_Ds[N];					//电网电压有功缓存数组
float Us_A_Qs[N],Us_B_Qs[N],Us_C_Qs[N];					//电网电压无功缓存数组
float Is_A_DS,Is_B_DS,Is_C_DS;							//电网电流有功周期值
float Is_A_QS,Is_B_QS,Is_C_QS;							//电网电流无功周期值
float Is_A_P,Is_B_P,Is_C_P;								//电网电流有功
float Is_A_Q,Is_B_Q,Is_C_Q;								//电网电流无功
float Is_A_Ds[N],Is_B_Ds[N],Is_C_Ds[N];					//电网电流有功缓存数组
float Is_A_Qs[N],Is_B_Qs[N],Is_C_Qs[N];					//电网电流无功缓存数组
float PFc_Isa,PFc_Isb,PFc_Isc;							//电网电流功率因数
float Rms_Usa,Rms_Usb,Rms_Usc;							//电网电压基波有效值
float Rms_Isa,Rms_Isb,Rms_Isc;							//电网电流基波有效值
float THD_Is_A,THD_Is_B,THD_Is_C;						//电网电流畸变率
float THD_Us_A,THD_Us_B,THD_Us_C;					    //电网电压畸变率
float Us_U_rms,Us_V_rms,Us_W_rms;                       //电网电压不平衡度
float Is_rms,Is_U_rms,Is_V_rms,Is_W_rms;				//电网电流不平衡度
unsigned int length_A=0,length_B=799,length_C=399;   				//相位长度
unsigned int Adc_result_total;							//DSP采样数据
unsigned int Adc_result;								//平均采样电压
unsigned int TEM_MODE;								//模块环境温度
float TEM_U;                                 //模块环境温度采样电压
extern unsigned int VT_Table[300];
float IGBT_U;											//散热器RT采样电压
float TEM_IGBT;										//散热器温度
float Error_ram_A[N*2],Error_ram_B[N*2],Error_ram_C[N*2];//跟踪误差缓存
float Repe_A_out1,Repe_B_out1,Repe_C_out1;
float Repe_A_out2,Repe_B_out2,Repe_C_out2;
float Repe_A_out3,Repe_B_out3,Repe_C_out3;
float Repe_A_out,Repe_B_out,Repe_C_out;

float Us_A_ram[N],Us_B_ram[N],Us_C_ram[N];
#pragma DATA_SECTION(Us_A_ram, "Ex_Ram");
#pragma DATA_SECTION(Us_B_ram, "Ex_Ram");
#pragma DATA_SECTION(Us_C_ram, "Ex_Ram"); 

#pragma DATA_SECTION(Us_A_Ds, "Ex_Ram");
#pragma DATA_SECTION(Us_B_Ds, "Ex_Ram");
#pragma DATA_SECTION(Us_C_Ds, "Ex_Ram");
#pragma DATA_SECTION(Us_A_Qs, "Ex_Ram");
#pragma DATA_SECTION(Us_B_Qs, "Ex_Ram");
#pragma DATA_SECTION(Us_C_Qs, "Ex_Ram");  

#pragma DATA_SECTION(Is_A_Ds, "Ex_Ram");
#pragma DATA_SECTION(Is_B_Ds, "Ex_Ram");
#pragma DATA_SECTION(Is_C_Ds, "Ex_Ram"); 
#pragma DATA_SECTION(Is_A_Qs, "Ex_Ram");
#pragma DATA_SECTION(Is_B_Qs, "Ex_Ram");
#pragma DATA_SECTION(Is_C_Qs, "Ex_Ram"); 
///////////////////////////////装置参数//////////////////////////////////////

/////////////////////////////电流检测数据///////////////////////////////////
float IlA_1th_Ds[N],IlB_1th_Ds[N],IlC_1th_Ds[N];
float IlA_1th_Qs[N],IlB_1th_Qs[N],IlC_1th_Qs[N];
float IlA_3th_Ds[N],IlB_3th_Ds[N],IlC_3th_Ds[N];
float IlA_3th_Qs[N],IlB_3th_Qs[N],IlC_3th_Qs[N];
float IlA_5th_Ds[N],IlB_5th_Ds[N],IlC_5th_Ds[N];
float IlA_5th_Qs[N],IlB_5th_Qs[N],IlC_5th_Qs[N];
float IlA_7th_Ds[N],IlB_7th_Ds[N],IlC_7th_Ds[N];
float IlA_7th_Qs[N],IlB_7th_Qs[N],IlC_7th_Qs[N];
float IlA_9th_Ds[N],IlB_9th_Ds[N],IlC_9th_Ds[N];
float IlA_9th_Qs[N],IlB_9th_Qs[N],IlC_9th_Qs[N]; 
float IlA_11th_Ds[N],IlB_11th_Ds[N],IlC_11th_Ds[N];
float IlA_11th_Qs[N],IlB_11th_Qs[N],IlC_11th_Qs[N];
float IlA_13th_Ds[N],IlB_13th_Ds[N],IlC_13th_Ds[N];
float IlA_13th_Qs[N],IlB_13th_Qs[N],IlC_13th_Qs[N];
float IlA_17th_Ds[N],IlB_17th_Ds[N],IlC_17th_Ds[N];
float IlA_17th_Qs[N],IlB_17th_Qs[N],IlC_17th_Qs[N];
float IlA_19th_Ds[N],IlB_19th_Ds[N],IlC_19th_Ds[N];
float IlA_19th_Qs[N],IlB_19th_Qs[N],IlC_19th_Qs[N];  
float IL_1th_Ds[N],IL_1th_Qs[N];

#pragma DATA_SECTION(IlA_1th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlA_3th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_3th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlA_5th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_5th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlA_7th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_7th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlA_9th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_9th_Qs, "Ex_Ram"); 
#pragma DATA_SECTION(IlA_11th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_11th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlA_13th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_13th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlA_17th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_17th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlA_19th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlA_19th_Qs, "Ex_Ram");  

#pragma DATA_SECTION(IlB_1th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlB_3th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_3th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlB_5th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_5th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlB_7th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_7th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlB_9th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_9th_Qs, "Ex_Ram"); 
#pragma DATA_SECTION(IlB_11th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_11th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlB_13th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_13th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlB_17th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_17th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlB_19th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlB_19th_Qs, "Ex_Ram");  

#pragma DATA_SECTION(IlC_1th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlC_3th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_3th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlC_5th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_5th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlC_7th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_7th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlC_9th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_9th_Qs, "Ex_Ram"); 
#pragma DATA_SECTION(IlC_11th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_11th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlC_13th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_13th_Qs, "Ex_Ram");  
#pragma DATA_SECTION(IlC_17th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_17th_Qs, "Ex_Ram");
#pragma DATA_SECTION(IlC_19th_Ds, "Ex_Ram");
#pragma DATA_SECTION(IlC_19th_Qs, "Ex_Ram");  

float IlA_1th_DS,IlB_1th_DS,IlC_1th_DS;
float IlA_1th_QS,IlB_1th_QS,IlC_1th_QS;
float IlA_3th_DS,IlB_3th_DS,IlC_3th_DS;
float IlA_3th_QS,IlB_3th_QS,IlC_3th_QS;
float IlA_5th_DS,IlB_5th_DS,IlC_5th_DS;
float IlA_5th_QS,IlB_5th_QS,IlC_5th_QS;
float IlA_7th_DS,IlB_7th_DS,IlC_7th_DS;
float IlA_7th_QS,IlB_7th_QS,IlC_7th_QS;
float IlA_9th_DS,IlB_9th_DS,IlC_9th_DS;
float IlA_9th_QS,IlB_9th_QS,IlC_9th_QS; 
float IlA_11th_DS,IlB_11th_DS,IlC_11th_DS;
float IlA_11th_QS,IlB_11th_QS,IlC_11th_QS;
float IlA_13th_DS,IlB_13th_DS,IlC_13th_DS;
float IlA_13th_QS,IlB_13th_QS,IlC_13th_QS;
float IlA_17th_DS,IlB_17th_DS,IlC_17th_DS;
float IlA_17th_QS,IlB_17th_QS,IlC_17th_QS;
float IlA_19th_DS,IlB_19th_DS,IlC_19th_DS;
float IlA_19th_QS,IlB_19th_QS,IlC_19th_QS; 
float IL_1th_DS,IL_1th_QS;

float IlA_mag_1th_p,IlB_mag_1th_p,IlC_mag_1th_p;
float IlA_mag_1th_q,IlB_mag_1th_q,IlC_mag_1th_q;
float IlA_mag_1th_Q,IlB_mag_1th_Q,IlC_mag_1th_Q;
float IlA_mag_1th,IlB_mag_1th,IlC_mag_1th;
float IlA_mag_3th,IlB_mag_3th,IlC_mag_3th;
float IlA_mag_5th,IlB_mag_5th,IlC_mag_5th;
float IlA_mag_7th,IlB_mag_7th,IlC_mag_7th;
float IlA_mag_9th,IlB_mag_9th,IlC_mag_9th;
float IlA_mag_11th,IlB_mag_11th,IlC_mag_11th;
float IlA_mag_13th,IlB_mag_13th,IlC_mag_13th;
float IlA_mag_17th,IlB_mag_17th,IlC_mag_17th;
float IlA_mag_19th,IlB_mag_19th,IlC_mag_19th; 
 
unsigned int IlA_phase_3th,IlB_phase_3th,IlC_phase_3th;
unsigned int IlA_phase_5th,IlB_phase_5th,IlC_phase_5th;
unsigned int IlA_phase_7th,IlB_phase_7th,IlC_phase_7th;
unsigned int IlA_phase_9th,IlB_phase_9th,IlC_phase_9th;
unsigned int IlA_phase_11th,IlB_phase_11th,IlC_phase_11th;
unsigned int IlA_phase_13th,IlB_phase_13th,IlC_phase_13th; 
unsigned int IlA_phase_17th,IlB_phase_17th,IlC_phase_17th;
unsigned int IlA_phase_19th,IlB_phase_19th,IlC_phase_19th; 

float IlA_peak_1th_p,IlB_peak_1th_p,IlC_peak_1th_p;
float IlA_peak_1th_q,IlB_peak_1th_q,IlC_peak_1th_q;
float IlA_peak_1th,IlB_peak_1th,IlC_peak_1th;
float IlA_peak_3th,IlB_peak_3th,IlC_peak_3th;
float IlA_peak_5th,IlB_peak_5th,IlC_peak_5th;
float IlA_peak_7th,IlB_peak_7th,IlC_peak_7th;
float IlA_peak_9th,IlB_peak_9th,IlC_peak_9th;
float IlA_peak_11th,IlB_peak_11th,IlC_peak_11th;
float IlA_peak_13th,IlB_peak_13th,IlC_peak_13th;
float IlA_peak_17th,IlB_peak_17th,IlC_peak_17th;
float IlA_peak_19th,IlB_peak_19th,IlC_peak_19th; 

float IlA_1th,IlB_1th,IlC_1th;
float IlA_3th,IlB_3th,IlC_3th;
float IlA_5th,IlB_5th,IlC_5th;
float IlA_7th,IlB_7th,IlC_7th;
float IlA_9th,IlB_9th,IlC_9th;
float IlA_11th,IlB_11th,IlC_11th;
float IlA_13th,IlB_13th,IlC_13th;
float IlA_17th,IlB_17th,IlC_17th;
float IlA_19th,IlB_19th,IlC_19th; 

float SinA,SinB,SinC;
float CosA,CosB,CosC;

extern void Harmonics_detection(void);
extern void Harmonics_detection_Low(void);
extern void Harmonics_detection_High(void);
extern void PS_limit_A(void);
extern void PS_limit_B(void);
extern void PS_limit_C(void);
extern void Var_limit_A(void);
extern void Var_limit_B(void);
extern void Var_limit_C(void);
extern void Harm_limit_A(void);
extern void Harm_limit_B(void);
extern void Harm_limit_C(void);
/////////////////////////////电流检测数据///////////////////////////////////

///////////////////////////////装置保护/////////////////////////////////////
void Abnormal_VI();                  		//多次故障判断
void alarm_VI();                     		//一次故障判断
void Close_process();						//故障处理
#pragma CODE_SECTION(Abnormal_VI,"ramfuncs");  
#pragma CODE_SECTION(alarm_VI,"ramfuncs");  
#pragma CODE_SECTION(Close_process,"ramfuncs");  
extern void case_deal(void);					

unsigned int WDR_Flag;				 		//踢狗标志
unsigned int fault_data;             		//故障数据
unsigned int Command_response_Flag;  		//命令响应标志
unsigned int PDP_response_Flag;      		//PDP响应标志
unsigned int PDP_count;       		 		//PDP计数
unsigned int Command_allowed;				//操作命令标志
unsigned int Gain_TT;						//降额运行标志

float Gain_TB;								//降额运行系数
float peak_limit1;							//电流峰值限值
float peak_limit2;							//电流峰值限值
float peak_limit_1th_p;						//电流有功限值
float peak_limit_1th_q;						//电流无功限值
float peak_limit_3th;   					//电流3次限值
float peak_limit_5th; 						//电流5次限值
float peak_limit_7th;  						//电流7次限值
float peak_limit_9th;  						//电流9次限值
float peak_limit_11th;						//电流11次限值
float peak_limit_13th;    					//电流13次限值
float peak_limit_17th;  					//电流17次限值
float peak_limit_19th;  					//电流19次限值
float RMS_limit1;							//电流有效值1次保护
float RMS_limit2;							//电流有效值2次保护
float RMS_limit3;							//电流有效值3次保护
float RMS_limit4;							//电流有效值4次保护
float PEAK_limit1;							//电流峰值1次保护
float PEAK_limit2;							//电流峰值2次保护
float RMS_limit1_O;							//中线电流有效值1次保护
float RMS_limit2_O;							//中线电流有效值2次保护
float RMS_limit3_O;							//中线电流有效值3次保护
float RMS_limit4_O;							//中线电流有效值4次保护

float RMS_limit1_Ratio;
float peak_limit_1th_p_Ratio;						//电流有功限值
float peak_limit_1th_q_Ratio;						//电流无功限值
float peak_limit_3th_Ratio;   					//电流3次限值
float peak_limit_5th_Ratio; 						//电流5次限值
float peak_limit_7th_Ratio;  						//电流7次限值
float peak_limit_9th_Ratio;  						//电流9次限值
float peak_limit_11th_Ratio;						//电流11次限值
float peak_limit_13th_Ratio;    					//电流13次限值
float peak_limit_17th_Ratio;  						//电流17次限值
float peak_limit_19th_Ratio;  						//电流19次限值
///////////////////////////////装置保护/////////////////////////////////////

///////////////////////////////通讯数据////////////////////////////////////
extern void Read_SYS(void);	
extern void	Rxd_Dwin(void);		  		    	
extern void	Txd_Dwin(void);		  		    	
extern void Command_deal(void);

unsigned int Status_Flag;            		//系统状态
unsigned int Start_sys;						//启动命令
unsigned int Command_key;					//操作标志
unsigned int Command_old;					//操作标志缓存
unsigned int Flag_command;					//操作命令标志
unsigned int Harmonic_flag;					//补偿模式标志
unsigned int Module_set_finish;				//参数设置完成标志
unsigned long int Module_set_count;			//设置计数
float Status_value;                  //故障值
float Uin_Min,Uin_Max;						//输入电压设置范围
float PFc_ref;								//功率因数给定
float IQ_PFC;								//功率因数参数
float React_ref;							//手动无功功率设置值
float IQ_manual;							//手动无功电流设置值
float IQ_auto_A,IQ_auto_B,IQ_auto_C;		//自动无功电流设置值
float inv_module,module_Gain;				//模组增益
float Percentage=0;
////////////////////DWIN_DGUS/////////////////////////
RamData Harm_select,Harm_selection; 
DWIN_Struct Dwin=Dwin_DEFAULTS;
Harmonic_thx Harmonic;

unsigned int ReceiveDwin;
unsigned int Moudle_All;
unsigned int RefreshCount;
unsigned int Dwin_receive[9];
unsigned int Dwin_receiveBuf[9];
unsigned int g_CurTime[6];

char DwinRTC_CHECK[13]=DwinRTC_CHECK_DEFAULTS;
char OnToOff[8]=OnToOff_DEFAULTS;
char OffToOn[8]=OffToOn_DEFAULTS;
char StaCode[8]=StaCode_DEFAULTS;
char DwinRTC[6]=DwinRTC_DEFAULTS;
char Tem_SYS[8]=Tem_SYS_DEFAULTS;
char Tem_PIN[8]=Tem_PIN_DEFAULTS;
char RMS_UsA[8]=RMS_UsA_DEFAULTS;
char RMS_UsB[8]=RMS_UsB_DEFAULTS;
char RMS_UsC[8]=RMS_UsC_DEFAULTS;
char RMS_IsA[8]=RMS_IsA_DEFAULTS;
char RMS_IsB[8]=RMS_IsB_DEFAULTS;
char RMS_IsC[8]=RMS_IsC_DEFAULTS;
char RMS_IdA[8]=RMS_IdA_DEFAULTS;
char RMS_IdB[8]=RMS_IdB_DEFAULTS;
char RMS_IdC[8]=RMS_IdC_DEFAULTS;
char THD_IsA[8]=THD_IsA_DEFAULTS;
char THD_IsB[8]=THD_IsB_DEFAULTS;
char THD_IsC[8]=THD_IsC_DEFAULTS;
char PFc_IsA[8]=PFc_IsA_DEFAULTS;
char PFc_IsB[8]=PFc_IsB_DEFAULTS;
char PFc_IsC[8]=PFc_IsC_DEFAULTS;
char Rms_IsA[8]=Rms_IsA_DEFAULTS;
char Rms_IsB[8]=Rms_IsB_DEFAULTS;
char Rms_IsC[8]=Rms_IsC_DEFAULTS;

char RMS_IlA[8]=RMS_IlA_DEFAULTS; 
char RMS_IlB[8]=RMS_IlB_DEFAULTS;
char RMS_IlC[8]=RMS_IlC_DEFAULTS;  
char RMS_SA[8]=RMS_SA_DEFAULTS; 
char RMS_SB[8]=RMS_SB_DEFAULTS;
char RMS_SC[8]=RMS_SC_DEFAULTS; 
char RMS_PA[8]=RMS_PA_DEFAULTS; 
char RMS_PB[8]=RMS_PB_DEFAULTS;
char RMS_PC[8]=RMS_PC_DEFAULTS;
char RMS_QA[8]=RMS_QA_DEFAULTS; 
char RMS_QB[8]=RMS_QB_DEFAULTS;
char RMS_QC[8]=RMS_QC_DEFAULTS;
char THD_UsA[8]=THD_UsA_DEFAULTS; 
char THD_UsB[8]=THD_UsB_DEFAULTS;
char THD_UsC[8]=THD_UsC_DEFAULTS; 
char RMS_IcA[8]=RMS_IcA_DEFAULTS; 
char RMS_IcB[8]=RMS_IcB_DEFAULTS; 
char RMS_IcC[8]=RMS_IcC_DEFAULTS; 
char RMS_Vpo[8]=RMS_Vpo_DEFAULTS;
char RMS_Von[8]=RMS_Von_DEFAULTS; 
char TSC_RUN_NUM[8]=TSC_RUN_NUM_DEFAULTS; 
char TSC_RUN_CAP[8]=TSC_RUN_CAP_DEFAULTS; 
char TSC_RUN_LED[8]=TSC_RUN_LED_DEFAULTS;  

unsigned int IGBT_ref;
unsigned int PEAK_limit2_K;
unsigned int IC_kp_ref;
unsigned int kr_ref;
unsigned int PR_ENABLE;

float PEAK_limit2_REF;
float kr;  
////////////////////MODBUS/////////////////////////
extern void Modbus_Rxd(void);
unsigned int Rx485_LEN;
unsigned int Receive_On;
unsigned int ModbusRxdStates;
unsigned int Modbus_Receive[N];
unsigned int UART0_Txbuf[N];
UART_TxRx UART_Rx;
UART_TxRx UART_Tx;
unsigned int System_Address;
unsigned int SCIB_count;
extern unsigned int Modbus_TxdW_Enable;
extern unsigned int Modbus_TxdR_Enable;
extern void Modbus_TxdW(void);
extern void Modbus_TxdR(void);
#pragma DATA_SECTION(UART0_Txbuf, "Ex_Ram");
#pragma DATA_SECTION(Modbus_Receive, "Ex_Ram");
///////////////////////////////通讯数据////////////////////////////////////
////////////////////MODBUS_2/////////////////////////
extern void Modbus_2_Rxd(void);
UART_TxRx UART2_Rx;
UART_TxRx UART2_Tx; 
unsigned int Receive_2_On;
unsigned int Modbus_2_Receive[8];
unsigned int Modbus_2_ReceiveBuf[8];
unsigned int SCIC_count;
extern unsigned int Modbus_2_TxdW_Enable;
extern unsigned int Modbus_2_TxdR_Enable;
extern void Modbus_2_TxdW(void);
extern void Modbus_2_TxdR(void);
///////////////////////////////MODBUS_2通讯数据////////////////////////////////////

unsigned int FPGA_Version;
unsigned int Vdccnt;
///////////////////////////////控制标志///////////////////////////////////
unsigned int CNT_Flag;             			//系统流程标志
unsigned int fault_flag;           			//故障标志
unsigned int Voltage_normal;       			//电压合格标志
unsigned int Flag_RMS_cal;         			//有效值计算标志
unsigned int soft_flag; 					//软启动标志
unsigned int FFT_flag;						//谐波计算标志
unsigned int cal_flag;             			//从机计算标志
unsigned int Auto_Start;					//自动启动标志
unsigned int Relay_Control;    				//开关命令
unsigned long int DC_stable;	   			//直流稳定计数
unsigned long int offset_count;         	//启动计数器
///////////////////////////////控制标�///////////////////////////////////

//////////////////////////////流程计数器//////////////////////////////////
unsigned int index_k,index_i;
unsigned int index_A,index_B,index_C;
unsigned int Ic_A_count,Ic_B_count,Ic_C_count;
unsigned long int Count_Ic_A_10min,Count_Ic_B_10min,Count_Ic_C_10min,Count_Ic_O_10min;
unsigned long int Count_Ic_A_1min,Count_Ic_B_1min,Count_Ic_C_1min,Count_Ic_O_1min;
unsigned long int Voltage_count_A,Voltage_count_B,Voltage_count_C;
unsigned long int XIntCount;
unsigned long int StandBy_count;
//////////////////////////////流程计数器//////////////////////////////////

extern float Sin[36000],Cos[36000];

interrupt void xint_isr(void);
interrupt void xnmi_isr(void);
interrupt void scibRxFifoIsr(void);
interrupt void scicRxFifoIsr(void);
#pragma CODE_SECTION(xint_isr,"ramfuncs");  
#pragma CODE_SECTION(xnmi_isr,"ramfuncs");  
#pragma CODE_SECTION(scibRxFifoIsr,"ramfuncs");  
#pragma CODE_SECTION(scicRxFifoIsr,"ramfuncs");  

extern void InitXintf(void);
extern void InitScibGpio();
extern void InitScicGpio();
extern void InitAdc();
extern void scib_fifo_init(void);
extern void scic_fifo_init(void);
extern void InitEPwmTimer(void);
extern void ADC_init(void);

//////////////算法结构体//////////////
SPLL_Struct spll_str_s=SPLL_Struct_DEFAULTS;
abctodq0 abctodq0_IL=abctodq0_DEFAULTS;
dq0toabc dq0toabc_IL=dq0toabc_DEFAULTS;
dq0toabc dq0toabc_Iref=dq0toabc_DEFAULTS;

LPF_Struct LPF_Struct_PFc_Isa=LPF_Struct_DEFAULTSS;
LPF_Struct LPF_Struct_PFc_Isb=LPF_Struct_DEFAULTSS;
LPF_Struct LPF_Struct_PFc_Isc=LPF_Struct_DEFAULTSS;

PI_Struct PI_Struct_Vdc=PI_Struct_VDC_DEFAULTS;
PI_Struct PI_Struct_Vpn=PI_Struct_Vpn_DEFAULTS;
PI_Struct PI_Struct_Ica=PI_Struct_Ica_DEFAULTS;
PI_Struct PI_Struct_Icb=PI_Struct_Icb_DEFAULTS;
PI_Struct PI_Struct_Icc=PI_Struct_Icc_DEFAULTS;

//szy PR
PR_Struct PR1th_CurrentA=PR_Struct_DEFAULTS;
PR_Struct PR1th_CurrentB=PR_Struct_DEFAULTS;
PR_Struct PR1th_CurrentC=PR_Struct_DEFAULTS;
//szy PR end
PI_Struct PI_Struct_Usa_delta=PI_Struct_delta_DEFAULTS;
PI_Struct PI_Struct_Usb_delta=PI_Struct_delta_DEFAULTS;
PI_Struct PI_Struct_Usc_delta=PI_Struct_delta_DEFAULTS;

PWM_OUT PWM_OUT_conv=PWM_OUT_DEFAULTS;
//////////////算法结构体//////////////

///////////////////电容参数变量//////////
extern void TSC_deal(void);
union TSC_Select TSC_Select;

unsigned long int TSC_count;
unsigned long int TSC_TIME1;
unsigned int Us_MAX_rms;
unsigned int Us_MIN_rms; 
unsigned int TSC_MAN_RUN;
unsigned int RUN_Ratio;
unsigned int TSC_Ush;
unsigned int TSC_G_NUM;
unsigned int TSC_G_CAP;
unsigned int TSC_F_NUM;
unsigned int TSC_F_CAP;
unsigned int TSC_TIME;
unsigned int TSC_Umax;
unsigned int TSC_Umin; 

unsigned int TSC_NEED_NUM;
unsigned int TSC_NUM_OLD;
unsigned int A[50];
unsigned int B[30];
unsigned int TSC_INPUT;
unsigned int TSC_OUTPUT; 
unsigned int TSC_ADD_NUM;
unsigned int TSC_ALL_VAL;
unsigned int TSC_DISABLE_NUM_OLD;
unsigned int TSC_DISABLE_NUM_NOW;  
unsigned int TSC_Num_NEED;
unsigned int ALL_TSC_Num;
unsigned int TSC_Num_WORK;
unsigned int I_Q_WORK;
unsigned int TSC_WORK_Q;
unsigned int TSC_LED;
unsigned int loop_run_flag;	

unsigned int TSC_NEED_NUM_OLD;
unsigned int TSC_count_flag;

float I_Q_MIN;
float I_TSC_Module; 
///////////////////电容参数变量//////////

extern void Modbus_2_TxdR2(void);

void main(void)
{
   memcpy(&ramfuncs_RunStart,&ramfuncs_LoadStart,&ramfuncs_LoadEnd-&ramfuncs_LoadStart);   
   memcpy(&IQmath_RunStart,&IQmath_LoadStart,&IQmath_LoadEnd-&IQmath_LoadStart);
   memcpy(&text1_RunStart,&text1_LoadStart,&text1_LoadEnd-&text1_LoadStart);

   InitFlash();
   InitSysCtrl();  

   DINT;

   IER = 0x0000;
   IFR = 0x0000;

   InitPieCtrl();

   EALLOW;
	 GpioCtrlRegs.GPAMUX1.bit.GPIO0=1;		//PWM1A
	 GpioCtrlRegs.GPAMUX1.bit.GPIO1=1;		//PWM1B
	 GpioCtrlRegs.GPAMUX1.bit.GPIO2=1;		//PWM2A
	 GpioCtrlRegs.GPAMUX1.bit.GPIO3=1;		//PWM2B
	 GpioCtrlRegs.GPAMUX1.bit.GPIO4=1;		//PWM3A
	 GpioCtrlRegs.GPAMUX1.bit.GPIO5=1;		//PWM3B
	 GpioCtrlRegs.GPAMUX1.bit.GPIO6=1;		//PWM4A
	 GpioCtrlRegs.GPAMUX1.bit.GPIO7=1;		//PWM4B
	 GpioCtrlRegs.GPAMUX1.bit.GPIO8=1;		//PWM5A
	 GpioCtrlRegs.GPAMUX1.bit.GPIO9=1;		//PWM5B
	 GpioCtrlRegs.GPAMUX1.bit.GPIO10=1;		//PWM6A
	 GpioCtrlRegs.GPAMUX1.bit.GPIO11=1;		//PWM6B
     GpioCtrlRegs.GPAMUX1.bit.GPIO12=0;		//C1Trip fault_reset
     GpioCtrlRegs.GPAMUX1.bit.GPIO13=0;		//C2Trip WD_reset
	 GpioCtrlRegs.GPAMUX1.bit.GPIO14=0;		//C3Trip PWM_enable
     GpioCtrlRegs.GPAMUX1.bit.GPIO15=0;		//C4Trip TSC_enable
	 GpioCtrlRegs.GPAMUX2.bit.GPIO16=0;		//C5Trip Relay_enable
     GpioCtrlRegs.GPAMUX2.bit.GPIO17=0;		//C6Trip Air_enable
	 GpioCtrlRegs.GPBMUX2.bit.GPIO53=0;     //TEST
	 GpioCtrlRegs.GPBMUX1.bit.GPIO34=0;		//XinT1 15k
	 GpioCtrlRegs.GPBMUX2.bit.GPIO60=0;		//PDPINTA

	 GpioCtrlRegs.GPADIR.bit.GPIO12=1;		 
	 GpioCtrlRegs.GPADIR.bit.GPIO13=1;	
	 GpioCtrlRegs.GPADIR.bit.GPIO14=1;
	 GpioCtrlRegs.GPADIR.bit.GPIO15=1;		 
	 GpioCtrlRegs.GPADIR.bit.GPIO16=1;	
	 GpioCtrlRegs.GPADIR.bit.GPIO17=1;	
	 GpioCtrlRegs.GPBDIR.bit.GPIO53=1;	
	 GpioCtrlRegs.GPBDIR.bit.GPIO34=0;		
	 GpioCtrlRegs.GPBDIR.bit.GPIO60=0;		

	 GpioCtrlRegs.GPBQSEL1.bit.GPIO34=0;		
	 GpioCtrlRegs.GPBQSEL2.bit.GPIO60=0;	
   	EDIS; 

   	GpioDataRegs.GPACLEAR.bit.GPIO12=1;
   	GpioDataRegs.GPACLEAR.bit.GPIO13=1;
   	GpioDataRegs.GPACLEAR.bit.GPIO14=1;
   	GpioDataRegs.GPACLEAR.bit.GPIO15=1;
   	GpioDataRegs.GPACLEAR.bit.GPIO16=1;
   	GpioDataRegs.GPACLEAR.bit.GPIO17=1;
	GpioDataRegs.GPBCLEAR.bit.GPIO53=1;
 
   	EALLOW;
   	  GpioIntRegs.GPIOXINT3SEL.bit.GPIOSEL=34;   
   	  GpioIntRegs.GPIOXINT4SEL.bit.GPIOSEL=60;   
   	EDIS;

   	InitScibGpio();
   	InitScicGpio();

#if RUN_PULSE_GPIO18_19
   	Init_RunPulse_Gpio18_19();      /* 400 ms 方波输出，占用 GPIO18/GPIO19 */
#endif

	if((SysCtrlRegs.WDCR & 0x80) == 0)
    {
        EALLOW;
        SysCtrlRegs.SCSR = 0x05;
        SysCtrlRegs.WDCR = 0x00B8;
        EDIS;
    }
    else
    {       	     
   	    EALLOW;
          SysCtrlRegs.WDCR = 0x00E8;
        EDIS;   
    }

   	InitXintf();
	memcpy(&Ex_Ram_RunStart, &Ex_Ram_LoadStart,&Ex_Ram_LoadEnd-&Ex_Ram_LoadStart);

   	InitAdc();
   	InitPieVectTable();
   
   	EALLOW;  
   	  PieVectTable.XINT3=&xint_isr;
   	  PieVectTable.XINT4=&xnmi_isr;
   	  PieVectTable.SCIRXINTC=&scicRxFifoIsr;
   	  PieVectTable.SCIRXINTB=&scibRxFifoIsr;	
   	EDIS;    

   	InitEPwmTimer();   
   	scib_fifo_init();
   	scic_fifo_init();
   	ADC_init(); 
  
   	//////////采样复位///////////////////
   	FPGA_address=(unsigned int*)0x4004;
   	*FPGA_address=0xF0F0;	
   	for(index_i=0;index_i<100;index_i++)
   	{asm("	NOP");}
   	*FPGA_address=0x0;	
   	//////////采样复位///////////////////

	//////////全局变量初始化//////////////
	Vdccnt=0;
	Start_sys=0;
	XIntCount=0;
    offset_count=0;
	fault_flag=1;
	CNT_Flag=0;
	FFT_flag=0;
	cal_flag=0;
	Relay_Control=0;
	Voltage_normal=0;
	Auto_Start=0;
	Flag_RMS_cal=0;
    Icd_ref=0;
    Icq_ref=0;
    Ic0_ref=0;
  	index_k=0;
  	index_A=0;
  	index_B=0;
  	index_C=0;
    soft_flag=0;
	DC_stable=0;
	Ic_A_total=0;
	Ic_B_total=0;
	Ic_C_total=0;
	Ic_O_total=0;
	Ic_A_rms=0;
	Ic_B_rms=0;
	Ic_C_rms=0;
	Ic_O_rms=0;
	Is_A_total=0;
	Is_B_total=0;
	Is_C_total=0;
	Il_A_total=0;
	Il_B_total=0;
	Il_C_total=0;
	Id_A_total=0;
	Id_B_total=0;
	Id_C_total=0;
	Is_A_rms=0;
	Is_B_rms=0;
	Is_C_rms=0;
	Il_A_rms=0;
	Il_B_rms=0;
	Il_C_rms=0;
	Id_A_rms=0;
	Id_B_rms=0;
	Id_C_rms=0;
	Us_A_total=0;
	Us_B_total=0;
	Us_C_total=0;
	Us_A_rms=0;
	Us_B_rms=0;
	Us_C_rms=0;
	Us_A_DS=0;
	Us_B_DS=0;
	Us_C_DS=0;
	Us_A_QS=0;
	Us_B_QS=0;
	Us_C_QS=0;

	THD_Us_A=0;
	THD_Us_B=0;
	THD_Us_C=0;

	Is_A_DS=0;
	Is_B_DS=0;
	Is_C_DS=0;
	Is_A_QS=0;
	Is_B_QS=0;
	Is_C_QS=0;
	Is_A_P=0;
	Is_B_P=0;
	Is_C_P=0;
	Is_A_Q=0;
	Is_B_Q=0;
	Is_C_Q=0;
	Is_rms=0;
	Is_U_rms=0;
	Is_V_rms=0;
	Is_W_rms=0;
	Repe_A_out=0;
	Repe_A_out1=0;
	Repe_A_out2=0;
	Repe_A_out3=0;
	Repe_B_out=0;
	Repe_B_out1=0;
	Repe_B_out2=0;
	Repe_B_out3=0;
	Repe_C_out=0;
	Repe_C_out1=0;
	Repe_C_out2=0;
	Repe_C_out3=0;
	for(index_i=0;index_i<24;index_i++)
 	{ADC_test[index_i]=0;}
	for(index_i=0;index_i<N;index_i++)
	{	 
		Us_A_ram[index_i]=0;
	   	Us_B_ram[index_i]=0;
	   	Us_C_ram[index_i]=0;

		Us_A_Ds[index_i]=0;
		Us_A_Qs[index_i]=0;
		Us_B_Ds[index_i]=0;
		Us_B_Qs[index_i]=0;
		Us_C_Ds[index_i]=0;
		Us_C_Qs[index_i]=0;

		Is_A_Ds[index_i]=0;
		Is_A_Qs[index_i]=0;
		Is_B_Ds[index_i]=0;
		Is_B_Qs[index_i]=0;
		Is_C_Ds[index_i]=0;
		Is_C_Qs[index_i]=0;

		Error_ram_A[index_i]=0;
		Error_ram_A[index_i+N]=0;
		Error_ram_B[index_i]=0;
		Error_ram_B[index_i+N]=0;
		Error_ram_C[index_i]=0;
		Error_ram_C[index_i+N]=0;

		IL_1th_Ds[index_i]=0;
		IL_1th_Qs[index_i]=0;
		IlA_1th_Ds[index_i]=0;   	
		IlA_1th_Qs[index_i]=0;   	
		IlA_3th_Ds[index_i]=0;   	
		IlA_3th_Qs[index_i]=0;   	
		IlA_5th_Ds[index_i]=0;   	
		IlA_5th_Qs[index_i]=0;   	
		IlA_7th_Ds[index_i]=0;   	
		IlA_7th_Qs[index_i]=0;   
		IlA_9th_Ds[index_i]=0;   	
		IlA_9th_Qs[index_i]=0;   	
		IlA_11th_Ds[index_i]=0;   	
		IlA_11th_Qs[index_i]=0;   	
		IlA_13th_Ds[index_i]=0;   	
		IlA_13th_Qs[index_i]=0;  
		IlA_17th_Ds[index_i]=0;   	
		IlA_17th_Qs[index_i]=0;   
		IlA_19th_Ds[index_i]=0;   	
		IlA_19th_Qs[index_i]=0;  	

		IlB_1th_Ds[index_i]=0;   	
		IlB_1th_Qs[index_i]=0;   	
		IlB_3th_Ds[index_i]=0;   	
		IlB_3th_Qs[index_i]=0;   	
		IlB_5th_Ds[index_i]=0;   	
		IlB_5th_Qs[index_i]=0;   	
		IlB_7th_Ds[index_i]=0;   	
		IlB_7th_Qs[index_i]=0;   
		IlB_9th_Ds[index_i]=0;   	
		IlB_9th_Qs[index_i]=0;   	
		IlB_11th_Ds[index_i]=0;   	
		IlB_11th_Qs[index_i]=0;   	
		IlB_13th_Ds[index_i]=0;   	
		IlB_13th_Qs[index_i]=0; 
	    IlB_17th_Ds[index_i]=0;   	
		IlB_17th_Qs[index_i]=0;   
		IlB_19th_Ds[index_i]=0;   	
		IlB_19th_Qs[index_i]=0;  	

		IlC_1th_Ds[index_i]=0;   	
		IlC_1th_Qs[index_i]=0;   	
		IlC_3th_Ds[index_i]=0;   	
		IlC_3th_Qs[index_i]=0;   	
		IlC_5th_Ds[index_i]=0;   	
		IlC_5th_Qs[index_i]=0;   	
		IlC_7th_Ds[index_i]=0;   	
		IlC_7th_Qs[index_i]=0;   
		IlC_9th_Ds[index_i]=0;   	
		IlC_9th_Qs[index_i]=0;   	
		IlC_11th_Ds[index_i]=0;   	
		IlC_11th_Qs[index_i]=0;   	
		IlC_13th_Ds[index_i]=0;   	
		IlC_13th_Qs[index_i]=0;	
		IlC_17th_Ds[index_i]=0;   	
		IlC_17th_Qs[index_i]=0;   
		IlC_19th_Ds[index_i]=0;   	
		IlC_19th_Qs[index_i]=0;
	} 
	IL_1th_DS=0;   	
	IL_1th_QS=0;   	
	IlA_1th_DS=0;   	
	IlA_1th_QS=0;   	
	IlA_3th_DS=0;   	
	IlA_3th_QS=0;   	
	IlA_5th_DS=0;   	
	IlA_5th_QS=0;   	
	IlA_7th_DS=0;   	
	IlA_7th_QS=0;  
	IlA_9th_DS=0;   	
	IlA_9th_QS=0; 	
	IlA_11th_DS=0;   	
	IlA_11th_QS=0;   	
	IlA_13th_DS=0;   	
	IlA_13th_QS=0; 
	IlA_17th_DS=0;   	
	IlA_17th_QS=0;  
	IlA_19th_DS=0;   	
	IlA_19th_QS=0;   	  
		
	IlB_1th_DS=0;   	
	IlB_1th_QS=0;   	
	IlB_3th_DS=0;   	
	IlB_3th_QS=0;   	
	IlB_5th_DS=0;   	
	IlB_5th_QS=0;   	
	IlB_7th_DS=0;   	
	IlB_7th_QS=0;  
	IlB_9th_DS=0;   	
	IlB_9th_QS=0; 	
	IlB_11th_DS=0;   	
	IlB_11th_QS=0;   	
	IlB_13th_DS=0;   	
	IlB_13th_QS=0;
	IlB_17th_DS=0;   	
	IlB_17th_QS=0;  
	IlB_19th_DS=0;   	
	IlB_19th_QS=0;    	   	

	IlC_1th_DS=0;   	
	IlC_1th_QS=0;   	
	IlC_3th_DS=0;   	
	IlC_3th_QS=0;   	
	IlC_5th_DS=0;   	
	IlC_5th_QS=0;   	
	IlC_7th_DS=0;   	
	IlC_7th_QS=0;  
	IlC_9th_DS=0;   	
	IlC_9th_QS=0; 	
	IlC_11th_DS=0;   	
	IlC_11th_QS=0;   	
	IlC_13th_DS=0;   	
	IlC_13th_QS=0; 
	IlC_17th_DS=0;   	
	IlC_17th_QS=0;  
	IlC_19th_DS=0;   	
	IlC_19th_QS=0;   	  	

	IlA_mag_1th_p=0;
	IlA_mag_1th_q=0;
	IlA_mag_1th_Q=0;
	IlA_mag_1th=0;
	IlA_mag_3th=0;
	IlA_mag_5th=0;
	IlA_mag_7th=0;
	IlA_mag_9th=0;
	IlA_mag_11th=0;
	IlA_mag_13th=0;
	IlA_mag_17th=0;
	IlA_mag_19th=0;

	IlB_mag_1th_p=0;
	IlB_mag_1th_q=0;
	IlB_mag_1th_Q=0;
	IlB_mag_1th=0;
	IlB_mag_3th=0;
	IlB_mag_5th=0;
	IlB_mag_7th=0;
	IlB_mag_9th=0;
	IlB_mag_11th=0;
	IlB_mag_13th=0;
	IlB_mag_17th=0;
	IlB_mag_19th=0;

	IlC_mag_1th_p=0;
	IlC_mag_1th_q=0;
	IlC_mag_1th_Q=0;
	IlC_mag_1th=0;
	IlC_mag_3th=0;
	IlC_mag_5th=0;
	IlC_mag_7th=0;
	IlC_mag_9th=0;
	IlC_mag_11th=0;
	IlC_mag_13th=0;
	IlC_mag_17th=0;
	IlC_mag_19th=0;

	IlA_phase_3th=0;
	IlA_phase_5th=0;
	IlA_phase_7th=0;
	IlA_phase_9th=0;
	IlA_phase_11th=0;
	IlA_phase_13th=0;
	IlA_phase_17th=0;
	IlA_phase_19th=0;

	IlB_phase_3th=0;
	IlB_phase_5th=0;
	IlB_phase_7th=0;
	IlB_phase_9th=0;
	IlB_phase_11th=0;
	IlB_phase_13th=0; 
	IlB_phase_17th=0;
	IlB_phase_19th=0;

	IlC_phase_3th=0;
	IlC_phase_5th=0;
	IlC_phase_7th=0;
	IlC_phase_9th=0;
	IlC_phase_11th=0;
	IlC_phase_13th=0;
	IlC_phase_17th=0;
	IlC_phase_19th=0;

   	FPGA_address=(unsigned int*)0x4000;
   	//*FPGA_address=0;	
	*FPGA_address=0x2020;
	*(FPGA_address+1)=0;
	*(FPGA_address+2)=0;
	*(FPGA_address+3)=0;

/*
   	FPGA_address=(unsigned int*)0x4011;
   	for(index_i=0;index_i<48;index_i++)
   	{AD_Read[index_i]=*(FPGA_address+index_i);}
   	for(index_i=0;index_i<16;index_i++)
   	{
   		AD_offset[index_i]=AD_Read[index_i];
		Gain_AD[index_i]=*(float *)(AD_Read+16+index_i*2);
   	}
*/

    delay(100);
	for(index_i=0;index_i<48;index_i++)
   	{ 
	   	  delay(200);
   	      AD_Read[index_i]=flash_sst39_read(SectorNum_SAVE_DATA,index_i);
   	}
   	for(index_i=0;index_i<16;index_i++)
   	{
   		AD_offset[index_i]=AD_Read[index_i];
		Gain_AD[index_i]=*(float *)(AD_Read+16+index_i*2);
   	} 

	/////////////150A�޷�///////////////
	peak_limit1=350;
	peak_limit2=300;
	peak_limit_1th_p=150;						
	peak_limit_1th_q=210;						
	peak_limit_3th=100;
	peak_limit_5th=140;
	peak_limit_7th=140;
	peak_limit_9th=50;   
	peak_limit_11th=100;
	peak_limit_13th=100;    
	peak_limit_17th=70;  
	peak_limit_19th=30;
	RMS_limit1=150;
	RMS_limit2=180;
	RMS_limit3=210;
	RMS_limit4=225;
	PEAK_limit1=480;
	PEAK_limit2=540;			
	RMS_limit1_O=350;
    RMS_limit2_O=400;
    RMS_limit3_O=450;
    RMS_limit4_O=500;  
    /////////////150A�޷�///////////////  

    Index_N=N;
	spll_str_s.omiga_0=314.159;

	Read_SYS();
	//////////////////保护/////////////////////////
    Ic_A_count=0;
    Ic_B_count=0;
    Ic_C_count=0;
    Count_Ic_A_10min=0;
    Count_Ic_B_10min=0;
    Count_Ic_C_10min=0;
    Count_Ic_O_10min=0;
    Count_Ic_A_1min=0;
    Count_Ic_B_1min=0;
    Count_Ic_C_1min=0;
    Count_Ic_O_1min=0;
	Command_response_Flag=0;
	PDP_response_Flag=0;
	PDP_count=0;
	StandBy_count=0;
	Voltage_count_A=0;
	Voltage_count_B=0;
	Voltage_count_C=0;
	Command_allowed=1;
	Gain_TT=0;
	Gain_TB=0;
	//////////////////保护/////////////////////////

	/////////////通讯///////////////
	Module_set_finish=0;
	Module_set_count=0;
	Status_Flag=0;
	Command_key=0;
  	Command_old=0;
    Flag_command=0;
  	IQ_manual=0;
	IQ_auto_A=0;
	IQ_auto_B=0;
	IQ_auto_C=0;
	Uin_Min=180;
	Uin_Max=250;
	ReceiveDwin=0;;
	RefreshCount=0;
	for(index_i=0;index_i<9;index_i++)
	{
		Dwin_receive[index_i]=0;
		Dwin_receiveBuf[index_i]=0;
	}
	for(index_i=0;index_i<6;index_i++)
	{  g_CurTime[index_i]=0;}

	Rx485_LEN=0;
	Receive_On=0;
	Receive_2_On=0;
	SCIB_count=0;
	SCIC_count=0;
	ModbusRxdStates=0;
	for(index_i=0;index_i<N;index_i++)
	{
		UART0_Txbuf[index_i]=0;	
		Modbus_Receive[index_i]=0;
	}
	for(index_i=0;index_i<8;index_i++)
	{		
		Modbus_2_Receive[index_i]=0;
		Modbus_2_ReceiveBuf[index_i]=0;
	}

	/////////////通讯///////////////

	////////////电容/////////////////
	I_Q_WORK=0;
	TSC_count=0;
	loop_run_flag=0;
	TSC_NEED_NUM_OLD=0;
    TSC_count_flag=0;
	TSC_Select.all=0;

	for(index_i=0;index_i<TSC_G_NUM;index_i++)
	{ 
	  A[index_i]=0;
      A[index_i+TSC_G_NUM]=index_i+1;
      B[index_i]=0;
    }
	TSC_ALL_VAL=2* TSC_G_NUM-1;
	////////////电容//////////////////

	//////////故障复位//////////////
   	GpioDataRegs.GPASET.bit.GPIO12=1;
   	for(index_i=0;index_i<100;index_i++)
   	asm("	NOP");
   	GpioDataRegs.GPACLEAR.bit.GPIO12=1; 
  	 //////////故障复位//////////////

   	FPGA_address=(unsigned int*)0x4000;
   	fault_data=*FPGA_address;

	FPGA_address=(unsigned int*)0x4050;
    FPGA_Version=*FPGA_address;
	if((FPGA_Version>10000)||(FPGA_Version<8000))
	{ FPGA_Version=8101;}
    /////////////上电复位一次////////
	delay(100);
	WDR_Flag=flash_sst39_read(SectorNum_RST,0);

	if(WDR_Flag!=0)
	{
		
		flash_sst39_sector_flash_erased(SectorNum_RST);
        delay(100);
		flash_sst39_write(SectorNum_RST,0,0);
		delay(100);
	}
	else
	{
		flash_sst39_sector_flash_erased(SectorNum_RST);
		delay(100);
		flash_sst39_write(SectorNum_RST,0,1);
		delay(100);
	}		
	/////////////上电复位一次////////


	/////////////看门狗设置///////////
	EALLOW;
   	  SysCtrlRegs.SCSR = 0; 
   	EDIS;
   	 
   	ServiceDog();
   	     
   	EALLOW;
   	  //SysCtrlRegs.WDCR = 0x00EF;
   	  SysCtrlRegs.WDCR = 0x002F;      
   	EDIS; 

	/////////////看门狗设置///////////

   	XIntruptRegs.XINT3CR.bit.POLARITY=0;      
   	XIntruptRegs.XINT3CR.bit.ENABLE=1;        
   	XIntruptRegs.XINT4CR.bit.POLARITY=0;      
   	XIntruptRegs.XINT4CR.bit.ENABLE=1;        

    PieCtrlRegs.PIEIER12.bit.INTx1 = 1; 
   	PieCtrlRegs.PIEIER12.bit.INTx2 = 1; 
   	IER |= M_INT12;
   	PieCtrlRegs.PIEIER8.bit.INTx5=1;  
   	IER |= M_INT8;                    
   	PieCtrlRegs.PIEIER9.bit.INTx3=1;  
   	IER |= M_INT9;               

   	EINT;   
   	ERTM;  

   	for(;;)
   	{  
		////////////////并网参数计算//////////////////
		if(Flag_RMS_cal==1)
	 	{
			Us_A_rms=sqrt(Us_A_total* Frequency_inv_N);
    		Us_B_rms=sqrt(Us_B_total* Frequency_inv_N);
    		Us_C_rms=sqrt(Us_C_total* Frequency_inv_N);

		    Ic_A_rms=sqrt(Ic_AA_total* Frequency_inv_N);
			Ic_B_rms=sqrt(Ic_BB_total* Frequency_inv_N);
			Ic_C_rms=sqrt(Ic_CC_total* Frequency_inv_N); 
			Ic_O_rms=sqrt(Ic_OO_total* Frequency_inv_N); 

	      	Is_A_rms=sqrt(Is_AA_total* Frequency_inv_N);
		  	Is_B_rms=sqrt(Is_BB_total* Frequency_inv_N);
		  	Is_C_rms=sqrt(Is_CC_total* Frequency_inv_N);
			Is_rms=(Is_A_rms+Is_B_rms+Is_C_rms)*0.33333;

			Il_A_rms=sqrt(Il_AA_total* Frequency_inv_N);
		  	Il_B_rms=sqrt(Il_BB_total* Frequency_inv_N);
		  	Il_C_rms=sqrt(Il_CC_total* Frequency_inv_N);

			Id_A_rms=sqrt(Id_AA_total* Frequency_inv_N);
		  	Id_B_rms=sqrt(Id_BB_total* Frequency_inv_N);
		  	Id_C_rms=sqrt(Id_CC_total* Frequency_inv_N);

			Us_A_P=Us_A_DS* Frequency_inv_N4;
			Us_A_Q=Us_A_QS* Frequency_inv_N4;
			Us_B_P=Us_B_DS* Frequency_inv_N4;
			Us_B_Q=Us_B_QS* Frequency_inv_N4;
			Us_C_P=Us_C_DS* Frequency_inv_N4;
			Us_C_Q=Us_C_QS* Frequency_inv_N4;

	  		Rms_Usa=Us_A_P* Us_A_P+Us_A_Q* Us_A_Q;			
	  		Rms_Usb=Us_B_P* Us_B_P+Us_B_Q* Us_B_Q;			
	  		Rms_Usc=Us_C_P* Us_C_P+Us_C_Q* Us_C_Q;		
	  		
	  		THD_Us_A=sqrt((Us_A_rms*Us_A_rms*2-Rms_Usa)/Rms_Usa)* 100;
	  		THD_Us_B=sqrt((Us_B_rms*Us_B_rms*2-Rms_Usb)/Rms_Usb)* 100;
	  		THD_Us_C=sqrt((Us_C_rms*Us_C_rms*2-Rms_Usc)/Rms_Usc)* 100;	
	  				
			Is_A_P=Is_A_DS* Frequency_inv_N4;
			Is_A_Q=Is_A_QS* Frequency_inv_N4;
			Is_B_P=Is_B_DS* Frequency_inv_N4;
			Is_B_Q=Is_B_QS* Frequency_inv_N4;
			Is_C_P=Is_C_DS* Frequency_inv_N4;
			Is_C_Q=Is_C_QS* Frequency_inv_N4;

	  		Rms_Isa=Is_A_P* Is_A_P+Is_A_Q* Is_A_Q;			
	  		Rms_Isb=Is_B_P* Is_B_P+Is_B_Q* Is_B_Q;			
	  		Rms_Isc=Is_C_P* Is_C_P+Is_C_Q* Is_C_Q;			

			SA=Us_A_rms*Is_A_rms*0.01;
			SB=Us_B_rms*Is_B_rms*0.01;
			SC=Us_C_rms*Is_C_rms*0.01;
			PA=Us_A_rms*Is_A_P*0.00707106;
			PB=Us_B_rms*Is_B_P*0.00707106;
			PC=Us_C_rms*Is_C_P*0.00707106;
			QA=-Us_A_rms*Is_A_Q*0.00707106;
			QB=-Us_B_rms*Is_B_Q*0.00707106;
			QC=-Us_C_rms*Is_C_Q*0.00707106;

			if(Rms_Isa>=100)
			{
				if(QA>0) PFc_Isa=(PA/SA)* 100;
				else PFc_Isa=-(PA/SA)* 100;			
				THD_Is_A=sqrt((Is_A_rms*Is_A_rms*2-Rms_Isa)/Rms_Isa)* 100;
			}
			else
			{
				PFc_Isa=99;
				THD_Is_A=5;
			}
			if(Rms_Isb>=100)
			{
			    if(QB>0) PFc_Isb=(PB/SB)* 100;
				else PFc_Isb=-(PB/SB)* 100;
				THD_Is_B=sqrt((Is_B_rms*Is_B_rms*2-Rms_Isb)/Rms_Isb)* 100;
			}
			else
			{
				PFc_Isb=99;
				THD_Is_B=5;
			}
			if(Rms_Isc>=100)
			{
			    if(QC>0) PFc_Isc=(PC/SC)* 100;
				else PFc_Isc=-(PC/SC)* 100;
				THD_Is_C=sqrt((Is_C_rms*Is_C_rms*2-Rms_Isc)/Rms_Isc)* 100;
			}
			else
			{
				PFc_Isc=99;
				THD_Is_C=5;
			}
			if(Is_rms>=20)
			{
				Is_U_rms=abs(Is_A_rms-Is_rms)/Is_rms* 100;
				Is_V_rms=abs(Is_B_rms-Is_rms)/Is_rms* 100;
				Is_W_rms=abs(Is_C_rms-Is_rms)/Is_rms* 100;
			}
			else
			{
				Is_U_rms=0;
				Is_V_rms=0;
				Is_W_rms=0;
			}

			/////////////温度采样计算///////////////////
			TEM_MODE=(6.1225*TEM_U*TEM_U+1.1227*TEM_U-14.9687);
            //TEM_IGBT=(-122.7317*IGBT_U*IGBT_U+726.2372*IGBT_U-843.484)/(IGBT_U*IGBT_U-11.6864*IGBT_U+31.8536);
			TEM_IGBT=(20.32*IGBT_U*IGBT_U+9.348*IGBT_U+5.228);			
			/////////////温度�样计算///////////////////

			if(PDP_response_Flag==0)
		 	{ Abnormal_VI();}

			Harmonics_detection();

			Flag_RMS_cal=0;

	 	}
		////////////////并网参数计算//////////////////
        Txd_Dwin();
		/////////////////////MODBUS_RTU///////////////////

		if((Rx485_LEN>6)&&(SCIB_count>=64))
	    {		  
		   Modbus_Rxd();
		   Rx485_LEN=0;
		   SCIB_count=0;
	    }
	    else if(SCIB_count>=30000)
	    {
		   scib_fifo_init();
		   SCIB_count=0;
	    }
	
		if(Modbus_TxdR_Enable==1)
		{ 
		  Modbus_TxdR();
		  Modbus_TxdR_Enable=0;
		}
		if(Modbus_TxdW_Enable==1)
		{ 
		  Modbus_TxdW();
		  Modbus_TxdW_Enable=0;
		}	       	  
	    /////////////////////MODBUS_RTU///////////////////
		/////////////////////MODBUS_2_RTU///////////////////
		if((Receive_2_On==1)&&(Modbus_2_TxdW_Enable==0))
	    {
  		   Modbus_2_Rxd();	
		   Receive_2_On=0;
		}
		if(Modbus_2_TxdR_Enable==1)
		{ 
		  Modbus_2_TxdR();
		  Modbus_2_TxdR_Enable=0;
		}
		if(Modbus_2_TxdW_Enable==1)
		{ 
		  Modbus_2_TxdW();
		  Modbus_2_TxdR2();
		  Modbus_2_TxdW_Enable=0;
		}
		if(SCIC_count>2000)
		{
		   scic_fifo_init();
		   SCIC_count=0;			
		}     	  
	    /////////////////////MODBUS_2_RTU///////////////////

		Command_deal();
		case_deal();

	    if(TSC_G_NUM>0)
	    {  TSC_deal();}
		else
		{
           GpioDataRegs.GPACLEAR.bit.GPIO15=1;
           FPGA_Address=(unsigned int*)0x4002;
           *FPGA_Address=0; 
		   TSC_NEED_NUM=0;
           I_Q_WORK=0;
           TSC_WORK_Q=0;
           TSC_LED=0;
		}

		FPGA_address=(unsigned int*)0x4063;
        ADDRES_S=*FPGA_address;

		switch(ADDRES_S)
		{
		  case 0x2F://2f
		            System_Address=1;
				    break;
		  case 0x1F://1f
		            System_Address=2;
				    break;
		  case 0x3B://3b
		            System_Address=3;
				    break;
		  case 0x37://37
		            System_Address=4;
				    break;
		  case 0x3E://3e
		            System_Address=5;
				    break;
		  case 0x3D://3d
		            System_Address=6;
				    break;
		    default:System_Address=1;
				    break;
		}
	}
}

#if RUN_PULSE_GPIO18_19
/*---------------------------------------------------------------------------
 * GPIO18 / GPIO19 配置为普通推挽输出，用于 400 ms 周期方波
 * 时序由 xint_isr（15 kHz）计数产生，见主中断内 RUN_PULSE_HALF_TICKS 段
 *---------------------------------------------------------------------------*/
void Init_RunPulse_Gpio18_19(void)
{
    EALLOW;
    GpioCtrlRegs.GPAMUX2.bit.GPIO18 = 0;      /* 取消 SCITXDB 复用，改为普通 GPIO */
    GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 0;      /* 取消 SCIRXDB 复用 */
    GpioCtrlRegs.GPADIR.bit.GPIO18  = 1;      /* 方向：输出 */
    GpioCtrlRegs.GPADIR.bit.GPIO19  = 1;
    GpioCtrlRegs.GPAPUD.bit.GPIO18  = 0;      /* 使能内部上拉，避免悬空 */
    GpioCtrlRegs.GPAPUD.bit.GPIO19  = 0;
    EDIS;

    GpioDataRegs.GPACLEAR.bit.GPIO18 = 1;     /* 上电先输出低电平，第一个下降沿在 200 ms 后 */
    GpioDataRegs.GPACLEAR.bit.GPIO19 = 1;
}
#endif

////////////////////主外部中断，15K////////////////////
interrupt void xint_isr(void)
{	
	unsigned int count;
	float temp;

	GpioDataRegs.GPBSET.bit.GPIO53=1;
		
    EPwm1Regs.TBCTR=0x0000;                      
    EPwm2Regs.TBCTR=0x0000;
    EPwm3Regs.TBCTR=0x0000;
    EPwm4Regs.TBCTR=0x0000;
    EPwm5Regs.TBCTR=0x0000;
    EPwm6Regs.TBCTR=0x0000;
        
    XIntCount++;

#if RUN_PULSE_GPIO18_19
    /* GPIO18/GPIO19：400 ms 周期方波（200 ms 高 + 200 ms 低） */
    RunPulse_Cnt++;
    if(RunPulse_Cnt >= RUN_PULSE_HALF_TICKS)
    {
        RunPulse_Cnt = 0;
        GpioDataRegs.GPATOGGLE.all = 0x000C0000;   /* 一次写翻转 bit18(GPIO18) 与 bit19(GPIO19) */
    }
#endif

    EPwm1Regs.TBCTR=0x0000;                      
    EPwm2Regs.TBCTR=0x0000;
    EPwm3Regs.TBCTR=0x0000;
    EPwm4Regs.TBCTR=0x0000;
    EPwm5Regs.TBCTR=0x0000;
    EPwm6Regs.TBCTR=0x0000;

	if(fault_flag==1)
    {GpioDataRegs.GPASET.bit.GPIO12=1;}   
        
	GpioDataRegs.GPASET.bit.GPIO13=1;        	

    //////////采样/////////////////////
	FPGA_Address=(unsigned int *)0x4001;
    ADC_test[0]=*FPGA_Address;
	ADC_test[1]=*(FPGA_Address+1);
	ADC_test[2]=*(FPGA_Address+2);
	ADC_test[3]=*(FPGA_Address+3);
    ADC_test[4]=*(FPGA_Address+4);
	ADC_test[5]=*(FPGA_Address+5);
	ADC_test[6]=*(FPGA_Address+6);
    ADC_test[7]=*(FPGA_Address+7);
	ADC_test[8]=*(FPGA_Address+8);
	ADC_test[9]=*(FPGA_Address+9);
	ADC_test[10]=*(FPGA_Address+10);
    ADC_test[11]=*(FPGA_Address+11);
	ADC_test[12]=*(FPGA_Address+12);
	ADC_test[13]=*(FPGA_Address+13);
    ADC_test[14]=*(FPGA_Address+14);
	ADC_test[15]=*(FPGA_Address+15);
   
    I_t_C=-(int)( ADC_test[0]-AD_offset[0])* Gain_AD[0]* CT_C;//0.07800633;//45950
	I_t_A=-(int)( ADC_test[1]-AD_offset[1])* Gain_AD[1]* CT_A;//0.07800633;//45950
	I_t_B=-(int)( ADC_test[2]-AD_offset[2])* Gain_AD[2]* CT_B;//0.07800633;//45950
    I_d_A= (int)( ADC_test[3]-AD_offset[3])* Gain_AD[3]* DEVICE_CT;//0.07800633;//45950//装置电流A
	I_d_B= (int)( ADC_test[4]-AD_offset[4])* Gain_AD[4]* DEVICE_CT;//49096;0.1079273//装置电流B
    I_d_C= (int)( ADC_test[5]-AD_offset[5])* Gain_AD[5]* DEVICE_CT;//49112;0.02455313//装置电流C
    V_0n=  (int)( ADC_test[7]-AD_offset[7])* Gain_AD[7];//49119;0.1057751
    U_s_A=-(int)( ADC_test[9]-AD_offset[9])* Gain_AD[9];//45951;0.0002608551
    U_s_C=-(int)( ADC_test[10]-AD_offset[10])* Gain_AD[10];//45786;0.0002701468
    U_s_B=-(int)( ADC_test[11]-AD_offset[11])* Gain_AD[11];//45953;0.0002652478
    V_p0= -(int)( ADC_test[12]-AD_offset[12])* Gain_AD[12];//49097;0.02455313;
    TEM_U= (int)( ADC_test[14]-31111)* 0.0001404;//31111)* 0.0001404;
    IGBT_U=(int)( ADC_test[15]-32417)* 0.0001502214;//0.0003075;// 32417)* 0.0001502214;   

	if(RMS_limit1>=100)
	{
	  I_c_A=-(int)( ADC_test[6]-AD_offset[6])* Gain_AD[6];//49119;0.1057751
	  I_c_B=-(int)( ADC_test[8]-AD_offset[8])* Gain_AD[8];//32768;0.0001524103
	  I_c_C= (int)( ADC_test[13]-AD_offset[13])* Gain_AD[13];//49119;0.1057751
	}
	else
    {
	  I_c_A= (int)( ADC_test[6]-AD_offset[6])* Gain_AD[6];//49119;0.1057751
	  I_c_B= (int)( ADC_test[8]-AD_offset[8])* Gain_AD[8];//32768;0.0001524103
	  I_c_C=-(int)( ADC_test[13]-AD_offset[13])* Gain_AD[13];//49119;0.1057751
	}   

    //////////采样/////////////////////
	V_dc=V_p0+V_0n;
	I_c_O=-I_c_A-I_c_B-I_c_C;             	

	//////////锁相环//////////////
	spll_str_s.xa=U_s_A;
	spll_str_s.xb=U_s_B;    
	spll_str_s.xc=U_s_C; 
	spll_str_s.calc(&spll_str_s);

	length_A=(unsigned int)(spll_str_s.ThetaA* 190.9859);
	length_B=(unsigned int)(spll_str_s.ThetaB* 190.9859);
	length_C=(unsigned int)(spll_str_s.ThetaC* 190.9859);

//	length_A+=4;
//	length_B+=4;
//	length_C+=4;
//	if(length_A>=1200) length_A-=1200;
//	if(length_B>=1200) length_B-=1200;
//	if(length_C>=1200) length_C-=1200; 

	SinA=Sin[length_A];
	SinB=Sin[length_B];
	SinC=Sin[length_C];

	CosA=Cos[length_A];
	CosB=Cos[length_B];
	CosC=Cos[length_C];
	//////////锁相环//////////////

	/////////TSC电流//////////////////
	I_TSC_A=I_d_A-I_c_A;
	I_TSC_B=I_d_B-I_c_B;
	I_TSC_C=I_d_C-I_c_C;
	/////////TSC电流///////////////////

	/////////系统&负载电流///////////////////
	if(CT_mode==1)
	{
	   I_s_A=I_t_A;
	   I_s_B=I_t_B;
	   I_s_C=I_t_C;
	   if(TSC_G_NUM>0)
	   {  
	     I_LL_A=I_d_A+I_t_A;
	     I_LL_B=I_d_B+I_t_B;
	     I_LL_C=I_d_C+I_t_C;
	   }
	   else
	   {
	     I_LL_A=I_c_A+I_t_A;
	     I_LL_B=I_c_B+I_t_B;
	     I_LL_C=I_c_C+I_t_C;
	   }	
	}
	else
	{
	   I_LL_A=I_t_A;
	   I_LL_B=I_t_B;
	   I_LL_C=I_t_C;

	   if(TSC_G_NUM>0)
	   {  
	     I_s_A=I_LL_A-I_d_A;
		 I_s_B=I_LL_B-I_d_B;
		 I_s_C=I_LL_C-I_d_C;
	   }
	   else
	   {
	     I_s_A=I_LL_A-I_c_A* module_Gain;
		 I_s_B=I_LL_B-I_c_B* module_Gain;
		 I_s_C=I_LL_C-I_c_C* module_Gain;
	   }
	}
	/////////系统&负载电流///////////////////

	I_L_A=I_LL_A* inv_module;
	I_L_B=I_LL_B* inv_module;
	I_L_C=I_LL_C* inv_module;

	if(fault_flag==1)
    {
    	GpioDataRegs.GPACLEAR.bit.GPIO12=1;       
        fault_flag=0;
    }

    GpioDataRegs.GPACLEAR.bit.GPIO13=1; 

	if(Flag_RMS_cal==0)
	{Flag_RMS_cal=1;}

	////////////电网电压有效值计算////////
    //Us_A_total=Us_A_total+U_s_A* U_s_A;
	//Us_B_total=Us_B_total+U_s_B* U_s_B;
	//Us_C_total=Us_C_total+U_s_C* U_s_C;
	Us_A_total=Us_A_total+U_s_A* U_s_A-Us_A_ram[index_k]* Us_A_ram[index_k];
	Us_B_total=Us_B_total+U_s_B* U_s_B-Us_B_ram[index_k]* Us_B_ram[index_k];
	Us_C_total=Us_C_total+U_s_C* U_s_C-Us_C_ram[index_k]* Us_C_ram[index_k];

	Us_A_ram[index_k]=U_s_A; 
	Us_B_ram[index_k]=U_s_B;
	Us_C_ram[index_k]=U_s_C;

	////////////电网电流有效值计算////////
	Is_A_total=Is_A_total+I_s_A* I_s_A;
	Is_B_total=Is_B_total+I_s_B* I_s_B;
	Is_C_total=Is_C_total+I_s_C* I_s_C; 

	////////////负载电流有效值计算////////
	Il_A_total=Il_A_total+I_LL_A* I_LL_A;
	Il_B_total=Il_B_total+I_LL_B* I_LL_B;
	Il_C_total=Il_C_total+I_LL_C* I_LL_C;

	////////////装置电流有效值计算////////
	Id_A_total=Id_A_total+I_d_A* I_d_A;
	Id_B_total=Id_B_total+I_d_B* I_d_B;
	Id_C_total=Id_C_total+I_d_C* I_d_C; 

	////////////补偿电流有�值计算////////
	Ic_A_total=Ic_A_total+I_c_A* I_c_A;
	Ic_B_total=Ic_B_total+I_c_B* I_c_B;
	Ic_C_total=Ic_C_total+I_c_C* I_c_C;
	Ic_O_total=Ic_O_total+I_c_O* I_c_O;

	/////////////电流检测/////////////////

	if(FFT_flag==0)
	{
		Harmonics_detection_Low();
		FFT_flag=1;
	}
	else
	{
		Harmonics_detection_High();
		FFT_flag=0;
	}
	/////////////电流检测16us(3th-19th)////////////////

	/////////////无功检测/////////////////
	temp=I_L_A* CosA;
	IlA_1th_QS=IlA_1th_QS+temp-IlA_1th_Qs[index_k];
	IlA_1th_Qs[index_k]=temp;

	temp=I_L_B* CosB;
	IlB_1th_QS=IlB_1th_QS+temp-IlB_1th_Qs[index_k];
	IlB_1th_Qs[index_k]=temp;

	temp=I_L_C* CosC;
	IlC_1th_QS=IlC_1th_QS+temp-IlC_1th_Qs[index_k];
	IlC_1th_Qs[index_k]=temp;
    /////////////无功检测/////////////////

	////////负序、零序有功电流计算/////////
	if(Harmonic_flag!=2)
	{
		abctodq0_IL.As=I_L_A;
		abctodq0_IL.Bs=I_L_B;
		abctodq0_IL.Cs=I_L_C;
		abctodq0_IL.SinA=SinA;
		abctodq0_IL.CosA=CosA;
		abctodq0_IL.SinB=SinC;
		abctodq0_IL.CosB=CosC;
		abctodq0_IL.SinC=SinB;
		abctodq0_IL.CosC=CosB;
		abctodq0_IL.calc(&abctodq0_IL);//负序坐标�换

		IL_1th_DS=IL_1th_DS+abctodq0_IL.Ds-IL_1th_Ds[index_k];
		IL_1th_Ds[index_k]=abctodq0_IL.Ds;
		IL_1th_QS=IL_1th_QS+abctodq0_IL.Qs-IL_1th_Qs[index_k];
		IL_1th_Qs[index_k]=abctodq0_IL.Qs;//平均值滤波器处理


		//szy
		dq0toabc_IL.Ds = IL_1th_DS * Frequency_inv_N;
		dq0toabc_IL.Qs = IL_1th_QS * Frequency_inv_N;
		dq0toabc_IL.Os = abctodq0_IL.Os;
		dq0toabc_IL.SinA = abctodq0_IL.SinA;
		dq0toabc_IL.CosA = abctodq0_IL.CosA;
		dq0toabc_IL.SinB = abctodq0_IL.SinB;
		dq0toabc_IL.CosB = abctodq0_IL.CosB;
		dq0toabc_IL.SinC = abctodq0_IL.SinC;
		dq0toabc_IL.CosC = abctodq0_IL.CosC;
		dq0toabc_IL.calc(&dq0toabc_IL);// 负序坐标反变换
		//szyend

/*		dq0toabc_IL.Ds=IL_1th_DS* Frequency_inv_N;
		dq0toabc_IL.Qs=IL_1th_QS* Frequency_inv_N;
		dq0toabc_IL.Os=abctodq0_IL.Os;
		dq0toabc_IL.SinA=abctodq0_IL.SinA;
		dq0toabc_IL.CosA=abctodq0_IL.CosA;
		dq0toabc_IL.SinB=abctodq0_IL.SinB;
		dq0toabc_IL.CosB=abctodq0_IL.CosB;
		dq0toabc_IL.SinC=abctodq0_IL.SinC;
		dq0toabc_IL.CosC=abctodq0_IL.CosC;
		dq0toabc_IL.calc(&dq0toabc_IL);

		temp=dq0toabc_IL.As* abctodq0_IL.SinA;
		IlA_1th_DS=IlA_1th_DS+temp-IlA_1th_Ds[index_k];
		IlA_1th_Ds[index_k]=temp;
		temp=dq0toabc_IL.Bs* abctodq0_IL.SinC;
		IlB_1th_DS=IlB_1th_DS+temp-IlB_1th_Ds[index_k];
		IlB_1th_Ds[index_k]=temp;
		temp=dq0toabc_IL.Cs* abctodq0_IL.SinB;
		IlC_1th_DS=IlC_1th_DS+temp-IlC_1th_Ds[index_k];
		IlC_1th_Ds[index_k]=temp;*/
	}
	/////////////负序、零序有功电流检测3us/////////////////
 
    if(IlA_mag_1th_p>=peak_limit_1th_p_Ratio)     {IlA_mag_1th_p=peak_limit_1th_p_Ratio;}
    if(IlA_mag_1th_p<=-peak_limit_1th_p_Ratio)    {IlA_mag_1th_p=-peak_limit_1th_p_Ratio;}
    //if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
    //if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
    if(IlA_mag_3th>=peak_limit_3th_Ratio)         {IlA_mag_3th=peak_limit_3th_Ratio;}
    if(IlA_mag_5th>=peak_limit_5th_Ratio)         {IlA_mag_5th=peak_limit_5th_Ratio;}
    if(IlA_mag_7th>=peak_limit_7th_Ratio)         {IlA_mag_7th=peak_limit_7th_Ratio;}
	if(IlA_mag_9th>=peak_limit_9th_Ratio)         {IlA_mag_9th=peak_limit_9th_Ratio;}
    if(IlA_mag_11th>=peak_limit_11th_Ratio)       {IlA_mag_11th=peak_limit_11th_Ratio;} 
	if(IlA_mag_13th>=peak_limit_13th_Ratio)    	  {IlA_mag_13th=peak_limit_13th_Ratio;} 
//	if(IlA_mag_17th>=peak_limit_17th_Ratio)       {IlA_mag_17th=peak_limit_17th_Ratio;}
//	if(IlA_mag_19th>=peak_limit_19th_Ratio)       {IlA_mag_19th=peak_limit_19th_Ratio;}

    if(IlB_mag_1th_p>=peak_limit_1th_p_Ratio)     {IlB_mag_1th_p=peak_limit_1th_p_Ratio;}
    if(IlB_mag_1th_p<=-peak_limit_1th_p_Ratio)    {IlB_mag_1th_p=-peak_limit_1th_p_Ratio;}
	//if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
    //if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
    if(IlB_mag_3th>=peak_limit_3th_Ratio)      	  {IlB_mag_3th=peak_limit_3th_Ratio;}
    if(IlB_mag_5th>=peak_limit_5th_Ratio)         {IlB_mag_5th=peak_limit_5th_Ratio;}
    if(IlB_mag_7th>=peak_limit_7th_Ratio)         {IlB_mag_7th=peak_limit_7th_Ratio;}
    if(IlB_mag_9th>=peak_limit_9th_Ratio)         {IlB_mag_9th=peak_limit_9th_Ratio;}
    if(IlB_mag_11th>=peak_limit_11th_Ratio)       {IlB_mag_11th=peak_limit_11th_Ratio;} 
	if(IlB_mag_13th>=peak_limit_13th_Ratio)    	  {IlB_mag_13th=peak_limit_13th_Ratio;} 
//    if(IlB_mag_17th>=peak_limit_17th_Ratio)       {IlB_mag_17th=peak_limit_17th_Ratio;}
//    if(IlB_mag_19th>=peak_limit_19th_Ratio)       {IlB_mag_19th=peak_limit_19th_Ratio;}

    if(IlC_mag_1th_p>=peak_limit_1th_p_Ratio)     {IlC_mag_1th_p=peak_limit_1th_p_Ratio;}
    if(IlC_mag_1th_p<=-peak_limit_1th_p_Ratio)    {IlC_mag_1th_p=-peak_limit_1th_p_Ratio;}
	//if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
    //if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}
    if(IlC_mag_3th>=peak_limit_3th_Ratio)         {IlC_mag_3th=peak_limit_3th_Ratio;}
    if(IlC_mag_5th>=peak_limit_5th_Ratio)         {IlC_mag_5th=peak_limit_5th_Ratio;}
    if(IlC_mag_7th>=peak_limit_7th_Ratio)         {IlC_mag_7th=peak_limit_7th_Ratio;}
    if(IlC_mag_9th>=peak_limit_9th_Ratio)         {IlC_mag_9th=peak_limit_9th_Ratio;}
    if(IlC_mag_11th>=peak_limit_11th_Ratio)       {IlC_mag_11th=peak_limit_11th_Ratio;} 
	if(IlC_mag_13th>=peak_limit_13th_Ratio)    	  {IlC_mag_13th=peak_limit_13th_Ratio;}
//	if(IlC_mag_17th>=peak_limit_17th_Ratio)       {IlC_mag_17th=peak_limit_17th_Ratio;}
//    if(IlC_mag_19th>=peak_limit_19th_Ratio)       {IlC_mag_19th=peak_limit_19th_Ratio;}

	////////////////////////补偿模式选择/////////////////////////////////////////////
    switch(Harmonic_flag)
	{
		case 1:		//固定无功模式
		{
            IQ_manual=_IQtoF(_IQdiv(React_ref,Us_A_rms+Us_B_rms+Us_C_rms))*1414.2135*inv_module;

			if(IQ_manual>peak_limit_1th_q_Ratio)		{IQ_manual=peak_limit_1th_q_Ratio;}
			if(IQ_manual<-peak_limit_1th_q_Ratio) 	    {IQ_manual=-peak_limit_1th_q_Ratio;}

			IlA_peak_1th_q=IQ_manual;
			IlB_peak_1th_q=IQ_manual;
			IlC_peak_1th_q=IQ_manual;

			IlA_peak_1th_p=0;
			IlA_peak_3th=0;
			IlA_peak_5th=0;
			IlA_peak_7th=0;
			IlA_peak_9th=0;
			IlA_peak_11th=0;
			IlA_peak_13th=0;
			IlA_peak_17th=0;
			IlA_peak_19th=0;

			IlB_peak_1th_p=0;
			IlB_peak_3th=0;
			IlB_peak_5th=0;
			IlB_peak_7th=0;
			IlB_peak_9th=0;
			IlB_peak_11th=0;
			IlB_peak_13th=0;
			IlB_peak_17th=0;
			IlB_peak_19th=0;

			IlC_peak_1th_p=0;
			IlC_peak_3th=0;
			IlC_peak_5th=0;
			IlC_peak_7th=0;
			IlC_peak_9th=0;
			IlC_peak_11th=0;
			IlC_peak_13th=0;
			IlC_peak_17th=0;
			IlC_peak_19th=0;
		    break;
		}
		case 2:  //补偿谐波模式
		{	
		    if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

		    Harm_limit_A();
		    Harm_limit_B();
		    Harm_limit_C();					    	
		    break;
		} 
	    case 3:	//补偿无功模式
		{
			if(IlA_mag_1th_q<0)
			{  IQ_auto_A=IlA_mag_1th_q-IQ_PFC*Is_A_P;}//�����޹�����
			else
			{  IQ_auto_A=IlA_mag_1th_q;} //�����޹�����

			if(IlB_mag_1th_q<0)
			{  IQ_auto_B=IlB_mag_1th_q-IQ_PFC*Is_B_P;}//�����޹�����
			else
			{  IQ_auto_B=IlB_mag_1th_q;} //�����޹�����

			if(IlC_mag_1th_q<0)
			{  IQ_auto_C=IlC_mag_1th_q-IQ_PFC*Is_C_P;}//�����޹�����
			else
			{  IQ_auto_C=IlC_mag_1th_q;} //�����޹�����

			if(IQ_auto_A>peak_limit_1th_q_Ratio)	{IQ_auto_A=peak_limit_1th_q_Ratio;}
			if(IQ_auto_A<-peak_limit_1th_q_Ratio) 	{IQ_auto_A=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_B>peak_limit_1th_q_Ratio)	{IQ_auto_B=peak_limit_1th_q_Ratio;}
			if(IQ_auto_B<-peak_limit_1th_q_Ratio) 	{IQ_auto_B=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_C>peak_limit_1th_q_Ratio)	{IQ_auto_C=peak_limit_1th_q_Ratio;}
			if(IQ_auto_C<-peak_limit_1th_q_Ratio) 	{IQ_auto_C=-peak_limit_1th_q_Ratio;}

			Var_limit_A();
			Var_limit_B();
			Var_limit_C();
		    break;
		}
		case 4: //补偿不平衡模式
		{			
			if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

			PS_limit_A();
			PS_limit_B();
			PS_limit_C(); 
			break;
		}
		case 5:  //补偿谐波+无功模式
		{	
		    if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

		    Harm_limit_A();
		    Harm_limit_B();
		    Harm_limit_C();					    	
		    break;
		}
		case 6:  //补偿谐波+不平衡模式
		{	
		    if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

		    Harm_limit_A();
		    Harm_limit_B();
		    Harm_limit_C();					    	
		    break;
		}
		case 7:	//补偿无功+谐波模式
		{
			IQ_auto_A=IlA_mag_1th_q-IQ_PFC*Is_A_P;
			IQ_auto_B=IlB_mag_1th_q-IQ_PFC*Is_B_P;
			IQ_auto_C=IlC_mag_1th_q-IQ_PFC*Is_C_P;

			if(IQ_auto_A>peak_limit_1th_q_Ratio)	{IQ_auto_A=peak_limit_1th_q_Ratio;}
			if(IQ_auto_A<-peak_limit_1th_q_Ratio) 	{IQ_auto_A=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_B>peak_limit_1th_q_Ratio)	{IQ_auto_B=peak_limit_1th_q_Ratio;}
			if(IQ_auto_B<-peak_limit_1th_q_Ratio) 	{IQ_auto_B=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_C>peak_limit_1th_q_Ratio)	{IQ_auto_C=peak_limit_1th_q_Ratio;}
			if(IQ_auto_C<-peak_limit_1th_q_Ratio) 	{IQ_auto_C=-peak_limit_1th_q_Ratio;}

			Var_limit_A();
			Var_limit_B();
			Var_limit_C();
		    break;
		}
		case 8:	//补偿无功+不平衡模式
		{
			IQ_auto_A=IlA_mag_1th_q-IQ_PFC*Is_A_P;
			IQ_auto_B=IlB_mag_1th_q-IQ_PFC*Is_B_P;
			IQ_auto_C=IlC_mag_1th_q-IQ_PFC*Is_C_P;

			if(IQ_auto_A>peak_limit_1th_q_Ratio)	{IQ_auto_A=peak_limit_1th_q_Ratio;}
			if(IQ_auto_A<-peak_limit_1th_q_Ratio) 	{IQ_auto_A=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_B>peak_limit_1th_q_Ratio)	{IQ_auto_B=peak_limit_1th_q_Ratio;}
			if(IQ_auto_B<-peak_limit_1th_q_Ratio) 	{IQ_auto_B=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_C>peak_limit_1th_q_Ratio)	{IQ_auto_C=peak_limit_1th_q_Ratio;}
			if(IQ_auto_C<-peak_limit_1th_q_Ratio) 	{IQ_auto_C=-peak_limit_1th_q_Ratio;}

			Var_limit_A();
			Var_limit_B();
			Var_limit_C();
		    break;
		}
		case 9: //补偿不平衡+谐波模式
		{			
			if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

			PS_limit_A();
			PS_limit_B();
			PS_limit_C(); 
			break;
		}
		case 10: //补偿不平衡+无功模式
		{			
			if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

			PS_limit_A();
			PS_limit_B();
			PS_limit_C(); 
			break;
		}
		case 11:  //补偿谐波+无功+不平衡模式
		{	
		    if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

		    Harm_limit_A();
		    Harm_limit_B();
		    Harm_limit_C();					    	
		    break;
		}
		case 12:  //补偿无功+谐波+不平衡模式
		{
			IQ_auto_A=IlA_mag_1th_q-IQ_PFC*Is_A_P;
			IQ_auto_B=IlB_mag_1th_q-IQ_PFC*Is_B_P;
			IQ_auto_C=IlC_mag_1th_q-IQ_PFC*Is_C_P;

			if(IQ_auto_A>peak_limit_1th_q_Ratio)	{IQ_auto_A=peak_limit_1th_q_Ratio;}
			if(IQ_auto_A<-peak_limit_1th_q_Ratio) 	{IQ_auto_A=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_B>peak_limit_1th_q_Ratio)	{IQ_auto_B=peak_limit_1th_q_Ratio;}
			if(IQ_auto_B<-peak_limit_1th_q_Ratio) 	{IQ_auto_B=-peak_limit_1th_q_Ratio;}
			if(IQ_auto_C>peak_limit_1th_q_Ratio)	{IQ_auto_C=peak_limit_1th_q_Ratio;}
			if(IQ_auto_C<-peak_limit_1th_q_Ratio) 	{IQ_auto_C=-peak_limit_1th_q_Ratio;}

			Var_limit_A();
			Var_limit_B();
			Var_limit_C();
		    break;
		}
		case 13: //补偿不平衡+谐波+无功模式
		{			
			if(IlA_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlA_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlA_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlA_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlB_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlB_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlB_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlB_mag_1th_q=-peak_limit_1th_q_Ratio;}
			if(IlC_mag_1th_q>=peak_limit_1th_q_Ratio)     {IlC_mag_1th_q=peak_limit_1th_q_Ratio;}
            if(IlC_mag_1th_q<=-peak_limit_1th_q_Ratio)    {IlC_mag_1th_q=-peak_limit_1th_q_Ratio;}

			PS_limit_A();
			PS_limit_B();
			PS_limit_C(); 
			break;
		}
		default:
		{
	    	IlA_peak_1th_p=0;
			IlA_peak_1th_q=0;
			IlA_peak_3th=0;
			IlA_peak_5th=0;
			IlA_peak_7th=0;
			IlA_peak_9th=0;
			IlA_peak_11th=0;
			IlA_peak_13th=0;
			IlA_peak_17th=0;
			IlA_peak_19th=0;

			IlB_peak_1th_p=0;
			IlB_peak_1th_q=0;
			IlB_peak_3th=0;
			IlB_peak_5th=0;
			IlB_peak_7th=0;
			IlB_peak_9th=0;
			IlB_peak_11th=0;
			IlB_peak_13th=0;
			IlB_peak_17th=0;
			IlB_peak_19th=0;

			IlC_peak_1th_p=0;
			IlC_peak_1th_q=0;
			IlC_peak_3th=0;
			IlC_peak_5th=0;
			IlC_peak_7th=0;
			IlC_peak_9th=0;
			IlC_peak_11th=0;
			IlC_peak_13th=0;
			IlC_peak_17th=0;
			IlC_peak_19th=0;
			break;
		}
	}
	////////////////////////补偿模�选择/////////////////////////////////////////////

    //IlA_1th=IlA_peak_1th_p* SinA+IlA_peak_1th_q* CosA;
	IlA_1th=IlA_peak_1th_q* CosA+dq0toabc_IL.As*SEL_P;
	IlA_3th=IlA_peak_3th* Sin[length_A*3+IlA_phase_3th+theta_correction_3th];
	IlA_5th=IlA_peak_5th* Sin[length_A*5+IlA_phase_5th+theta_correction_5th];
	IlA_7th=IlA_peak_7th* Sin[length_A*7+IlA_phase_7th+theta_correction_7th];
	IlA_9th=IlA_peak_9th* Sin[length_A*9+IlA_phase_9th+theta_correction_9th];
    IlA_11th=IlA_peak_11th* Sin[length_A*11+IlA_phase_11th+theta_correction_11th];
	IlA_13th=IlA_peak_13th* Sin[length_A*13+IlA_phase_13th+theta_correction_13th];
//	IlA_17th=IlA_peak_17th* Sin[length_A*17+IlA_phase_17th+theta_correction_17th];
//	IlA_19th=IlA_peak_19th* Sin[length_A*19+IlA_phase_19th+theta_correction_19th];

	//IlB_1th=IlB_peak_1th_p* SinB+IlB_peak_1th_q* CosB;
	IlB_1th=IlA_peak_1th_q* CosB+dq0toabc_IL.Bs*SEL_P;
	IlB_3th=IlB_peak_3th* Sin[length_B*3+IlB_phase_3th+theta_correction_3th];
	IlB_5th=IlB_peak_5th* Sin[length_B*5+IlB_phase_5th+theta_correction_5th];
	IlB_7th=IlB_peak_7th* Sin[length_B*7+IlB_phase_7th+theta_correction_7th];
	IlB_9th=IlB_peak_9th* Sin[length_B*9+IlB_phase_9th+theta_correction_9th];
    IlB_11th=IlB_peak_11th* Sin[length_B*11+IlB_phase_11th+theta_correction_11th];
	IlB_13th=IlB_peak_13th* Sin[length_B*13+IlB_phase_13th+theta_correction_13th];
//	IlB_17th=IlB_peak_17th* Sin[length_B*17+IlB_phase_17th+theta_correction_17th];
//	IlB_19th=IlB_peak_19th* Sin[length_B*19+IlB_phase_19th+theta_correction_19th];

	//IlC_1th=IlC_peak_1th_p* SinC+IlC_peak_1th_q* CosC;
	IlC_1th=IlA_peak_1th_q* CosC+dq0toabc_IL.Cs*SEL_P;
	IlC_3th=IlC_peak_3th* Sin[length_C*3+IlC_phase_3th+theta_correction_3th];
	IlC_5th=IlC_peak_5th* Sin[length_C*5+IlC_phase_5th+theta_correction_5th];
	IlC_7th=IlC_peak_7th* Sin[length_C*7+IlC_phase_7th+theta_correction_7th];
	IlC_9th=IlC_peak_9th* Sin[length_C*9+IlC_phase_9th+theta_correction_9th];
    IlC_11th=IlC_peak_11th* Sin[length_C*11+IlC_phase_11th+theta_correction_11th];
	IlC_13th=IlC_peak_13th* Sin[length_C*13+IlC_phase_13th+theta_correction_13th];
//	IlC_17th=IlC_peak_17th* Sin[length_C*17+IlC_phase_17th+theta_correction_17th];
//	IlC_19th=IlC_peak_19th* Sin[length_C*19+IlC_phase_19th+theta_correction_19th];
			
	I_ref_A=IlA_1th+IlA_3th+IlA_5th+IlA_7th+IlA_9th+IlA_11th+IlA_13th;//+IlA_17th+IlA_19th;
	I_ref_B=IlB_1th+IlB_3th+IlB_5th+IlB_7th+IlB_9th+IlB_11th+IlB_13th;//+IlB_17th+IlB_19th;
	I_ref_C=IlC_1th+IlC_3th+IlC_5th+IlC_7th+IlC_9th+IlC_11th+IlC_13th;//+IlC_17th+IlC_19th;
	////////////参考电流计算///////////////////////
	////////////////////////补偿模式选择/////////////////////////////////////////////
   	////////////系统僮髁鞒�////////////////////

   	switch (CNT_Flag)
   	{
		case 0:		//启动条件判断
		{
		    if(Module_set_finish==1)
			{
		    	if((Voltage_normal==7)&&(TEM_IGBT<70))
				{  CNT_Flag=1;}
			}
			else
			{
			    if(Auto_Start==1)
			    {
				  Module_set_count++;
				  if(Module_set_count==9000000)
				  {
					Command_key=2;
					Module_set_finish=1;
					Module_set_count=0;				
				  }
			    }
			}
			break;
		}
	    case 1:		//等待启动命令
		{
			if(Start_sys==1)
			{
				FPGA_Address=(unsigned int *)0x4000;
				*FPGA_Address=0x1F1F;
				CNT_Flag=2;
				offset_count=0;
			}
		    break;
		}
		case 2:		//启动故障判断
		{
      		offset_count++;
      		      		
      		if(offset_count==45000)
			{
				////继电器合闸故障//////////
			  	if((V_p0<1.4*Uin_MIN)|(V_0n<1.4*Uin_MIN))     
			  	{
				  	Status_Flag=11;   
					Status_value=V_dc;
					Command_allowed=0;
					CNT_Flag=20;				
			  	}
			  	////继电器合闸故障//////////
			}

      		if(offset_count==75000)
   	  		{
		         ////////故障复位///////////
		        GpioDataRegs.GPASET.bit.GPIO12=1;
			    for(count=0;count<50;count++)
				{asm("	NOP");}
			    GpioDataRegs.GPACLEAR.bit.GPIO12=1;
		         ////////故障复位///////////
   	  		} 
			if(offset_count==90000)
   	  		{ 
				offset_count=0;
 				CNT_Flag=3;
			}                
		    break;
		}
		case 3:	//PWM启动准备
		{
 			V_dc_ref=V_dc;
            inv_pu_Vdc=_IQtoF(_IQdiv(0x10000,_IQ(V_dc_ref)));

			if((spll_str_s.ThetaA>0)&(spll_str_s.ThetaA<0.1)) 
		 	{
 				CNT_Flag=4;
				Status_Flag=2;
			 	GpioDataRegs.GPASET.bit.GPIO14=1;
			}
			break;
		}
	    case 4:		//正常启动
		{
			if(soft_flag==0)
			{								
				V_dc_ref=V_dc_ref+0.01;
             	inv_pu_Vdc=_IQtoF(_IQdiv(0x10000,_IQ(V_dc_ref)));

			    if(V_dc_ref>Vdc_ref)
			    {
			    	V_dc_ref=Vdc_ref;
			    	inv_pu_Vdc=inv_Vdc_ref;
					soft_flag=1;			       
					DC_stable=0;			       
					index_A=0;			       
					index_B=0;			       
					index_C=0;			       
			  	}
            }		       
	        if(soft_flag==1)
	        {
	        	DC_stable++;					
	            if(DC_stable==30000)
				{
					CNT_Flag=5;
					DC_stable=0;
					Gain_TB=1;
				}

				Error_ram_A[index_A]=0;
				Error_ram_B[index_B]=0;
				Error_ram_C[index_C]=0;
				Repe_A_out1=0;
				Repe_A_out2=0;
				Repe_A_out3=0;
				Repe_B_out1=0;
				Repe_B_out2=0;
				Repe_B_out3=0;
				Repe_C_out1=0;
				Repe_C_out2=0;
				Repe_C_out3=0;
				index_A++;
				if(index_A>=N*2)
				{index_A=0;}
				index_B++;
				if(index_B>=N*2)
				{index_B=0;}
				index_C++;
				if(index_C>=N*2)
				{index_C=0;}
			}
		       	       		       
		    PI_Struct_Vdc.input=V_dc_ref-V_dc;           
		    PI_Struct_Vdc.calc(&PI_Struct_Vdc);

		    PI_Struct_Vpn.input=V_p0-V_0n;           
		    PI_Struct_Vpn.calc(&PI_Struct_Vpn);
                                      
		    Icd_ref=-PI_Struct_Vdc.output;   
            Icq_ref=0;              
            Ic0_ref=PI_Struct_Vpn.output;  
              
            dq0toabc_Iref.Ds=Icd_ref;
            dq0toabc_Iref.Qs=Icq_ref;
            dq0toabc_Iref.Os=Ic0_ref;
			dq0toabc_Iref.SinA=SinA;       
		    dq0toabc_Iref.CosA=CosA;
			dq0toabc_Iref.SinB=SinB;       
		    dq0toabc_Iref.CosB=CosB;
			dq0toabc_Iref.SinC=SinC;       
		    dq0toabc_Iref.CosC=CosC;
			dq0toabc_Iref.calc(&dq0toabc_Iref);
                     
		    PI_Struct_Ica.input=dq0toabc_Iref.As-I_c_A;     
		    PI_Struct_Ica.calc(&PI_Struct_Ica);
			   
		    PI_Struct_Icb.input=dq0toabc_Iref.Bs-I_c_B;             
		    PI_Struct_Icb.calc(&PI_Struct_Icb);

		    PI_Struct_Icc.input=dq0toabc_Iref.Cs-I_c_C;     
		    PI_Struct_Icc.calc(&PI_Struct_Icc);
/*		       
		    Uca_ref=(PI_Struct_Ica.output+Us_A_rms* SinA* Kc+V_0n)* inv_pu_Vdc;
		    Ucb_ref=(PI_Struct_Icb.output+Us_B_rms* SinB* Kc+V_0n)* inv_pu_Vdc;   
            Ucc_ref=(PI_Struct_Icc.output+Us_C_rms* SinC* Kc+V_0n)* inv_pu_Vdc;
               			 		       		       
			if(Uca_ref>=0.95)  {Uca_ref=0.95;}
			if(Uca_ref<=0)	{Uca_ref=0;}
			if(Ucb_ref>=0.95)  {Ucb_ref=0.95;}
			if(Ucb_ref<=0)	{Ucb_ref=0;}
			if(Ucc_ref>=0.95)  {Ucc_ref=0.95;}
			if(Ucc_ref<=0)	{Ucc_ref=0;} 
		       
		    PWM_OUT_conv.As=Uca_ref* 2-1;
		    PWM_OUT_conv.Bs=Ucb_ref* 2-1;
		    PWM_OUT_conv.Cs=Ucc_ref* 2-1;
*/	  
			Uca_ref=(PI_Struct_Ica.output+Us_A_rms* SinA* Kc)* inv_pu_Vdc * 2;
		    Ucb_ref=(PI_Struct_Icb.output+Us_B_rms* SinB* Kc)* inv_pu_Vdc * 2;   
            Ucc_ref=(PI_Struct_Icc.output+Us_C_rms* SinC* Kc)* inv_pu_Vdc * 2;
               			 		       		       
			if(Uca_ref>=0.95)  {Uca_ref=0.95;}
			if(Uca_ref<=-0.95)	{Uca_ref=-0.95;}
			if(Ucb_ref>=0.95)  {Ucb_ref=0.95;}
			if(Ucb_ref<=-0.95)	{Ucb_ref=-0.95;}
			if(Ucc_ref>=0.95)  {Ucc_ref=0.95;}
			if(Ucc_ref<=-0.95)	{Ucc_ref=-0.95;}

		    PWM_OUT_conv.As=Uca_ref;
		    PWM_OUT_conv.Bs=Ucb_ref;
		    PWM_OUT_conv.Cs=Ucc_ref;

		    PWM_OUT_conv.PWM_PERIOD=PWM_PERIOD1;
		    PWM_OUT_conv.calc(&PWM_OUT_conv);		       	           
		    break;
		}
		case 5:
		{
			////////////过温、过流降额//////////////
			if(Gain_TT>0)         
			{
				Gain_TB=Gain_TB-1.111e-6;
				if(Gain_TB<=0)
				{  Gain_TB=0;}
			}
			else
			{
				Gain_TB=Gain_TB+1.111e-6;
				if(Gain_TB>=1)
				{  Gain_TB=1;}
			}					
			////////////过温、过流降额//////////////
			//szy
			inv_pu_Vdc=_IQtoF(_IQdiv(0x10000,_IQ(V_dc)));//计算直流电压倒数
			//szy end

		    PI_Struct_Vdc.input=V_dc_ref-V_dc;           
		    PI_Struct_Vdc.calc(&PI_Struct_Vdc);

		    PI_Struct_Vpn.input=V_p0-V_0n;           
		    PI_Struct_Vpn.calc(&PI_Struct_Vpn);
                                      
            Icd_ref=-PI_Struct_Vdc.output;
            Icq_ref=0; 
            Ic0_ref=PI_Struct_Vpn.output*0.5;//PI_Struct_Vpn.output*0.5���

            dq0toabc_Iref.Ds=Icd_ref;
            dq0toabc_Iref.Qs=Icq_ref;
            dq0toabc_Iref.Os=Ic0_ref;
			dq0toabc_Iref.SinA=SinA;       
		    dq0toabc_Iref.CosA=CosA;
			dq0toabc_Iref.SinB=SinB;       
		    dq0toabc_Iref.CosB=CosB;
			dq0toabc_Iref.SinC=SinC;       
		    dq0toabc_Iref.CosC=CosC;
			dq0toabc_Iref.calc(&dq0toabc_Iref);

		    PI_Struct_Ica.input=dq0toabc_Iref.As+I_ref_A* Gain_TB-I_c_A;     
		    PI_Struct_Ica.calc(&PI_Struct_Ica);

		    //szy PR控制器
		    PR1th_CurrentA.Input = PI_Struct_Ica.input;
		    PR1th_CurrentA.calc(&PR1th_CurrentA);
			   
			Error_ram_A[index_A+Index_N]=PI_Struct_Ica.input+Error_ram_A[index_A]*0.90;
			Repe_A_out=0.010*(Error_ram_A[index_A+4]+Error_ram_A[index_A+3]*3+Error_ram_A[index_A+2]*3+Error_ram_A[index_A+1])+0.9657797*Repe_A_out1-0.5826441*Repe_A_out2+0.106017*Repe_A_out3;
			Error_ram_A[index_A]=Error_ram_A[index_A+Index_N];
			Repe_A_out3=Repe_A_out2;											
			Repe_A_out2=Repe_A_out1;											
			Repe_A_out1=Repe_A_out;
			index_A++;
			if(index_A>=Index_N)
			{  index_A=0;}	

		    PI_Struct_Icb.input=dq0toabc_Iref.Bs+I_ref_B* Gain_TB-I_c_B;     
		    PI_Struct_Icb.calc(&PI_Struct_Icb);

		    //szy PR
		    PR1th_CurrentB.Input = PI_Struct_Icb.input;
		    PR1th_CurrentB.calc(&PR1th_CurrentB);

			Error_ram_B[index_B+Index_N]=PI_Struct_Icb.input+Error_ram_B[index_B]*0.90;
			Repe_B_out=0.010*(Error_ram_B[index_B+4]+Error_ram_B[index_B+3]*3+Error_ram_B[index_B+2]*3+Error_ram_B[index_B+1])+0.9657797*Repe_B_out1-0.5826441*Repe_B_out2+0.106017*Repe_B_out3;
			Error_ram_B[index_B]=Error_ram_B[index_B+Index_N];
			Repe_B_out3=Repe_B_out2;											
			Repe_B_out2=Repe_B_out1;											
			Repe_B_out1=Repe_B_out;
			index_B++;
			if(index_B>=Index_N)
			{  index_B=0;}	

		    PI_Struct_Icc.input=dq0toabc_Iref.Cs+I_ref_C* Gain_TB-I_c_C;     
		    PI_Struct_Icc.calc(&PI_Struct_Icc);

		    //szy PR
		    PR1th_CurrentC.Input = PI_Struct_Icc.input;
		    PR1th_CurrentC.calc(&PR1th_CurrentC);

			Error_ram_C[index_C+Index_N]=PI_Struct_Icc.input+Error_ram_C[index_C]*0.90;
			Repe_C_out=0.010*(Error_ram_C[index_C+4]+Error_ram_C[index_C+3]*3+Error_ram_C[index_C+2]*3+Error_ram_C[index_C+1])+0.9657797*Repe_C_out1-0.5826441*Repe_C_out2+0.106017*Repe_C_out3;
			Error_ram_C[index_C]=Error_ram_C[index_C+Index_N];
			Repe_C_out3=Repe_C_out2;											
			Repe_C_out2=Repe_C_out1;											
			Repe_C_out1=Repe_C_out;
			index_C++;
			if(index_C>=Index_N)
			{  index_C=0;}	

            if(PR_ENABLE==1)
		    {
		      Uca_ref=(PR1th_CurrentA.Output+PI_Struct_Ica.output+Repe_A_out+Us_A_rms* SinA* Kc)* inv_pu_Vdc*2;
		      Ucb_ref=(PR1th_CurrentB.Output+PI_Struct_Icb.output+Repe_B_out+Us_B_rms* SinB* Kc)* inv_pu_Vdc*2;
              Ucc_ref=(PR1th_CurrentC.Output+PI_Struct_Icc.output+Repe_C_out+Us_C_rms* SinC* Kc)* inv_pu_Vdc*2;
            }
			else
			{
		      Uca_ref=(PI_Struct_Ica.output+Repe_A_out+Us_A_rms* SinA* Kc)* inv_pu_Vdc*2;
		      Ucb_ref=(PI_Struct_Icb.output+Repe_B_out+Us_B_rms* SinB* Kc)* inv_pu_Vdc*2;
              Ucc_ref=(PI_Struct_Icc.output+Repe_C_out+Us_C_rms* SinC* Kc)* inv_pu_Vdc*2;
            }

			if(Uca_ref>=0.95)  {Uca_ref=0.95;}
			if(Uca_ref<=-0.95)	{Uca_ref=-0.95;}
			if(Ucb_ref>=0.95)  {Ucb_ref=0.95;}
			if(Ucb_ref<=-0.95)	{Ucb_ref=-0.95;}
			if(Ucc_ref>=0.95)  {Ucc_ref=0.95;}
			if(Ucc_ref<=-0.95)	{Ucc_ref=-0.95;}

		    PWM_OUT_conv.As=Uca_ref;
		    PWM_OUT_conv.Bs=Ucb_ref;
		    PWM_OUT_conv.Cs=Ucc_ref;

		    PWM_OUT_conv.PWM_PERIOD=PWM_PERIOD1;
		    PWM_OUT_conv.calc(&PWM_OUT_conv);					    		       	           
		    break;
		}
		case 10:   //PDP故障
		{		       			   		       		       		       	                        
			PDP_count++;
			if(PDP_count==60000)  			      
			{
			  	////////故障复位///////////
		        GpioDataRegs.GPASET.bit.GPIO12=1;
			    for(count=0;count<80;count++)
				{asm("	NOP");}
			    GpioDataRegs.GPACLEAR.bit.GPIO12=1;
		        ////////故障复位///////////
				PDP_count=0;
			}
			break;
		}
		case 20:   //旁路模式
		{		       			   		       		       		       	                        
			Close_process();						
			StandBy_count++;
			if(StandBy_count==9000000)  			      
			{
				CNT_Flag=0;
				Status_Flag=0;
				Command_allowed=1;
				Command_key=2;
				Module_set_count=0;
				StandBy_count=0;
			}
			break;
		}
	    default: break;
	}
   	/////////////系统操作流程///////////////////

	if(PDP_response_Flag==0)
	{ alarm_VI();}

   	Count_Ic_A_10min++;
	Count_Ic_B_10min++;
	Count_Ic_C_10min++;
	Count_Ic_O_10min++;

   	Count_Ic_A_1min++;
	Count_Ic_B_1min++;
	Count_Ic_C_1min++;
	Count_Ic_O_1min++;

	index_k++;
 	if(index_k>=Index_N)	  
 	{
 		//Us_AA_total=Us_A_total;
		//Us_BB_total=Us_B_total;
		//Us_CC_total=Us_C_total;
		Ic_AA_total=Ic_A_total;
		Ic_BB_total=Ic_B_total;
		Ic_CC_total=Ic_C_total;
		Ic_OO_total=Ic_O_total;
		Is_AA_total=Is_A_total;
		Is_BB_total=Is_B_total;
		Is_CC_total=Is_C_total;
		Il_AA_total=Il_A_total;
		Il_BB_total=Il_B_total;
		Il_CC_total=Il_C_total;
		Id_AA_total=Id_A_total;
		Id_BB_total=Id_B_total;
		Id_CC_total=Id_C_total;

		//Us_A_total=0;
        //Us_B_total=0;
		//Us_C_total=0;
		Ic_A_total=0;
		Ic_B_total=0;
		Ic_C_total=0;
		Ic_O_total=0;
		Is_A_total=0;
		Is_B_total=0;
		Is_C_total=0;
		Il_A_total=0;
		Il_B_total=0;
		Il_C_total=0;
		Id_A_total=0;
		Id_B_total=0;
		Id_C_total=0;

 		index_k=0;
		cal_flag=1;
 	}

	SCIB_count++;
	SCIC_count++;

	if(TSC_count_flag==1)
	{  TSC_count++;}

	////////踢狗////////
	if(WDR_Flag==0)    
	{ ServiceDog();}	
	////////踢狗////////

	PieCtrlRegs.PIEACK.all|=PIEACK_GROUP12;  

	GpioDataRegs.GPBCLEAR.bit.GPIO53=1;

}

///////////////MODBUS_1接收中断///////////////////////
interrupt void scibRxFifoIsr(void)
{
	Modbus_Receive[Rx485_LEN]=ScibRegs.SCIRXBUF.all;

	if(Rx485_LEN>255)
		Rx485_LEN=0;
	else
		Rx485_LEN++;
	     
	SCIB_count=0;
	ScibRegs.SCIFFRX.bit.RXFFOVRCLR=1; 
	ScibRegs.SCIFFRX.bit.RXFFINTCLR=1; 	
	PieCtrlRegs.PIEACK.all|=PIEACK_GROUP9;  	  
} 
///////////////MODBUS_1接收中断///////////////////////

///////////////MODBUS_2接收中断///////////////////////
interrupt void scicRxFifoIsr(void)
{
	Modbus_2_ReceiveBuf[0]=ScicRegs.SCIRXBUF.all;
	Modbus_2_ReceiveBuf[1]=ScicRegs.SCIRXBUF.all;
	Modbus_2_ReceiveBuf[2]=ScicRegs.SCIRXBUF.all;
	Modbus_2_ReceiveBuf[3]=ScicRegs.SCIRXBUF.all;
	Modbus_2_ReceiveBuf[4]=ScicRegs.SCIRXBUF.all;
	Modbus_2_ReceiveBuf[5]=ScicRegs.SCIRXBUF.all;
	Modbus_2_ReceiveBuf[6]=ScicRegs.SCIRXBUF.all;
	Modbus_2_ReceiveBuf[7]=ScicRegs.SCIRXBUF.all;

	if(Receive_2_On==0)
	{
		Modbus_2_Receive[0]=Modbus_2_ReceiveBuf[0];
		Modbus_2_Receive[1]=Modbus_2_ReceiveBuf[1];
		Modbus_2_Receive[2]=Modbus_2_ReceiveBuf[2];
		Modbus_2_Receive[3]=Modbus_2_ReceiveBuf[3];
		Modbus_2_Receive[4]=Modbus_2_ReceiveBuf[4];
		Modbus_2_Receive[5]=Modbus_2_ReceiveBuf[5];
		Modbus_2_Receive[6]=Modbus_2_ReceiveBuf[6];
		Modbus_2_Receive[7]=Modbus_2_ReceiveBuf[7];
		Receive_2_On=1;
	}
	     
	SCIC_count=0;
	ScicRegs.SCIFFRX.bit.RXFFOVRCLR=1; 
	ScicRegs.SCIFFRX.bit.RXFFINTCLR=1; 	
	PieCtrlRegs.PIEACK.all|=PIEACK_GROUP8;  	  
} 
///////////////MODBUS_2接收中断///////////////////////

///////////////////昤�器接收中断///////////////////////
/*interrupt void scicRxFifoIsr(void)
{
	Dwin_receiveBuf[0]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[1]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[2]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[3]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[4]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[5]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[6]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[7]=ScicRegs.SCIRXBUF.all;
	Dwin_receiveBuf[8]=ScicRegs.SCIRXBUF.all;

	if(ReceiveDwin==0)
	{
		Dwin_receive[0]=Dwin_receiveBuf[0];
		Dwin_receive[1]=Dwin_receiveBuf[1];
		Dwin_receive[2]=Dwin_receiveBuf[2];
		Dwin_receive[3]=Dwin_receiveBuf[3];
		Dwin_receive[4]=Dwin_receiveBuf[4];
		Dwin_receive[5]=Dwin_receiveBuf[5];
		Dwin_receive[6]=Dwin_receiveBuf[6];
		Dwin_receive[7]=Dwin_receiveBuf[7];
		Dwin_receive[8]=Dwin_receiveBuf[8];
		ReceiveDwin=1;
	}

	ScicRegs.SCIFFRX.bit.RXFFOVRCLR=1; 
	ScicRegs.SCIFFRX.bit.RXFFINTCLR=1; 	
	PieCtrlRegs.PIEACK.all|=PIEACK_GROUP8;  	  
}*/
///////////////////显示器接收中断///////////////////////

//////////////////PDP中断//////////////////////////////
interrupt void xnmi_isr(void)
{
	GpioDataRegs.GPACLEAR.bit.GPIO14=1;
	GpioDataRegs.GPACLEAR.bit.GPIO15=1;
	GpioDataRegs.GPACLEAR.bit.GPIO16=1;
	FPGA_Address=(unsigned int*)0x4000;
	*FPGA_Address=0x4040;
    fault_data=*FPGA_Address;
    PDP_response_Flag=1;
	PDP_count=0;
	Command_allowed=0;
	CNT_Flag=10;
	Start_sys=0;
	PieCtrlRegs.PIEACK.all|=PIEACK_GROUP12;  	  
}
//////////////////PDP中断//////////////////////////////

//////////////////直流电压、补偿电流一次保护//////////////////
void alarm_VI()
{
	/////////直流过压//////
 	if((V_dc>Vdc_max2)|(V_p0>Vdc_max1)|(V_0n>Vdc_max1))                           
 	{   
 	    Vdccnt++;
        if (Vdccnt>3)
		{
			if((CNT_Flag==4)|(CNT_Flag==5))
			{
		        Status_Flag=12;
				Status_value=V_dc;
				Command_allowed=0;
				CNT_Flag=20;
			}
		}				
    }
	else
	{
         Vdccnt=0;
	}
	/////////直流过压//////

	/////////直流欠压//////
 	if(((V_p0<Vdc_min1)|(V_0n<Vdc_min1))&(CNT_Flag==5))                           
 	{
        Status_Flag=13;
		Status_value=V_dc;
		Command_allowed=0;
		CNT_Flag=20;				
    }
	/////////直流欠压//////

	/////////A相电流有效值1.6倍过流//////
	if(Ic_A_rms>RMS_limit4)          
    {
    	Status_Flag=14;
		Status_value=Ic_A_rms;
		Command_allowed=0;
		CNT_Flag=20;
    }
	/////////A相电流有效值1.6倍过流//////

	/////////B相电流有效值1.6倍过流//////
    if(Ic_B_rms>RMS_limit4)             
    {
    	Status_Flag=15;
		Status_value=Ic_B_rms;
		Command_allowed=0;
		CNT_Flag=20;
    }
	/////////B相电流有效值1.6倍过流//////

	/////////C相电流有效值1.6倍过流//////
    if(Ic_C_rms>RMS_limit4)          
    {
    	Status_Flag=16;
		Status_value=Ic_C_rms;
		Command_allowed=0;
		CNT_Flag=20;
    }
	/////////C相电流有效值1.6倍过流//////

	/////////中线电流有效值1.6倍过流//////
    if(Ic_O_rms>RMS_limit4_O)          
    {
    	Status_Flag=17;
		Status_value=Ic_O_rms;
		Command_allowed=0;
		CNT_Flag=20;
	}				
	/////////中线电流有效值1.6倍过流//////

    /////////A相电流峰值过流//////
    if((I_c_A>PEAK_limit2_REF)|(I_c_A<-PEAK_limit2_REF))  
 	{
        Status_Flag=18;
		Status_value=I_c_A;
		Command_allowed=0;
		CNT_Flag=20;				
    }
    /////////A相电流峰值过流//////

    /////////B相电流峰值过流//////
    if((I_c_B>PEAK_limit2_REF)|(I_c_B<-PEAK_limit2_REF))  
 	{
        Status_Flag=19;
		Status_value=I_c_B;
		Command_allowed=0;
		CNT_Flag=20;				
    }
    /////////B相电流峰值过流//////

    /////////C相电流峰值过流//////
    if((I_c_C>PEAK_limit2_REF)|(I_c_C<-PEAK_limit2_REF))  
 	{
        Status_Flag=20;
		Status_value=I_c_C;
		Command_allowed=0;
		CNT_Flag=20;				
    }
    /////////C相电流峰值过流//////
}
//////////////////直流电压、补偿电流一次保护//////////////////

//////////////////电压正常判断、电流二次保护////////////////////////
void Abnormal_VI()
{	 
	if(cal_flag)
	{
		if((Us_A_rms>TSC_Umin)&(Us_A_rms<TSC_Umax))
		{
			Voltage_normal=Voltage_normal|0x01;
			Voltage_count_A=0;
		}
		else
		{
		    if(Us_A_rms>TSC_Umax)
			{ 
			  Status_Flag=5;
			  FPGA_Address=(unsigned int*)0x4001;
	          *FPGA_Address=0x0101;
            }
			else{ Status_Flag=8;}
				
			Voltage_normal=Voltage_normal&0xFFFE;
			Status_value=Us_A_rms;	
			Voltage_count_A=0;
			Command_allowed=0;
			CNT_Flag=20;			
		}

		if((Us_B_rms>TSC_Umin)&(Us_B_rms<TSC_Umax))
		{
			Voltage_normal=Voltage_normal|0x02;
			Voltage_count_B=0;
		}
		else
		{
			if(Us_B_rms>TSC_Umax)
			{ 
			  Status_Flag=6;
			  FPGA_Address=(unsigned int*)0x4001;
	          *FPGA_Address=0x0101;
            }
			else{ Status_Flag=9;}

			Voltage_normal=Voltage_normal&0xFFFD;		
		    Status_value=Us_B_rms;	
			Voltage_count_B=0;
			Command_allowed=0;
			CNT_Flag=20;				
		}

		if((Us_C_rms>TSC_Umin)&(Us_C_rms<TSC_Umax))
		{
			Voltage_normal=Voltage_normal|0x04;
			Voltage_count_C=0;
		}
		else
		{
			if(Us_C_rms>TSC_Umax)
			{ 
			  Status_Flag=7;
			  FPGA_Address=(unsigned int*)0x4001;
	          *FPGA_Address=0x0101;
            }
			else{ Status_Flag=10;} 

			Voltage_normal=Voltage_normal&0xFFFB;
		    Status_value=Us_C_rms;	
			Voltage_count_C=0;
			Command_allowed=0;
			CNT_Flag=20;				
		} 

		////////////////模块过温保护/////////////////////
		if(TEM_MODE>70) 
		{
			Status_Flag=32;
			Status_value=TEM_MODE;
			Command_allowed=0;
			CNT_Flag=20;
		}
		////////////////模块过温保护/////////////////////
		////////////////IGBT过温保护/////////////////////
		if(TEM_IGBT>IGBT_ref) 
		{
			Status_Flag=33;
			Status_value=TEM_IGBT;
			Command_allowed=0;
			CNT_Flag=20;
		}
		////////////////IGBT过温保护/////////////////////

	   ////////////////电压谐波保护/////////////////////
	   /*if((CNT_Flag>2)&&(CNT_Flag!=20))
	   {
		   if((THD_Us_A>TSC_Ush)|(THD_Us_B>TSC_Ush)|(THD_Us_C>TSC_Ush))
		   {
	          Status_Flag=37;
			  Command_allowed=0;
			  CNT_Flag=20;
		   }
	   }*/
	   ////////////////电压谐波保护/////////////////////
	}
	
	//////////A相电流有效值1.2倍过流////////
	if(Ic_A_rms>RMS_limit2)
	{
		if(Count_Ic_A_10min>9000000)
		{
			Status_Flag=21;
			Status_value=Ic_A_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_A_10min=0;}
	//////////A相电流有效值1.2倍过流////////


	//////////B相电流有效值1.2倍过流////////
	if(Ic_B_rms>RMS_limit2)
	{
		if(Count_Ic_B_10min>9000000)
		{
			Status_Flag=22;
			Status_value=Ic_B_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_B_10min=0;}
	//////////B相电流有效值1.2倍过流////////

	//////////C相电流有效值1.2倍过流////////
	if(Ic_C_rms>RMS_limit2)
	{
		if(Count_Ic_C_10min>9000000)
		{
			Status_Flag=23;
			Status_value=Ic_C_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_C_10min=0;}
	//////////C相电流有效值1.2倍过?///////

	//////////中线电流有效值1.2倍过流////////
	if(Ic_O_rms>RMS_limit2_O)
	{
		if(Count_Ic_O_10min>9000000)
		{
			Status_Flag=24;
			Status_value=Ic_O_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_O_10min=0;}
	//////////中线电流有效值1.2倍过流////////

	//////////A相电流有效值1.4倍过流////////
	if(Ic_A_rms>RMS_limit3)
	{
		if(Count_Ic_A_1min>900000)
		{
			Status_Flag=25;
			Status_value=Ic_A_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_A_1min=0;}
	//////////A相电流有效值1.4倍过流////////

	//////////B相电流有效值1.4倍过流////////
	if(Ic_B_rms>RMS_limit3)
	{
		if(Count_Ic_B_1min>900000)
		{
			Status_Flag=26;
			Status_value=Ic_B_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_B_1min=0;}
	//////////B相缌饔行е?.4倍过��////////

	//////////C相电流有效值1.4倍过流////////
	if(Ic_C_rms>RMS_limit3)
	{
		if(Count_Ic_C_1min>900000)
		{
			Status_Flag=27;
			Status_value=Ic_C_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_C_1min=0;}
	//////////C相电流有效值1.4倍过流////////

	//////////中线电流有效值1.4倍�////////
	if(Ic_O_rms>RMS_limit3_O)
	{
		if(Count_Ic_O_1min>900000)
		{
			Status_Flag=28;
		    Status_value=Ic_O_rms;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Count_Ic_O_1min=0;}
	//////////中线电流有效值1.4倍过流////////

	//////////A相电流峰值5次过流///////////
	if((I_c_A>PEAK_limit1)|(I_c_A<-PEAK_limit1))   
    {       
        Ic_A_count++;
		if (Ic_A_count>4)
		{
        	Status_Flag=29;
			Status_value=I_c_A;
			Command_allowed=0;
			CNT_Flag=20;
		}
    }
	else
	{Ic_A_count=0;}
	//////////A相电流峰值5次过流///////////

	//////////B相电流峰5次过流///////////
	if((I_c_B>PEAK_limit1)|(I_c_B<-PEAK_limit1))
	{      
		Ic_B_count++;
		if(Ic_B_count>4)
		{
			Status_Flag=30;
            Status_value=I_c_B;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Ic_B_count=0;}
	//////////B相电流峰值5次过流///////////

	//////////C相电流峰值5次过流///////////
	if((I_c_C>PEAK_limit1)|(I_c_C<-PEAK_limit1))
	{      
		Ic_C_count++;
		if(Ic_C_count>4)
		{
			Status_Flag=31;
			Status_value=I_c_C;
			Command_allowed=0;
			CNT_Flag=20;
		}
	}
	else
	{Ic_C_count=0;}
	//////////C相电流峰值5次过流///////////

	//////////////额运判断//////////////////
	if(TEM_IGBT>100) 
	{Gain_TT=Gain_TT|0x01;}
	else
	{Gain_TT=Gain_TT&0xFFFE;}

	if(Ic_A_rms>RMS_limit1_Ratio) 
	{Gain_TT=Gain_TT|0x02;}
	else
	{Gain_TT=Gain_TT&0xFFFD;}

	if(Ic_B_rms>RMS_limit1_Ratio) 
	{Gain_TT=Gain_TT|0x04;}
	else
	{Gain_TT=Gain_TT&0xFFFB;}

	if(Ic_C_rms>RMS_limit1_Ratio) 
	{Gain_TT=Gain_TT|0x08;}
	else
	{Gain_TT=Gain_TT&0xFFF7;}

	if(Ic_O_rms>RMS_limit1_O) 
	{Gain_TT=Gain_TT|0x10;}
	else
	{Gain_TT=Gain_TT&0xFFEF;}
	//////////////降额运行判断//////////////////
}
//////////////////缪拐Ｅ卸稀⒌缌鞫保护////////////////////////

void Close_process()
{
	GpioDataRegs.GPACLEAR.bit.GPIO14=1;
	GpioDataRegs.GPACLEAR.bit.GPIO15=1;
	GpioDataRegs.GPACLEAR.bit.GPIO16=1;
	FPGA_Address=(unsigned int*)0x4000;
	*FPGA_Address=0x4040;
	Start_sys=0;
	Auto_Start=0;
	Command_old=0;
	soft_flag=0;
	//////////积分复位///////////
	PI_Struct_Vdc.ki_sum=0;
	PI_Struct_Vpn.ki_sum=0;
	PI_Struct_Ica.ki_sum=0;
	PI_Struct_Icb.ki_sum=0;
	PI_Struct_Icc.ki_sum=0;
	//////////积分复位///////////
}
//===========================================================================
// No more.
//===========================================================================   
