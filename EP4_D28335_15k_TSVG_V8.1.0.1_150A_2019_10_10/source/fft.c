#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "DSP2833x_Device.h"     // DSP2833x Headerfile Include File
#include "DSP2833x_Examples.h"   // DSP2833x Examples Include File 
#include "function.h"  
#include "IQmathlib.h"  

extern RamData Harm_selection;
extern Harmonic_thx Harmonic;

extern unsigned int Harmonic_flag;
extern unsigned int SEL_P;
extern unsigned int SEL_Q;
extern unsigned int index_k;
extern unsigned int length_A, length_B, length_C;
extern unsigned int TSC_G_NUM;

extern float U_s_A, U_s_B, U_s_C;
extern float I_s_A, I_s_B, I_s_C;
extern float I_L_A, I_L_B, I_L_C;
extern float inv_module, module_Gain;
extern float Percentage;

extern float Us_A_DS, Us_B_DS, Us_C_DS;
extern float Us_A_QS, Us_B_QS, Us_C_QS;
extern float Us_A_Ds[N], Us_B_Ds[N], Us_C_Ds[N];
extern float Us_A_Qs[N], Us_B_Qs[N], Us_C_Qs[N];

extern float Is_A_DS, Is_B_DS, Is_C_DS;
extern float Is_A_QS, Is_B_QS, Is_C_QS;
extern float Is_A_Ds[N], Is_B_Ds[N], Is_C_Ds[N];
extern float Is_A_Qs[N], Is_B_Qs[N], Is_C_Qs[N];

extern float IlA_1th_Ds[N], IlB_1th_Ds[N], IlC_1th_Ds[N];
extern float IlA_1th_Qs[N], IlB_1th_Qs[N], IlC_1th_Qs[N];
extern float IlA_3th_Ds[N], IlB_3th_Ds[N], IlC_3th_Ds[N];
extern float IlA_3th_Qs[N], IlB_3th_Qs[N], IlC_3th_Qs[N];
extern float IlA_5th_Ds[N], IlB_5th_Ds[N], IlC_5th_Ds[N];
extern float IlA_5th_Qs[N], IlB_5th_Qs[N], IlC_5th_Qs[N];
extern float IlA_7th_Ds[N], IlB_7th_Ds[N], IlC_7th_Ds[N];
extern float IlA_7th_Qs[N], IlB_7th_Qs[N], IlC_7th_Qs[N];
extern float IlA_9th_Ds[N], IlB_9th_Ds[N], IlC_9th_Ds[N];
extern float IlA_9th_Qs[N], IlB_9th_Qs[N], IlC_9th_Qs[N];
extern float IlA_11th_Ds[N], IlB_11th_Ds[N], IlC_11th_Ds[N];
extern float IlA_11th_Qs[N], IlB_11th_Qs[N], IlC_11th_Qs[N];
extern float IlA_13th_Ds[N], IlB_13th_Ds[N], IlC_13th_Ds[N];
extern float IlA_13th_Qs[N], IlB_13th_Qs[N], IlC_13th_Qs[N];
extern float IlA_17th_Ds[N], IlB_17th_Ds[N], IlC_17th_Ds[N];
extern float IlA_17th_Qs[N], IlB_17th_Qs[N], IlC_17th_Qs[N];
extern float IlA_19th_Ds[N], IlB_19th_Ds[N], IlC_19th_Ds[N];
extern float IlA_19th_Qs[N], IlB_19th_Qs[N], IlC_19th_Qs[N];

extern float IlA_1th_DS, IlB_1th_DS, IlC_1th_DS;
extern float IlA_1th_QS, IlB_1th_QS, IlC_1th_QS;
extern float IlA_3th_DS, IlB_3th_DS, IlC_3th_DS;
extern float IlA_3th_QS, IlB_3th_QS, IlC_3th_QS;
extern float IlA_5th_DS, IlB_5th_DS, IlC_5th_DS;
extern float IlA_5th_QS, IlB_5th_QS, IlC_5th_QS;
extern float IlA_7th_DS, IlB_7th_DS, IlC_7th_DS;
extern float IlA_7th_QS, IlB_7th_QS, IlC_7th_QS;
extern float IlA_9th_DS, IlB_9th_DS, IlC_9th_DS;
extern float IlA_9th_QS, IlB_9th_QS, IlC_9th_QS;
extern float IlA_11th_DS, IlB_11th_DS, IlC_11th_DS;
extern float IlA_11th_QS, IlB_11th_QS, IlC_11th_QS;
extern float IlA_13th_DS, IlB_13th_DS, IlC_13th_DS;
extern float IlA_13th_QS, IlB_13th_QS, IlC_13th_QS;
extern float IlA_17th_DS, IlB_17th_DS, IlC_17th_DS;
extern float IlA_17th_QS, IlB_17th_QS, IlC_17th_QS;
extern float IlA_19th_DS, IlB_19th_DS, IlC_19th_DS;
extern float IlA_19th_QS, IlB_19th_QS, IlC_19th_QS;

extern float IlA_mag_1th_p, IlB_mag_1th_p, IlC_mag_1th_p;
extern float IlA_mag_1th_q, IlB_mag_1th_q, IlC_mag_1th_q;
extern float IlA_mag_1th_Q, IlB_mag_1th_Q, IlC_mag_1th_Q;
extern float IlA_mag_1th, IlB_mag_1th, IlC_mag_1th;
extern float IlA_mag_3th, IlB_mag_3th, IlC_mag_3th;
extern float IlA_mag_5th, IlB_mag_5th, IlC_mag_5th;
extern float IlA_mag_7th, IlB_mag_7th, IlC_mag_7th;
extern float IlA_mag_9th, IlB_mag_9th, IlC_mag_9th;
extern float IlA_mag_11th, IlB_mag_11th, IlC_mag_11th;
extern float IlA_mag_13th, IlB_mag_13th, IlC_mag_13th;
extern float IlA_mag_17th, IlB_mag_17th, IlC_mag_17th;
extern float IlA_mag_19th, IlB_mag_19th, IlC_mag_19th;

extern unsigned int IlA_phase_3th, IlB_phase_3th, IlC_phase_3th;
extern unsigned int IlA_phase_5th, IlB_phase_5th, IlC_phase_5th;
extern unsigned int IlA_phase_7th, IlB_phase_7th, IlC_phase_7th;
extern unsigned int IlA_phase_9th, IlB_phase_9th, IlC_phase_9th;
extern unsigned int IlA_phase_11th, IlB_phase_11th, IlC_phase_11th;
extern unsigned int IlA_phase_13th, IlB_phase_13th, IlC_phase_13th;
extern unsigned int IlA_phase_17th, IlB_phase_17th, IlC_phase_17th;
extern unsigned int IlA_phase_19th, IlB_phase_19th, IlC_phase_19th;

extern float SinA, SinB, SinC;
extern float CosA, CosB, CosC;

extern float Sin[36000], Cos[36000];

int fft_cal_flag = 0;
float IlA_3th_DS_temp = 0, IlB_3th_DS_temp = 0, IlC_3th_DS_temp = 0;
float IlA_3th_QS_temp = 0, IlB_3th_QS_temp = 0, IlC_3th_QS_temp = 0;
unsigned int len3A=0,len3B=0,len3C=0;

void Harmonics_detection(void);
void Harmonics_detection_Low(void);
void Harmonics_detection_High(void);

#pragma CODE_SECTION(Harmonics_detection,"ramfuncs");
#pragma CODE_SECTION(Harmonics_detection_Low,"ramfuncs");
#pragma CODE_SECTION(Harmonics_detection_High,"ramfuncs"); 

void Harmonics_detection(void) {
	IlA_mag_1th_p = IlA_1th_DS * Frequency_inv_N2 * SEL_P;
	IlB_mag_1th_p = IlB_1th_DS * Frequency_inv_N2 * SEL_P;
	IlC_mag_1th_p = IlC_1th_DS * Frequency_inv_N2 * SEL_P;

	IlA_mag_1th_Q = IlA_1th_QS * Frequency_inv_N2 * module_Gain * SEL_Q;
	IlB_mag_1th_Q = IlB_1th_QS * Frequency_inv_N2 * module_Gain * SEL_Q;
	IlC_mag_1th_Q = IlC_1th_QS * Frequency_inv_N2 * module_Gain * SEL_Q;

	if (TSC_G_NUM == 0) {
		IlA_mag_1th_q = IlA_mag_1th_Q * inv_module;
		IlB_mag_1th_q = IlB_mag_1th_Q * inv_module;
		IlC_mag_1th_q = IlC_mag_1th_Q * inv_module;
	}

	IlA_mag_3th = sqrt(IlA_3th_DS * IlA_3th_DS + IlA_3th_QS * IlA_3th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx3;
	if(IlA_mag_3th<2) IlA_mag_3th=0;
	IlB_mag_3th = sqrt(IlB_3th_DS * IlB_3th_DS + IlB_3th_QS * IlB_3th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx3;
	if(IlB_mag_3th<2) IlB_mag_3th=0;
	IlC_mag_3th = sqrt(IlC_3th_DS * IlC_3th_DS + IlC_3th_QS * IlC_3th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx3;
	if(IlC_mag_3th<2) IlC_mag_3th=0;
	IlA_phase_3th = (_IQmpy(_IQatan2PU(_IQ(IlA_3th_QS),_IQ(IlA_3th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_3th = (_IQmpy(_IQatan2PU(_IQ(IlB_3th_QS),_IQ(IlB_3th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_3th = (_IQmpy(_IQatan2PU(_IQ(IlC_3th_QS),_IQ(IlC_3th_DS)),
			0x4B00000)) >> 16;

	IlA_mag_5th = sqrt(IlA_5th_DS * IlA_5th_DS + IlA_5th_QS * IlA_5th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx5;
	IlB_mag_5th = sqrt(IlB_5th_DS * IlB_5th_DS + IlB_5th_QS * IlB_5th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx5;
	IlC_mag_5th = sqrt(IlC_5th_DS * IlC_5th_DS + IlC_5th_QS * IlC_5th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx5;
	IlA_phase_5th = (_IQmpy(_IQatan2PU(_IQ(IlA_5th_QS),_IQ(IlA_5th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_5th = (_IQmpy(_IQatan2PU(_IQ(IlB_5th_QS),_IQ(IlB_5th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_5th = (_IQmpy(_IQatan2PU(_IQ(IlC_5th_QS),_IQ(IlC_5th_DS)),
			0x4B00000)) >> 16;

	IlA_mag_7th = sqrt(IlA_7th_DS * IlA_7th_DS + IlA_7th_QS * IlA_7th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx7;
	IlB_mag_7th = sqrt(IlB_7th_DS * IlB_7th_DS + IlB_7th_QS * IlB_7th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx7;
	IlC_mag_7th = sqrt(IlC_7th_DS * IlC_7th_DS + IlC_7th_QS * IlC_7th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx7;
	IlA_phase_7th = (_IQmpy(_IQatan2PU(_IQ(IlA_7th_QS),_IQ(IlA_7th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_7th = (_IQmpy(_IQatan2PU(_IQ(IlB_7th_QS),_IQ(IlB_7th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_7th = (_IQmpy(_IQatan2PU(_IQ(IlC_7th_QS),_IQ(IlC_7th_DS)),
			0x4B00000)) >> 16;

	IlA_mag_9th = sqrt(IlA_9th_DS * IlA_9th_DS + IlA_9th_QS * IlA_9th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx9;
	IlB_mag_9th = sqrt(IlB_9th_DS * IlB_9th_DS + IlB_9th_QS * IlB_9th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx9;
	IlC_mag_9th = sqrt(IlC_9th_DS * IlC_9th_DS + IlC_9th_QS * IlC_9th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx9;
	IlA_phase_9th = (_IQmpy(_IQatan2PU(_IQ(IlA_9th_QS),_IQ(IlA_9th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_9th = (_IQmpy(_IQatan2PU(_IQ(IlB_9th_QS),_IQ(IlB_9th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_9th = (_IQmpy(_IQatan2PU(_IQ(IlC_9th_QS),_IQ(IlC_9th_DS)),
			0x4B00000)) >> 16;

	IlA_mag_11th = sqrt(IlA_11th_DS * IlA_11th_DS + IlA_11th_QS * IlA_11th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx11;
	IlB_mag_11th = sqrt(IlB_11th_DS * IlB_11th_DS + IlB_11th_QS * IlB_11th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx11;
	IlC_mag_11th = sqrt(IlC_11th_DS * IlC_11th_DS + IlC_11th_QS * IlC_11th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx11;
	IlA_phase_11th = (_IQmpy(_IQatan2PU(_IQ(IlA_11th_QS),_IQ(IlA_11th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_11th = (_IQmpy(_IQatan2PU(_IQ(IlB_11th_QS),_IQ(IlB_11th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_11th = (_IQmpy(_IQatan2PU(_IQ(IlC_11th_QS),_IQ(IlC_11th_DS)),
			0x4B00000)) >> 16;

	IlA_mag_13th = sqrt(IlA_13th_DS * IlA_13th_DS + IlA_13th_QS * IlA_13th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx13;
	IlB_mag_13th = sqrt(IlB_13th_DS * IlB_13th_DS + IlB_13th_QS * IlB_13th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx13;
	IlC_mag_13th = sqrt(IlC_13th_DS * IlC_13th_DS + IlC_13th_QS * IlC_13th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx13;
	IlA_phase_13th = (_IQmpy(_IQatan2PU(_IQ(IlA_13th_QS),_IQ(IlA_13th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_13th = (_IQmpy(_IQatan2PU(_IQ(IlB_13th_QS),_IQ(IlB_13th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_13th = (_IQmpy(_IQatan2PU(_IQ(IlC_13th_QS),_IQ(IlC_13th_DS)),
			0x4B00000)) >> 16;

	IlA_mag_17th = sqrt(IlA_17th_DS * IlA_17th_DS + IlA_17th_QS * IlA_17th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx17;
	IlB_mag_17th = sqrt(IlB_17th_DS * IlB_17th_DS + IlB_17th_QS * IlB_17th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx17;
	IlC_mag_17th = sqrt(IlC_17th_DS * IlC_17th_DS + IlC_17th_QS * IlC_17th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx17;
	IlA_phase_17th = (_IQmpy(_IQatan2PU(_IQ(IlA_17th_QS),_IQ(IlA_17th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_17th = (_IQmpy(_IQatan2PU(_IQ(IlB_17th_QS),_IQ(IlB_17th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_17th = (_IQmpy(_IQatan2PU(_IQ(IlC_17th_QS),_IQ(IlC_17th_DS)),
			0x4B00000)) >> 16;

	IlA_mag_19th = sqrt(IlA_19th_DS * IlA_19th_DS + IlA_19th_QS * IlA_19th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx19;
	IlB_mag_19th = sqrt(IlB_19th_DS * IlB_19th_DS + IlB_19th_QS * IlB_19th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx19;
	IlC_mag_19th = sqrt(IlC_19th_DS * IlC_19th_DS + IlC_19th_QS * IlC_19th_QS)
			* Frequency_inv_N4 * Percentage * Harmonic.thx19;
	IlA_phase_19th = (_IQmpy(_IQatan2PU(_IQ(IlA_19th_QS),_IQ(IlA_19th_DS)),
			0x4B00000)) >> 16;
	IlB_phase_19th = (_IQmpy(_IQatan2PU(_IQ(IlB_19th_QS),_IQ(IlB_19th_DS)),
			0x4B00000)) >> 16;
	IlC_phase_19th = (_IQmpy(_IQatan2PU(_IQ(IlC_19th_QS),_IQ(IlC_19th_DS)),
			0x4B00000)) >> 16;

}

void Harmonics_detection_Low(void) {
	float temp_test;

	////////////电网电压计算////////
	temp_test = U_s_A * SinA;
	Us_A_DS = Us_A_DS + temp_test - Us_A_Ds[index_k];
	Us_A_Ds[index_k] = temp_test;
	temp_test = U_s_A * CosA;
	Us_A_QS = Us_A_QS + temp_test - Us_A_Qs[index_k];
	Us_A_Qs[index_k] = temp_test;
	temp_test = U_s_B * SinB;
	Us_B_DS = Us_B_DS + temp_test - Us_B_Ds[index_k];
	Us_B_Ds[index_k] = temp_test;
	temp_test = U_s_B * CosB;
	Us_B_QS = Us_B_QS + temp_test - Us_B_Qs[index_k];
	Us_B_Qs[index_k] = temp_test;
	temp_test = U_s_C * SinC;
	Us_C_DS = Us_C_DS + temp_test - Us_C_Ds[index_k];
	Us_C_Ds[index_k] = temp_test;
	temp_test = U_s_C * CosC;
	Us_C_QS = Us_C_QS + temp_test - Us_C_Qs[index_k];
	Us_C_Qs[index_k] = temp_test;
	////////////电网电压计算////////

/*	if (fft_cal_flag == 0) {
		IlA_3th_DS = IlA_3th_DS_temp;
		IlA_3th_QS = IlA_3th_QS_temp;
		IlB_3th_DS = IlB_3th_DS_temp;
		IlB_3th_QS = IlB_3th_QS_temp;
		IlC_3th_DS = IlC_3th_DS_temp;
		IlC_3th_QS = IlC_3th_QS_temp;
		IlA_3th_DS_temp = 0;
		IlA_3th_QS_temp = 0;
		IlB_3th_DS_temp = 0;
		IlB_3th_QS_temp = 0;
		IlC_3th_DS_temp = 0;
		IlC_3th_QS_temp = 0;
		fft_cal_flag = 1;
	}*/
/*	temp_test = I_L_A * Sin[length_A * 3];
	IlA_3th_DS_temp = IlA_3th_DS_temp + temp_test;
	IlA_3th_Ds[index_k] = temp_test;

	temp_test = I_L_A * Cos[length_A * 3];
	IlA_3th_QS_temp = IlA_3th_QS_temp + temp_test;
	IlA_3th_Qs[index_k] = temp_test;

	temp_test = I_L_B * Sin[length_B * 3];
	IlB_3th_DS_temp = IlB_3th_DS_temp + temp_test;
	IlB_3th_Ds[index_k] = temp_test;

	temp_test = I_L_B * Cos[length_B * 3];
	IlB_3th_QS_temp = IlB_3th_QS_temp + temp_test;
	IlB_3th_Qs[index_k] = temp_test;

	temp_test = I_L_C * Sin[length_C * 3];
	IlC_3th_DS_temp = IlC_3th_DS_temp + temp_test;
	IlC_3th_Ds[index_k] = temp_test;

	temp_test = I_L_C * Cos[length_C * 3];
	IlC_3th_QS_temp = IlC_3th_QS_temp + temp_test;
	IlC_3th_Qs[index_k] = temp_test;*/

	len3A+=24;
	if(len3A>=3600) len3A-=3600;
	temp_test = I_L_A * Sin[len3A];
	IlA_3th_DS_temp = IlA_3th_DS_temp + temp_test;
	IlA_3th_Ds[index_k] = temp_test;

	temp_test = I_L_A * Cos[len3A];
	IlA_3th_QS_temp = IlA_3th_QS_temp + temp_test;
	IlA_3th_Qs[index_k] = temp_test;

	len3B+=24;
	if(len3B>=3600) len3B-=3600;
	temp_test = I_L_B * Sin[len3B];
	IlB_3th_DS_temp = IlB_3th_DS_temp + temp_test;
	IlB_3th_Ds[index_k] = temp_test;

	temp_test = I_L_B * Cos[len3B];
	IlB_3th_QS_temp = IlB_3th_QS_temp + temp_test;
	IlB_3th_Qs[index_k] = temp_test;

	len3C+=24;
	if(len3C>=3600) len3C-=3600;
	temp_test = I_L_C * Sin[len3C];
	IlC_3th_DS_temp = IlC_3th_DS_temp + temp_test;
	IlC_3th_Ds[index_k] = temp_test;

	temp_test = I_L_C * Cos[len3C];
	IlC_3th_QS_temp = IlC_3th_QS_temp + temp_test;
	IlC_3th_Qs[index_k] = temp_test;

/*	len3A+=24;
	if(len3A>=3600) len3A-=3600;
	temp_test=I_L_A* Sin[len3A];
	IlA_3th_DS=IlA_3th_DS+temp_test-IlA_3th_Ds[index_k];
	IlA_3th_Ds[index_k]=temp_test;

	temp_test=I_L_A* Cos[len3A];
	IlA_3th_QS=IlA_3th_QS+temp_test-IlA_3th_Qs[index_k];
	IlA_3th_Qs[index_k]=temp_test;*/

	temp_test = I_L_A * Sin[length_A * 5];
	IlA_5th_DS = IlA_5th_DS + temp_test - IlA_5th_Ds[index_k];
	IlA_5th_Ds[index_k] = temp_test;

	temp_test = I_L_A * Cos[length_A * 5];
	IlA_5th_QS = IlA_5th_QS + temp_test - IlA_5th_Qs[index_k];
	IlA_5th_Qs[index_k] = temp_test;

	temp_test = I_L_A * Sin[length_A * 7];
	IlA_7th_DS = IlA_7th_DS + temp_test - IlA_7th_Ds[index_k];
	IlA_7th_Ds[index_k] = temp_test;

	temp_test = I_L_A * Cos[length_A * 7];
	IlA_7th_QS = IlA_7th_QS + temp_test - IlA_7th_Qs[index_k];
	IlA_7th_Qs[index_k] = temp_test;

	/*len3B+=24;
	if(len3B>=3600) len3B-=3600;
	temp_test=I_L_B* Sin[len3B];
	IlB_3th_DS=IlB_3th_DS+temp_test-IlB_3th_Ds[index_k];
	IlB_3th_Ds[index_k]=temp_test;

	temp_test=I_L_B* Cos[len3B];
	IlB_3th_QS=IlB_3th_QS+temp_test-IlB_3th_Qs[index_k];
	IlB_3th_Qs[index_k]=temp_test;*/

	temp_test = I_L_B * Sin[length_B * 5];
	IlB_5th_DS = IlB_5th_DS + temp_test - IlB_5th_Ds[index_k];
	IlB_5th_Ds[index_k] = temp_test;

	temp_test = I_L_B * Cos[length_B * 5];
	IlB_5th_QS = IlB_5th_QS + temp_test - IlB_5th_Qs[index_k];
	IlB_5th_Qs[index_k] = temp_test;

	temp_test = I_L_B * Sin[length_B * 7];
	IlB_7th_DS = IlB_7th_DS + temp_test - IlB_7th_Ds[index_k];
	IlB_7th_Ds[index_k] = temp_test;

	temp_test = I_L_B * Cos[length_B * 7];
	IlB_7th_QS = IlB_7th_QS + temp_test - IlB_7th_Qs[index_k];
	IlB_7th_Qs[index_k] = temp_test;

	/*len3C+=24;
	if(len3C>=3600) len3C-=3600;
	temp_test=I_L_C* Sin[len3C];
	IlC_3th_DS=IlC_3th_DS+temp_test-IlC_3th_Ds[index_k];
	IlC_3th_Ds[index_k]=temp_test;

	temp_test=I_L_C* Cos[len3C];
	IlC_3th_QS=IlC_3th_QS+temp_test-IlC_3th_Qs[index_k];
	IlC_3th_Qs[index_k]=temp_test;*/

	temp_test = I_L_C * Sin[length_C * 5];
	IlC_5th_DS = IlC_5th_DS + temp_test - IlC_5th_Ds[index_k];
	IlC_5th_Ds[index_k] = temp_test;

	temp_test = I_L_C * Cos[length_C * 5];
	IlC_5th_QS = IlC_5th_QS + temp_test - IlC_5th_Qs[index_k];
	IlC_5th_Qs[index_k] = temp_test;

	temp_test = I_L_C * Sin[length_C * 7];
	IlC_7th_DS = IlC_7th_DS + temp_test - IlC_7th_Ds[index_k];
	IlC_7th_Ds[index_k] = temp_test;

	temp_test = I_L_C * Cos[length_C * 7];
	IlC_7th_QS = IlC_7th_QS + temp_test - IlC_7th_Qs[index_k];
	IlC_7th_Qs[index_k] = temp_test;

	/*if(Harmonic_flag==2)
	 {
	 temp_test=I_L_A* Sin[length_A*17];
	 IlA_17th_DS=IlA_17th_DS+temp_test-IlA_17th_Ds[index_k];
	 IlA_17th_Ds[index_k]=temp_test;
	 temp_test=I_L_A* Cos[length_A*17];
	 IlA_17th_QS=IlA_17th_QS+temp_test-IlA_17th_Qs[index_k];
	 IlA_17th_Qs[index_k]=temp_test;

	 temp_test=I_L_B* Sin[length_B*17];
	 IlB_17th_DS=IlB_17th_DS+temp_test-IlB_17th_Ds[index_k];
	 IlB_17th_Ds[index_k]=temp_test;
	 temp_test=I_L_B* Cos[length_B*17];
	 IlB_17th_QS=IlB_17th_QS+temp_test-IlB_17th_Qs[index_k];
	 IlB_17th_Qs[index_k]=temp_test;

	 temp_test=I_L_C* Sin[length_C*17];
	 IlC_17th_DS=IlC_17th_DS+temp_test-IlC_17th_Ds[index_k];
	 IlC_17th_Ds[index_k]=temp_test;
	 temp_test=I_L_C* Cos[length_C*17];
	 IlC_17th_QS=IlC_17th_QS+temp_test-IlC_17th_Qs[index_k];
	 IlC_17th_Qs[index_k]=temp_test;
	 }*/

}

void Harmonics_detection_High(void) {
	float temp_test;

	////////////电网电压电流基波计算////////
	temp_test = I_s_A * SinA;
	Is_A_DS = Is_A_DS + temp_test - Is_A_Ds[index_k];
	Is_A_Ds[index_k] = temp_test;
	temp_test = I_s_A * CosA;
	Is_A_QS = Is_A_QS + temp_test - Is_A_Qs[index_k];
	Is_A_Qs[index_k] = temp_test;
	temp_test = I_s_B * SinB;
	Is_B_DS = Is_B_DS + temp_test - Is_B_Ds[index_k];
	Is_B_Ds[index_k] = temp_test;
	temp_test = I_s_B * CosB;
	Is_B_QS = Is_B_QS + temp_test - Is_B_Qs[index_k];
	Is_B_Qs[index_k] = temp_test;
	temp_test = I_s_C * SinC;
	Is_C_DS = Is_C_DS + temp_test - Is_C_Ds[index_k];
	Is_C_Ds[index_k] = temp_test;
	temp_test = I_s_C * CosC;
	Is_C_QS = Is_C_QS + temp_test - Is_C_Qs[index_k];
	Is_C_Qs[index_k] = temp_test;
	////////////电网电压电流有效值计算////////

	temp_test = I_L_A * Sin[length_A * 9];
	IlA_9th_DS = IlA_9th_DS + temp_test - IlA_9th_Ds[index_k];
	IlA_9th_Ds[index_k] = temp_test;

	temp_test = I_L_A * Cos[length_A * 9];
	IlA_9th_QS = IlA_9th_QS + temp_test - IlA_9th_Qs[index_k];
	IlA_9th_Qs[index_k] = temp_test;

	temp_test = I_L_A * Sin[length_A * 11];
	IlA_11th_DS = IlA_11th_DS + temp_test - IlA_11th_Ds[index_k];
	IlA_11th_Ds[index_k] = temp_test;

	temp_test = I_L_A * Cos[length_A * 11];
	IlA_11th_QS = IlA_11th_QS + temp_test - IlA_11th_Qs[index_k];
	IlA_11th_Qs[index_k] = temp_test;

	temp_test = I_L_A * Sin[length_A * 13];
	IlA_13th_DS = IlA_13th_DS + temp_test - IlA_13th_Ds[index_k];
	IlA_13th_Ds[index_k] = temp_test;

	temp_test = I_L_A * Cos[length_A * 13];
	IlA_13th_QS = IlA_13th_QS + temp_test - IlA_13th_Qs[index_k];
	IlA_13th_Qs[index_k] = temp_test;

	temp_test = I_L_B * Sin[length_B * 9];
	IlB_9th_DS = IlB_9th_DS + temp_test - IlB_9th_Ds[index_k];
	IlB_9th_Ds[index_k] = temp_test;

	temp_test = I_L_B * Cos[length_B * 9];
	IlB_9th_QS = IlB_9th_QS + temp_test - IlB_9th_Qs[index_k];
	IlB_9th_Qs[index_k] = temp_test;

	temp_test = I_L_B * Sin[length_B * 11];
	IlB_11th_DS = IlB_11th_DS + temp_test - IlB_11th_Ds[index_k];
	IlB_11th_Ds[index_k] = temp_test;

	temp_test = I_L_B * Cos[length_B * 11];
	IlB_11th_QS = IlB_11th_QS + temp_test - IlB_11th_Qs[index_k];
	IlB_11th_Qs[index_k] = temp_test;

	temp_test = I_L_B * Sin[length_B * 13];
	IlB_13th_DS = IlB_13th_DS + temp_test - IlB_13th_Ds[index_k];
	IlB_13th_Ds[index_k] = temp_test;

	temp_test = I_L_B * Cos[length_B * 13];
	IlB_13th_QS = IlB_13th_QS + temp_test - IlB_13th_Qs[index_k];
	IlB_13th_Qs[index_k] = temp_test;

	temp_test = I_L_C * Sin[length_C * 9];
	IlC_9th_DS = IlC_9th_DS + temp_test - IlC_9th_Ds[index_k];
	IlC_9th_Ds[index_k] = temp_test;

	temp_test = I_L_C * Cos[length_C * 9];
	IlC_9th_QS = IlC_9th_QS + temp_test - IlC_9th_Qs[index_k];
	IlC_9th_Qs[index_k] = temp_test;

	temp_test = I_L_C * Sin[length_C * 11];
	IlC_11th_DS = IlC_11th_DS + temp_test - IlC_11th_Ds[index_k];
	IlC_11th_Ds[index_k] = temp_test;

	temp_test = I_L_C * Cos[length_C * 11];
	IlC_11th_QS = IlC_11th_QS + temp_test - IlC_11th_Qs[index_k];
	IlC_11th_Qs[index_k] = temp_test;

	temp_test = I_L_C * Sin[length_C * 13];
	IlC_13th_DS = IlC_13th_DS + temp_test - IlC_13th_Ds[index_k];
	IlC_13th_Ds[index_k] = temp_test;

	temp_test = I_L_C * Cos[length_C * 13];
	IlC_13th_QS = IlC_13th_QS + temp_test - IlC_13th_Qs[index_k];
	IlC_13th_Qs[index_k] = temp_test;

	/*if(Harmonic_flag==2)
	 {
	 temp_test=I_L_A* Sin[length_A*19];
	 IlA_19th_DS=IlA_19th_DS+temp_test-IlA_19th_Ds[index_k];
	 IlA_19th_Ds[index_k]=temp_test;
	 temp_test=I_L_A* Cos[length_A*19];
	 IlA_19th_QS=IlA_19th_QS+temp_test-IlA_19th_Qs[index_k];
	 IlA_19th_Qs[index_k]=temp_test;

	 temp_test=I_L_B* Sin[length_B*19];
	 IlB_19th_DS=IlB_19th_DS+temp_test-IlB_19th_Ds[index_k];
	 IlB_19th_Ds[index_k]=temp_test;
	 temp_test=I_L_B* Cos[length_B*19];
	 IlB_19th_QS=IlB_19th_QS+temp_test-IlB_19th_Qs[index_k];
	 IlB_19th_Qs[index_k]=temp_test;

	 temp_test=I_L_C* Sin[length_C*19];
	 IlC_19th_DS=IlC_19th_DS+temp_test-IlC_19th_Ds[index_k];
	 IlC_19th_Ds[index_k]=temp_test;
	 temp_test=I_L_C* Cos[length_C*19];
	 IlC_19th_QS=IlC_19th_QS+temp_test-IlC_19th_Qs[index_k];
	 IlC_19th_Qs[index_k]=temp_test;
	 }*/
}

//=========================================================================================================
// No more.
//=========================================================================================================
