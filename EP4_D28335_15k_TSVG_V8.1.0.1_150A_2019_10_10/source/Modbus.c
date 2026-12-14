#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "DSP2833x_Device.h"     
#include "DSP2833x_Examples.h"   
#include "function.h"
#include "IQmathLib.h"
#include "Dwin.h" 
#include "lib_flash_sst39lf800a.h"

/////////////MODBUS参数//////////////
extern void delay(unsigned int dly);
void Modbus_Rxd(void);
void Modbus_TxdW(void);
void Modbus_TxdR(void);
void scib_xmit(unsigned int);
void RxCRC(unsigned char x);
void TxCRC(unsigned char x);
#pragma CODE_SECTION(Modbus_Rxd,"Ex_Ram");  
#pragma CODE_SECTION(Modbus_TxdW,"Ex_Ram");  
#pragma CODE_SECTION(Modbus_TxdR,"Ex_Ram");  
#pragma CODE_SECTION(scib_xmit,"Ex_Ram"); 
#pragma CODE_SECTION(RxCRC,"Ex_Ram");   
#pragma CODE_SECTION(TxCRC,"Ex_Ram");   

extern UART_TxRx UART_Rx;
extern UART_TxRx UART_Tx; 
extern RamData Harm_select,Harm_selection; 
extern Harmonic_thx Harmonic;

extern float Us_A_rms,Us_B_rms,Us_C_rms;

extern unsigned int index_i;
extern unsigned int Receive_On;
extern unsigned int ModbusRxdStates;
extern unsigned int	Modbus_Receive[N];
extern unsigned int	UART0_Txbuf[N];
extern unsigned int System_Address; 

unsigned int Byte_NUM;
unsigned int count_start;
unsigned int count_end;  
unsigned int DATA_Address;
unsigned int Modbus_TxdW_Enable=0;
unsigned int Modbus_TxdR_Enable=0;

const unsigned char CRCLo[256]={ 
    0x00,0xc0,0xc1,0x01,0xc3,0x03,0x02,0xc2,0xc6,0x06,0x07,0xc7,0x05,0xc5,0xc4,0x04,
    0xcc,0x0c,0x0d,0xcd,0x0f,0xcf,0xce,0x0e,0x0a,0xca,0xcb,0x0b,0xc9,0x09,0x08,0xc8,
    0xd8,0x18,0x19,0xd9,0x1b,0xdb,0xda,0x1a,0x1e,0xde,0xdf,0x1f,0xdd,0x1d,0x1c,0xdc,
    0x14,0xd4,0xd5,0x15,0xd7,0x17,0x16,0xd6,0xd2,0x12,0x13,0xd3,0x11,0xd1,0xd0,0x10,
    0xf0,0x30,0x31,0xf1,0x33,0xf3,0xf2,0x32,0x36,0xf6,0xf7,0x37,0xf5,0x35,0x34,0xf4,
    0x3c,0xfc,0xfd,0x3d,0xff,0x3f,0x3e,0xfe,0xfa,0x3a,0x3b,0xfb,0x39,0xf9,0xf8,0x38,
    0x28,0xe8,0xe9,0x29,0xeb,0x2b,0x2a,0xea,0xee,0x2e,0x2f,0xef,0x2d,0xed,0xec,0x2c,
    0xe4,0x24,0x25,0xe5,0x27,0xe7,0xe6,0x26,0x22,0xe2,0xe3,0x23,0xe1,0x21,0x20,0xe0,
    0xa0,0x60,0x61,0xa1,0x63,0xa3,0xa2,0x62,0x66,0xa6,0xa7,0x67,0xa5,0x65,0x64,0xa4,
    0x6c,0xac,0xad,0x6d,0xaf,0x6f,0x6e,0xae,0xaa,0x6a,0x6b,0xab,0x69,0xa9,0xa8,0x68,
    0x78,0xb8,0xb9,0x79,0xbb,0x7b,0x7a,0xba,0xbe,0x7e,0x7f,0xbf,0x7d,0xbd,0xbc,0x7c,
    0xb4,0x74,0x75,0xb5,0x77,0xb7,0xb6,0x76,0x72,0xb2,0xb3,0x73,0xb1,0x71,0x70,0xb0,
    0x50,0x90,0x91,0x51,0x93,0x53,0x52,0x92,0x96,0x56,0x57,0x97,0x55,0x95,0x94,0x54,
    0x9c,0x5c,0x5d,0x9d,0x5f,0x9f,0x9e,0x5e,0x5a,0x9a,0x9b,0x5b,0x99,0x59,0x58,0x98,
    0x88,0x48,0x49,0x89,0x4b,0x8b,0x8a,0x4a,0x4e,0x8e,0x8f,0x4f,0x8d,0x4d,0x4c,0x8c,
    0x44,0x84,0x85,0x45,0x87,0x47,0x46,0x86,0x82,0x42,0x43,0x83,0x41,0x81,0x80,0x40
};

const unsigned char CRCHi[256]={ 
    0x00,0xC1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,
    0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,
    0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40,0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,
    0x00,0xc1,0x81,0x40,0x01,0xc0,0x80,0x41,0x01,0xc0,0x80,0x41,0x00,0xc1,0x81,0x40
};
#pragma DATA_SECTION(CRCLo, "Ex_Ram");
#pragma DATA_SECTION(CRCHi, "Ex_Ram");  
/////////////MODBUS参数////////////// 

/////////////设置参数//////////////
extern RamData Harm_select,Harm_selection; 

extern PI_Struct PI_Struct_Vdc;
extern PI_Struct PI_Struct_Vpn;
extern PI_Struct PI_Struct_Ica;
extern PI_Struct PI_Struct_Icb;
extern PI_Struct PI_Struct_Icc; 

int PI_Ic_Kp,PI_Vpn_Kp;

extern unsigned int IGBT_ref;
extern unsigned int PEAK_limit2_K;
extern unsigned int IC_kp_ref;
extern unsigned int kr_ref;
extern unsigned int PR_ENABLE;

extern float PEAK_limit2_REF;
extern float PEAK_limit2;
extern float kr; 

extern int CT_A,CT_B,CT_C;
extern int DEVICE_CT;	

extern float PFc_ref;
extern float IQ_PFC;
extern float React_ref;
extern float inv_module; 
extern float module_Gain;   
extern float Percentage;

extern unsigned int Auto_Start;
extern unsigned int Moudle_All;
extern unsigned int CT_mode;					
extern unsigned int Command_key;
extern unsigned int Harmonic_flag;
extern unsigned int SEL_P;
extern unsigned int SEL_Q; 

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
/////////////设置参数//////////////

///////////////电容参数////////////////
extern union TSC_Select TSC_Select; 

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
///////////////电容参数////////////////

void Modbus_Rxd(void)
{
	if((Modbus_Receive[0]==System_Address)||(Modbus_Receive[0]==0xFF))
	{
       UART_Rx.CRCH=0xFF;
       UART_Rx.CRCL=0xFF;
       RxCRC(Modbus_Receive[0]);

	   if((Modbus_Receive[1]==0x03)||(Modbus_Receive[1]==0x06))
	   {	  
		  UART_Rx.FunctionCode=Modbus_Receive[1];				 
		  RxCRC(UART_Rx.FunctionCode);			  	

		  UART_Rx.AddressH=Modbus_Receive[2];
		  RxCRC(UART_Rx.AddressH);	

		  UART_Rx.AddressL=Modbus_Receive[3];		  
		  RxCRC(UART_Rx.AddressL);		
		  UART_Rx.Address=UART_Rx.AddressH*256+UART_Rx.AddressL;

		  switch(UART_Rx.FunctionCode)
		  {
		    case 0x03:
					  UART_Rx.NumberH=Modbus_Receive[4];
					  RxCRC(UART_Rx.NumberH);		
					  UART_Rx.NumberL=Modbus_Receive[5];
					  RxCRC(UART_Rx.NumberL);	
					  UART_Rx.Number=UART_Rx.NumberH*256+UART_Rx.NumberL;
					  break;
			case 0x06:			
					  UART_Rx.DATAByteH=Modbus_Receive[4];
					  RxCRC(UART_Rx.DATAByteH);	
					  UART_Rx.DATAByteL=Modbus_Receive[5];
					  RxCRC(UART_Rx.DATAByteL);	
					  UART_Rx.DATAByte=UART_Rx.DATAByteH*256+UART_Rx.DATAByteL;
					  DATA_Address=UART_Rx.Address;
					  break;

			default:break;
		  }
			
		  if((Modbus_Receive[6]==UART_Rx.CRCH)&(Modbus_Receive[7]==UART_Rx.CRCL))
		  {
			 switch(UART_Rx.FunctionCode)
			 {
				case 03:
                        if(Modbus_Receive[0]==System_Address)
                        { 
                          Modbus_TxdR_Enable=1;
						}
						break;
				case 06:
						if((Modbus_Receive[0]==System_Address)||(Modbus_Receive[0]==0xFF))
						{ 
						  Modbus_TxdW_Enable=1;
						}
						break;
				default: break;
             } 
          } 
        }		
	}
}		

void Modbus_TxdR(void)
{
	unsigned int count;

	Byte_NUM=UART_Rx.Number*2;
	count_start=(UART_Rx.Address-1)*2;
    count_end=Byte_NUM+count_start;

	UART_Tx.CRCH=0xFF;
	UART_Tx.CRCL=0xFF;

	scib_xmit(System_Address);
	delay(2);
	TxCRC(System_Address);
	scib_xmit(UART_Rx.FunctionCode);
	delay(2);
	TxCRC(UART_Rx.FunctionCode);
	scib_xmit(Byte_NUM);
	delay(3);
	TxCRC(Byte_NUM);

	for(count=count_start;count<count_end;count++)
	{
		while (ScibRegs.SCIFFTX.bit.TXFFST != 0) {}
		scib_xmit(UART0_Txbuf[count]);
	 	TxCRC(UART0_Txbuf[count]);
	}
	scib_xmit(UART_Tx.CRCH);	
	delay(2);
	scib_xmit(UART_Tx.CRCL);	
} 

void Modbus_TxdW(void)
{ 
   switch(DATA_Address)
   {
		case 0x64://ON-OFF键	
        {
			if(UART_Rx.DATAByte==1)
			{Command_key=2;}
			else
			{Command_key=0;}      
         	break;
		}
		case 0x65://复位键
		{
	    	if(UART_Rx.DATAByte==1)
			{Command_key=1;}   
         	break;
	  	}
		case 0x66://手动自动
		{
	    	if(UART_Rx.DATAByte==1)
			{ Auto_Start=1;}
			else
			{ Auto_Start=0;}
			flash_sst39_sector_flash_erased(SectorNum_Auto_Start);
			flash_sst39_write(SectorNum_Auto_Start,0,UART_Rx.DATAByte);   
         	break;
	  	}
		case 0x67://闭环模式
		{
			if(UART_Rx.DATAByte==1)
			{ CT_mode=1;}
			else
			{ CT_mode=0;}
			flash_sst39_sector_flash_erased(SectorNum_CTM);
			flash_sst39_write(SectorNum_CTM,0,CT_mode);
			break;
		}
		case 0x68://开环模式
		{
	        if(UART_Rx.DATAByte==1)
			{ CT_mode=0;}
			else
			{ CT_mode=1;}
			flash_sst39_sector_flash_erased(SectorNum_CTM);
			flash_sst39_write(SectorNum_CTM,0,CT_mode);
			break;
		}
		case 0x69://CTA设置
		{
	  		CT_A=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_CTA);
			flash_sst39_write(SectorNum_CTA,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x6A://CTB设置
		{
	  		CT_B=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_CTB);
			flash_sst39_write(SectorNum_CTB,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x6B://CTC设置
		{
	  		CT_C=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_CTC);
			flash_sst39_write(SectorNum_CTC,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x6C://设备CT设置
		{
	  		DEVICE_CT=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_DEVICE_CT);
			flash_sst39_write(SectorNum_DEVICE_CT,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x6D://设备容量
		{
            Moudle_All=(int)UART_Rx.DATAByte;
			inv_module=RMS_limit1/Moudle_All;
			if(inv_module>1)inv_module=1;
	        module_Gain=Moudle_All/RMS_limit1;

			flash_sst39_sector_flash_erased(SectorNum_All);
			flash_sst39_write(SectorNum_All,0,UART_Rx.DATAByte);
			break;
		}
		case 0x6E://补偿率
		{
	  		RUN_Ratio=(int)UART_Rx.DATAByte;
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
			flash_sst39_sector_flash_erased(SectorNum_RUN_Ratio);
			flash_sst39_write(SectorNum_RUN_Ratio,0,UART_Rx.DATAByte);
			break;
		}
		case 0x6F://功率因数设置
		{
			PFc_ref=(int)UART_Rx.DATAByte;
			if(PFc_ref>=100)	{PFc_ref=100;}
			if(PFc_ref<=-100)	{PFc_ref=-100;}
 			if(PFc_ref!=0)
			{IQ_PFC=-sqrt(10000-PFc_ref*PFc_ref)/PFc_ref;}
			else
			{IQ_PFC=0;}

			flash_sst39_sector_flash_erased(SectorNum_PF);
			flash_sst39_write(SectorNum_PF,0,UART_Rx.DATAByte);
			break;
		}
		case 0x70://无功设定
		{
			React_ref=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_Ref);
			flash_sst39_write(SectorNum_Ref,0,UART_Rx.DATAByte);
			break;
		}
		case 0x71://补偿模式
		{
			Harmonic_flag=(int)UART_Rx.DATAByte;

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

			flash_sst39_sector_flash_erased(SectorNum_RUN);
			flash_sst39_write(SectorNum_RUN,0,Harmonic_flag);
			break;
		}
		case 0x72://补偿次数选择--3次
		{
			Harmonic.thx3=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx3);
			flash_sst39_write(SectorNum_thx3,0,UART_Rx.DATAByte);
			break;
		}
		case 0x73://补偿次数选择--5次
		{
			Harmonic.thx5=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx5);
			flash_sst39_write(SectorNum_thx5,0,UART_Rx.DATAByte);
			break;
		}
		case 0x74://补偿次数选择--7次
		{
			Harmonic.thx7=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx7);
			flash_sst39_write(SectorNum_thx7,0,UART_Rx.DATAByte);
			break;
		}
		case 0x75://补偿次数选择--9次
		{
			Harmonic.thx9=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx9);
			flash_sst39_write(SectorNum_thx9,0,UART_Rx.DATAByte);
			break;
		}
		case 0x76://补偿次数选择--11次
		{
			Harmonic.thx11=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx11);
			flash_sst39_write(SectorNum_thx11,0,UART_Rx.DATAByte);
			break;
		}
		case 0x77://补偿次数选择--13次
		{
			Harmonic.thx13=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx13);
			flash_sst39_write(SectorNum_thx13,0,UART_Rx.DATAByte);
			break;
		}
		case 0x78://补偿次数选择--15次
		{
			Harmonic.thx15=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx15);
			flash_sst39_write(SectorNum_thx15,0,UART_Rx.DATAByte);
			break;
		}
		case 0x79://补偿次数选择--17次
		{
			Harmonic.thx17=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx17);
			flash_sst39_write(SectorNum_thx17,0,UART_Rx.DATAByte);
			break;
		}
	    case 0x7A://补偿次数选择--19次
		{
			Harmonic.thx19=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx19);
			flash_sst39_write(SectorNum_thx19,0,UART_Rx.DATAByte);
			break;
		}
		case 0x7B://补偿次数选择--21次
		{
			Harmonic.thx21=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx21);
			flash_sst39_write(SectorNum_thx21,0,UART_Rx.DATAByte);
			break;
		}
		case 0x7C://补偿次数选择--23次
		{
			Harmonic.thx23=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx23);
			flash_sst39_write(SectorNum_thx23,0,UART_Rx.DATAByte);
			break;
		}
		case 0x7D://补偿次数选择--25次
		{
			Harmonic.thx25=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx25);
			flash_sst39_write(SectorNum_thx25,0,UART_Rx.DATAByte);
			break;
		}
	    ////////0x7E-0x8A表示27次-51次保留/////////////
		case 0x8B://补偿次数选择--确认
		{
			if(UART_Rx.DATAByte==1)
			{ Harm_selection.all=Harm_select.all;}
			
		    flash_sst39_sector_flash_erased(SectorNum_Harm);
			flash_sst39_write(SectorNum_Harm,0,Harm_selection.all);
			break;
		}
		case 0x8C://补偿次数选择--取消
		{
			if(UART_Rx.DATAByte==1)
			{ 
			  Harm_select.all=0;
			  Harm_selection.all=0;
			}

		    flash_sst39_sector_flash_erased(SectorNum_Harm);
			flash_sst39_write(SectorNum_Harm,0,Harm_selection.all);
			break;
		}
		case 0x8D://电网电压畸变率限值
		{
	  		TSC_Ush=UART_Rx.DATAByte;
	        if(TSC_Ush>=50)	{TSC_Ush=50;}
	        if(TSC_Ush<=0)	{TSC_Ush=20;}
			flash_sst39_sector_flash_erased(SectorNum_TSC_Ush);
			flash_sst39_write(SectorNum_TSC_Ush,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x8E://TSC共补模组数量
		{
	  		TSC_G_NUM=UART_Rx.DATAByte;
	        if(TSC_G_NUM>=10)	{TSC_G_NUM=10;}
	        if(TSC_G_NUM<=0)	{TSC_G_NUM=0;}
			////////////TSC/////////////////	      
			for(index_i=0;index_i<TSC_G_NUM;index_i++)
			{ 
			  A[index_i]=0;
			  A[index_i+TSC_G_NUM]=index_i+1;
			  B[index_i]=0;			  
			}
	        TSC_ALL_VAL=2* TSC_G_NUM-1;
 	        ////////////TSC//////////////////
			flash_sst39_sector_flash_erased(SectorNum_TSC_G_NUM);
			flash_sst39_write(SectorNum_TSC_G_NUM,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x8F://TSC共补模组容量kvar
		{
	  		TSC_G_CAP=UART_Rx.DATAByte;
	        if(TSC_G_CAP>=200)	{TSC_G_CAP=200;}
	        if(TSC_G_CAP<=0)	{TSC_G_CAP=0;}
			I_TSC_Module=_IQtoF(_IQdiv(TSC_G_CAP,Us_A_rms+Us_B_rms+Us_C_rms))*1414.2135;//TSC模组峰值电流
			flash_sst39_sector_flash_erased(SectorNum_TSC_G_CAP);
			flash_sst39_write(SectorNum_TSC_G_CAP,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x90://TSC投切间隔时间设定ms
		{
	  		TSC_TIME=UART_Rx.DATAByte;
			if(TSC_TIME>=10000)	{TSC_TIME=10000;}
	        if(TSC_TIME<=0)	{TSC_TIME=0;}
			TSC_TIME1=(long int)TSC_TIME*15;
			flash_sst39_sector_flash_erased(SectorNum_TSC_TIME);
			flash_sst39_write(SectorNum_TSC_TIME,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x91://过压保护值
		{
	  		TSC_Umax=UART_Rx.DATAByte;
			if(TSC_Umax<=245)	{TSC_Umax=245;}
	        if(TSC_Umax>=265)	{TSC_Umax=265;}
			flash_sst39_sector_flash_erased(SectorNum_TSC_Umax);
			flash_sst39_write(SectorNum_TSC_Umax,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x92://欠压保护值
		{
	  		TSC_Umin=UART_Rx.DATAByte;
			if(TSC_Umin<=176)	{TSC_Umin=176;} 
			if(TSC_Umin>=210)	{TSC_Umin=210;} 
			flash_sst39_sector_flash_erased(SectorNum_TSC_Umin);
			flash_sst39_write(SectorNum_TSC_Umin,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x93://TSC手自动模式：0手动,1自动
		{
	  		TSC_MAN_RUN=(int)UART_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_TSC_MAN);
			flash_sst39_write(SectorNum_TSC_MAN,0,UART_Rx.DATAByte);
			break;
      	}
		case 0x94://TSC手动模式第1组
		{
	  		TSC_Select.bit.Module1=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x95://TSC手动模式第2组
		{
	  		TSC_Select.bit.Module2=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x96://TSC手动模式第3组
		{
	  		TSC_Select.bit.Module3=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x97://TSC手动模式第4组
		{
	  		TSC_Select.bit.Module4=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x98://TSC手动模式第5组
		{
	  		TSC_Select.bit.Module5=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x99://TSC手动模式第6组
		{
	  		TSC_Select.bit.Module6=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x9A://TSC手动模式第7组
		{
	  		TSC_Select.bit.Module7=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x9B://TSC手动模式第8组
		{
	  		TSC_Select.bit.Module8=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x9C://TSC手动模式第9组
		{
	  		TSC_Select.bit.Module9=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x9D://TSC手动模式第10组
		{
	  		TSC_Select.bit.Module10=(int)UART_Rx.DATAByte;
 	        break;
      	}	
      	case 0x9E://TSC手动模式第11组
		{
	  		TSC_Select.bit.Module11=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0x9F://TSC手动模式第12组
		{
	  		TSC_Select.bit.Module12=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0xA0://TSC手动模式第13组
		{
	  		TSC_Select.bit.Module13=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0xA1://TSC手动模式第14组
		{
	  		TSC_Select.bit.Module14=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0xA2://TSC手动模式第15组
		{
	  		TSC_Select.bit.Module15=(int)UART_Rx.DATAByte;
			break;
      	}
		case 0xA3://TSC手动模式第16组
		{
	  		TSC_Select.bit.Module16=(int)UART_Rx.DATAByte;
 	        break;
      	}
        case 0xA4://IGBT温度保护设置80-120℃
		{
	  		IGBT_ref=(int)UART_Rx.DATAByte;
			if((IGBT_ref>120)|(IGBT_ref<80))
	        { IGBT_ref=100;}
			flash_sst39_sector_flash_erased(SectorNum_IGBT_REF);
			flash_sst39_write(SectorNum_IGBT_REF,0,IGBT_ref);
			break;
      	}
		case 0xA5://电流峰值一次保护设置0.80-1.20
		{
	  		PEAK_limit2_K=(int)UART_Rx.DATAByte;
			if((PEAK_limit2_K>100)|(PEAK_limit2_K<80))
	        { PEAK_limit2_K=100;}
			flash_sst39_sector_flash_erased(SectorNum_IC_peak);
			flash_sst39_write(SectorNum_IC_peak,0,PEAK_limit2_K);
			PEAK_limit2_REF=PEAK_limit2_K*0.01*PEAK_limit2;
			break;
      	}
		case 0xA6://电流环kp设置0.40-1.50
		{
	  		IC_kp_ref=(int)UART_Rx.DATAByte;
			if((IC_kp_ref>150)|(IC_kp_ref<40))
	        { IC_kp_ref=60;}

			flash_sst39_sector_flash_erased(SectorNum_Ic_kp);
			flash_sst39_write(SectorNum_Ic_kp,0,IC_kp_ref);
            PI_Struct_Ica.kp=IC_kp_ref*0.01;
			PI_Struct_Icb.kp=PI_Struct_Ica.kp;
			PI_Struct_Icc.kp=PI_Struct_Ica.kp;
			break;
      	}
		case 0xA7://重复控制Kr设置0.80-1.00
		{
	  		kr_ref=(int)UART_Rx.DATAByte;
			if((kr_ref>100)|(kr_ref<80))
	        { kr_ref=90;}

			flash_sst39_sector_flash_erased(SectorNum_Kr);
			flash_sst39_write(SectorNum_Kr,0,kr_ref);
            kr=kr_ref*0.01;
			break;
      	}
		case 0xA8://比例谐振控制使能 0/1
		{
	  		if(UART_Rx.DATAByte==1)
			{ PR_ENABLE=1;}
			else
			{ PR_ENABLE=0;}

			flash_sst39_sector_flash_erased(SectorNum_PR);
			flash_sst39_write(SectorNum_PR,0,PR_ENABLE);

			break;
      	}
		default:break; 
	}
}   

void scib_xmit(unsigned int a)
{
    ScibRegs.SCITXBUF=a;
}

void RxCRC(unsigned char Data)
{	
	unsigned char Index;

	Index = UART_Rx.CRCH ^ Data;
	UART_Rx.CRCH=UART_Rx.CRCL^CRCHi[Index];
	UART_Rx.CRCL=CRCLo[Index];
}

void TxCRC(unsigned char Data)
{	
	unsigned char Index;

	Index = UART_Tx.CRCH ^ Data;
	UART_Tx.CRCH=UART_Tx.CRCL^CRCHi[Index];
	UART_Tx.CRCL=CRCLo[Index];
}
//=========================================================================================================
// No more.
//=========================================================================================================
