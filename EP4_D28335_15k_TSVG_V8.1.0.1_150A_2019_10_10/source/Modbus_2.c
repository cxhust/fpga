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
extern void RxCRC(unsigned char x);
extern void TxCRC(unsigned char x); 

void Modbus_2_Rxd(void);
void Modbus_2_TxdW(void);
void Modbus_2_TxdR(void);
void scic_xmit(unsigned int);
#pragma CODE_SECTION(Modbus_2_Rxd,"Ex_Ram");  
#pragma CODE_SECTION(Modbus_2_TxdW,"Ex_Ram");  
#pragma CODE_SECTION(Modbus_2_TxdR,"Ex_Ram");  
#pragma CODE_SECTION(scic_xmit,"Ex_Ram");   

extern UART_TxRx UART2_Rx;
extern UART_TxRx UART2_Tx;
extern RamData Harm_select,Harm_selection; 
extern Harmonic_thx Harmonic;

extern float Us_A_rms,Us_B_rms,Us_C_rms;

extern unsigned int index_i;
extern unsigned int Receive_2_On;
extern unsigned int ModbusRxdStates;
extern unsigned int	Modbus_2_Receive[8];
extern unsigned int	UART0_Txbuf[N];
extern unsigned int System_Address; 

extern unsigned int Byte_NUM;
extern unsigned int count_start;
extern unsigned int count_end;  

unsigned int Modbus_2_TxdW_Enable=0;
unsigned int Modbus_2_TxdR_Enable=0;

/////////////设置参数//////////////
extern RamData Harm_select,Harm_selection; 

extern PI_Struct PI_Struct_Vdc;
extern PI_Struct PI_Struct_Vpn;
extern PI_Struct PI_Struct_Ica;
extern PI_Struct PI_Struct_Icb;
extern PI_Struct PI_Struct_Icc; 

extern int PI_Ic_Kp,PI_Vpn_Kp;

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

void Modbus_2_TxdR2(void);
void Rx2CRC(unsigned char x);
void Tx2CRC(unsigned char x);
#pragma CODE_SECTION(Rx2CRC,"Ex_Ram");   
#pragma CODE_SECTION(Tx2CRC,"Ex_Ram"); 
#pragma CODE_SECTION(Modbus_2_TxdR2,"Ex_Ram"); 

extern const unsigned char CRCHi[256];
extern const unsigned char CRCLo[256];

void Modbus_2_Rxd(void)
{
	//if((Modbus_2_Receive[0]==System_Address)||(Modbus_2_Receive[0]==0xFF))
	if(Modbus_2_Receive[0]==System_Address)
	{
       UART2_Rx.CRCH=0xFF;
       UART2_Rx.CRCL=0xFF;
       Rx2CRC(Modbus_2_Receive[0]);

	   if((Modbus_2_Receive[1]==0x03)||(Modbus_2_Receive[1]==0x06))
	   {	  
		  UART2_Rx.FunctionCode=Modbus_2_Receive[1];				 
		  Rx2CRC(UART2_Rx.FunctionCode);			  	

		  UART2_Rx.AddressH=Modbus_2_Receive[2];
		  Rx2CRC(UART2_Rx.AddressH);	

		  UART2_Rx.AddressL=Modbus_2_Receive[3];		  
		  Rx2CRC(UART2_Rx.AddressL);		
		  UART2_Rx.Address=UART2_Rx.AddressH*256+UART2_Rx.AddressL;

		  switch(UART2_Rx.FunctionCode)
		  {
		    case 0x03:
					  UART2_Rx.NumberH=Modbus_2_Receive[4];
					  Rx2CRC(UART2_Rx.NumberH);		
					  UART2_Rx.NumberL=Modbus_2_Receive[5];
					  Rx2CRC(UART2_Rx.NumberL);	
					  UART2_Rx.Number=UART2_Rx.NumberH*256+UART2_Rx.NumberL;
					  break;
			case 0x06:			
					  UART2_Rx.DATAByteH=Modbus_2_Receive[4];
					  Rx2CRC(UART2_Rx.DATAByteH);	
					  UART2_Rx.DATAByteL=Modbus_2_Receive[5];
					  Rx2CRC(UART2_Rx.DATAByteL);	
					  UART2_Rx.DATAByte=UART2_Rx.DATAByteH*256+UART2_Rx.DATAByteL;
					  break;

			default:break;
		  }
			
		  if((Modbus_2_Receive[6]==UART2_Rx.CRCH)&(Modbus_2_Receive[7]==UART2_Rx.CRCL))
		  {
			 switch(UART2_Rx.FunctionCode)
			 {
				case 03:
                        if(Modbus_2_Receive[0]==System_Address)
                        { 
                          Modbus_2_TxdR_Enable=1;
						}
						break;
				case 06:
					//	if((Modbus_2_Receive[0]==System_Address)||(Modbus_2_Receive[0]==0xFF))
						if(Modbus_2_Receive[0]==System_Address)
						{ 
						  Modbus_2_TxdW_Enable=1;
						}
						break;
				default: break;
             } 
          } 
        }		
	}
}		

void Modbus_2_TxdR(void)
{
	unsigned int count;

	Byte_NUM=UART2_Rx.Number*2;
	count_start=(UART2_Rx.Address-1)*2;
    count_end=Byte_NUM+count_start;

	UART2_Tx.CRCH=0xFF;
	UART2_Tx.CRCL=0xFF;

	scic_xmit(System_Address);
	delay(2);
	Tx2CRC(System_Address);
	scic_xmit(UART2_Rx.FunctionCode);
	delay(2);
	Tx2CRC(UART2_Rx.FunctionCode);
	scic_xmit(Byte_NUM);
	delay(3);
	Tx2CRC(Byte_NUM);

	for(count=count_start;count<count_end;count++)
	{
		while (ScicRegs.SCIFFTX.bit.TXFFST != 0) {}
		scic_xmit(UART0_Txbuf[count]);
	 	Tx2CRC(UART0_Txbuf[count]);
	}
	scic_xmit(UART2_Tx.CRCH);	
	delay(2);
	scic_xmit(UART2_Tx.CRCL);	
} 

void Modbus_2_TxdW(void)
{ 
   switch(UART2_Rx.Address)
   {
		case 0x64://ON-OFF键	
        {
			if(UART2_Rx.DATAByte==1)
			{Command_key=2;}
			else
			{Command_key=0;}      
         	break;
		}
		case 0x65://复位键
		{
	    	if(UART2_Rx.DATAByte==1)
			{Command_key=1;}   
         	break;
	  	}
		case 0x66://手动自动
		{
	    	if(UART2_Rx.DATAByte==1)
			{ Auto_Start=1;}
			else
			{ Auto_Start=0;}
			flash_sst39_sector_flash_erased(SectorNum_Auto_Start);
			flash_sst39_write(SectorNum_Auto_Start,0,UART2_Rx.DATAByte);   
         	break;
	  	}
		case 0x67://闭环模式
		{
			if(UART2_Rx.DATAByte==1)
			{ CT_mode=1;}
			else
			{ CT_mode=0;}
			flash_sst39_sector_flash_erased(SectorNum_CTM);
			flash_sst39_write(SectorNum_CTM,0,CT_mode);
			break;
		}
		case 0x68://开环模式
		{
	        if(UART2_Rx.DATAByte==1)
			{ CT_mode=0;}
			else
			{ CT_mode=1;}
			flash_sst39_sector_flash_erased(SectorNum_CTM);
			flash_sst39_write(SectorNum_CTM,0,CT_mode);
			break;
		}
		case 0x69://CTA设置
		{
	  		CT_A=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_CTA);
			flash_sst39_write(SectorNum_CTA,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x6A://CTB设置
		{
	  		CT_B=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_CTB);
			flash_sst39_write(SectorNum_CTB,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x6B://CTC设置
		{
	  		CT_C=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_CTC);
			flash_sst39_write(SectorNum_CTC,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x6C://设备CT设置
		{
	  		DEVICE_CT=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_DEVICE_CT);
			flash_sst39_write(SectorNum_DEVICE_CT,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x6D://设备容量
		{
            Moudle_All=(int)UART2_Rx.DATAByte;
			inv_module=RMS_limit1/Moudle_All;
			if(inv_module>1)inv_module=1;
	        module_Gain=Moudle_All/RMS_limit1;

			flash_sst39_sector_flash_erased(SectorNum_All);
			flash_sst39_write(SectorNum_All,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x6E://补偿率
		{
	  		RUN_Ratio=(int)UART2_Rx.DATAByte;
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
			flash_sst39_write(SectorNum_RUN_Ratio,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x6F://功率因数设置
		{
			PFc_ref=(int)UART2_Rx.DATAByte;
			if(PFc_ref>=100)	{PFc_ref=100;}
			if(PFc_ref<=-100)	{PFc_ref=-100;}
 			if(PFc_ref!=0)
			{IQ_PFC=-sqrt(10000-PFc_ref*PFc_ref)/PFc_ref;}
			else
			{IQ_PFC=0;}

			flash_sst39_sector_flash_erased(SectorNum_PF);
			flash_sst39_write(SectorNum_PF,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x70://无功设定
		{
			React_ref=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_Ref);
			flash_sst39_write(SectorNum_Ref,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x71://补偿模式
		{
			Harmonic_flag=(int)UART2_Rx.DATAByte;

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
			Harmonic.thx3=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx3);
			flash_sst39_write(SectorNum_thx3,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x73://补偿次数选择--5次
		{
			Harmonic.thx5=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx5);
			flash_sst39_write(SectorNum_thx5,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x74://补偿次数选择--7次
		{
			Harmonic.thx7=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx7);
			flash_sst39_write(SectorNum_thx7,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x75://补偿次数选择--9次
		{
			Harmonic.thx9=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx9);
			flash_sst39_write(SectorNum_thx9,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x76://补偿次数选择--11次
		{
			Harmonic.thx11=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx11);
			flash_sst39_write(SectorNum_thx11,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x77://补偿次数选择--13次
		{
			Harmonic.thx13=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx13);
			flash_sst39_write(SectorNum_thx13,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x78://补偿次数选择--15次
		{
			Harmonic.thx15=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx15);
			flash_sst39_write(SectorNum_thx15,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x79://补偿次数选择--17次
		{
			Harmonic.thx17=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx17);
			flash_sst39_write(SectorNum_thx17,0,UART2_Rx.DATAByte);
			break;
		}
	    case 0x7A://补偿次数选择--19次
		{
			Harmonic.thx19=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx19);
			flash_sst39_write(SectorNum_thx19,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x7B://补偿次数选择--21次
		{
			Harmonic.thx21=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx21);
			flash_sst39_write(SectorNum_thx21,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x7C://补偿次数选择--23次
		{
			Harmonic.thx23=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx23);
			flash_sst39_write(SectorNum_thx23,0,UART2_Rx.DATAByte);
			break;
		}
		case 0x7D://补偿次数选择--25次
		{
			Harmonic.thx25=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_thx25);
			flash_sst39_write(SectorNum_thx25,0,UART2_Rx.DATAByte);
			break;
		}
	    ////////0x7E-0x8A表示27次-51次保留/////////////
		case 0x8B://补偿次数选择--确认
		{		
			if(UART2_Rx.DATAByte==1)
			{ Harm_selection.all=Harm_select.all;}
		    flash_sst39_sector_flash_erased(SectorNum_Harm);
			flash_sst39_write(SectorNum_Harm,0,Harm_selection.all);
			break;
		}
		case 0x8C://补偿次数选择--取消
		{
			if(UART2_Rx.DATAByte==1)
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
	  		TSC_Ush=UART2_Rx.DATAByte;
	        if(TSC_Ush>=50)	{TSC_Ush=50;}
	        if(TSC_Ush<=0)	{TSC_Ush=20;}
			flash_sst39_sector_flash_erased(SectorNum_TSC_Ush);
			flash_sst39_write(SectorNum_TSC_Ush,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x8E://TSC共补模组数量
		{
	  		TSC_G_NUM=UART2_Rx.DATAByte;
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
			flash_sst39_write(SectorNum_TSC_G_NUM,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x8F://TSC共补模组容量kvar
		{
	  		TSC_G_CAP=UART2_Rx.DATAByte;
	        if(TSC_G_CAP>=200)	{TSC_G_CAP=200;}
	        if(TSC_G_CAP<=0)	{TSC_G_CAP=0;}
			I_TSC_Module=_IQtoF(_IQdiv(TSC_G_CAP,Us_A_rms+Us_B_rms+Us_C_rms))*1414.2135;//TSC模组峰值电流
			flash_sst39_sector_flash_erased(SectorNum_TSC_G_CAP);
			flash_sst39_write(SectorNum_TSC_G_CAP,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x90://TSC投切间隔时间设定ms
		{
	  		TSC_TIME=UART2_Rx.DATAByte;
			if(TSC_TIME>=10000)	{TSC_TIME=10000;}
	        if(TSC_TIME<=0)	{TSC_TIME=0;}
			TSC_TIME1=(long int)TSC_TIME*15;
			flash_sst39_sector_flash_erased(SectorNum_TSC_TIME);
			flash_sst39_write(SectorNum_TSC_TIME,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x91://过压保护值
		{
	  		TSC_Umax=UART2_Rx.DATAByte;
			if(TSC_Umax<=245)	{TSC_Umax=245;}
	        if(TSC_Umax>=265)	{TSC_Umax=265;}
			flash_sst39_sector_flash_erased(SectorNum_TSC_Umax);
			flash_sst39_write(SectorNum_TSC_Umax,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x92://欠压保护值
		{
	  		TSC_Umin=UART2_Rx.DATAByte;
			if(TSC_Umin<=176)	{TSC_Umin=176;} 
			if(TSC_Umin>=210)	{TSC_Umin=210;} 
			flash_sst39_sector_flash_erased(SectorNum_TSC_Umin);
			flash_sst39_write(SectorNum_TSC_Umin,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x93://TSC手自动模式：0手动,1自动
		{
	  		TSC_MAN_RUN=(int)UART2_Rx.DATAByte;
			flash_sst39_sector_flash_erased(SectorNum_TSC_MAN);
			flash_sst39_write(SectorNum_TSC_MAN,0,UART2_Rx.DATAByte);
			break;
      	}
		case 0x94://TSC手动模式第1组
		{
	  		TSC_Select.bit.Module1=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x95://TSC手动模式第2组
		{
	  		TSC_Select.bit.Module2=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x96://TSC手动模式第3组
		{
	  		TSC_Select.bit.Module3=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x97://TSC手动模式第4组
		{
	  		TSC_Select.bit.Module4=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x98://TSC手动模式第5组
		{
	  		TSC_Select.bit.Module5=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x99://TSC手动模式第6组
		{
	  		TSC_Select.bit.Module6=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x9A://TSC手动模式第7组
		{
	  		TSC_Select.bit.Module7=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x9B://TSC手动模式第8组
		{
	  		TSC_Select.bit.Module8=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x9C://TSC手动模第9组
		{
	  		TSC_Select.bit.Module9=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x9D://TSC手动模式第10组
		{
	  		TSC_Select.bit.Module10=(int)UART2_Rx.DATAByte;
 	        break;
      	}	
      	case 0x9E://TSC手动模式第11组
		{
	  		TSC_Select.bit.Module11=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0x9F://TSC手动模式第12组
		{
	  		TSC_Select.bit.Module12=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0xA0://TSC手动模式第13组
		{
	  		TSC_Select.bit.Module13=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0xA1://TSC手动模式第14组
		{
	  		TSC_Select.bit.Module14=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0xA2://TSC手动模式第15组
		{
	  		TSC_Select.bit.Module15=(int)UART2_Rx.DATAByte;
			break;
      	}
		case 0xA3://TSC手动模式第16组
		{
	  		TSC_Select.bit.Module16=(int)UART2_Rx.DATAByte;
 	        break;
      	}
      	case 0xA4://IGBT温度保护设置80-120℃
		{
	  		IGBT_ref=(int)UART2_Rx.DATAByte;
			if((IGBT_ref>120)|(IGBT_ref<80))
	        { IGBT_ref=100;}
			flash_sst39_sector_flash_erased(SectorNum_IGBT_REF);
			flash_sst39_write(SectorNum_IGBT_REF,0,IGBT_ref);
			break;
      	}
		case 0xA5://电流峰值一次保护设置0.80-1.20
		{
	  		PEAK_limit2_K=(int)UART2_Rx.DATAByte;
			if((PEAK_limit2_K>100)|(PEAK_limit2_K<80))
	        { PEAK_limit2_K=100;}
			flash_sst39_sector_flash_erased(SectorNum_IC_peak);
			flash_sst39_write(SectorNum_IC_peak,0,PEAK_limit2_K);
			PEAK_limit2_REF=PEAK_limit2_K*0.01*PEAK_limit2;
			break;
      	}
		case 0xA6://电流环kp设置0.40-1.50
		{
	  		IC_kp_ref=(int)UART2_Rx.DATAByte;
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
	  		kr_ref=(int)UART2_Rx.DATAByte;
			if((kr_ref>100)|(kr_ref<80))
	        { kr_ref=90;}

			flash_sst39_sector_flash_erased(SectorNum_Kr);
			flash_sst39_write(SectorNum_Kr,0,kr_ref);
            kr=kr_ref*0.01;
			break;
      	}
		case 0xA8://比例谐振控制使能 0/1
		{
	  		if(UART2_Rx.DATAByte==1)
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

void Modbus_2_TxdR2(void)
{
	UART2_Tx.CRCH=0xFF;
	UART2_Tx.CRCL=0xFF;

	scic_xmit(System_Address);
	delay(2);
	Tx2CRC(System_Address);
	scic_xmit(UART2_Rx.FunctionCode);
	delay(2);
	Tx2CRC(UART2_Rx.FunctionCode);

	scic_xmit(UART2_Rx.AddressH);
	delay(3);
	Tx2CRC(UART2_Rx.AddressH);
	scic_xmit(UART2_Rx.AddressL);
	delay(3);
	Tx2CRC(UART2_Rx.AddressL);

	scic_xmit(UART2_Rx.DATAByteH);
	delay(3);
	Tx2CRC(UART2_Rx.DATAByteH);
	scic_xmit(UART2_Rx.DATAByteL);
	delay(3);
	Tx2CRC(UART2_Rx.DATAByteL);

	scic_xmit(UART2_Tx.CRCH);	
	delay(2);
	scic_xmit(UART2_Tx.CRCL);	
}  

void scic_xmit(unsigned int a)
{
    ScicRegs.SCITXBUF=a;
}

void Rx2CRC(unsigned char Data)
{	
	unsigned char Index;

	Index = UART2_Rx.CRCH ^ Data;
	UART2_Rx.CRCH=UART2_Rx.CRCL^CRCHi[Index];
	UART2_Rx.CRCL=CRCLo[Index];
}

void Tx2CRC(unsigned char Data)
{	
	unsigned char Index;

	Index = UART2_Tx.CRCH ^ Data;
	UART2_Tx.CRCH=UART2_Tx.CRCL^CRCHi[Index];
	UART2_Tx.CRCL=CRCLo[Index];
}
//=========================================================================================================
// No more.
//=========================================================================================================
