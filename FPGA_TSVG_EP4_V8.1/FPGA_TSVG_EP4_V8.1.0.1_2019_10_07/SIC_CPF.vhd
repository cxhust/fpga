library ieee;
use ieee.std_logic_1164.all;
use ieee.std_logic_unsigned.all;
use ieee.std_logic_arith.all;

entity SIC_CPF is------88PIN
 port(  
 
	 ---------CLK_PIN-----------------------------	
			      clk :    in std_logic;     -----------30MHz   
	
    ---------FUNCTION_PIN-----------------------------	
			RELAYIN   :    in  std_logic; --RELAYIN
         RELAYOUT  :    out std_logic_vector(7 downto 1); --RELAYOUT
         SW        :    in  std_logic_vector(6 downto 1); --SW
			S         :    in  std_logic_vector(6 downto 1); --S
			LED       :    out std_logic_vector(4 downto 1); 
         PWM_FAULT1:    in  std_logic; --PWM_FAULT1
         PWM_RESET :    out std_logic; --PWM_RESET
         FPGA_PWM  :    out std_logic_vector(12 downto 1); --PWM_DR
			DSP_PWM   :    in  std_logic_vector(12 downto 1);
			FPGA_TSC  :    out std_logic_vector(18 downto 1); 
		
	  ---------AD7606_PIN-----------------------------
		   ADC_DA    :    in  std_logic_vector(15 downto 0); --ADC_DA
         ADC_CS   :    out std_logic_vector(1 downto 0);--ADC1_CS,ADC_CS
         ADC_RD   :    out std_logic;--ADC_RD
         ADC_RESET :    out std_logic;--ADC_RESET
         ADC_CONVST:    out std_logic;--ADC_CONVST		
		---------DSP28335_PIN-----------------------------
         TRIP1  :    in  std_logic;
			TRIP2  :    in  std_logic;   
			TRIP3  :    in  std_logic;
			TRIP4  :    in  std_logic;
			TRIP5  :    in  std_logic;
			TRIP6  :    out  std_logic;
         CAP1   :    in  std_logic;   
			CAP2   :    in  std_logic;
			CAP3   :    in  std_logic;
			CAP4   :    in  std_logic;
			CAP5   :    in  std_logic;
			CAP6   :    in  std_logic;
         PDPINTA   :    out  std_logic; --PDPINTA
			XINT1     :    out  std_logic; --TIME_15K
			
         XRD      :    in   std_logic; --XRD
         XWE     :    in   std_logic; --XWE
         XZ0CS    :    in   std_logic; --XZOCS
			XA       :    in  std_logic_vector(15 downto 0);--XA
         XDB       :    inout std_logic_vector(15 downto 0)--XDB
	  );
End SIC_CPF;

architecture RTL of SIC_CPF is

-------------------------------------------------------------------------------
	 Component PLL30_150M IS
	   PORT
	   (
		inclk0		: IN STD_LOGIC  := '0';
		c0		: OUT STD_LOGIC ;
		c1		: OUT STD_LOGIC 
	    );
    End  component PLL30_150M;
	
    Component DQ
		port(	
			    clk: in std_logic;
				   D: in std_logic;
				   Q: out std_logic				
			 );
	End component DQ;	
    
	Component Watch_Dog is
  		Port(                   
			  	  	Clk:       in std_logic;-----------3MHz        ------
		  		   F_Reset:   in std_logic;-----------Fault Reset ------
          		WD_Kick:   in std_logic;-----------Watch Dog R ------
         	   WD_Fault:  out std_logic -----------Fault Output------		 	
	   	 );
	End Component Watch_Dog;
	
---------------------------------------------------------------------------------------------------------
---------------------------------------------------------------------------------------------------------
type    RAM8_16 IS array (1 to 8) Of std_logic_vector(15 downto 0);
type    RAM8_19 IS array (0 to 7) Of std_logic_vector(18 downto 0);
type    RAM16_19 IS array (0 to 15) Of std_logic_vector(18 downto 0);

signal	         clkm:std_logic;     -----3MHz
Signal        clk_120M:std_logic;
Signal         clk_60M:std_logic;
signal	      clk_15k:std_logic;

Signal         Fault_R:std_logic;
Signal        WD_Fault:std_logic;

Signal	      PWM_Lock:std_logic;
Signal	        PWM_En:std_logic;
Signal	      PWM_En_A:std_logic;
Signal	      PWM_En_B:std_logic;
Signal	      PWM_En_C:std_logic;
Signal	        TSC_En:std_logic;
Signal	      TSC_Lock:std_logic;
Signal	    Relay_Lock:std_logic;
Signal	      Relay_En:std_logic;
		 
Signal         Fault_Data:std_logic_vector(15 downto 0);
Signal         PWM_EN_Reg:std_logic_vector(15 downto 0):=x"0000";
Signal         Relay_Reg:std_logic_vector(15 downto 0):=x"0000";
Signal         TSC_EN_Reg:std_logic_vector(15 downto 0):=x"0000";
Signal         TSC_EN_Reg1:std_logic_vector(15 downto 0):=x"0000";
Signal            ADC_Reg:std_logic_vector(15 downto 0):=x"0000";

Signal      Moudle_Number:std_logic_vector(15 downto 0);
Signal       Moudle_level:std_logic_vector(15 downto 0);
Signal   Frefuency_switch:std_logic_vector(15 downto 0);
Signal           ADDRES_S:std_logic_vector(15 downto 0);
Signal       FPGA_Version:std_logic_vector(15 downto 0);


Signal         PWM_Reg:RAM8_16;
Signal   ADC_Result_CH:RAM16_19;
Signal   ADC_Data_CH7:RAM8_16;
Begin
-----------------------------------------------------------------------------------------------------------------
----------------------------------------------PLL--------------------------------------------		        
PLL_60M_120M:Block    
		   Begin		 
		        PLL_Generation:PLL30_150M port map(clk,clk_120M,clk_60M);  
         End Block PLL_60M_120M;
          
Divide_CLK_3MHz:Process(clk)
		          variable counter:integer range 1 to 10;
		          begin
				     If clk'event and clk='1' then
						  Case counter is
							    when      1=>counter:=counter+1;   clkm<='1';    ---------3MHz --------
							    when      6=>counter:=counter+1;   clkm<='0';
							    when     10=>counter:=1;                    
							    when others=>counter:=counter+1;   
						  End case;
					  End if;
		          End process Divide_CLK_3MHz;

Divide_CLK_15kHz:Process(clk)
		          variable counter:integer range 1 to 2000;
		          begin
				     if clk'event and clk='1' then
						case counter is
							when       1=>counter:=counter+1;   clk_15k<='1'; ---------15kHz --------
							when    1001=>counter:=counter+1;   clk_15k<='0';
							when    2000=>counter:=1;                    
							when  others=>counter:=counter+1;   
						end case;
					 end if;
		          End process Divide_CLK_15kHz;

-----------------------------------------------------------------------------------------------------------------
-----------------------------------------------运行指示灯 LED1~LED4--------------------------------------------------
-- 说明：LED1~LED4 不再指示故障/使能状态，统一改为 FPGA 运行指示灯(心跳灯)。
--       30MHz 主时钟计数，每 200ms 翻转一次电平 —— 亮 200ms、灭 200ms，闪烁周期 400ms。
--       硬件极性：+3V3 -> LED(A->K) -> 10k 限流电阻 -> FPGA 引脚，引脚拉低点亮，故输出取反。
--       如需改成 4 灯流水(每 200ms 走一步)，把 LED(n) <= LED_Run 改成相位译码即可。
Run_LED_Indicator:Block
                 constant Half_Period   : integer := 6000000;  -- 200ms x 30MHz = 6,000,000
                 constant LED_ACTIVE_LOW: boolean := true;     -- 原理图为低电平点亮；若实测相反改为 false
                 Signal   LED_Counter   : integer range 0 to Half_Period-1 := 0;
                 Signal   LED_Toggle    : std_logic := '0';
                 Signal   LED_Run       : std_logic;
                 Begin
                      Process(clk)
                      Begin
                           If clk'event and clk='1' Then
                                If LED_Counter = Half_Period-1 Then
                                     LED_Counter <= 0;
                                     LED_Toggle  <= not LED_Toggle;
                                Else
                                     LED_Counter <= LED_Counter+1;
                                End If;
                           End If;
                      End Process;

                      LED_Run <= (not LED_Toggle) when LED_ACTIVE_LOW else LED_Toggle;

                      LED(1)  <= LED_Run;
                      LED(2)  <= LED_Run;
                      LED(3)  <= LED_Run;
                      LED(4)  <= LED_Run;
                 End Block Run_LED_Indicator;
-----------------------------------------------运行指示灯 LED1~LED4--------------------------------------------------


-----------------------------------------------PLL--------------------------------------------
-----------------------------------------------------------------------------------------------------------------
-----------------------------------------------定时中断-------------------------------------------
Timer_Interupt:Block
			      Signal  clk_15k_Mid:std_logic_vector(15 downto 0);
			      Begin 	    		        
					        clk_15k_Mid(0)<=clk_15k;
					  Loop2:For i in 0 to 14 Generate				                         ---Delay 4us 		
						    Clk_15k_Delay:DQ port map(clkm,clk_15k_Mid(i),clk_15k_Mid(i+1));
		    		        End Generate Loop2;
					        XINT1<='0' when (clk_15k_Mid(0)='1' and clk_15k_Mid(15)='0') else
		    		               '1';     
			      End Block Timer_Interupt; 
-----------------------------------------------定时中断-------------------------------------------
-----------------------------------------------------------------------------------------------------------------
-----------------------------------------------C---------------------------------------
Fault_Reset:Block            
			   Signal   Fault_Reg:std_logic_vector(15 downto 0);
			   Begin			    
			        Fault_Reg(0)<=TRIP1;                                       
			    
					  Loop1:For i in 0 to 14 Generate				                         	
						     Reset_Delay:DQ port map(clkm,Fault_Reg(i),Fault_Reg(i+1));
		    		        End Generate Loop1;		
		    		  			                               
				     Fault_R<='1' when (Fault_Reg(0)='1' and Fault_Reg(15)='0') else
						       '0';	
					  												
			   End Block Fault_Reset;
------------------------------------------------故障复位-------------------------------------------
-----------------------------------------------------------------------------------------------------------------
---------------------------------------------看门???--------------------------------------
WatchDog_Kick:Block
			     Begin	      			  
					    Dsp_Kick_WD:Watch_Dog port map(clkm,Fault_R,TRIP2,WD_Fault);					  
			     End Block WatchDog_Kick;
----------------------------------------------看门???---------------------------------------
-------------------------------------------fault_tag_form--------------------------------------
Fault_Tag_Form:Block
			      Signal  Fault_Tag:std_logic_vector(15 downto 0);
			      Signal  Fault_C:std_logic_vector(15 downto 0);
			      Signal  Fault_Mid:std_logic;  	
			      Signal  PWMF_Reg:std_logic; 
			      Begin
					     PWMF_Reg<=PWM_FAULT1 when PWM_En='1' else
					               '1';
					            					            				           				 		    						   
					     Fault_Tag<=('1',WD_Fault,RELAYIN,PWMF_Reg,'0','0','0','0','0','0','0','0','0','0','0','0');
					
					 ----------------------------?????????ж?--------------------------------------------
					     Fault_Mid<='1' when Fault_Tag=x"F000" else           
							          '0';                                     
					     
					     Fault_Data<=x"F000" when Fault_R='1' else
					                 Fault_Tag when Fault_Mid'event and Fault_Mid='0' ;	         				            																						
					
					     PWM_Lock<=Fault_Mid;
					     Relay_Lock<=Fault_Mid;
						  TSC_Lock<=Fault_Mid;

					----------------------------?ж?????γ?-------------------------------------------
					     Fault_C(0)<=Fault_Mid;			    
		    		     Loop1:For i in 0 to 14 Generate						
						        Fault_Delay:DQ port map(clkm,Fault_C(i),Fault_C(i+1));				
		    			        End Generate Loop1;	
			
					     PDPINTA<='0' When (Fault_C(0)='0' and Fault_C(15)='1') Else
						           '1';
									  
                    --LED(1)<=Fault_Mid;   ----已取消：LED1 改为运行指示灯，见 Run_LED_Indicator

						  
		       End Block Fault_Tag_Form;
---------------------------------------------fault_tag_form--------------------------------------
------------------------------------------SW----------------------------------------
parallel_communication:Block
                       Begin                                                                                              
               									 
									 Moudle_Number<=('0','0','0','0','0','0','0','0','0',SW(3),SW(2),SW(1),'0',SW(3),SW(2),SW(1));
                            Moudle_level<=('0','0','0','0','0','0','0','0','0','0','0','0','0','0',SW(5),SW(4));
							       Frefuency_switch<=('0','0','0','0','0','0','0','0','0','0','0','0','0','0','0',SW(6));
									 ADDRES_S<=('0','0','0','0','0','0','0','0','0','0',S(6),S(5),S(4),S(3),S(2),S(1));
									 
									 FPGA_Version<=x"1FA5";--版本:8101

                       End Block  parallel_communication;
-----------------------------------------SW-------------------------------------------------------------------------   
-----------------------------------------------ADC_Control---------------------------------------
ADC_Convert_Program:Block
						  Signal ADC_ConTag_Reg:std_logic_vector(0 to 7);
						  Signal ADC_ConTag_Rst:std_logic;
						  Signal    ADC_Counter:integer range 0 to 503;
						  Signal ADC_ConTag_Sta:std_logic;
						  Signal              K:integer range 0 to 8;
						  Signal        Counter:integer range 0 to 403;
					
						  Signal   ADC_Data_CH0:RAM8_16;
						  Signal   ADC_Data_CH1:RAM8_16;
						  Signal   ADC_Data_CH2:RAM8_16;
						  Signal   ADC_Data_CH3:RAM8_16;
						  Signal   ADC_Data_CH4:RAM8_16;
						  Signal   ADC_Data_CH5:RAM8_16;
						  Signal   ADC_Data_CH6:RAM8_16;
						  --Signal   ADC_Data_CH7:RAM8_16;	
						  Signal   ADC_Data_CH8:RAM8_16;
						  Signal   ADC_Data_CH9:RAM8_16;
						  Signal   ADC_Data_CH10:RAM8_16;
						  Signal   ADC_Data_CH11:RAM8_16;
						  Signal   ADC_Data_CH12:RAM8_16;
						  Signal   ADC_Data_CH13:RAM8_16;
						  Signal   ADC_Data_CH14:RAM8_16;
						  Signal   ADC_Data_CH15:RAM8_16;											
						  Begin
					
                    --------------------------------------------ADC Initial Reset----------------------------------------------------------------------------------------------------------------------					
						       ADC_RESET<='1' when ADC_Reg=x"F0F0" else                    ----ADC Reset
									         '0';									
					     --------------------------------------12kHz synchrous Signal Generator-------------------------------------------------------------------------------------------------------					
					          ADC_ConTag_Reg(0)<=clk_15k;					                       
					                        						    				
						       Loop1:For i in 0 to 6 Generate						
						   			 ADC_ConTag_Delay:DQ port map(clk_60M,ADC_ConTag_Reg(i),ADC_ConTag_Reg(i+1));
		    		                End Generate Loop1;			
						       ADC_ConTag_Rst<='1' when ADC_ConTag_Reg(0)='1' and ADC_ConTag_Reg(7)='0' else
						                       '0';							                      											      
                    --------------------------------------------Divide Control Tag Generator-----------------------------------------------------------------------------------------------------------							
						       ADC_Convert_START:process(ADC_ConTag_Rst,clk_60M)
											          Begin
												          If     ADC_ConTag_Rst='1'    Then
														           ADC_Counter<=0;	          ADC_ConTag_Sta<='1';																	
												          Else    
															 If clk_60M'event and clk_60M='1' then
																 Case ADC_counter is
																		when      0=>ADC_Counter<=1;              ADC_ConTag_Sta<='1';     K<=0;                       
																		when      1=>ADC_Counter<=2;              ADC_ConTag_Sta<='1';     K<=K+1;     
																		when      2=>ADC_Counter<=3;              ADC_ConTag_Sta<='1';     
																		when      3=>ADC_Counter<=4;              ADC_ConTag_Sta<='1';     
																		when      4=>ADC_Counter<=5;              ADC_ConTag_Sta<='1';     
																		when      5=>ADC_Counter<=6;              ADC_ConTag_Sta<='1';      
																		when      6=>ADC_Counter<=7;              ADC_ConTag_Sta<='1';      
																		when      7=>ADC_Counter<=8;              ADC_ConTag_Sta<='1';    
																		when      8=>ADC_Counter<=9;              ADC_ConTag_Sta<='0'; 	   														
																		when    503=>ADC_Counter<=1;              ADC_ConTag_Sta<='0';
																		when others=>ADC_Counter<=ADC_Counter+1;  ADC_ConTag_Sta<='0';
																 End Case;
															 End If;
														 End if; 
													 End Process ADC_Convert_START;		 
										  
                    --------------------------------------------ADC Data Input program----------------------------------------------------------------------------------------------------------------- 					
					      ADC_Convert_Pro:Process(clk_60M,ADC_ConTag_Sta)										
										  Begin
										    If    ADC_ConTag_Sta='1' Then                 
																	 counter<=0;
										    ElsIf ADC_ConTag_Sta='0' Then
												If clk_60M'event and clk_60M='1' Then      
													Case counter is
														When      0=>counter<=counter+1; ADC_CONVST<='0'; ADC_CS<="11"; ADC_RD<='1';                      ------?????  (0.00us)
														When      1=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="11"; ADC_RD<='1';                     	------???????(0.015625us)														
														When    300=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="11"; ADC_RD<='1';                      ------????????(4.21875us)																					
														When    301=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1';                      ------Read_ready-----
														
														When    303=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  
														When    305=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH0(K)<=ADC_DA+x"8000";
														When    307=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1';                      	
														
														When    309=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';                      	
														When    311=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH1(K)<=ADC_DA+x"8000";
														When    313=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1'; 
														
														When    315=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';                     	 
														When    317=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH2(K)<=ADC_DA+x"8000";
														When    319=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1'; 
														
														When    321=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';                         
														When    323=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH3(K)<=ADC_DA+x"8000";
														When    325=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1'; 
														
														When    327=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';                        
														When    329=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH4(K)<=ADC_DA+x"8000";
														When    331=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1'; 
														
														When    333=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';                         
														When    335=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH5(K)<=ADC_DA+x"8000";
														When    337=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1'; 
																																										
														When    339=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';                      	
														When    341=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH6(K)<=ADC_DA+x"8000";
														When    343=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1';
														
														When    345=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';                        
														When    347=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='0';  ADC_Data_CH7(K)<=ADC_DA+x"8000";
														When    349=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="01"; ADC_RD<='1'; 
										
														When    351=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1';									
														When    353=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  
														When    357=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH8(K)<=ADC_DA+x"8000";
														When    359=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1';                      												
													
														When    361=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';                      	
														When    363=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH9(K)<=ADC_DA+x"8000";
														When    365=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1'; 
														
														When    367=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';                     	 
														When    369=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH10(K)<=ADC_DA+x"8000";
														When    371=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1'; 
														
														When    373=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';                         
														When    375=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH11(K)<=ADC_DA+x"8000";
														When    377=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1'; 
														
														When    379=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';                        
														When    381=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH12(K)<=ADC_DA+x"8000";
														When    383=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1'; 
														
														When    385=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';                         
														When    387=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH13(K)<=ADC_DA+x"8000";
														When    389=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1'; 
																																										
														When    391=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';                      	
														When    393=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH14(K)<=ADC_DA+x"8000";
														When    395=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1';
														
														When    397=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';                        
														When    399=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='0';  ADC_Data_CH15(K)<=ADC_DA+x"8000";
														When    401=>counter<=counter+1; ADC_CONVST<='1'; ADC_CS<="10"; ADC_RD<='1'; 				
														
														When    403=>counter<=403;       ADC_CONVST<='0'; ADC_CS<="11"; ADC_RD<='1';
																												
														When others=>counter<=counter+1; 
													End Case;											
												End If;
										    End If;
										  End Process ADC_Convert_Pro;		
										  								  
                    --------------------------------------------Final Data Gnerator---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------									            
									ADC_Result_CH(0) <=("0000000000000000000"+ ADC_Data_CH0(8)+ ADC_Data_CH0(7)+ ADC_Data_CH0(6)+ ADC_Data_CH0(5)+ ADC_Data_CH0(4)+ ADC_Data_CH0(3)+ ADC_Data_CH0(2)+ ADC_Data_CH0(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(1) <=("0000000000000000000"+ ADC_Data_CH1(8)+ ADC_Data_CH1(7)+ ADC_Data_CH1(6)+ ADC_Data_CH1(5)+ ADC_Data_CH1(4)+ ADC_Data_CH1(3)+ ADC_Data_CH1(2)+ ADC_Data_CH1(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(2) <=("0000000000000000000"+ ADC_Data_CH2(8)+ ADC_Data_CH2(7)+ ADC_Data_CH2(6)+ ADC_Data_CH2(5)+ ADC_Data_CH2(4)+ ADC_Data_CH2(3)+ ADC_Data_CH2(2)+ ADC_Data_CH2(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(3) <=("0000000000000000000"+ ADC_Data_CH3(8)+ ADC_Data_CH3(7)+ ADC_Data_CH3(6)+ ADC_Data_CH3(5)+ ADC_Data_CH3(4)+ ADC_Data_CH3(3)+ ADC_Data_CH3(2)+ ADC_Data_CH3(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(4) <=("0000000000000000000"+ ADC_Data_CH4(8)+ ADC_Data_CH4(7)+ ADC_Data_CH4(6)+ ADC_Data_CH4(5)+ ADC_Data_CH4(4)+ ADC_Data_CH4(3)+ ADC_Data_CH4(2)+ ADC_Data_CH4(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(5) <=("0000000000000000000"+ ADC_Data_CH5(8)+ ADC_Data_CH5(7)+ ADC_Data_CH5(6)+ ADC_Data_CH5(5)+ ADC_Data_CH5(4)+ ADC_Data_CH5(3)+ ADC_Data_CH5(2)+ ADC_Data_CH5(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);  					
									ADC_Result_CH(6) <=("0000000000000000000"+ ADC_Data_CH6(8)+ ADC_Data_CH6(7)+ ADC_Data_CH6(6)+ ADC_Data_CH6(5)+ ADC_Data_CH6(4)+ ADC_Data_CH6(3)+ ADC_Data_CH6(2)+ ADC_Data_CH6(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(7) <=("0000000000000000000"+ ADC_Data_CH7(8)+ ADC_Data_CH7(7)+ ADC_Data_CH7(6)+ ADC_Data_CH7(5)+ ADC_Data_CH7(4)+ ADC_Data_CH7(3)+ ADC_Data_CH7(2)+ ADC_Data_CH7(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);																														  
									ADC_Result_CH(8) <=("0000000000000000000"+ ADC_Data_CH8(8)+ ADC_Data_CH8(7)+ ADC_Data_CH8(6)+ ADC_Data_CH8(5)+ ADC_Data_CH8(4)+ ADC_Data_CH8(3)+ ADC_Data_CH8(2)+ ADC_Data_CH8(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(9) <=("0000000000000000000"+ ADC_Data_CH9(8)+ ADC_Data_CH9(7)+ ADC_Data_CH9(6)+ ADC_Data_CH9(5)+ ADC_Data_CH9(4)+ ADC_Data_CH9(3)+ ADC_Data_CH9(2)+ ADC_Data_CH9(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(10)<=("0000000000000000000"+ ADC_Data_CH10(8)+ ADC_Data_CH10(7)+ ADC_Data_CH10(6)+ ADC_Data_CH10(5)+ ADC_Data_CH10(4)+ ADC_Data_CH10(3)+ ADC_Data_CH10(2)+ ADC_Data_CH10(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(11)<=("0000000000000000000"+ ADC_Data_CH11(8)+ ADC_Data_CH11(7)+ ADC_Data_CH11(6)+ ADC_Data_CH11(5)+ ADC_Data_CH11(4)+ ADC_Data_CH11(3)+ ADC_Data_CH11(2)+ ADC_Data_CH11(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(12)<=("0000000000000000000"+ ADC_Data_CH12(8)+ ADC_Data_CH12(7)+ ADC_Data_CH12(6)+ ADC_Data_CH12(5)+ ADC_Data_CH12(4)+ ADC_Data_CH12(3)+ ADC_Data_CH12(2)+ ADC_Data_CH12(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(13)<=("0000000000000000000"+ ADC_Data_CH13(8)+ ADC_Data_CH13(7)+ ADC_Data_CH13(6)+ ADC_Data_CH13(5)+ ADC_Data_CH13(4)+ ADC_Data_CH13(3)+ ADC_Data_CH13(2)+ ADC_Data_CH13(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);  					
									ADC_Result_CH(14)<=("0000000000000000000"+ ADC_Data_CH14(8)+ ADC_Data_CH14(7)+ ADC_Data_CH14(6)+ ADC_Data_CH14(5)+ ADC_Data_CH14(4)+ ADC_Data_CH14(3)+ ADC_Data_CH14(2)+ ADC_Data_CH14(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);
									ADC_Result_CH(15)<=("0000000000000000000"+ ADC_Data_CH15(8)+ ADC_Data_CH15(7)+ ADC_Data_CH15(6)+ ADC_Data_CH15(5)+ ADC_Data_CH15(4)+ ADC_Data_CH15(3)+ ADC_Data_CH15(2)+ ADC_Data_CH15(1)) when (ADC_ConTag_Rst='1' and ADC_ConTag_Rst'event);							
					End Block ADC_Convert_Program;
-----------------------------------------------ADC_Control   -----------------------------------------------
------------------------------------------------DATA_WR--------------------------------------------
Parallel_DSP_WR:Block 
                Signal    SxAD:std_logic_vector(15 downto 0);
				    Begin
						   SxAD<=XA;		    				
						   DSP_Write:Process(XWE,XZ0CS,SxAD,XDB)
								  Begin									
									If XZ0CS='0' Then
										If XWE'event and XWE='1' Then    
											Case SxAD is   
												when x"4000"=> Relay_Reg<=XDB;
												when x"4001"=> PWM_EN_Reg<=XDB;
											   when x"4002"=> TSC_EN_Reg<=XDB;	
												when x"4003"=> TSC_EN_Reg1<=XDB;	
                                    when x"4004"=> ADC_Reg<=XDB;												
												when  others=>Null;
											End Case;
										End If; 
									Else
										 XDB<="ZZZZZZZZZZZZZZZZ"; 
									End If;
								  End Process DSP_Write;
					   
						 DSP_Read:Process(XRD,XZ0CS,SxAD,XDB)
								  Begin									
									If XZ0CS='0' Then
										If XRD'event and XRD='0' Then
											Case SxAD is 
												When x"4000"=>XDB<=Fault_Data; 
												When x"4001"=>XDB<=ADC_Result_CH(0)(18 downto 3);   ----ICB   
												When x"4002"=>XDB<=ADC_Result_CH(1)(18 downto 3);   ----UA   
												When x"4003"=>XDB<=ADC_Result_CH(2)(18 downto 3);   ----UC   
												When x"4004"=>XDB<=ADC_Result_CH(3)(18 downto 3);   ----UB  															
												When x"4005"=>XDB<=ADC_Result_CH(4)(18 downto 3);   ----VDC+   
												When x"4006"=>XDB<=ADC_Result_CH(5)(18 downto 3);   ----ICC  
												When x"4007"=>XDB<=ADC_Result_CH(6)(18 downto 3);   ----MODE_TEM  
												When x"4008"=>XDB<=ADC_Result_CH(7)(18 downto 3);   ----IGBT_TEM
												When x"4009"=>XDB<=ADC_Result_CH(8)(18 downto 3);   ----ISC_TSC   
												When x"400A"=>XDB<=ADC_Result_CH(9)(18 downto 3);   ----ISA_TSC   
												When x"400B"=>XDB<=ADC_Result_CH(10)(18 downto 3);  ----ISB_TSC    
												When x"400C"=>XDB<=ADC_Result_CH(11)(18 downto 3);  ----ISA   															
												When x"400D"=>XDB<=ADC_Result_CH(12)(18 downto 3);  ----ISB    
												When x"400E"=>XDB<=ADC_Result_CH(13)(18 downto 3);  ----ISC    
												When x"400F"=>XDB<=ADC_Result_CH(14)(18 downto 3);  ----ICA   
												When x"4010"=>XDB<=ADC_Result_CH(15)(18 downto 3);  ----VDC-	
												

												When x"4011"=>XDB<=ADC_Data_CH7(1);
												When x"4012"=>XDB<=ADC_Data_CH7(2);
												When x"4013"=>XDB<=ADC_Data_CH7(3);
												When x"4014"=>XDB<=ADC_Data_CH7(4);
												When x"4015"=>XDB<=ADC_Data_CH7(5);
												When x"4016"=>XDB<=ADC_Data_CH7(6);
												When x"4017"=>XDB<=ADC_Data_CH7(7);
												When x"4018"=>XDB<=ADC_Data_CH7(8);
												When x"4019"=>XDB<=ADC_Data_CH7(8);
												When x"401A"=>XDB<=x"B94B";--AD_offset[9]电网电压A相
												When x"401B"=>XDB<=x"B946";--AD_offset[10]电网电压C相
												When x"401C"=>XDB<=x"B940";--AD_offset[11]电网电压B相

												When x"401D"=>XDB<=x"BF69";--AD_offset[12]直流电压上
												When x"401E"=>XDB<=x"BF76";--AD_offset[13]装置电流C相
												When x"401F"=>XDB<=x"7FFD";--AD_offset[14]
												When x"4020"=>XDB<=x"7FFD";--AD_offset[15]
										
								            When x"4021"=>XDB<=x"EA7E";--Gain_AD[0]电网电流C相增益低3A0FEA7E
												When x"4022"=>XDB<=x"3A0F";--          电网电流C相增益高
												When x"4023"=>XDB<=x"11DF";--Gain_AD[1]电网电流A相增益低3A1011DF
												When x"4024"=>XDB<=x"3A10";--          电网电流A相增益高	
											   When x"4025"=>XDB<=x"F8CE";--Gain_AD[2]电网电流B相增益低3A0FF8CE
												When x"4026"=>XDB<=x"3A0F";--          电网电流B相增益高
												
												When x"4027"=>XDB<=x"CA57";--Gain_AD[3]TSC电流A相增益低3A0FCA57
												When x"4028"=>XDB<=x"3A0F";--          TSC电流A相增益高
												
										      When x"4029"=>XDB<=x"11DF";--Gain_AD[4]TSC电流B相增益低3A1011DF
												When x"402A"=>XDB<=x"3A10";--          TSC电流B相增益高		
										      When x"402B"=>XDB<=x"E6EC";--Gain_AD[5]TSC电流B相增益低3A0FE6EC
												When x"402C"=>XDB<=x"3A0F";--          TSC电流B相增益高		
										      When x"402D"=>XDB<=x"B253";--Gain_AD[6]装置电流A相增益低3CC3B253
												When x"402E"=>XDB<=x"3CC3";--          装置电流A相增益高
								
				                        When x"402F"=>XDB<=x"EACD";--Gain_AD[7]直流电压下增益低3E5BEACD
												When x"4030"=>XDB<=x"3E5B";--	         直流电压下增益高	
										      When x"4031"=>XDB<=x"300C";--Gain_AD[8]装置电流B相增益低3CC2300C
												When x"4032"=>XDB<=x"3CC2";--          装置电流B相增益高		
										      When x"4033"=>XDB<=x"E203";--Gain_AD[9]电网电压A相增益低3D9AE203
												When x"4034"=>XDB<=x"3D9A";--          电网电压A相增益高	
						
						                  When x"4035"=>XDB<=x"615E";--Gain_AD[10]电网电压B相增益低3D9A615E
												When x"4036"=>XDB<=x"3D9A";--           电网电压B相增益高		
										      When x"4037"=>XDB<=x"7CDD";--Gain_AD[11]电网电压C相增益低3D9A7CDD
												When x"4038"=>XDB<=x"3D9A";--           电网电压C相增益高
												
										      When x"4039"=>XDB<=x"EACD";--Gain_AD[12]直流电压上增益低3E5BEACD
												When x"403A"=>XDB<=x"3E5B";--	          直流电压上增益高
											   When x"403B"=>XDB<=x"E4D7";--Gain_AD[13]装置电流C相增益低3CC4E4D7
												When x"403C"=>XDB<=x"3CC4";--           装置电流C相增益高
											   When x"403D"=>XDB<=x"37F4";--Gain_AD[14]
												When x"403E"=>XDB<=x"39A1";
											   When x"403F"=>XDB<=x"37F4";--Gain_AD[15]
												When x"4040"=>XDB<=x"39A1";
										
												When x"4050"=>XDB<=FPGA_Version;
												
                                    When x"4060"=>XDB<=Moudle_Number;
						                  When x"4061"=>XDB<=Moudle_level;
                                    When x"4062"=>XDB<=Frefuency_switch;
												When x"4063"=>XDB<=ADDRES_S;
																											   										 												
												When  others=>XDB<="ZZZZZZZZZZZZZZZZ";
											End Case;  	  
										End If;
									Else
										XDB<="ZZZZZZZZZZZZZZZZ";
									End If;
								  End Process DSP_Read;	
								  								
						   													
				End Block Parallel_DSP_WR; 
-----------------------------------------------DATA_WR---------------------------------------------
-----------------------------------------------PWM_Distribute---------------------------------------------
PWM_Control:Block
			   Begin										                                       
					PWM_En<=TRIP3;
					--LED(2)<=TRIP3;        ----已取消：LED2 改为运行指示灯，见 Run_LED_Indicator
					
					--PWM_En_A<=PWM_EN_Reg(0) and PWM_EN_Reg(8); 
					--PWM_En_B<=PWM_EN_Reg(1) and PWM_EN_Reg(9); 					
					--PWM_En_C<=PWM_EN_Reg(2) and PWM_EN_Reg(10); 
						       			
					---------------------------phase A--------------------------------
					FPGA_PWM(1)<=DSP_PWM(9) and (Not DSP_PWM(10)) and PWM_En and PWM_Lock;--IGBT1--clk_12k;--
					FPGA_PWM(3)<=DSP_PWM(10) and (Not DSP_PWM(9)) and PWM_En and PWM_Lock;--IGBT3--clk_12k;--
					FPGA_PWM(4)<=DSP_PWM(11) and (Not DSP_PWM(12)) and PWM_En and PWM_Lock;--IGBT4--clk_12k;--
					FPGA_PWM(2)<=DSP_PWM(12) and (Not DSP_PWM(11)) and PWM_En and PWM_Lock;--IGBT2--clk_12k;--
					
					FPGA_PWM(5)<=DSP_PWM(5) and (Not DSP_PWM(6)) and PWM_En and PWM_Lock;--IGBT1--clk_12k;--
					FPGA_PWM(7)<=DSP_PWM(6) and (Not DSP_PWM(5)) and PWM_En and PWM_Lock;--IGBT3--clk_12k;--
					FPGA_PWM(8)<=DSP_PWM(7) and (Not DSP_PWM(8)) and PWM_En and PWM_Lock;--IGBT4--clk_12k;--
					FPGA_PWM(6)<=DSP_PWM(8) and (Not DSP_PWM(7)) and PWM_En and PWM_Lock;--IGBT2--clk_12k;--
					
					FPGA_PWM(9)<=DSP_PWM(1) and (Not DSP_PWM(2)) and PWM_En and PWM_Lock;--IGBT1--clk_12k;--
					FPGA_PWM(11)<=DSP_PWM(2) and (Not DSP_PWM(1)) and PWM_En and PWM_Lock;--IGBT3--clk_12k;--
					FPGA_PWM(12)<=DSP_PWM(3) and (Not DSP_PWM(4)) and PWM_En and PWM_Lock;--IGBT4--clk_12k;--
					FPGA_PWM(10)<=DSP_PWM(4) and (Not DSP_PWM(3)) and PWM_En and PWM_Lock;--IGBT2--clk_12k;--
					PWM_RESET<=Fault_R;						
															
			End Block PWM_Control;
-----------------------------------------------PWM_Distribute---------------------------------------------
TSC_Control:Block

              Begin 
				       TSC_En<=TRIP4;
						 --LED(3)<=TRIP4;        ----已取消：LED3 改为运行指示灯，见 Run_LED_Indicator
						 
						 FPGA_TSC(18)<=TSC_En and TSC_EN_Reg(0) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(17)<=TSC_En and TSC_EN_Reg(1) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(16)<=TSC_En and TSC_EN_Reg(2) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(15)<=TSC_En and TSC_EN_Reg(3) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(14)<=TSC_En and TSC_EN_Reg(4) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(13)<=TSC_En and TSC_EN_Reg(5) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(12)<=TSC_En and TSC_EN_Reg(6) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(11)<=TSC_En and TSC_EN_Reg(7) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(10)<=TSC_En and TSC_EN_Reg(8) and TSC_Lock;--clk_12k;--
						 
						 FPGA_TSC(9)<=TSC_En and TSC_EN_Reg(9) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(8)<=TSC_En and TSC_EN_Reg(10) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(7)<=TSC_En and TSC_EN_Reg(11) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(6)<=TSC_En and TSC_EN_Reg(12) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(5)<=TSC_En and TSC_EN_Reg(13) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(4)<=TSC_En and TSC_EN_Reg(14) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(3)<=TSC_En and TSC_EN_Reg(15) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(2)<=TSC_En and TSC_EN_Reg1(0) and TSC_Lock;--clk_12k;--
						 FPGA_TSC(1)<=TSC_En and TSC_EN_Reg1(1) and TSC_Lock;--clk_12k;--
						 
					End Block TSC_Control;
-----------------------------------------------Relay/TSC control----------------------------------------------
Relay_Control:Block
           
			     Begin
						Relay_EN<=TRIP5;
						--LED(4)<=TRIP5;        ----已取消：LED4 改为运行指示灯，见 Run_LED_Indicator
						
						--TRIP6<=NOT RELAYIN;
						
						RELAYOUT(1)<=Relay_Reg(0) and Relay_Reg(8)  and Relay_EN and Relay_Lock;--SWA
						RELAYOUT(2)<=Relay_Reg(1) and Relay_Reg(9)  and Relay_EN and Relay_Lock;--SWFAN
						RELAYOUT(3)<=Relay_Reg(2) and Relay_Reg(10) and Relay_EN and Relay_Lock;--SWB
						RELAYOUT(4)<=Relay_Reg(3) and Relay_Reg(11) and Relay_EN and Relay_Lock;--SWC
						RELAYOUT(5)<=Relay_Reg(4) and Relay_Reg(12);--and Relay_EN and Relay_Lock;--LED_RUN
						RELAYOUT(6)<=Relay_Reg(5) and Relay_Reg(13);--and Relay_EN and Relay_Lock;--LED_STOP
		            RELAYOUT(7)<=Relay_Reg(6) and Relay_Reg(14);--and Relay_EN and Relay_Lock;--LED_FAULT
			     End Block Relay_Control;
-----------------------------------------------Relay/TSC control----------------------------------------------

End RTL; 