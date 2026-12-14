library ieee;
use ieee.std_logic_1164.all;
use ieee.std_logic_unsigned.all;
use ieee.std_logic_arith.all;

Entity Watch_Dog is
  Port(                   
		  	     Clk:   in std_logic;-----------3MHz        ------
		    F_Reset:   in std_logic;-----------Fault Reset ------
          WD_Kick:   in std_logic;-----------Watch Dog R ------
         WD_Fault:   out std_logic -----------Fault Output------		 	
	   );
End Watch_Dog;

Architecture RTL of Watch_Dog is
-------------------------------------------------------------------------------
    Component DQ
		port(	
			    Clk:in std_logic;
				   D:in std_logic;
				   Q:out std_logic				
			 );
	End component DQ;
-------------------------------------------------------------------------------	

Signal   WD_Reg:std_logic_vector(7 downto 0);
Signal   WD_Res:std_logic;                      ----Watch_Dog_Register
Signal    Int_M:std_logic;

Begin
--------------------------------���Ź�������λ-----------------------------------------------------------------
		   WD_Reg(0)<=WD_Kick;                                            ---------���Ź���λ�����ź�      -----------
     Loop1:For i in 0 to 6 Generate						
			  Watch_Dog_Reset:DQ port map(Clk,WD_Reg(i),WD_Reg(i+1));				
		   End Generate Loop1;                                            ---------���Ź���λ�ź���ʱ2.67us-----------
	       WD_Res<='1' when WD_Reg(0)='1' and WD_Reg(7)='0' else
				   '0';                                                   ---------���Ź���λ�ź��γ�      -----------
--------------------------------���Ź�����    --------------------------------------------
Form_Reset:Process(WD_Res,clk,F_Reset)
		   Variable Counter:integer range 0 to 500;
		   Begin 
			 If   F_Reset='1'   then 
								                   Counter:=0;         Int_M<='0';
			 Else
			   Case WD_Res Is 
			     when    '1'=>                     Counter:=0;         Int_M<='0';
				 when others=>
							  If clk'event and clk='1' then					
									case Counter is
									  when    500=>Counter:=500;       Int_M<='1';
									  when others=>Counter:=Counter+1; Int_M<='0';
									end case;								 
							  End if;
			   End case;
			 End if;  							  
		   End process Form_Reset;	
			
-------------------------------���Ź������γ�------------------------	
Interruption:Process(F_Reset,WD_Res,Int_M)
			 Begin					
			   If F_Reset='1' or WD_Res='1' then 
						WD_Fault<='1';                                     ---------���Ź����ϸ�λ
			   Else
				 If Int_M'event and Int_M='1' then
						WD_Fault<='0';                                     ---------���Ź������γ�
				 End if;
			   End if;								
			 End process Interruption;

End RTL;