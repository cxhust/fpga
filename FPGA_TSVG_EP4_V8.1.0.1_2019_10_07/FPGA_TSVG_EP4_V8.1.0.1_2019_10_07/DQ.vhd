library ieee;
use ieee.std_logic_1164.all;
use ieee.std_logic_arith.all;
use ieee.std_logic_unsigned.all;

ENTITY DQ IS
	PORT(	
	      clk:in std_Logic;
			  D:in std_logic;
			  Q:out std_logic			 
		);
END DQ;

ARCHITECTURE RTL OF DQ IS	

begin
DQ_Delay:process(clk)
		 begin
			if clk'event and clk='1' then
				Q<=D;
			end if;
		 end process DQ_Delay;	
end;