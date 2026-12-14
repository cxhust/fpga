#include "DSP2833x_Device.h"     
#include "DSP2833x_Examples.h"   
#include "function.h"

void PWM_out(PWM_OUT *v)
{
	if(v->As>0)
	{
		EPwm1Regs.CMPA.half.CMPA=v->As* v->PWM_PERIOD;   
		EPwm2Regs.CMPA.half.CMPA=0;   
	}
	else
	{
		EPwm1Regs.CMPA.half.CMPA=0;   
		EPwm2Regs.CMPA.half.CMPA=(-v->As)* v->PWM_PERIOD;   
	}

	if(v->Bs>0)
	{
		EPwm3Regs.CMPA.half.CMPA=v->Bs* v->PWM_PERIOD;   
		EPwm4Regs.CMPA.half.CMPA=0;   
	}
	else
	{
		EPwm3Regs.CMPA.half.CMPA=0;   
		EPwm4Regs.CMPA.half.CMPA=(-v->Bs)* v->PWM_PERIOD;   
	}

	if(v->Cs>0)
	{
		EPwm5Regs.CMPA.half.CMPA=v->Cs* v->PWM_PERIOD;   
		EPwm6Regs.CMPA.half.CMPA=0;   
	}
	else
	{
		EPwm5Regs.CMPA.half.CMPA=0;   
		EPwm6Regs.CMPA.half.CMPA=(-v->Cs)* PWM_PERIOD1;   
	}
}



//=========================================================================================================
// No more.
//=========================================================================================================
