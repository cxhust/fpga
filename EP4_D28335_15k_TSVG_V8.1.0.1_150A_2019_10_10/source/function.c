#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "function.h"

///////////abctodq0算法///////
void abctodq0_calc(abctodq0 *v)
{
     v->Ds=0.666666667* (v->As* v->SinA+ v->Bs* v->SinB+ v->Cs* v->SinC);
     v->Qs=0.666666667* (v->As* v->CosA+ v->Bs* v->CosB+ v->Cs* v->CosC);
     v->Os=0.333333333* (v->As+ v->Bs+ v->Cs);
}
///////////abctodq0算法///////


///////////dq0toabc算法///////
void dq0toabc_calc(dq0toabc *v)
{
 	v->As = v->Ds * v->SinA + v->Qs * v->CosA + v->Os;
 	v->Bs = v->Ds * v->SinB + v->Qs * v->CosB + v->Os;
 	v->Cs = v->Ds * v->SinC + v->Qs * v->CosC + v->Os;
}
///////////dq0toabc算法///////

///////////低通滤波算法///////
void Low_Pass_Filter(LPF_Struct *lpf_str)
{
  lpf_str->output=lpf_str->B0 * lpf_str->input
                  +lpf_str->B1 * lpf_str->input_last
                  -lpf_str->A1 * lpf_str->output_last;
                           
  lpf_str->input_last=lpf_str->input;
  lpf_str->output_last=lpf_str->output;   
} 
///////////低通滤波算法///////

///////////PI算法////////////
void PI_regulater(PI_Struct *pi_str)
{ 
   
   float p_part_of_PI;
   float i_part_of_PI;
   float kp_sum;
   float pi_sum;

   p_part_of_PI=pi_str->input * pi_str->kp;
   kp_sum=p_part_of_PI;
   i_part_of_PI=pi_str->input * pi_str->ki * pi_str->Ts;
   pi_str->ki_sum+=i_part_of_PI;

   if(pi_str->ki_sum>=pi_str->up)
   pi_str->ki_sum=pi_str->up;
   if(pi_str->ki_sum<=pi_str->down)
   pi_str->ki_sum=pi_str->down;

   pi_sum=kp_sum+pi_str->ki_sum;

   if(pi_sum>=pi_str->up)
   pi_sum=pi_str->up;
   if(pi_sum<=pi_str->down)
   pi_sum=pi_str->down;

   pi_str->output=pi_sum;
}


//szy PR ///
void PR_1thCalculation(PR_Struct *PR)
{

    PR->Y = PR->PreY + PR->Ts*PR->Ki*PR->PreInput-PR->Ts*PR->PreV;
    PR->Output = PR->Kp*PR->Input+PR->Y;
    PR->V = PR->PreV+PR->Ts*98696.040643747*PR->Y;

    if(PR->Output>PR->MaxOutput)
		PR->Output=PR->MaxOutput;
    if(PR->Output<PR->MinOutput)
        PR->Output=PR->MinOutput;

    PR->PreY = PR->Y;
    PR->PreV = PR->V;
    PR->PreInput = PR->Input;
    PR->PreOutput = PR->Output;
}

//szy PR end///




/*
///////////////////重复控制///////////////////////
1.X(k)+Y(k-N)*Q(z)=Y(k);
2.Y(k-N+m)*Kr*S(z)=G(out);

注:：
 	Q（z)为小于1常数;
 	Kr为重复控制增益系数;
 	m为超前环节;
 	S(z)为2.5kHz低通滤波;
///////////////////重复控制///////////////////////
*/



//=========================================================================================================
// No more.
//=========================================================================================================
