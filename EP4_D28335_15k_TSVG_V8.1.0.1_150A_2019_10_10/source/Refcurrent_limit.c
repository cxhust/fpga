#include <math.h>
#include <stdio.h>
#include <stdlib.h> 
#include "function.h"
#include "IQmathLib.h"

extern float peak_limit1;							
extern float peak_limit2;						
extern float peak_limit_1th_p;						
extern float peak_limit_1th_q;					
extern float peak_limit_3th;   				
extern float peak_limit_5th; 					
extern float peak_limit_7th;  
extern float peak_limit_9th; 						
extern float peak_limit_11th;					
extern float peak_limit_13th;
extern float peak_limit_17th;  
extern float peak_limit_19th;					

extern float IlA_mag_1th_p,IlB_mag_1th_p,IlC_mag_1th_p;
extern float IlA_mag_1th_q,IlB_mag_1th_q,IlC_mag_1th_q;
extern float IlA_mag_1th,IlB_mag_1th,IlC_mag_1th;
extern float IlA_mag_3th,IlB_mag_3th,IlC_mag_3th;
extern float IlA_mag_5th,IlB_mag_5th,IlC_mag_5th;
extern float IlA_mag_7th,IlB_mag_7th,IlC_mag_7th;
extern float IlA_mag_9th,IlB_mag_9th,IlC_mag_9th;
extern float IlA_mag_11th,IlB_mag_11th,IlC_mag_11th;
extern float IlA_mag_13th,IlB_mag_13th,IlC_mag_13th; 
extern float IlA_mag_17th,IlB_mag_17th,IlC_mag_17th;
extern float IlA_mag_19th,IlB_mag_19th,IlC_mag_19th; 

extern float IlA_peak_1th_p,IlB_peak_1th_p,IlC_peak_1th_p;
extern float IlA_peak_1th_q,IlB_peak_1th_q,IlC_peak_1th_q;
extern float IlA_peak_1th,IlB_peak_1th,IlC_peak_1th;
extern float IlA_peak_3th,IlB_peak_3th,IlC_peak_3th;
extern float IlA_peak_5th,IlB_peak_5th,IlC_peak_5th;
extern float IlA_peak_7th,IlB_peak_7th,IlC_peak_7th;
extern float IlA_peak_9th,IlB_peak_9th,IlC_peak_9th;
extern float IlA_peak_11th,IlB_peak_11th,IlC_peak_11th;
extern float IlA_peak_13th,IlB_peak_13th,IlC_peak_13th; 
extern float IlA_peak_17th,IlB_peak_17th,IlC_peak_17th;
extern float IlA_peak_19th,IlB_peak_19th,IlC_peak_19th; 

extern float IQ_auto_A,IQ_auto_B,IQ_auto_C;

void PS_limit_A(void);
void PS_limit_B(void);
void PS_limit_C(void);
void Var_limit_A(void);
void Var_limit_B(void);
void Var_limit_C(void);
void Harm_limit_A(void);
void Harm_limit_B(void);
void Harm_limit_C(void);
#pragma CODE_SECTION(PS_limit_A,"ramfuncs");
#pragma CODE_SECTION(PS_limit_B,"ramfuncs");
#pragma CODE_SECTION(PS_limit_C,"ramfuncs"); 
#pragma CODE_SECTION(Var_limit_A,"ramfuncs");
#pragma CODE_SECTION(Var_limit_B,"ramfuncs");
#pragma CODE_SECTION(Var_limit_C,"ramfuncs");
#pragma CODE_SECTION(Harm_limit_A,"ramfuncs");
#pragma CODE_SECTION(Harm_limit_B,"ramfuncs");
#pragma CODE_SECTION(Harm_limit_C,"ramfuncs");

void PS_limit_A(void)
{
	float Total;
	float Q_max;
	float Gain;

	IlA_mag_1th=sqrt(IlA_mag_1th_p*IlA_mag_1th_p+IlA_mag_1th_q*IlA_mag_1th_q);

	if(IlA_mag_1th>=peak_limit_1th_q)
	{
		IlA_peak_1th_p=IlA_mag_1th_p;
		IlA_peak_1th_q=IlA_mag_1th_q;

		Q_max=sqrt(peak_limit_1th_q*peak_limit_1th_q-IlA_mag_1th_p*IlA_mag_1th_p);
		if(IlA_peak_1th_q>=Q_max) 	{IlA_peak_1th_q=Q_max;}
		if(IlA_peak_1th_q<=-Q_max) 	{IlA_peak_1th_q=-Q_max;}

		IlA_peak_3th=0;
		IlA_peak_5th=0;
		IlA_peak_7th=0;
	}
	else
	{
		IlA_peak_1th_p=IlA_mag_1th_p;
		IlA_peak_1th_q=IlA_mag_1th_q;

		Q_max=peak_limit2-IlA_mag_1th;
		Total=IlA_mag_3th+IlA_mag_5th+IlA_mag_7th;
					       	
		if(Total>Q_max)	
		{
	    	Gain=_IQtoF(_IQdiv(Q_max,Total));

			IlA_peak_3th=IlA_mag_3th* Gain;
			IlA_peak_5th=IlA_mag_5th* Gain;
			IlA_peak_7th=IlA_mag_7th* Gain;
		}
		else
		{
			IlA_peak_3th=IlA_mag_3th;
			IlA_peak_5th=IlA_mag_5th;
			IlA_peak_7th=IlA_mag_7th;
		}
	}

	IlA_peak_9th=0;
	IlA_peak_11th=0;
	IlA_peak_13th=0;
	IlA_peak_17th=0;
	IlA_peak_19th=0;
}

void PS_limit_B(void)
{
	float Total;
	float Q_max;
	float Gain;

	IlB_mag_1th=sqrt(IlB_mag_1th_p*IlB_mag_1th_p+IlB_mag_1th_q*IlB_mag_1th_q);

	if(IlB_mag_1th>=peak_limit_1th_q)
	{
		IlB_peak_1th_p=IlB_mag_1th_p;
		IlB_peak_1th_q=IlB_mag_1th_q;

		Q_max=sqrt(peak_limit_1th_q*peak_limit_1th_q-IlB_mag_1th_p*IlB_mag_1th_p);
		if(IlB_peak_1th_q>=Q_max) 	{IlB_peak_1th_q=Q_max;}
		if(IlB_peak_1th_q<=-Q_max) 	{IlB_peak_1th_q=-Q_max;}

		IlB_peak_3th=0;
		IlB_peak_5th=0;
		IlB_peak_7th=0;
	}
	else
	{
		IlB_peak_1th_p=IlB_mag_1th_p;
		IlB_peak_1th_q=IlB_mag_1th_q;

		Q_max=peak_limit2-IlB_mag_1th;
		Total=IlB_mag_3th+IlB_mag_5th+IlB_mag_7th;
					       	
		if(Total>Q_max)	
		{
	    	Gain=_IQtoF(_IQdiv(Q_max,Total));

			IlB_peak_3th=IlB_mag_3th* Gain;
			IlB_peak_5th=IlB_mag_5th* Gain;
			IlB_peak_7th=IlB_mag_7th* Gain;
		}
		else
		{
			IlB_peak_3th=IlB_mag_3th;
			IlB_peak_5th=IlB_mag_5th;
			IlB_peak_7th=IlB_mag_7th;
		}
	}

	IlB_peak_9th=0;
	IlB_peak_11th=0;
	IlB_peak_13th=0;
	IlB_peak_17th=0;
	IlB_peak_19th=0;
}

void PS_limit_C(void)
{
	float Total;
	float Q_max;
	float Gain;

	IlC_mag_1th=sqrt(IlC_mag_1th_p*IlC_mag_1th_p+IlC_mag_1th_q*IlC_mag_1th_q);

	if(IlC_mag_1th>=peak_limit_1th_q)
	{
		IlC_peak_1th_p=IlC_mag_1th_p;
		IlC_peak_1th_q=IlC_mag_1th_q;

		Q_max=sqrt(peak_limit_1th_q*peak_limit_1th_q-IlC_mag_1th_p*IlC_mag_1th_p);
		if(IlC_peak_1th_q>=Q_max) 	{IlC_peak_1th_q=Q_max;}
		if(IlC_peak_1th_q<=-Q_max) 	{IlC_peak_1th_q=-Q_max;}

		IlC_peak_3th=0;
		IlC_peak_5th=0;
		IlC_peak_7th=0;
	}
	else
	{
		IlC_peak_1th_p=IlC_mag_1th_p;
		IlC_peak_1th_q=IlC_mag_1th_q;

		Q_max=peak_limit2-IlC_mag_1th;
		Total=IlC_mag_3th+IlC_mag_5th+IlC_mag_7th;
					       	
		if(Total>Q_max)	
		{
	    	Gain=_IQtoF(_IQdiv(Q_max,Total));

			IlC_peak_3th=IlC_mag_3th* Gain;
			IlC_peak_5th=IlC_mag_5th* Gain;
			IlC_peak_7th=IlC_mag_7th* Gain;
		}
		else
		{
			IlC_peak_3th=IlC_mag_3th;
			IlC_peak_5th=IlC_mag_5th;
			IlC_peak_7th=IlC_mag_7th;
		}
	}

	IlC_peak_9th=0;
	IlC_peak_11th=0;
	IlC_peak_13th=0;
	IlC_peak_17th=0;
	IlC_peak_19th=0;
}

void Var_limit_A(void)
{
	float Total;
	float Q_max;
	float Gain;

	IlA_mag_1th=sqrt(IlA_mag_1th_p* IlA_mag_1th_p+IQ_auto_A* IQ_auto_A);

	if(IlA_mag_1th>=peak_limit_1th_q)
	{
		IlA_peak_1th_p=IlA_mag_1th_p;
		IlA_peak_1th_q=IQ_auto_A;

		Q_max=sqrt(peak_limit_1th_q* peak_limit_1th_q-IQ_auto_A* IQ_auto_A);
		if(IlA_peak_1th_p>=Q_max) 	{IlA_peak_1th_p=Q_max;}
		if(IlA_peak_1th_p<=-Q_max) 	{IlA_peak_1th_p=-Q_max;}

		IlA_peak_5th=0;
		IlA_peak_7th=0;
		IlA_peak_11th=0;
		IlA_peak_13th=0;
	}
	else
	{
		IlA_peak_1th_p=IlA_mag_1th_p;
		IlA_peak_1th_q=IQ_auto_A;

		Q_max=peak_limit2-IlA_mag_1th;
		Total=IlA_mag_5th+IlA_mag_7th+IlA_mag_11th+IlA_mag_13th;
					       	
		if(Total>Q_max)	
		{
	    	Gain=_IQtoF(_IQdiv(Q_max,Total));
			IlA_peak_5th=IlA_mag_5th* Gain;
			IlA_peak_7th=IlA_mag_7th* Gain;
			IlA_peak_11th=IlA_mag_11th* Gain;
			IlA_peak_13th=IlA_mag_13th* Gain;
		}
		else
		{
			IlA_peak_5th=IlA_mag_5th;
			IlA_peak_7th=IlA_mag_7th;
			IlA_peak_11th=IlA_mag_11th;
			IlA_peak_13th=IlA_mag_13th;
		}
	}

	IlA_peak_3th=0;
	IlA_peak_9th=0;
	IlA_peak_17th=0;
	IlA_peak_19th=0;
} 

void Var_limit_B(void)
{
	float Total;
	float Q_max;
	float Gain;

	IlB_mag_1th=sqrt(IlB_mag_1th_p* IlB_mag_1th_p+IQ_auto_B* IQ_auto_B);

	if(IlB_mag_1th>=peak_limit_1th_q)
	{
		IlB_peak_1th_p=IlB_mag_1th_p;
		IlB_peak_1th_q=IQ_auto_B;

		Q_max=sqrt(peak_limit_1th_q* peak_limit_1th_q-IQ_auto_B* IQ_auto_B);
		if(IlB_peak_1th_p>=Q_max) 	{IlB_peak_1th_p=Q_max;}
		if(IlB_peak_1th_p<=-Q_max) 	{IlB_peak_1th_p=-Q_max;}

		IlB_peak_5th=0;
		IlB_peak_7th=0;
		IlB_peak_11th=0;
		IlB_peak_13th=0;
	}
	else
	{
		IlB_peak_1th_p=IlB_mag_1th_p;
		IlB_peak_1th_q=IQ_auto_B;

		Q_max=peak_limit2-IlB_mag_1th;
		Total=IlB_mag_5th+IlB_mag_7th+IlB_mag_11th+IlB_mag_13th;
					       	
		if(Total>Q_max)	
		{
	    	Gain=_IQtoF(_IQdiv(Q_max,Total));

			IlB_peak_5th=IlB_mag_5th* Gain;
			IlB_peak_7th=IlB_mag_7th* Gain;
			IlB_peak_11th=IlB_mag_11th* Gain;
			IlB_peak_13th=IlB_mag_13th* Gain;
		}
		else
		{
			IlB_peak_5th=IlB_mag_5th;
			IlB_peak_7th=IlB_mag_7th;
			IlB_peak_11th=IlB_mag_11th;
			IlB_peak_13th=IlB_mag_13th;
		}
	}

	IlB_peak_3th=0;
	IlB_peak_9th=0;
	IlB_peak_17th=0;
	IlB_peak_19th=0;
}

void Var_limit_C(void)
{
	float Total;
	float Q_max;
	float Gain;

	IlC_mag_1th=sqrt(IlC_mag_1th_p* IlC_mag_1th_p+IQ_auto_C* IQ_auto_C);

	if(IlC_mag_1th>=peak_limit_1th_q)
	{
		IlC_peak_1th_p=IlC_mag_1th_p;
		IlC_peak_1th_q=IQ_auto_C;

		Q_max=sqrt(peak_limit_1th_q* peak_limit_1th_q-IQ_auto_C* IQ_auto_C);
		if(IlC_peak_1th_p>=Q_max) 	{IlC_peak_1th_p=Q_max;}
		if(IlC_peak_1th_p<=-Q_max) 	{IlC_peak_1th_p=-Q_max;}

		IlC_peak_5th=0;
		IlC_peak_7th=0;
		IlC_peak_11th=0;
		IlC_peak_13th=0;
	}
	else
	{
		IlC_peak_1th_p=IlC_mag_1th_p;
		IlC_peak_1th_q=IQ_auto_C;

		Q_max=peak_limit2-IlC_mag_1th;
		Total=IlC_mag_5th+IlC_mag_7th+IlC_mag_11th+IlC_mag_13th;
					       	
		if(Total>Q_max)	
		{
	    	Gain=_IQtoF(_IQdiv(Q_max,Total));

			IlC_peak_5th=IlC_mag_5th* Gain;
			IlC_peak_7th=IlC_mag_7th* Gain;
			IlC_peak_11th=IlC_mag_11th* Gain;
			IlC_peak_13th=IlC_mag_13th* Gain;
		}
		else
		{
			IlC_peak_5th=IlC_mag_5th;
			IlC_peak_7th=IlC_mag_7th;
			IlC_peak_11th=IlC_mag_11th;
			IlC_peak_13th=IlC_mag_13th;
		}
	}

	IlC_peak_3th=0;
	IlC_peak_9th=0;
	IlC_peak_17th=0;
	IlC_peak_19th=0;
} 

void Harm_limit_A(void)
{
	float Total;
	float Q_max;
	float Gain;

	Total=IlA_mag_3th+IlA_mag_5th+IlA_mag_7th+IlA_mag_9th+IlA_mag_11th+IlA_mag_13th+IlA_mag_17th+IlA_mag_19th;
					       	
	if(Total>peak_limit1)	
	{
	    Gain=_IQtoF(_IQdiv(peak_limit1,Total));

		IlA_peak_1th_p=0;
		IlA_peak_1th_q=0;
		IlA_peak_3th=IlA_mag_3th* Gain;
		IlA_peak_5th=IlA_mag_5th* Gain;
		IlA_peak_7th=IlA_mag_7th* Gain;
		IlA_peak_9th=IlA_mag_9th* Gain;
		IlA_peak_11th=IlA_mag_11th* Gain;
		IlA_peak_13th=IlA_mag_13th* Gain;
		IlA_peak_17th=IlA_mag_17th* Gain;
		IlA_peak_19th=IlA_mag_19th* Gain;
	}
	else
	{
		IlA_peak_1th=sqrt(IlA_mag_1th_p*IlA_mag_1th_p+IlA_mag_1th_q*IlA_mag_1th_q);
		IlA_peak_3th=IlA_mag_3th;
		IlA_peak_5th=IlA_mag_5th;
		IlA_peak_7th=IlA_mag_7th;
		IlA_peak_9th=IlA_mag_9th;
		IlA_peak_11th=IlA_mag_11th;
		IlA_peak_13th=IlA_mag_13th;
		IlA_peak_17th=IlA_mag_17th;
		IlA_peak_19th=IlA_mag_19th;

		if(Total>peak_limit2)
		{IlA_peak_1th=0;}
		else
		{
			Q_max=peak_limit2-Total;
			if(IlA_peak_1th>Q_max)	
			{
			  Gain=_IQtoF(_IQdiv(Q_max,IlA_peak_1th));
			  IlA_peak_1th_p=IlA_mag_1th_p* Gain;
		      IlA_peak_1th_q=IlA_mag_1th_q* Gain;
			}
			else
			{
              IlA_peak_1th_p=IlA_mag_1th_p;
		      IlA_peak_1th_q=IlA_mag_1th_q;
			}
		}
	}
}

void Harm_limit_B(void)
{
	float Total;
	float Q_max;
	float Gain;

	
	Total=IlB_mag_3th+IlB_mag_5th+IlB_mag_7th+IlB_mag_9th+IlB_mag_11th+IlB_mag_13th+IlB_mag_17th+IlB_mag_19th;
					       	
	if(Total>peak_limit1)	
	{
	    Gain=_IQtoF(_IQdiv(peak_limit1,Total));

		IlB_peak_1th_p=0;
		IlB_peak_1th_q=0;
		IlB_peak_3th=IlB_mag_3th* Gain;
		IlB_peak_5th=IlB_mag_5th* Gain;
		IlB_peak_7th=IlB_mag_7th* Gain;
		IlB_peak_9th=IlB_mag_9th* Gain;
		IlB_peak_11th=IlB_mag_11th* Gain;
		IlB_peak_13th=IlB_mag_13th* Gain;
		IlB_peak_17th=IlB_mag_17th* Gain;
		IlB_peak_19th=IlB_mag_19th* Gain;
	}
	else
	{
		IlB_peak_1th=sqrt(IlB_mag_1th_p*IlB_mag_1th_p+IlB_mag_1th_q*IlB_mag_1th_q);
		IlB_peak_3th=IlB_mag_3th;
		IlB_peak_5th=IlB_mag_5th;
		IlB_peak_7th=IlB_mag_7th;
		IlB_peak_9th=IlB_mag_9th;
		IlB_peak_11th=IlB_mag_11th;
		IlB_peak_13th=IlB_mag_13th;
		IlB_peak_17th=IlB_mag_17th;
		IlB_peak_19th=IlB_mag_19th;

		if(Total>peak_limit2)
		{IlB_peak_1th=0;}
		else
		{
			Q_max=peak_limit2-Total;
			if(IlB_peak_1th>Q_max)	
			{
			  Gain=_IQtoF(_IQdiv(Q_max,IlB_peak_1th));
			  IlB_peak_1th_p=IlB_mag_1th_p* Gain;
		      IlB_peak_1th_q=IlB_mag_1th_q* Gain;
			}
			else
			{
              IlB_peak_1th_p=IlB_mag_1th_p;
		      IlB_peak_1th_q=IlB_mag_1th_q;
			}
		}
	}
}

void Harm_limit_C(void)
{
	float Total;
	float Q_max;
	float Gain;

	
	Total=IlC_mag_3th+IlC_mag_5th+IlC_mag_7th+IlC_mag_9th+IlC_mag_11th+IlC_mag_13th+IlC_mag_17th+IlC_mag_19th;
					       	
	if(Total>peak_limit1)	
	{
	    Gain=_IQtoF(_IQdiv(peak_limit1,Total));

		IlC_peak_1th_p=0;
		IlC_peak_1th_q=0;
		IlC_peak_3th=IlC_mag_3th* Gain;
		IlC_peak_5th=IlC_mag_5th* Gain;
		IlC_peak_7th=IlC_mag_7th* Gain;
		IlC_peak_9th=IlC_mag_9th* Gain;
		IlC_peak_11th=IlC_mag_11th* Gain;
		IlC_peak_13th=IlC_mag_13th* Gain;
		IlC_peak_17th=IlC_mag_17th* Gain;
		IlC_peak_19th=IlC_mag_19th* Gain;
	}
	else
	{
		IlC_peak_1th=sqrt(IlC_mag_1th_p*IlC_mag_1th_p+IlC_mag_1th_q*IlC_mag_1th_q);
		IlC_peak_3th=IlC_mag_3th;
		IlC_peak_5th=IlC_mag_5th;
		IlC_peak_7th=IlC_mag_7th;
		IlC_peak_9th=IlC_mag_9th;
		IlC_peak_11th=IlC_mag_11th;
		IlC_peak_13th=IlC_mag_13th;
		IlC_peak_17th=IlC_mag_17th;
		IlC_peak_19th=IlC_mag_19th;

		if(Total>peak_limit2)
		{IlC_peak_1th=0;}
		else
		{
			Q_max=peak_limit2-Total;
			if(IlC_peak_1th>Q_max)	
			{
			  Gain=_IQtoF(_IQdiv(Q_max,IlC_peak_1th));
			  IlC_peak_1th_p=IlC_mag_1th_p* Gain;
		      IlC_peak_1th_q=IlC_mag_1th_q* Gain;
			}
			else
			{
              IlC_peak_1th_p=IlC_mag_1th_p;
		      IlC_peak_1th_q=IlC_mag_1th_q;
			}
		}
	}
}



//=========================================================================================================
// No more.
//=========================================================================================================
