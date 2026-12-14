MEMORY
{
PAGE 0 :
                    
   RAMM0      : origin = 0x000050, length = 0x0003B0
   RAML0      : origin = 0x008000, length = 0x005B80 
   FLASHA     : origin = 0x300000, length = 0x008000   
   CSM_RSVD   : origin = 0x33FF80, length = 0x000076
   BEGIN      : origin = 0x33FFF6, length = 0x000002    
   CSM_PWL    : origin = 0x33FFF8, length = 0x000008     
   OTP        : origin = 0x380400, length = 0x000400
   ADC_CAL    : origin = 0x380080, length = 0x000009

   IQTABLES   : origin = 0x3FE000, length = 0x000B50    
   IQTABLES2  : origin = 0x3FEB50, length = 0x00008C     
   FPUTABLES  : origin = 0x3FEBDC, length = 0x0006A0    
   ROM        : origin = 0x3FF27C, length = 0x000D44                  
   RESET      : origin = 0x3FFFC0, length = 0x000002
   VECTORS    : origin = 0x3FFFC2, length = 0x00003E 
         
PAGE 1 : 
   BOOT_RSVD  : origin = 0x000000, length = 0x000050
   RAMM1      : origin = 0x000400, length = 0x000400
   RAML1      : origin = 0x00DB80, length = 0x002480  
   FLASHB     : origin = 0x308000, length = 0x037F80       
   ZONE6_ExRam: origin = 0x100000, length = 0x0100000
   ZONE7_Flash: origin = 0x200000, length = 0x0100000    
}
 
 
SECTIONS
{

   codestart        : > BEGIN,     PAGE = 0

   ramfuncs         : LOAD = FLASHA,
                      RUN  = RAML0,
                      LOAD_START(_ramfuncs_LoadStart),
                      LOAD_END(_ramfuncs_LoadEnd),
                      RUN_START(_ramfuncs_RunStart)
                      PAGE = 0

   .text            : > FLASHA      PAGE = 0
   text1            : LOAD = FLASHA,
                      RUN = RAMM0,
                      LOAD_START(_text1_LoadStart),
                      LOAD_END(_text1_LoadEnd),
                      RUN_START(_text1_RunStart)
                      PAGE = 0
                      {-lrts2800_fpu32.lib <sin.obj cos.obj sqrt.obj > (.text)}

   .cinit           : > FLASHA      PAGE = 0
   .pinit           : > FLASHA      PAGE = 0
   .switch          : > FLASHA      PAGE = 0
   .econst          : > FLASHA      PAGE = 0 

   .stack           : > RAMM1,     PAGE = 1
   .ebss            : > RAML1,     PAGE = 1      
   .esysmem         : > RAMM1,     PAGE = 1

   IQmath           : LOAD = FLASHA,
                      RUN  = RAMM0,
                      LOAD_START(_IQmath_LoadStart),
                      LOAD_END(_IQmath_LoadEnd),
                      RUN_START(_IQmath_RunStart)
					  PAGE = 0

   IQmathTables     : > IQTABLES,  PAGE = 0, TYPE = NOLOAD 
   IQmathTables2    : > IQTABLES2, PAGE = 0, TYPE = NOLOAD 
   FPUmathTables    : > FPUTABLES, PAGE = 0, TYPE = NOLOAD  

   .reset           : > RESET,     PAGE = 0, TYPE = DSECT
   vectors          : > VECTORS    PAGE = 0, TYPE = DSECT                
   csm_rsvd         : > CSM_RSVD   PAGE = 0, TYPE = DSECT 
   csmpasswds       : > CSM_PWL    PAGE = 0, TYPE = DSECT 
  
   .adc_cal         : load=ADC_CAL,    PAGE = 0, TYPE = NOLOAD

   Ex_Ram		    : LOAD=FLASHB,
                      RUN =ZONE6_ExRam,   
                      LOAD_START(_Ex_Ram_LoadStart),
                      LOAD_END(_Ex_Ram_LoadEnd),
                      RUN_START(_Ex_Ram_RunStart)
                      PAGE = 1

   ZONE7DATA        : > ZONE7_Flash,    PAGE = 1    
}