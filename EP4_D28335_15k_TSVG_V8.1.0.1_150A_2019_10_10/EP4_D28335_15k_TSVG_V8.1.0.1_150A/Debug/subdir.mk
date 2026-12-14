################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
LIB_SRCS += \
E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/lib/IQmath_fpu32.lib \
E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/lib/rts2800_fpu32.lib 

CMD_SRCS += \
E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/DSP2833x_Headers_nonBIOS.cmd \
E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/F28335.cmd 


# Each subdirectory must supply rules for building sources it contributes
DSP2833x_Headers_nonBIOS.out: E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/DSP2833x_Headers_nonBIOS.cmd $(OBJS)
	@echo 'Building file: $<'
	@echo 'Invoking: Linker'
	$(shell echo --silicon_version=28 > ccsLinker.opt)
	$(shell echo -g >> ccsLinker.opt)
	$(shell echo --define="_DEBUG" --define="LARGE_MODEL" >> ccsLinker.opt)
	$(shell echo --quiet >> ccsLinker.opt)
	$(shell echo --diag_warning=225 >> ccsLinker.opt)
	$(shell echo --issue_remarks >> ccsLinker.opt)
	$(shell echo --large_memory_model >> ccsLinker.opt)
	$(shell echo --unified_memory >> ccsLinker.opt)
	$(shell echo --float_support=fpu32 >> ccsLinker.opt)
	$(shell echo --asm_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo --obj_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo -z >> ccsLinker.opt)
	$(shell echo -m"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug/EP4_D28335_15k_TSVG_V8.1.0.1_150A.map" >> ccsLinker.opt)
	$(shell echo --stack_size=0x200 >> ccsLinker.opt)
	$(shell echo --warn_sections >> ccsLinker.opt)
	$(shell echo -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/lib" -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/include" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/EP4_D28335_15k_TSVG_V8.1.0.1_150A" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/include" >> ccsLinker.opt)
	$(shell echo --reread_libs >> ccsLinker.opt)
	$(shell echo --rom_model >> ccsLinker.opt)
	$(shell echo $< >> ccsLinker.opt)
	$(shell echo ../DSP2833x_Headers_nonBIOS.cmd >> ccsLinker.opt)
	$(shell echo ../F28335.cmd >> ccsLinker.opt)
	$(shell echo ../IQmath_fpu32.lib >> ccsLinker.opt)
	$(shell echo ../rts2800_fpu32.lib >> ccsLinker.opt)
	$(shell type ccsObjs.opt >> ccsLinker.opt)
	"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/bin/cl2000" -@ccsLinker.opt -o "$@"
	@echo 'Finished building: $<'
	@echo ' '

F28335.out: E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/F28335.cmd $(OBJS)
	@echo 'Building file: $<'
	@echo 'Invoking: Linker'
	$(shell echo --silicon_version=28 > ccsLinker.opt)
	$(shell echo -g >> ccsLinker.opt)
	$(shell echo --define="_DEBUG" --define="LARGE_MODEL" >> ccsLinker.opt)
	$(shell echo --quiet >> ccsLinker.opt)
	$(shell echo --diag_warning=225 >> ccsLinker.opt)
	$(shell echo --issue_remarks >> ccsLinker.opt)
	$(shell echo --large_memory_model >> ccsLinker.opt)
	$(shell echo --unified_memory >> ccsLinker.opt)
	$(shell echo --float_support=fpu32 >> ccsLinker.opt)
	$(shell echo --asm_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo --obj_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo -z >> ccsLinker.opt)
	$(shell echo -m"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug/EP4_D28335_15k_TSVG_V8.1.0.1_150A.map" >> ccsLinker.opt)
	$(shell echo --stack_size=0x200 >> ccsLinker.opt)
	$(shell echo --warn_sections >> ccsLinker.opt)
	$(shell echo -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/lib" -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/include" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/EP4_D28335_15k_TSVG_V8.1.0.1_150A" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/include" >> ccsLinker.opt)
	$(shell echo --reread_libs >> ccsLinker.opt)
	$(shell echo --rom_model >> ccsLinker.opt)
	$(shell echo $< >> ccsLinker.opt)
	$(shell echo ../DSP2833x_Headers_nonBIOS.cmd >> ccsLinker.opt)
	$(shell echo ../F28335.cmd >> ccsLinker.opt)
	$(shell echo ../IQmath_fpu32.lib >> ccsLinker.opt)
	$(shell echo ../rts2800_fpu32.lib >> ccsLinker.opt)
	$(shell type ccsObjs.opt >> ccsLinker.opt)
	"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/bin/cl2000" -@ccsLinker.opt -o "$@"
	@echo 'Finished building: $<'
	@echo ' '

IQmath_fpu32.out: E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/lib/IQmath_fpu32.lib $(OBJS)
	@echo 'Building file: $<'
	@echo 'Invoking: Linker'
	$(shell echo --silicon_version=28 > ccsLinker.opt)
	$(shell echo -g >> ccsLinker.opt)
	$(shell echo --define="_DEBUG" --define="LARGE_MODEL" >> ccsLinker.opt)
	$(shell echo --quiet >> ccsLinker.opt)
	$(shell echo --diag_warning=225 >> ccsLinker.opt)
	$(shell echo --issue_remarks >> ccsLinker.opt)
	$(shell echo --large_memory_model >> ccsLinker.opt)
	$(shell echo --unified_memory >> ccsLinker.opt)
	$(shell echo --float_support=fpu32 >> ccsLinker.opt)
	$(shell echo --asm_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo --obj_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo -z >> ccsLinker.opt)
	$(shell echo -m"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug/EP4_D28335_15k_TSVG_V8.1.0.1_150A.map" >> ccsLinker.opt)
	$(shell echo --stack_size=0x200 >> ccsLinker.opt)
	$(shell echo --warn_sections >> ccsLinker.opt)
	$(shell echo -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/lib" -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/include" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/EP4_D28335_15k_TSVG_V8.1.0.1_150A" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/include" >> ccsLinker.opt)
	$(shell echo --reread_libs >> ccsLinker.opt)
	$(shell echo --rom_model >> ccsLinker.opt)
	$(shell echo $< >> ccsLinker.opt)
	$(shell echo ../DSP2833x_Headers_nonBIOS.cmd >> ccsLinker.opt)
	$(shell echo ../F28335.cmd >> ccsLinker.opt)
	$(shell echo ../IQmath_fpu32.lib >> ccsLinker.opt)
	$(shell echo ../rts2800_fpu32.lib >> ccsLinker.opt)
	$(shell type ccsObjs.opt >> ccsLinker.opt)
	"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/bin/cl2000" -@ccsLinker.opt -o "$@"
	@echo 'Finished building: $<'
	@echo ' '

rts2800_fpu32.out: E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/lib/rts2800_fpu32.lib $(OBJS)
	@echo 'Building file: $<'
	@echo 'Invoking: Linker'
	$(shell echo --silicon_version=28 > ccsLinker.opt)
	$(shell echo -g >> ccsLinker.opt)
	$(shell echo --define="_DEBUG" --define="LARGE_MODEL" >> ccsLinker.opt)
	$(shell echo --quiet >> ccsLinker.opt)
	$(shell echo --diag_warning=225 >> ccsLinker.opt)
	$(shell echo --issue_remarks >> ccsLinker.opt)
	$(shell echo --large_memory_model >> ccsLinker.opt)
	$(shell echo --unified_memory >> ccsLinker.opt)
	$(shell echo --float_support=fpu32 >> ccsLinker.opt)
	$(shell echo --asm_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo --obj_directory="E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug" >> ccsLinker.opt)
	$(shell echo -z >> ccsLinker.opt)
	$(shell echo -m"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/Debug/EP4_D28335_15k_TSVG_V8.1.0.1_150A.map" >> ccsLinker.opt)
	$(shell echo --stack_size=0x200 >> ccsLinker.opt)
	$(shell echo --warn_sections >> ccsLinker.opt)
	$(shell echo -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/lib" -i"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/include" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/EP4_D28335_15k_TSVG_V8.1.0.1_150A" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10" -i"E:/level3_con/EP4_D28335_15k_TSVG_V8.1.0.1_150A_2019_10_10/include" >> ccsLinker.opt)
	$(shell echo --reread_libs >> ccsLinker.opt)
	$(shell echo --rom_model >> ccsLinker.opt)
	$(shell echo $< >> ccsLinker.opt)
	$(shell echo ../DSP2833x_Headers_nonBIOS.cmd >> ccsLinker.opt)
	$(shell echo ../F28335.cmd >> ccsLinker.opt)
	$(shell echo ../IQmath_fpu32.lib >> ccsLinker.opt)
	$(shell echo ../rts2800_fpu32.lib >> ccsLinker.opt)
	$(shell type ccsObjs.opt >> ccsLinker.opt)
	"C:/Program Files (x86)/Texas Instruments/ccsv4/tools/compiler/c2000/bin/cl2000" -@ccsLinker.opt -o "$@"
	@echo 'Finished building: $<'
	@echo ' '


