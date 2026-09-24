################################################################################
# MRS Version: 2.5.0
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../../../../src/evt3_accum.c \
../../../../src/evt3_decode.c 

C_DEPS += \
./EvtCamDriver/src/evt3_accum.d \
./EvtCamDriver/src/evt3_decode.d \

OBJS += \
./EvtCamDriver/src/evt3_accum.o \
./EvtCamDriver/src/evt3_decode.o \

DIR_OBJS += \
./EvtCamDriver/src/*.o \

DIR_DEPS += \
./EvtCamDriver/src/*.d \

DIR_EXPANDS += \
./EvtCamDriver/src/*.253r.expand \


# Each subdirectory must supply rules for building sources it contributes
EvtCamDriver/src/evt3_accum.o: ../../../../src/evt3_accum.c
	@	riscv-wch-elf-gcc -march=rv32imac_zba_zbb_zbc_zbs_xw -mabi=ilp32 -msmall-data-limit=8 -msave-restore -fmax-errors=20 -Os -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -Wunused -Wuninitialized -g -DCore_V5F -DDEBUG=1 -I"../../Common/Debug" -I"../../Common/Core" -I"../../V5F/User" -I"../../Common/Peripheral/inc" -I"../../Common/Common" -I"../../../../inc" -std=gnu99 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
EvtCamDriver/src/evt3_decode.o: ../../../../src/evt3_decode.c
	@	riscv-wch-elf-gcc -march=rv32imac_zba_zbb_zbc_zbs_xw -mabi=ilp32 -msmall-data-limit=8 -msave-restore -fmax-errors=20 -Os -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -Wunused -Wuninitialized -g -DCore_V5F -DDEBUG=1 -I"../../Common/Debug" -I"../../Common/Core" -I"../../V5F/User" -I"../../Common/Peripheral/inc" -I"../../Common/Common" -I"../../../../inc" -std=gnu99 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
