#
# Generated Makefile - do not edit!
#
# Edit the Makefile in the project folder instead (../Makefile). Each target
# has a -pre and a -post target defined where you can add customized code.
#
# This makefile implements configuration specific macros and targets.


# Include project Makefile
ifeq "${IGNORE_LOCAL}" "TRUE"
# do not include local makefile. User is passing all local related variables already
else
include Makefile
# Include makefile containing local settings
ifeq "$(wildcard nbproject/Makefile-local-default.mk)" "nbproject/Makefile-local-default.mk"
include nbproject/Makefile-local-default.mk
endif
endif

# Environment
MKDIR=mkdir -p
RM=rm -f 
MV=mv 
CP=cp 

# Macros
CND_CONF=default
ifeq ($(TYPE_IMAGE), DEBUG_RUN)
IMAGE_TYPE=debug
OUTPUT_SUFFIX=elf
DEBUGGABLE_SUFFIX=elf
FINAL_IMAGE=${DISTDIR}/firmware.${IMAGE_TYPE}.${OUTPUT_SUFFIX}
else
IMAGE_TYPE=production
OUTPUT_SUFFIX=hex
DEBUGGABLE_SUFFIX=elf
FINAL_IMAGE=${DISTDIR}/firmware.${IMAGE_TYPE}.${OUTPUT_SUFFIX}
endif

ifeq ($(COMPARE_BUILD), true)
COMPARISON_BUILD=-mafrlcsj
else
COMPARISON_BUILD=
endif

# Object Directory
OBJECTDIR=build/${CND_CONF}/${IMAGE_TYPE}

# Distribution Directory
DISTDIR=dist/${CND_CONF}/${IMAGE_TYPE}

# Source Files Quoted if spaced
SOURCEFILES_QUOTED_IF_SPACED=src/display/lcd.c src/debug_uart/debug_uart.c src/main.c src/robot/path.c src/robot/state.c src/sensors/motor/motor.c src/uart/protocol.c src/uart/uart.c

# Object Files Quoted if spaced
OBJECTFILES_QUOTED_IF_SPACED=${OBJECTDIR}/src/display/lcd.o ${OBJECTDIR}/src/debug_uart/debug_uart.o ${OBJECTDIR}/src/main.o ${OBJECTDIR}/src/robot/path.o ${OBJECTDIR}/src/robot/state.o ${OBJECTDIR}/src/sensors/motor/motor.o ${OBJECTDIR}/src/uart/protocol.o ${OBJECTDIR}/src/uart/uart.o
POSSIBLE_DEPFILES=${OBJECTDIR}/src/display/lcd.o.d ${OBJECTDIR}/src/debug_uart/debug_uart.o.d ${OBJECTDIR}/src/main.o.d ${OBJECTDIR}/src/robot/path.o.d ${OBJECTDIR}/src/robot/state.o.d ${OBJECTDIR}/src/sensors/motor/motor.o.d ${OBJECTDIR}/src/uart/protocol.o.d ${OBJECTDIR}/src/uart/uart.o.d

# Object Files
OBJECTFILES=${OBJECTDIR}/src/display/lcd.o ${OBJECTDIR}/src/debug_uart/debug_uart.o ${OBJECTDIR}/src/main.o ${OBJECTDIR}/src/robot/path.o ${OBJECTDIR}/src/robot/state.o ${OBJECTDIR}/src/sensors/motor/motor.o ${OBJECTDIR}/src/uart/protocol.o ${OBJECTDIR}/src/uart/uart.o

# Source Files
SOURCEFILES=src/display/lcd.c src/debug_uart/debug_uart.c src/main.c src/robot/path.c src/robot/state.c src/sensors/motor/motor.c src/uart/protocol.c src/uart/uart.c



CFLAGS=
ASFLAGS=
LDLIBSOPTIONS=

############# Tool locations ##########################################
# If you copy a project from one host to another, the path where the  #
# compiler is installed may be different.                             #
# If you open this project with MPLAB X in the new host, this         #
# makefile will be regenerated and the paths will be corrected.       #
#######################################################################
# fixDeps replaces a bunch of sed/cat/printf statements that slow down the build
FIXDEPS=fixDeps

.build-conf:  ${BUILD_SUBPROJECTS}
ifneq ($(INFORMATION_MESSAGE), )
	@echo $(INFORMATION_MESSAGE)
endif
	${MAKE}  -f nbproject/Makefile-default.mk ${DISTDIR}/firmware.${IMAGE_TYPE}.${OUTPUT_SUFFIX}

MP_PROCESSOR_OPTION=AVR128DB48
# ------------------------------------------------------------------------------------
# Rules for buildStep: compile
ifeq ($(TYPE_IMAGE), DEBUG_RUN)
${OBJECTDIR}/src/debug_uart/debug_uart.o: src/debug_uart/debug_uart.c  .generated_files/flags/default/53dcd174dcb26c23f82f82b3e1ed2960a57a940d .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/debug_uart" 
	@${RM} ${OBJECTDIR}/src/debug_uart/debug_uart.o.d 
	@${RM} ${OBJECTDIR}/src/debug_uart/debug_uart.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/debug_uart/debug_uart.o.d" -MT "${OBJECTDIR}/src/debug_uart/debug_uart.o.d" -MT ${OBJECTDIR}/src/debug_uart/debug_uart.o -o ${OBJECTDIR}/src/debug_uart/debug_uart.o src/debug_uart/debug_uart.c 

${OBJECTDIR}/src/display/lcd.o: src/display/lcd.c  .generated_files/flags/default/53dcd174dcb26c23f82f82b3e1ed2960a57a940d .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/display"
	@${RM} ${OBJECTDIR}/src/display/lcd.o.d
	@${RM} ${OBJECTDIR}/src/display/lcd.o
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/display/lcd.o.d" -MT "${OBJECTDIR}/src/display/lcd.o.d" -MT ${OBJECTDIR}/src/display/lcd.o -o ${OBJECTDIR}/src/display/lcd.o src/display/lcd.c

${OBJECTDIR}/src/main.o: src/main.c  .generated_files/flags/default/a1d27b7f746a5decda13694b8d757b2797775d81 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src" 
	@${RM} ${OBJECTDIR}/src/main.o.d 
	@${RM} ${OBJECTDIR}/src/main.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/main.o.d" -MT "${OBJECTDIR}/src/main.o.d" -MT ${OBJECTDIR}/src/main.o -o ${OBJECTDIR}/src/main.o src/main.c 

${OBJECTDIR}/src/robot/path.o: src/robot/path.c  .generated_files/flags/default/d1612a5a1228134fba35f1a10723340567edd0ec .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/robot" 
	@${RM} ${OBJECTDIR}/src/robot/path.o.d 
	@${RM} ${OBJECTDIR}/src/robot/path.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/robot/path.o.d" -MT "${OBJECTDIR}/src/robot/path.o.d" -MT ${OBJECTDIR}/src/robot/path.o -o ${OBJECTDIR}/src/robot/path.o src/robot/path.c 

${OBJECTDIR}/src/robot/state.o: src/robot/state.c  .generated_files/flags/default/4cca12abdbb382842fc0a739e5419565b72805 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/robot" 
	@${RM} ${OBJECTDIR}/src/robot/state.o.d 
	@${RM} ${OBJECTDIR}/src/robot/state.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/robot/state.o.d" -MT "${OBJECTDIR}/src/robot/state.o.d" -MT ${OBJECTDIR}/src/robot/state.o -o ${OBJECTDIR}/src/robot/state.o src/robot/state.c 

${OBJECTDIR}/src/sensors/motor/motor.o: src/sensors/motor/motor.c  .generated_files/flags/default/8d7d31d1216d298316bd24a409361cabf23d2172 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/sensors/motor" 
	@${RM} ${OBJECTDIR}/src/sensors/motor/motor.o.d 
	@${RM} ${OBJECTDIR}/src/sensors/motor/motor.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/sensors/motor/motor.o.d" -MT "${OBJECTDIR}/src/sensors/motor/motor.o.d" -MT ${OBJECTDIR}/src/sensors/motor/motor.o -o ${OBJECTDIR}/src/sensors/motor/motor.o src/sensors/motor/motor.c 

${OBJECTDIR}/src/uart/protocol.o: src/uart/protocol.c  .generated_files/flags/default/8594be2587477c3b5d67a2bf724a3719bd042c1a .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/uart" 
	@${RM} ${OBJECTDIR}/src/uart/protocol.o.d 
	@${RM} ${OBJECTDIR}/src/uart/protocol.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/uart/protocol.o.d" -MT "${OBJECTDIR}/src/uart/protocol.o.d" -MT ${OBJECTDIR}/src/uart/protocol.o -o ${OBJECTDIR}/src/uart/protocol.o src/uart/protocol.c 

${OBJECTDIR}/src/uart/uart.o: src/uart/uart.c  .generated_files/flags/default/a91be3d292eb49ad0c45de5c781ab229038774ad .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/uart" 
	@${RM} ${OBJECTDIR}/src/uart/uart.o.d 
	@${RM} ${OBJECTDIR}/src/uart/uart.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -D__DEBUG=1 -g -DDEBUG  -gdwarf-2  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/uart/uart.o.d" -MT "${OBJECTDIR}/src/uart/uart.o.d" -MT ${OBJECTDIR}/src/uart/uart.o -o ${OBJECTDIR}/src/uart/uart.o src/uart/uart.c 

else
${OBJECTDIR}/src/debug_uart/debug_uart.o: src/debug_uart/debug_uart.c  .generated_files/flags/default/df311ffab77a47729b85e4aa8d364e40b8d042a1 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/debug_uart" 
	@${RM} ${OBJECTDIR}/src/debug_uart/debug_uart.o.d 
	@${RM} ${OBJECTDIR}/src/debug_uart/debug_uart.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/debug_uart/debug_uart.o.d" -MT "${OBJECTDIR}/src/debug_uart/debug_uart.o.d" -MT ${OBJECTDIR}/src/debug_uart/debug_uart.o -o ${OBJECTDIR}/src/debug_uart/debug_uart.o src/debug_uart/debug_uart.c 

${OBJECTDIR}/src/display/lcd.o: src/display/lcd.c  .generated_files/flags/default/df311ffab77a47729b85e4aa8d364e40b8d042a1 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/display"
	@${RM} ${OBJECTDIR}/src/display/lcd.o.d
	@${RM} ${OBJECTDIR}/src/display/lcd.o
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/display/lcd.o.d" -MT "${OBJECTDIR}/src/display/lcd.o.d" -MT ${OBJECTDIR}/src/display/lcd.o -o ${OBJECTDIR}/src/display/lcd.o src/display/lcd.c

${OBJECTDIR}/src/main.o: src/main.c  .generated_files/flags/default/82a25784ba38e2889107b63436e8184188bf4dd4 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src" 
	@${RM} ${OBJECTDIR}/src/main.o.d 
	@${RM} ${OBJECTDIR}/src/main.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/main.o.d" -MT "${OBJECTDIR}/src/main.o.d" -MT ${OBJECTDIR}/src/main.o -o ${OBJECTDIR}/src/main.o src/main.c 

${OBJECTDIR}/src/robot/path.o: src/robot/path.c  .generated_files/flags/default/98359c0b0d53177a5da75f9f24882b9a6a9eb76d .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/robot" 
	@${RM} ${OBJECTDIR}/src/robot/path.o.d 
	@${RM} ${OBJECTDIR}/src/robot/path.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/robot/path.o.d" -MT "${OBJECTDIR}/src/robot/path.o.d" -MT ${OBJECTDIR}/src/robot/path.o -o ${OBJECTDIR}/src/robot/path.o src/robot/path.c 

${OBJECTDIR}/src/robot/state.o: src/robot/state.c  .generated_files/flags/default/4ac804b31830e581be40267966814e9ecc1722dc .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/robot" 
	@${RM} ${OBJECTDIR}/src/robot/state.o.d 
	@${RM} ${OBJECTDIR}/src/robot/state.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/robot/state.o.d" -MT "${OBJECTDIR}/src/robot/state.o.d" -MT ${OBJECTDIR}/src/robot/state.o -o ${OBJECTDIR}/src/robot/state.o src/robot/state.c 

${OBJECTDIR}/src/sensors/motor/motor.o: src/sensors/motor/motor.c  .generated_files/flags/default/de08eb449c93ba6b3ee3cc8788dbfe60ead079e2 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/sensors/motor" 
	@${RM} ${OBJECTDIR}/src/sensors/motor/motor.o.d 
	@${RM} ${OBJECTDIR}/src/sensors/motor/motor.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/sensors/motor/motor.o.d" -MT "${OBJECTDIR}/src/sensors/motor/motor.o.d" -MT ${OBJECTDIR}/src/sensors/motor/motor.o -o ${OBJECTDIR}/src/sensors/motor/motor.o src/sensors/motor/motor.c 

${OBJECTDIR}/src/uart/protocol.o: src/uart/protocol.c  .generated_files/flags/default/adf0e89829d04fe2a7e48ac6102110f1054b4e72 .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/uart" 
	@${RM} ${OBJECTDIR}/src/uart/protocol.o.d 
	@${RM} ${OBJECTDIR}/src/uart/protocol.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/uart/protocol.o.d" -MT "${OBJECTDIR}/src/uart/protocol.o.d" -MT ${OBJECTDIR}/src/uart/protocol.o -o ${OBJECTDIR}/src/uart/protocol.o src/uart/protocol.c 

${OBJECTDIR}/src/uart/uart.o: src/uart/uart.c  .generated_files/flags/default/12584d73e6fb1345b7bd634caea7113a4b29b42a .generated_files/flags/default/da39a3ee5e6b4b0d3255bfef95601890afd80709
	@${MKDIR} "${OBJECTDIR}/src/uart" 
	@${RM} ${OBJECTDIR}/src/uart/uart.o.d 
	@${RM} ${OBJECTDIR}/src/uart/uart.o 
	${MP_CC} $(MP_EXTRA_CC_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -c  -x c -D__$(MP_PROCESSOR_OPTION)__   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -DXPRJ_default=$(CND_CONF)  $(COMPARISON_BUILD)  -gdwarf-3 -mno-const-data-in-progmem     -MD -MP -MF "${OBJECTDIR}/src/uart/uart.o.d" -MT "${OBJECTDIR}/src/uart/uart.o.d" -MT ${OBJECTDIR}/src/uart/uart.o -o ${OBJECTDIR}/src/uart/uart.o src/uart/uart.c 

endif

# ------------------------------------------------------------------------------------
# Rules for buildStep: assemble
ifeq ($(TYPE_IMAGE), DEBUG_RUN)
else
endif

# ------------------------------------------------------------------------------------
# Rules for buildStep: assembleWithPreprocess
ifeq ($(TYPE_IMAGE), DEBUG_RUN)
else
endif

# ------------------------------------------------------------------------------------
# Rules for buildStep: link
ifeq ($(TYPE_IMAGE), DEBUG_RUN)
${DISTDIR}/firmware.${IMAGE_TYPE}.${OUTPUT_SUFFIX}: ${OBJECTFILES}  nbproject/Makefile-${CND_CONF}.mk    
	@${MKDIR} ${DISTDIR} 
	${MP_CC} $(MP_EXTRA_LD_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -Wl,-Map=${DISTDIR}/firmware.${IMAGE_TYPE}.map  -D__DEBUG=1  -DXPRJ_default=$(CND_CONF)  -Wl,--defsym=__MPLAB_BUILD=1   -mdfp="${DFP_DIR}/xc8"   -gdwarf-2 -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -gdwarf-3 -mno-const-data-in-progmem     $(COMPARISON_BUILD) -Wl,--memorysummary,${DISTDIR}/memoryfile.xml -o ${DISTDIR}/firmware.${IMAGE_TYPE}.${DEBUGGABLE_SUFFIX}  -o ${DISTDIR}/firmware.${IMAGE_TYPE}.${OUTPUT_SUFFIX}  ${OBJECTFILES_QUOTED_IF_SPACED}      -Wl,--start-group  -Wl,-lm -Wl,--end-group  -Wl,--defsym=__MPLAB_DEBUG=1,--defsym=__DEBUG=1
	@${RM} ${DISTDIR}/firmware.${IMAGE_TYPE}.hex 


else
${DISTDIR}/firmware.${IMAGE_TYPE}.${OUTPUT_SUFFIX}: ${OBJECTFILES}  nbproject/Makefile-${CND_CONF}.mk   
	@${MKDIR} ${DISTDIR} 
	${MP_CC} $(MP_EXTRA_LD_PRE) -mcpu=$(MP_PROCESSOR_OPTION) -Wl,-Map=${DISTDIR}/firmware.${IMAGE_TYPE}.map  -DXPRJ_default=$(CND_CONF)  -Wl,--defsym=__MPLAB_BUILD=1   -mdfp="${DFP_DIR}/xc8"  -Wl,--gc-sections -O2 -ffunction-sections -fdata-sections -fshort-enums -fno-common -funsigned-char -funsigned-bitfields -I"src" -Wall -gdwarf-3 -mno-const-data-in-progmem     $(COMPARISON_BUILD) -Wl,--memorysummary,${DISTDIR}/memoryfile.xml -o ${DISTDIR}/firmware.${IMAGE_TYPE}.${DEBUGGABLE_SUFFIX}  -o ${DISTDIR}/firmware.${IMAGE_TYPE}.${DEBUGGABLE_SUFFIX}  ${OBJECTFILES_QUOTED_IF_SPACED}      -Wl,--start-group  -Wl,-lm -Wl,--end-group 
	${MP_CC_DIR}/avr-objcopy -O ihex "${DISTDIR}/firmware.${IMAGE_TYPE}.${DEBUGGABLE_SUFFIX}" "${DISTDIR}/firmware.${IMAGE_TYPE}.hex"

endif


# Subprojects
.build-subprojects:


# Subprojects
.clean-subprojects:

# Clean Targets
.clean-conf: ${CLEAN_SUBPROJECTS}
	${RM} -r ${OBJECTDIR}
	${RM} -r ${DISTDIR}

# Enable dependency checking
.dep.inc: .depcheck-impl

DEPFILES=$(wildcard ${POSSIBLE_DEPFILES})
ifneq (${DEPFILES},)
include ${DEPFILES}
endif
