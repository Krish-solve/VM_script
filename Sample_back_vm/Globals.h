// Globals.h
// Header file for global variable declarations
#ifndef INC_GLOBALS_H_
#define INC_GLOBALS_H_

#include <stdio.h>
#include <stdint.h>

// Modbus and Frame Constants
#define Read_Holding_Registers 0x03
#define Write_Single_Register 0x06
#define Write_Multiple_Register 0x10
#define Max_Frame_Length 160
#define HOLDING_REGISTER_COUNT 126

// Sensor Types
#define Voltage 0
#define Current 1
#define Resistance 2
#define NTC_20K 4
#define NTC_10K 3
#define PT_1000 5
#define Digital 6
#define Dry_Contact 0x08
#define V_Ref 10


#define COIL_COUNT 45
extern uint8_t Coils[COIL_COUNT]; // Declare the array
// Global Variable Declarations
extern uint16_t crc, Analog_Out_Value[4], Analog_Raw_Values[8];
extern uint8_t Dipswitches_State;
extern uint32_t Current_Time, Last_Time, Selected_Baud;
extern uint16_t Modbus_Silence_Time_Ms;
extern uint8_t Function_Type, Frame_Type, Modbus_Frame[50], Digital_Outputs, Rx_Data, Modbus_Response[66], Protocol, Device_Address, Frame_Completed;
extern uint16_t Digital_Holding_Registers[4], Holding_Registers[100], Quantity, Register_value, Frame_Index, Response_Length, Start_Address, Byte_Count;
extern uint32_t Volt, Curr, Res;
extern float A_Ref, ADC_Res, Analog_In_Value[8];
extern char buffer[100], uart_buffer[50];
extern uint8_t ADC_Completed;
extern uint8_t AI_Mode[8] ;
extern uint8_t AO_Mode[8],  Digital_Count[8] ;
extern float Gain_Check ;
extern float Sampled_Value[8] ;
extern volatile uint8_t Digital_Inputs ;
extern float Analog_value[3] ;
extern uint8_t old_coils[6];
extern float sample_out[4]  ;
extern uint16_t EN_Mode ;
extern uint8_t Const_Write;
#define VM_FRAME_MAX 256  // adjust size based on your VM bytecode length
extern int datetime_set_flag ;
extern uint8_t VM_Frame[VM_FRAME_MAX];
extern uint16_t VM_FrameIndex ;
extern uint8_t VM_FrameReady ;   // flag: 1 = complete frame is ready
extern uint8_t Validated_VM_Frame[VM_FRAME_MAX];
extern uint8_t Validated_VM_FrameLen ;
 // Each coil is 1 byte: 0 (OFF) or 1 (ON)
extern uint8_t First_Time ;
extern uint8_t use_sample_values;
extern float Analog_Const[13];
extern uint8_t Binary_Const[13];

#endif /* INC_GLOBALS_H_ */
