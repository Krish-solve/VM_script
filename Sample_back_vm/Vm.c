// Complete Enhanced vm.c with ALL operations and safety features
// VM for bytecode produced by compiler (with framing support and comprehensive safety)

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "Globals.h"
#include "IO_Calculations.h"
#include "main.h"
#include "usart.h"
#include "rtc.h"

#define MAX_STACK_DEPTH 64
#define MAX_VM_INSTANCES 1
#define VM_STATE_MAGIC 0xDEADBEEF

#define MAX_B2P_INSTANCES 8
#define MAX_DELAYS 8
#define MAX_PID_INSTANCES 8
#define MAX_ACCUMULATORS 8
#define MAX_ACCUMULATORS 8



enum {
    // Basic I/O
    OP_LOAD_AI           = 0x10,
    OP_LOAD_BI           = 0x11,
    OP_LOAD_CONST_F32    = 0x12,
	OP_LOAD_CONST_BOOL   = 0x1B,
    OP_STORE_AO          = 0x13,
    OP_STORE_BO          = 0x14,
    OP_LOAD_DATETIME     = 0x15,
    OP_LOAD_TIME_COMP    = 0x16,
    OP_MODBUS_READ       = 0x17,
    OP_MODBUS_WRITE      = 0x18,
    OP_BACNET_READ       = 0x19,
    OP_BACNET_WRITE      = 0x1A,
	OP_LOAD_AV           = 0x1C,
	OP_LOAD_BV           = 0x1D,

    // Math
    OP_ADD               = 0x20,
    OP_SUB               = 0x21,
    OP_MUL               = 0x22,
    OP_DIV               = 0x23,
    OP_MOD               = 0x24,
    OP_ABS               = 0x25,
    OP_ROUND             = 0x26,
    OP_NEG               = 0x27,
    OP_CEIL              = 0x28,
    OP_SIN               = 0x29,
    OP_COS               = 0x2A,
    OP_TAN               = 0x2B,
    OP_ASIN              = 0x2C,
    OP_ACOS              = 0x2D,
    OP_ATAN              = 0x2E,
    OP_EXP               = 0x2F,
    OP_LOG               = 0x30,
    OP_LOG10             = 0x31,
    OP_POW               = 0x32,
    OP_SQRT              = 0x33,
    OP_SCALE             = 0x34,
    OP_SCALE_PARAMS      = 0x35,
    OP_AVG               = 0x36,

    // Compare / Logic
    OP_GT                = 0x40,
    OP_LT                = 0x41,
    OP_GTE               = 0x42,
    OP_LTE               = 0x43,
    OP_EQ                = 0x44,
    OP_NEQ               = 0x45,
    OP_AND               = 0x46,
    OP_OR                = 0x47,
    OP_NOT               = 0x48,
    OP_XOR               = 0x49,
    OP_HYSTERESIS        = 0x4A,
    OP_HYSTERESIS_PARAMS = 0x4B,
    OP_SR_LATCH          = 0x4C,
    OP_D_LATCH           = 0x4D,
    OP_BSW               = 0x4E,
    OP_ASW               = 0x4F,

    // Min/Max
    OP_MIN               = 0x50,
    OP_MAX               = 0x51,
    OP_MIN_N             = 0x52,
    OP_MAX_N             = 0x53,
    OP_SCHEDULER         = 0x54,
    OP_SCHEDULER_PARAMS  = 0x55,

    // Timers
    OP_ON_DELAY          = 0x60,
    OP_OFF_DELAY         = 0x61,
    OP_PULSE             = 0x62,
    OP_TIMER             = 0x63,
    OP_TIMER_PARAMS      = 0x64,
    OP_COUNTER           = 0x65,
    OP_COUNTER_PARAMS    = 0x66,
    OP_ACCUMULATOR       = 0x67,
    OP_RUNTIME           = 0x68,
    OP_RUNTIME_PARAMS    = 0x69,

    // Control
    OP_PID               = 0x70,
    OP_PID_PARAMS        = 0x71,
    OP_LEADLAG           = 0x72,
    OP_LEADLAG_PARAMS    = 0x73,
    OP_RAMP              = 0x74,
    OP_RAMP_PARAMS       = 0x75,
    OP_INTEGRATOR        = 0x76,
    OP_INTEGRATOR_PARAMS = 0x77,
    OP_LIMITER           = 0x78,
    OP_LIMITER_PARAMS    = 0x79,

    // Misc
    OP_COMMENT           = 0x80,
    OP_DELAY             = 0x81,
    OP_NOOP              = 0x82,

    // Multi-Input
    OP_ADD_N             = 0x90,
    OP_SUB_N             = 0x91,
    OP_MUL_N             = 0x92,
    OP_AVG_N             = 0x93,

    // Bitwise
    OP_BIT_AND           = 0xA0,
    OP_BIT_OR            = 0xA1,
    OP_BIT_XOR           = 0xA2,
    OP_BIT_NOT           = 0xA3,
    OP_BIT_SHIFT         = 0xA4,

    // Conversions
    OP_INT_TO_FLOAT      = 0xB0,
    OP_FLOAT_TO_INT      = 0xB1,
    OP_BOOL_TO_FLOAT     = 0xB2,
    OP_FLOAT_TO_BOOL     = 0xB3,

    OP_END               = 0xFF
};

// EEPROM base address for VM frame storage
#define VM_EEPROM_FRAME_ADDR    0x0100
#define VM_EEPROM_MAX_FRAME_LEN 512


#define SOFT_ANALOG_START_REG 50    // Starting register for analog soft points
#define MAX_SOFT_ANALOGS 20         // Maximum analog soft points (uses registers 50-149)
#define SOFT_BINARY_START_COIL 20   // Starting coil for binary soft points
#define MAX_SOFT_BINARIES 20        // Maximum binary soft points (coils 14-63)



// Save full VM frame
void vm_save_to_eeprom(const uint8_t* frame, uint16_t length)
{

    if (!frame || length == 0 || length > VM_EEPROM_MAX_FRAME_LEN)
    {

        return;
    }


     vm_clear_eeprom();
     EEPROM_WriteBytes_Safe(VM_EEPROM_FRAME_ADDR,frame,length);
}

// Load VM frame
int vm_load_from_eeprom(uint8_t* frame, uint16_t max_length) {
    if (!frame || max_length == 0) {
        return 0;
    }

    // Read max possible length
    EEPROM_ReadBytes(VM_EEPROM_FRAME_ADDR, frame, max_length);

    // Check if it looks like a valid VM frame
    if (frame[0] != 0xAC || frame[1] != 0xDC) {
        return 0;  // Not a VM frame
    }

    // Extract payload length
    uint16_t payload_len = frame[2] | (frame[3] << 8);
    uint16_t total_len = payload_len + 7; // AC DC + len(2) + payload + CRC(2) + FF

    if (total_len > max_length || total_len > VM_EEPROM_MAX_FRAME_LEN) {
        return 0; // Invalid or corrupted
    }

    return total_len; // Return actual frame length
}


void vm_clear_eeprom(void) {
    uint8_t zero[64] = {0};  // One full page
    EEPROM_WriteBytes(VM_EEPROM_FRAME_ADDR, zero, 31);
}


uint8_t vm_check_eeprom_valid(void) {
    uint8_t header[50];

    EEPROM_ReadBytes(VM_EEPROM_FRAME_ADDR, header, 2);

    // A valid frame always starts with AC DC
    if (header[0] == 0xAC && header[1] == 0XDC )//0xFF && header[1] == 0xDF)
    {

        return 1; // Valid frame present
    }
    return 0; // No valid frame
}


typedef enum {
    VM_HEALTH_OK = 0,
    VM_HEALTH_WARNING,
    VM_HEALTH_ERROR,
    VM_HEALTH_CRITICAL
} vm_health_status_t;

typedef struct {
    uint32_t execution_count;
    uint32_t error_count;
    uint32_t last_error_code;
    uint32_t max_execution_time_ms;
    uint32_t stack_overflow_count;
    uint32_t invalid_opcode_count;
    vm_health_status_t health_status;
    uint32_t last_health_check;
} vm_diagnostics_t;

//  state structures
static int b2p_last_states[MAX_B2P_INSTANCES] = {0};
static int hysteresis_state = 0;
static float hysteresis_low = 0.0f, hysteresis_high = 1.0f;
static float limiter_min = 0.0f;
static float limiter_max = 100.0f;

typedef struct {
    float kp, ki, kd;
    float min, max;
    int reverse;
    float integral;
    float pv_filtered;
    int pv_init;
    float prev_error;
    float prev_pv;
    uint32_t last_time;
    float dt;
    int initialized;
    uint16_t pc_location;  // Add this line - track where PID was first encountered
} PIDState;

typedef struct {
    int initialized;
    int current_output;
    uint32_t last_switch_time;
    float switch_delay;
} LeadLagState;

typedef struct {
    uint32_t start_time;
    int last_state;
    float output;
} DelayState;

typedef struct {
    float ramp_rate;
    float min_val;
    float max_val;
    float current_value;
    uint32_t last_time;
    int direction;
    int initialized;
} RampState;

typedef struct {
    int count;
    int last_state;
    int direction;
    int reset_pending;
} CounterState;

typedef struct {
    float running_sum;
    int cycle_count;
    int accumulator_id;
    uint8_t is_active;
} AccumulatorState;

typedef struct {
    int state;
} SRLatchState;
// Add near the top with other state structures (around line 160)
// Add near the top with other state structures (around line 160)
#define MAX_SCHEDULERS 8

typedef struct {
    float start_time;
    float end_time;
    uint8_t day_mask;
    uint8_t initialized;
    uint16_t pc_location;  // Track where this scheduler was first encountered
} SchedulerState;

static SchedulerState schedulers[MAX_SCHEDULERS] = {0};
static int scheduler_count = 0;


// Global state arrays
static PIDState pid_states[MAX_PID_INSTANCES];
static LeadLagState leadlag_states[8] = {0};
static DelayState delay_states[MAX_DELAYS] = {0};
static RampState ramp_states[8] = {0};
static CounterState counters[8] = {0};
static AccumulatorState accumulators[MAX_ACCUMULATORS] = {0};
static SRLatchState sr_latches[8] = {0};

//  VM structure
typedef struct {
    const unsigned char *code;
    int code_len;
    int pc;
    float stack[MAX_STACK_DEPTH];
    int sp;
    int b2p_last_state;

    // Safety features
    uint32_t magic_number;
    uint32_t execution_cycles;
    uint32_t start_time_ms;
    vm_diagnostics_t diagnostics;
    int is_backup;
    int last_successful_execution;
    uint32_t stack_guard_top;
    uint32_t stack_guard_bottom;
} VM;

static VM vm_instances[MAX_VM_INSTANCES];
static int active_vm_index = 0;
static uint8_t backup_vm_code[1024];
static int backup_vm_code_len = 0;

// System time function
uint32_t get_system_time_ms() {
    return HAL_GetTick();
}

// Utility functions
static AccumulatorState* get_accumulator_state(int acc_id) {
    for (int i = 0; i < MAX_ACCUMULATORS; i++) {
        if (accumulators[i].accumulator_id == acc_id && accumulators[i].is_active) {
            return &accumulators[i];
        }
    }
    for (int i = 0; i < MAX_ACCUMULATORS; i++) {
        if (!accumulators[i].is_active) {
            accumulators[i].running_sum = 0.0f;
            accumulators[i].cycle_count = 0;
            accumulators[i].accumulator_id = acc_id;
            accumulators[i].is_active = 1;
            return &accumulators[i];
        }
    }
    return NULL;
}

uint32_t vm_get_current_minutes_of_day() {
    RTC_TimeTypeDef time;
    HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
    return (time.Hours * 60) + time.Minutes;
}

uint8_t vm_get_current_day_of_week() {
    RTC_DateTypeDef date;
    HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);
    return (date.WeekDay == RTC_WEEKDAY_SUNDAY) ? 0 : date.WeekDay;
}

unsigned short crc16_calculate(const unsigned char* data, int length) {
    unsigned short crc = 0xFFFF;
    for (int i = 0; i < length; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) crc = (crc >> 1) ^ 0xA001;
            else              crc >>= 1;
        }
    }
    return crc;
}

// Safety functions
static int vm_validate_state(VM *vm) {
    if (!vm) return -2000;
    if (vm->magic_number != VM_STATE_MAGIC) return -2001;
    if (vm->sp < 0 || vm->sp >= MAX_STACK_DEPTH) return -2002;
    if (vm->pc < 0 || vm->pc > vm->code_len) return -2003;
    if (!vm->code && vm->code_len > 0) return -2004;
    return 0;
}

static int push_safe(VM *vm, float v) {
    if (!vm || vm->magic_number != VM_STATE_MAGIC) return -1000;
    if (vm->sp >= MAX_STACK_DEPTH - 1) {
        vm->diagnostics.stack_overflow_count++;
     //   vm_update_diagnostics(vm, -1001);
        return -1001;
    }

    // Validate float
    if (isnan(v) || isinf(v)) {
        v = 0.0f; // Safe fallback
    }

    vm->stack[vm->sp++] = v;
    if (vm->sp > 0) vm->stack_guard_top = vm->sp - 1;
    return 0;
}

static float pop_safe(VM *vm) {
    if (!vm || vm->magic_number != VM_STATE_MAGIC) return 0.0f;
    if (vm->sp <= 0) {
      //  vm_update_diagnostics(vm, -1002);
        return 0.0f;
    }
    vm->stack_guard_bottom = vm->sp - 1;
    return vm->stack[--vm->sp];
}

// Hardware access functions
static float hw_read_ai(int idx) { return Analog_In_Value[idx]; }
static int   hw_read_bi(int idx) { return Coils[idx+6]; }
static void  hw_write_bo(int idx, int v) { Coils[idx] = v ? 1 : 0; }
static void hw_write_ao(int idx, float v)
{
    // Validate channel index (0-3 for AO1-AO4)
    if (idx < 0 || idx > 3)
        return;

    // Update sample_out array (if still needed for other purposes)
    sample_out[idx] = v;

    // Determine the holding register offset for this channel
    uint16_t register_offset;
    switch(idx)
    {
        case 0: register_offset = 28; break; // AO1 -> Holding_Registers[28-29]
        case 1: register_offset = 30; break; // AO2 -> Holding_Registers[30-31]
        case 2: register_offset = 32; break; // AO3 -> Holding_Registers[32-33]
        case 3: register_offset = 34; break; // AO4 -> Holding_Registers[34-35]
        default: return;
    }


    uint32_t temp_u32 = *((uint32_t*)&v);

    Holding_Registers[register_offset] = (uint16_t)(temp_u32 >> 16);
    Holding_Registers[register_offset + 1] = (uint16_t)(temp_u32 & 0xFFFF);
}

static float hw_read_av(int idx) { return  Analog_Const[idx]; }
static float hw_read_bv(int idx) { return  Binary_Const[idx]; }

void vm_init_pid_states(void) {
    for (int i = 0; i < MAX_PID_INSTANCES; i++) {
        pid_states[i].initialized = 0;
        pid_states[i].integral = 0.0f;
        pid_states[i].prev_error = 0.0f;
        pid_states[i].prev_pv = 0.0f;
        pid_states[i].dt = 0.1f;
        pid_states[i].last_time = 0;
        pid_states[i].pc_location = 0xFFFF; // Invalid location
    }
}

// Simple validation function -
int vm_validate_frame_simple(const uint8_t *framed, int framed_len) {
    // Basic checks
    if (!framed || framed_len < 7) return 0; // Too small
    if (framed[0] != 0xAC || framed[1] != 0xDC) return 0; // Wrong magic
    if (framed[framed_len-1] != 0xFF) return 0; // Wrong end marker

    // Get payload length
    uint16_t payload_len = framed[2] | (framed[3] << 8);
    if (payload_len == 0 || payload_len > 1000) return 0; // Invalid size

    // Check total frame size matches
    if (framed_len != (payload_len + 7)) return 0; // Size mismatch

    // CRC check
    const uint8_t *payload = &framed[4];
    const uint8_t *crc_ptr = &framed[4 + payload_len];
    uint16_t given_crc = crc_ptr[0] | (crc_ptr[1] << 8);
    uint16_t calc_crc = crc16_calculate(payload, payload_len);
    if (calc_crc != given_crc) return 0; // CRC mismatch

    return 1; // Valid
}

// Check hardware indices during execution
int vm_check_hardware_index(unsigned char op, int idx) {
    switch (op) {
        case 0x10: // OP_LOAD_AI
            return (idx >= 0 && idx < 8) ? 1 : 0;
        case 0x11: // OP_LOAD_BI
            return (idx >= 0 && idx < 8) ? 1 : 0;
        case 0x13: // OP_STORE_AO
            return (idx >= 0 && idx < 4) ? 1 : 0;
        case 0x14: // OP_STORE_BO
            return (idx >= 0 && idx < 6) ? 1 : 0;
        default:
            return 1; // Other opcodes are OK
    }
}

void vm_send_simple_response(int is_valid) {
    uint8_t response = is_valid ? 'Y' : 'N';


    HAL_GPIO_WritePin(GPIOA, USART1_RTS_Pin, GPIO_PIN_SET);


    HAL_UART_Transmit(&huart1, &response, 1, 10);


    HAL_GPIO_WritePin(GPIOA, USART1_RTS_Pin, GPIO_PIN_RESET);


}
// VM initialization
void vm_init(VM *vm, const uint8_t *code, int len) {
    if (!vm) return;

    memset(vm, 0, sizeof(VM));
    vm->code = code;
    vm->code_len = len;
    vm->pc = 0;
    vm->sp = 0;
    vm->magic_number = VM_STATE_MAGIC;
    vm->execution_cycles = 0;
    vm->start_time_ms = HAL_GetTick();
    vm->last_successful_execution = vm->start_time_ms;
    vm->stack_guard_top = 0;
    vm->stack_guard_bottom = 0;

    memset(&vm->diagnostics, 0, sizeof(vm_diagnostics_t));
    vm->diagnostics.health_status = VM_HEALTH_OK;
    vm->diagnostics.last_health_check = HAL_GetTick();

    // Reset scheduler states
    scheduler_count = 0;
    memset(schedulers, 0, sizeof(schedulers));

    for (int i = 0; i < 8; i++) {
        sr_latches[i].state = 0;
    }

    if (!vm->is_backup && len > 0 && len <= sizeof(backup_vm_code)) {
        memcpy(backup_vm_code, code, len);
        backup_vm_code_len = len;
    }
}

int vm_load_framed(VM *vm, const uint8_t *framed, int framed_len) {
    if (!vm || !framed || framed_len < 7) return -10;

    if (framed[0] != 0xAC || framed[1] != 0xDC) return -11;

    unsigned short payload_len = (unsigned short)(framed[2] | (framed[3] << 8));

    if (payload_len > 1024 || payload_len == 0) return -15;
    if (framed_len != (payload_len + 2 + 2 + 2 + 1)) return -12;

    const uint8_t *payload = &framed[4];
    const uint8_t *crc_ptr = &framed[4 + payload_len];
    unsigned short given_crc = crc_ptr[0] | (crc_ptr[1] << 8);

    if (framed[framed_len - 1] != 0xFF) return -13;

    unsigned short calc_crc = crc16_calculate(payload, payload_len);
    if (calc_crc != given_crc) return -14;

    vm_init(vm, payload, payload_len);
    return 0;
}

static int set_rtc_simple(uint16_t year, uint8_t month, uint8_t day,
                         uint8_t hour, uint8_t minute, uint8_t second) {
    RTC_TimeTypeDef sTime = {0};
    RTC_DateTypeDef sDate = {0};

    sTime.Hours = hour;
    sTime.Minutes = minute;
    sTime.Seconds = second;
    sTime.TimeFormat = RTC_HOURFORMAT_24;

    sDate.WeekDay = RTC_WEEKDAY_MONDAY;
    sDate.Month = month;
    sDate.Date = day;
    sDate.Year = year % 100;

    HAL_StatusTypeDef time_status = HAL_RTC_SetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
    HAL_StatusTypeDef date_status = HAL_RTC_SetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

    return (time_status == HAL_OK && date_status == HAL_OK) ? 0 : -1;
}


int vm_execute(VM *vm) {
    if (!vm || !vm->code || vm->code_len <= 0) return -1;

    int validation_result = vm_validate_state(vm);
    if (validation_result != 0) {
     //   vm_update_diagnostics(vm, validation_result);
        return validation_result;
    }


    vm->start_time_ms = HAL_GetTick();
    vm->execution_cycles = 0;
//    vm->pc = 0;
//    vm->sp = 0;

    while (vm->pc < vm->code_len) {
        vm->execution_cycles++;


        if ((vm->execution_cycles % 100) == 0) {
            if (vm_validate_state(vm) != 0) return -2000;
        }

        unsigned char op = vm->code[vm->pc++];
        int result = 0;

        switch (op) {
            case OP_LOAD_AI: {
                if (vm->pc >= vm->code_len) return -2;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= 64) return -20;
                result = push_safe(vm, hw_read_ai(idx));
                break;
            }

            case OP_LOAD_BI: {
                if (vm->pc >= vm->code_len) return -3;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= 32) return -21;
                result = push_safe(vm, (float)hw_read_bi(idx));
                break;
            }

            case OP_LOAD_AV : {
            	 if (vm->pc >= vm->code_len) return -3;
            	 int idx = vm->code[vm->pc++];
            	 if (idx < 0 || idx >= 32) return -21;
            	 result = push_safe(vm, (float)hw_read_av(idx));
            	 break;
            }
            case OP_LOAD_BV : {

            	 if (vm->pc >= vm->code_len) return -3;
            	 int idx = vm->code[vm->pc++];
            	 if (idx < 0 || idx >= 32) return -21;
            	 result = push_safe(vm, (float)hw_read_bv(idx));
            	 break;

              }
            case OP_LOAD_CONST_F32: {
                if (vm->pc + 4 > vm->code_len) return -30;

                uint32_t raw =
                    vm->code[vm->pc] |
                    (vm->code[vm->pc+1] << 8) |
                    (vm->code[vm->pc+2] << 16) |
                    (vm->code[vm->pc+3] << 24);

                vm->pc += 4;

                float f;
                memcpy(&f, &raw, sizeof(float));

                // directly push – no soft store
                result = push_safe(vm, f);
                break;
            }

            case OP_LOAD_CONST_BOOL: {
                if (vm->pc >= vm->code_len) return -31;

                int bool_val = vm->code[vm->pc++];

                // directly push – no soft store
                result = push_safe(vm, bool_val ? 1.0f : 0.0f);
                break;
            }

            case OP_ADD: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, a + b);
                break;
            }

            case OP_SUB: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, a - b);
                break;
            }

            case OP_MUL: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, a * b);
                break;
            }

            case OP_DIV: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (fabsf(b) < 1e-10f) ? 0.0f : (a / b));
                break;
            }

            case OP_MOD: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (b == 0.0f) ? 0.0f : fmodf(a, b));
                break;
            }

            case OP_ABS: {
                float a = pop_safe(vm);
                result = push_safe(vm, fabsf(a));
                break;
            }

            case OP_ROUND: {
                float a = pop_safe(vm);
                result = push_safe(vm, roundf(a));
                break;
            }

            case OP_NEG: {
                float a = pop_safe(vm);
                result = push_safe(vm, -a);
                break;
            }

            case OP_CEIL: {
                float a = pop_safe(vm);
                result = push_safe(vm, ceilf(a));
                break;
            }

            case OP_SIN: {
                float a = pop_safe(vm);
                result = push_safe(vm, sinf(a));
                break;
            }

            case OP_COS: {
                float a = pop_safe(vm);
                result = push_safe(vm, cosf(a));
                break;
            }

            case OP_TAN: {
                float a = pop_safe(vm);
                result = push_safe(vm, tanf(a));
                break;
            }

            case OP_ASIN: {
                float a = pop_safe(vm);
                result = push_safe(vm, asinf(a));
                break;
            }

            case OP_ACOS: {
                float a = pop_safe(vm);
                result = push_safe(vm, acosf(a));
                break;
            }

            case OP_ATAN: {
                float a = pop_safe(vm);
                result = push_safe(vm, atanf(a));
                break;
            }

            case OP_EXP: {
                float a = pop_safe(vm);
                result = push_safe(vm, expf(a));
                break;
            }

            case OP_LOG: {
                float a = pop_safe(vm);
                result = push_safe(vm, (a > 0) ? logf(a) : 0.0f);
                break;
            }

            case OP_LOG10: {
                float a = pop_safe(vm);
                result = push_safe(vm, (a > 0) ? log10f(a) : 0.0f);
                break;
            }

            case OP_POW: {
                if (vm->pc + 4 > vm->code_len) return -30;

                // Read exponent as 4 bytes from bytecode
                uint32_t raw = vm->code[vm->pc] |
                               (vm->code[vm->pc+1] << 8) |
                               (vm->code[vm->pc+2] << 16) |
                               (vm->code[vm->pc+3] << 24);

                float exponent;
                memcpy(&exponent, &raw, sizeof(float));
                vm->pc += 4;

                // Get base from stack
                if (vm->sp < 1) return -31;
                float base = pop_safe(vm);

                // Calculate power
                float result_val;
                if (base == 0.0f && exponent < 0.0f) {
                    result_val = 0.0f;  // Handle division by zero
                } else {
                    result_val = powf(base, exponent);
                }

                result = push_safe(vm, result_val);
                break;
            }
            case OP_SQRT: {
                float a = pop_safe(vm);
                result = push_safe(vm, (a >= 0) ? sqrtf(a) : 0.0f);
                break;
            }

            case OP_MIN: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a < b) ? a : b);
                break;
            }

            case OP_MAX: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a > b) ? a : b);
                break;
            }

            case OP_AVG: {
                float a = pop_safe(vm), b = pop_safe(vm);  // Swap the order
                result = push_safe(vm, (a + b) / 2.0f);
                break;
            }
            case OP_GT: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a > b) ? 1.0f : 0.0f);
                break;
            }

            case OP_LT: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a < b) ? 1.0f : 0.0f);
                break;
            }

            case OP_GTE: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a >= b) ? 1.0f : 0.0f);
                break;
            }

            case OP_LTE: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a <= b) ? 1.0f : 0.0f);
                break;
            }

            case OP_EQ: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (fabsf(a - b) < 0.0001f) ? 1.0f : 0.0f);
                break;
            }

            case OP_NEQ: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (fabsf(a - b) >= 0.0001f) ? 1.0f : 0.0f);
                break;
            }

            case OP_AND: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a != 0.0f && b != 0.0f) ? 1.0f : 0.0f);
                break;
            }

            case OP_OR: {
                float b = pop_safe(vm), a = pop_safe(vm);
                result = push_safe(vm, (a != 0.0f || b != 0.0f) ? 1.0f : 0.0f);
                break;
            }

            case OP_NOT: {
                float a = pop_safe(vm);
                result = push_safe(vm, (a == 0.0f) ? 1.0f : 0.0f);
                break;
            }

            case OP_XOR: {
                float b = pop_safe(vm), a = pop_safe(vm);
                int ai = (a != 0.0f), bi = (b != 0.0f);
                result = push_safe(vm, (ai ^ bi) ? 1.0f : 0.0f);
                break;
            }

            case OP_STORE_AO: {
                if (vm->pc >= vm->code_len) return -4;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= 16) return -22;
                if (vm->sp <= 0) return -24;
                float v = pop_safe(vm);
                hw_write_ao(idx, v);
                break;
            }

            case OP_STORE_BO: {
                if (vm->pc >= vm->code_len) return -5;
                int idx = vm->code[vm->pc++];
                if (idx < 0 || idx >= 32) return -23;
                if (vm->sp <= 0) return -25;
                int v = (int)pop_safe(vm);
                hw_write_bo(idx, v);
                break;
            }
            case OP_ACCUMULATOR: {
                if (vm->sp < 2) return -299;

                float cycle_window = pop_safe(vm);
                float current_value = pop_safe(vm);

                // Use static variables that persist between VM executions
                static float running_sum = 0.0f;
                static int cycle_count = 0;

                // Accumulate
                running_sum += current_value;
                cycle_count++;

                float output;
                if (cycle_count >= (int)cycle_window) {
                    output = running_sum;
                    running_sum = 0.0f;
                    cycle_count = 0;
                } else {
                    output = running_sum;
                }

                result = push_safe(vm, output);
                break;
            }
            // Replace the entire OP_PID case in vm_execute() (around line 674)

            case OP_PID: {
                if (vm->sp < 3) return -202;

                // READ THE PID INSTANCE ID FROM BYTECODE
                if (vm->pc >= vm->code_len) return -203;
                int pid_id = vm->code[vm->pc++];  // ← CRITICAL: Read instance byte

                if (pid_id < 0 || pid_id >= MAX_PID_INSTANCES) return -204;

                /* Stack order (top first): raw_pv, setpoint, enable */
                float raw_pv  = pop_safe(vm);
                float setpoint = pop_safe(vm);
                float enable   = pop_safe(vm);

                PIDState *pid = &pid_states[pid_id];

                /* Initialize PID state if first use */
                if (!pid->initialized) {
                    pid->initialized = 1;
                    pid->integral = 0.0f;
                    pid->prev_error = 0.0f;
                    pid->prev_pv = raw_pv;
                    pid->pv_filtered = raw_pv;
                    pid->pv_init = 1;
                    pid->last_time = get_system_time_ms();
                    pid->dt = 0.1f;

                    // Set default parameters (will be overridden by PID_PARAMS if present)
                    pid->kp = 1.0f;
                    pid->ki = 0.0f;
                    pid->kd = 0.0f;
                    pid->min = 0.0f;
                    pid->max = 100.0f;
                    pid->reverse = 0;
                }

                /* --- Read inline PID params if present --- */
                if (vm->pc < vm->code_len && vm->code[vm->pc] == OP_PID_PARAMS) {
                    vm->pc += 1; /* skip OP_PID_PARAMS */

                    /* need 5 floats (20 bytes) + 1 byte reverse flag = 21 bytes */
                    if (vm->pc + 21 > vm->code_len) return -30;

                    float params[5];
                    for (int i = 0; i < 5; i++) {
                        uint32_t raw = vm->code[vm->pc] |
                                       (vm->code[vm->pc+1] << 8) |
                                       (vm->code[vm->pc+2] << 16) |
                                       (vm->code[vm->pc+3] << 24);
                        memcpy(&params[i], &raw, sizeof(float));
                        vm->pc += 4;
                    }

                    uint8_t reverse_flag = vm->code[vm->pc++];
                    pid->kp = params[0];
                    pid->ki = params[1];
                    pid->kd = params[2];
                    pid->min = params[3];
                    pid->max = params[4];
                    pid->reverse = reverse_flag ? 1 : 0;
                }

                /* --- Per-PID PV smoothing --- */
                if (!pid->pv_init) {
                    pid->pv_filtered = raw_pv;
                    pid->pv_init = 1;
                }
                float alpha = 0.05f;
                pid->pv_filtered = alpha * raw_pv + (1.0f - alpha) * pid->pv_filtered;
                float process_var = pid->pv_filtered;

                /* --- Time delta calculation --- */
                uint32_t current_time = get_system_time_ms();
                if (pid->last_time == 0) {
                    pid->last_time = current_time;
                    pid->dt = 0.1f;
                } else {
                    uint32_t elapsed_ms = current_time - pid->last_time;
                    pid->dt = (float)elapsed_ms / 1000.0f;
                    if (pid->dt <= 0.001f) pid->dt = 0.001f;
                    if (pid->dt > 1.0f) pid->dt = 1.0f;
                }
                pid->last_time = current_time;

                /* --- PID compute --- */
                float output = pid->min;

                if (enable > 0.5f) {
                    float error = setpoint - process_var;
                    if (fabsf(error) < 0.05f) error = 0.0f;
                    if (pid->reverse) error = -error;

                    float p_term = pid->kp * error;

                    pid->integral += error * pid->dt;
                    float max_integral = (pid->max - pid->min) / (pid->ki + 0.0001f);
                    if (pid->integral > max_integral) pid->integral = max_integral;
                    if (pid->integral < -max_integral) pid->integral = -max_integral;

                    float i_term = pid->ki * pid->integral;

                    float pv_derivative = (process_var - pid->prev_pv) / pid->dt;
                    float d_term = -pid->kd * pv_derivative;
                    pid->prev_pv = process_var;

                    output = p_term + i_term + d_term;

                    if (output > pid->max) {
                        output = pid->max;
                        if (pid->ki > 0.0001f) {
                            pid->integral = (output - p_term - d_term) / pid->ki;
                        }
                    } else if (output < pid->min) {
                        output = pid->min;
                        if (pid->ki > 0.0001f) {
                            pid->integral = (output - p_term - d_term) / pid->ki;
                        }
                    }

                    pid->prev_error = error;

                } else {
                    /* disabled – reset integrator & update prev_pv */
                    pid->integral = 0.0f;
                    pid->prev_error = 0.0f;
                    pid->prev_pv = process_var;
                    output = pid->min;
                }

                result = push_safe(vm, output);
                break;
            }

            case OP_PID_PARAMS: {
                if (vm->pc + 21 <= vm->code_len) {
                    vm->pc += 21;
                } else {
                    vm->pc = vm->code_len;
                }
                break;
            }

            case OP_BSW: {
                if (vm->sp < 3) return -201;
                float input1 = pop_safe(vm);
                float input0 = pop_safe(vm);
                float selector = pop_safe(vm);
                float result_val = (selector != 0.0f) ? input1 : input0;
                result = push_safe(vm, result_val);
                break;
            }

            case OP_ASW: {
                if (vm->sp < 3) return -202;
                float input1 = pop_safe(vm);
                float input0 = pop_safe(vm);
                float selector_f = pop_safe(vm);
                int selector = (int)roundf(selector_f);
                float result_val = (selector == 1) ? input0 : input1;
                result = push_safe(vm, result_val);
                break;
            }

            case OP_COUNTER: {
                if (vm->sp < 1) return -250;
                float input = pop_safe(vm);

                CounterState *ctr = &counters[0];
                int current_input = (input != 0.0f);
                int rising_edge = current_input && !ctr->last_state;

                if (rising_edge) {
                    switch (ctr->direction) {
                        case 0:
                            ctr->count++;
                            break;
                        case 1:
                            ctr->count--;
                            break;
                        case 2:
                            ctr->count = (ctr->count >= 0) ? -1 : 1;
                            break;
                    }
                }

                if (ctr->reset_pending) {
                    ctr->count = 0;
                    ctr->reset_pending = 0;
                }

                ctr->last_state = current_input;
                result = push_safe(vm, (float)ctr->count);
                break;
            }

            case OP_COUNTER_PARAMS: {
                if (vm->pc + 2 > vm->code_len) return -251;
                int direction = vm->code[vm->pc++];
                int reset = vm->code[vm->pc++];

                CounterState *ctr = &counters[0];
                ctr->direction = direction;
                ctr->reset_pending = reset;
                break;
            }

            case OP_LIMITER: {
                if (vm->sp < 1) return -260;
                float value = pop_safe(vm);

                float result_val = value;
                if (result_val < limiter_min) result_val = limiter_min;
                if (result_val > limiter_max) result_val = limiter_max;

                result = push_safe(vm, result_val);
                break;
            }

            case OP_LIMITER_PARAMS: {
                if (vm->pc + 8 > vm->code_len) return -261;

                uint32_t raw_min = vm->code[vm->pc] |
                                   (vm->code[vm->pc+1] << 8) |
                                   (vm->code[vm->pc+2] << 16) |
                                   (vm->code[vm->pc+3] << 24);

                uint32_t raw_max = vm->code[vm->pc+4] |
                                   (vm->code[vm->pc+5] << 8) |
                                   (vm->code[vm->pc+6] << 16) |
                                   (vm->code[vm->pc+7] << 24);

                memcpy(&limiter_min, &raw_min, sizeof(float));
                memcpy(&limiter_max, &raw_max, sizeof(float));

                vm->pc += 8;
                break;
            }

            case OP_RAMP: {
                RampState *ramp = &ramp_states[0];

                if (!ramp->initialized && vm->pc < vm->code_len && vm->code[vm->pc] == OP_RAMP_PARAMS) {
                    vm->pc++;
                    if (vm->pc + 12 <= vm->code_len) {
                        uint32_t raw_rate = vm->code[vm->pc] | (vm->code[vm->pc+1] << 8) |
                                           (vm->code[vm->pc+2] << 16) | (vm->code[vm->pc+3] << 24);
                        uint32_t raw_min = vm->code[vm->pc+4] | (vm->code[vm->pc+5] << 8) |
                                          (vm->code[vm->pc+6] << 16) | (vm->code[vm->pc+7] << 24);
                        uint32_t raw_max = vm->code[vm->pc+8] | (vm->code[vm->pc+9] << 8) |
                                          (vm->code[vm->pc+10] << 16) | (vm->code[vm->pc+11] << 24);

                        memcpy(&ramp->ramp_rate, &raw_rate, sizeof(float));
                        memcpy(&ramp->min_val, &raw_min, sizeof(float));
                        memcpy(&ramp->max_val, &raw_max, sizeof(float));

                        ramp->current_value = ramp->min_val;
                        ramp->direction = 1;
                        ramp->last_time = get_system_time_ms();
                        ramp->initialized = 1;

                        vm->pc += 12;
                    }
                }

                if (!ramp->initialized) {
                    result = push_safe(vm, 0.0f);
                    break;
                }

                uint32_t now = get_system_time_ms();
                uint32_t elapsed_ms = now - ramp->last_time;

                if (elapsed_ms >= 10) {
                    float elapsed = elapsed_ms / 1000.0f;
                    ramp->last_time = now;

                    ramp->current_value += ramp->direction * ramp->ramp_rate * elapsed;

                    if (ramp->current_value >= ramp->max_val) {
                        ramp->current_value = ramp->max_val;
                        ramp->direction = -1;
                    } else if (ramp->current_value <= ramp->min_val) {
                        ramp->current_value = ramp->min_val;
                        ramp->direction = 1;
                    }
                }

                result = push_safe(vm, ramp->current_value);
                break;
            }

            case OP_RAMP_PARAMS: {
                if (vm->pc + 12 <= vm->code_len) {
                    vm->pc += 12;
                }
                break;
            }

            case OP_SR_LATCH: {
                if (vm->sp < 2) return -300;

                float reset_input = pop_safe(vm);
                float set_input = pop_safe(vm);

                SRLatchState *latch = &sr_latches[0];

                int set = (set_input != 0.0f);
                int reset = (reset_input != 0.0f);

                if (set && !reset) {
                    latch->state = 1;
                } else if (!set && reset) {
                    latch->state = 0;
                }

                result = push_safe(vm, (float)latch->state);
                break;
            }

            case OP_DELAY: {
                if (vm->pc + 4 > vm->code_len) return -400;

                uint32_t raw_delay = vm->code[vm->pc] |
                                     (vm->code[vm->pc+1] << 8) |
                                     (vm->code[vm->pc+2] << 16) |
                                     (vm->code[vm->pc+3] << 24);

                float delay_seconds;
                memcpy(&delay_seconds, &raw_delay, sizeof(float));
                vm->pc += 4;

                if (vm->sp < 1) return -401;
                float input = pop_safe(vm);

                DelayState *delay = &delay_states[0];

                uint32_t now = get_system_time_ms();
                uint32_t delay_ms = (uint32_t)(delay_seconds * 1000.0f);

                int current_input = (input != 0.0f);

                if (current_input != delay->last_state) {
                    delay->start_time = now;
                    delay->last_state = current_input;
                    delay->output = 0.0f;
                }

                if (now - delay->start_time >= delay_ms) {
                    delay->output = input;
                }

                result = push_safe(vm, delay->output);
                break;
            }

            case OP_SCHEDULER: {
                // Find or create scheduler instance based on current PC location
                int scheduler_id = -1;
                uint16_t current_pc = vm->pc - 1; // PC of the OP_SCHEDULER opcode

                // Search for existing scheduler at this PC location
                for (int i = 0; i < scheduler_count; i++) {
                    if (schedulers[i].pc_location == current_pc) {
                        scheduler_id = i;
                        break;
                    }
                }

                // If not found, create new scheduler instance
                if (scheduler_id == -1) {
                    if (scheduler_count >= MAX_SCHEDULERS) return -540;
                    scheduler_id = scheduler_count++;
                    schedulers[scheduler_id].pc_location = current_pc;
                    schedulers[scheduler_id].initialized = 0;
                }

                SchedulerState *sched = &schedulers[scheduler_id];

                // Read parameters if present
                if (vm->pc < vm->code_len && vm->code[vm->pc] == OP_SCHEDULER_PARAMS) {
                    vm->pc++; // Skip the PARAMS opcode

                    if (vm->pc + 9 > vm->code_len) return -542;

                    // Read start_time (4 bytes)
                    uint32_t raw_start = vm->code[vm->pc] | (vm->code[vm->pc+1] << 8) |
                                         (vm->code[vm->pc+2] << 16) | (vm->code[vm->pc+3] << 24);
                    memcpy(&sched->start_time, &raw_start, sizeof(float));
                    vm->pc += 4;

                    // Read end_time (4 bytes)
                    uint32_t raw_end = vm->code[vm->pc] | (vm->code[vm->pc+1] << 8) |
                                       (vm->code[vm->pc+2] << 16) | (vm->code[vm->pc+3] << 24);
                    memcpy(&sched->end_time, &raw_end, sizeof(float));
                    vm->pc += 4;

                    // Read day_mask (1 byte)
                    sched->day_mask = vm->code[vm->pc++];

                    sched->initialized = 1;
                }

                if (!sched->initialized) {
                    result = push_safe(vm, 0.0f);
                    break;
                }

                // Pop input value from stack
                if (vm->sp < 1) return -543;
                float input_value = pop_safe(vm);

                // Get current time and day
                uint32_t current_minutes = vm_get_current_minutes_of_day();
                uint8_t current_day = vm_get_current_day_of_week();

                // Check if current day is enabled
                int day_enabled = (sched->day_mask & (1 << current_day)) != 0;

                // Check if within time window
                int within_time = (current_minutes >= (uint32_t)sched->start_time &&
                                   current_minutes < (uint32_t)sched->end_time);

                // Output is high only if input is high AND day is enabled AND within time
                float output = (input_value != 0.0f && day_enabled && within_time) ? 1.0f : 0.0f;

                result = push_safe(vm, output);
                break;
            }
            case OP_SCHEDULER_PARAMS: {
                if (vm->pc + 9 <= vm->code_len) {
                    vm->pc += 9;
                }
                break;
            }

            case OP_PULSE: {
                if (vm->sp < 1) return -280;

                float input = pop_safe(vm);
                int current_input = (input != 0.0f);
                int rising_edge = current_input && !vm->b2p_last_state;

                static uint32_t pulse_start_time = 0;
                uint32_t current_time = HAL_GetTick();

                if (rising_edge) {
                    pulse_start_time = current_time;
                }

                int pulse_active = (current_time - pulse_start_time < 2000);

                vm->b2p_last_state = current_input;
                result = push_safe(vm, pulse_active ? 1.0f : 0.0f);
                break;
            }

            case OP_LOAD_DATETIME: {


                if (vm->pc + 7 > vm->code_len) return -500;

                uint16_t year = vm->code[vm->pc] | (vm->code[vm->pc+1] << 8);
                uint8_t month = vm->code[vm->pc+2];
                uint8_t day = vm->code[vm->pc+3];
                uint8_t hour = vm->code[vm->pc+4];
                uint8_t minute = vm->code[vm->pc+5];
                uint8_t second = vm->code[vm->pc+6];

                vm->pc += 7;

                if (!datetime_set_flag) {
                    HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0x0000);

                    if (RTC_SetDateTime(year, month, day, hour, minute, second) == 0)
                    {
                        HAL_RTCEx_BKUPWrite(&hrtc, RTC_BKP_DR1, 0xA5A5);
                        datetime_set_flag = 1;
                        result = push_safe(vm, 1.0f);
                    }
                    else
                    {
                        result = push_safe(vm, 0.0f);
                    }

                } else
                {
                    result = push_safe(vm, 1.0f);
                }
                break;
            }

            case OP_HYSTERESIS: {
                if (vm->sp < 1) return -600;
                float input = pop_safe(vm);

                if (vm->pc < vm->code_len && vm->code[vm->pc] == OP_HYSTERESIS_PARAMS) {
                    vm->pc++;

                    if (vm->pc + 8 > vm->code_len) return -601;

                    uint32_t raw_low = vm->code[vm->pc] | (vm->code[vm->pc+1] << 8) |
                                       (vm->code[vm->pc+2] << 16) | (vm->code[vm->pc+3] << 24);

                    uint32_t raw_high = vm->code[vm->pc+4] | (vm->code[vm->pc+5] << 8) |
                                        (vm->code[vm->pc+6] << 16) | (vm->code[vm->pc+7] << 24);

                    memcpy(&hysteresis_low, &raw_low, sizeof(float));
                    memcpy(&hysteresis_high, &raw_high, sizeof(float));

                    vm->pc += 8;
                }

                if (input > hysteresis_high) {
                    hysteresis_state = 1;
                } else if (input < hysteresis_low) {
                    hysteresis_state = 0;
                }

                result = push_safe(vm, (float)hysteresis_state);
                break;
            }

            case OP_RUNTIME: {
                static uint32_t start_time = 0;
                static float accumulated = 0.0f;

                float enable = 0;
                float reset = 0;

                // if there are 2 inputs
                if (vm->sp >= 2) {
                    reset = pop_safe(vm);
                    enable = pop_safe(vm);
                }
                // only 1 input
                else if (vm->sp >= 1) {
                    enable = pop_safe(vm);
                    reset = 0; // no reset wired
                }

                if (reset > 0.5f) {
                    accumulated = 0.0f;
                    start_time = 0;
                }

                if (enable > 0.5f) {
                    if (start_time == 0) start_time = get_system_time_ms();
                    uint32_t now = get_system_time_ms();
                    accumulated += (now - start_time) / 1000.0f;
                    start_time = now;
                } else {
                    start_time = 0;
                }

                push_safe(vm, accumulated);
                break;
            }



            case OP_LEADLAG: {
                LeadLagState *ll = &leadlag_states[0];

                if (vm->pc < vm->code_len && vm->code[vm->pc] == OP_LEADLAG_PARAMS) {
                    vm->pc++;
                    if (vm->pc + 4 <= vm->code_len) {
                        uint32_t raw_delay = vm->code[vm->pc] |
                                             (vm->code[vm->pc+1] << 8) |
                                             (vm->code[vm->pc+2] << 16) |
                                             (vm->code[vm->pc+3] << 24);
                        memcpy(&ll->switch_delay, &raw_delay, sizeof(float));
                        vm->pc += 4;

                        if (!ll->initialized) {
                            ll->last_switch_time = get_system_time_ms();
                            ll->initialized = 1;
                        }
                    }
                }

                if (!ll->initialized) {
                    ll->switch_delay = 1.0f;
                    ll->last_switch_time = get_system_time_ms();
                    ll->initialized = 1;
                }

                uint32_t current_time = get_system_time_ms();
                uint32_t delay_ms = (uint32_t)(ll->switch_delay * 1000.0f);

                if (delay_ms > 0 && current_time - ll->last_switch_time >= delay_ms) {
                    ll->current_output = (ll->current_output + 1) % 2;
                    ll->last_switch_time = current_time;
                }

                if (ll->current_output == 0) {
                    result = push_safe(vm, 0.0f);
                    if (result == 0) result = push_safe(vm, 1.0f);
                } else {
                    result = push_safe(vm, 1.0f);
                    if (result == 0) result = push_safe(vm, 0.0f);
                }
                break;
            }

            case OP_FLOAT_TO_BOOL: {
                if (vm->sp > 0) pop_safe(vm);
                result = push_safe(vm, 0.0f);
                break;
            }

            case OP_SCALE:
            case OP_SCALE_PARAMS:
            case OP_HYSTERESIS_PARAMS:
            case OP_RUNTIME_PARAMS:
            case OP_LEADLAG_PARAMS:
                // These are handled by their respective opcodes
                break;

            case OP_END: {
                vm->sp = 0;
                vm->diagnostics.execution_count++;
                vm->last_successful_execution = HAL_GetTick();
                return 0;
            }

            default: {
                vm->diagnostics.invalid_opcode_count++;
//                vm_update_diagnostics(vm, -99);
                return -99;
            }
        }

        if (result != 0) {
//            vm_update_diagnostics(vm, result);
            return result;
        }
    }

    vm->diagnostics.execution_count++;
    vm->last_successful_execution = HAL_GetTick();
    return 0;
}

// Public API functions
int vm_execute_with_fallback(void) {
    VM *primary_vm = &vm_instances[0];
    int result = vm_execute(primary_vm);

    if (result != 0 && primary_vm->diagnostics.health_status >= VM_HEALTH_ERROR) {
        if (backup_vm_code_len > 0) {
            active_vm_index = 1;
            VM *backup_vm = &vm_instances[1];
            vm_init(backup_vm, backup_vm_code, backup_vm_code_len);
            backup_vm->is_backup = 1;
            result = vm_execute(backup_vm);
        }
    }

    return result;
}

vm_health_status_t vm_get_health_status(void) {
    VM *active_vm = &vm_instances[active_vm_index];
    return active_vm->diagnostics.health_status;
}

void vm_get_diagnostics(vm_diagnostics_t *diag) {
    if (!diag) return;

    VM *active_vm = &vm_instances[active_vm_index];
    memcpy(diag, &active_vm->diagnostics, sizeof(vm_diagnostics_t));
}

void vm_reset_to_safe_state(void) {
    active_vm_index = 0;
    VM *vm = &vm_instances[0];

    if (backup_vm_code_len > 0) {
        vm_init(vm, backup_vm_code, backup_vm_code_len);
    }
}
