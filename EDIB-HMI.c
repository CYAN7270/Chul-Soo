/*******************************************************
This program was created by the CodeWizardAVR V3.31
Automatic Program Generator
?Copyright 1998-2017 Pavel Haiduc, HP InfoTech s.r.l.
http://www.hpinfotech.com

Project : COM
File name: EDIB-HMI
Version : 1.0
Date    : 2026-08-16
Author  : Chul-Soo Kim
Company : Cyan Holdings Co., Ltd.
Comments: 10 ADC Add
1. : 태평초 등기 SMPS 로 진행 2025-04-15
2. : 태평초 등기 SMPS 로 진행 2025-06-11
7. : CT Sensor 적용
8. : EDIB
9. : HMI
Chip type               : ATmega324A
Program type            : Application
AVR Core Clock frequency: 18.432000 MHz
Memory model            : Small
External RAM size       : 0
Data Stack size         : 512
*******************************************************/
#include <io.h>
#include <delay.h>
#include <alcd.h> // Alphanumeric LCD functions
#include <i2c.h>
#include <ds1307.h>
#include <stdint.h> // For CRC Check
#include <stddef.h> // For CRC Check
#include <stdio.h> // Standard Input/Output functions
#include <string.h>
/*---------------------------------------
 Declare global IO
---------------------------------------*/
#define     FG              PINA.0  // Lamp Output  with Green Input
#define     FR              PINA.1  // Lamp Output with Red Input

#define     R_CON           PINA.2  // Lamp Output  with Green Input
#define     G_CON           PINA.3  // Lamp Output with Red Input

#define     DIR_0           PORTA.4  // RS485 Channel 0
#define     DIR_1           PORTA.5  // RS485 Channel 1 for debugging port
#define     DIMMING         PORTA.6  // for DIMMING port

//#define     BUZZER          PORTB.0  // Buzzer
#define     POWER           PORTB.1  // Power On Off
#define     R_DIM           PORTB.2  // Red LED dimming
#define     G_DIM           PORTB.3  // Green LED dimming

#define     MODE            PINB.4  // Switch "MODE"
#define     UP              PINB.5  // Switch "UP"
#define     DOWN            PINB.6  // Switch "DOWN"
#define     SET             PINB.7  // Switch "SET"

//#define     MAIN_POWER_SEN  PIND.2 // Main power sensor
#define     POWER_OUT_SEN   PINB.0 // Main power sensor  #define     POWER_OUT_SEN   PIND.3 // Main power sensor

#define     KST             1 // Korea Standard Time
#define     UTC             2 // Universal Time Coordinated

// Declare global variables
//                        76543210 Bit
#define     WALK_SIGNAL 0b00100000 // Walk Signal Green ///////////////////////////////0x20
//                        76543210 Bit
#define     WALK_FLASH  0b00000001 // Walk Flash Green Flash  /////////////////////////0x01
#define     BYTE        unsigned char

#define CRC_ERROR_THRESHOLD    200 // CRC Check 수량 
#define RS485_TIMEOUT_LIMIT    10000  // 타임아웃 임계값 (예: 100ms)
#define RS485_TIMEOUT_SATURATE 10001  // 오버플로우 방지용 포화(Saturation) 값

#define NORTH                  1 //
#define EAST                   2 //
#define SOUTH                  3 //
#define WEST                   4 //
#define NORTH_EST              5 //
#define SOUTH_EAST             6 //
#define SOUTH_WEST             7 //
#define NORTH_WEST             8 //

// 링 버퍼 크기 정의 (2의 거듭제곱이 연산에 효율적)
//#define RX_BUFFER_SIZE0 128
#define RX_BUFFER_SIZE1 128


unsigned char   my_id;
char            lcd_buffer[20];   // 2024-0629
//unsigned char   c;

bit Rs_485_error_flag, Special_error_flag, Status_error_flag; //Dim_control,Time_out_error_flag
bit bit_flag_key ;//bit_flag_your_id, bit_flag
//bit bit_flag_green_check; //  green on 2 green off 0 all off
bit bit_flag_status_check;
bit crc_check_bit;
unsigned int Run_time_counter;
                               
unsigned char Rtc_Hour = 0;
unsigned char Rtc_Minute = 0;
unsigned char Rtc_Second = 0;
unsigned char Rtc_Week_day = 0;
unsigned char Rtc_Day = 0;
unsigned char Rtc_Month = 0;
unsigned char Rtc_Year = 0;

//int Lan, Your_id, Opcode; // Stx1, Stx2, Lan,   7E 7E 14 01 50 (5 Packet)
//unsigned char Lan, Your_id, Opcode; // Stx1, Stx2, Lan,   7E 7E 14 01 50 (5 Packet)
//int Status, Walk, Straight, Left_turn, Special_order, Status_error, Reservation1, Reservation2; //(8 Packet)
unsigned char Status, Special_order, Status_error; //(8 Packet)Walk, Straight,Left_turn, Reservation1, Reservation2  

//int Year, Month, Day, Hour, Minute, Second, Week, Zero_zone; //(8 Packet)
//unsigned char Year, Month, Week_day, Day, Hour, Minute, Second, Week, Zero_zone; //(8 Packet)
//unsigned char Week, Zero_zone; //(8 Packet)
//int LRC_check; //(1 Packet) //End_packet
unsigned int Checksum;// , LRC_check
unsigned int crc_result; // CRC Result

//Start Code
unsigned char Stx_1, Stx_2, Len, Cpu_ver, Opt_ver, Ack_id, Vendor;
//방향별 신호등 출력 상태(8Byte)
unsigned char TL_North, TL_East, TL_South, TL_West, TL_Northeast, TL_Southeast, TL_Southwest, TL_Northwest;
//보행 잔여시간(8Byte)
unsigned char WL_North, WL_East, WL_South, WL_West, WL_Northeast, WL_Southeast, WL_Southwest, WL_Northwest;
//상태 변수 (8Byte)
unsigned char Current_Cycle_counter, Current_Number, A_Ring_Counter, B_Ring_Counter, A_Ring_Setting_Status, B_Ring_Setting_Status, Special_Control_Status_Bit, Divice_Anomaly_Status_Bit;
// 신호부가정보 (8Byte)
unsigned char   Sld_09, Sld_10, Psrt_09, Psrt_10, Sld_Spare_1, Sld_Spare_2, Psrt_Spare_1, Psrt_Spare_2;  
// Time_t (4Byte)
unsigned char Time_t_1,Time_t_2,Time_t_3,Time_t_4;
// Check Sum (2Byte)
unsigned char Check_Sum_1, Check_Sum_2;

unsigned int Walk_flsh_Counter, Walk_flsh_Run_Counter, Walk_flsh_max_Counter ;
int green_check, bit_flag_delay;
int Time_over_counter, Second_check, Dimming_counter;// Walk_flsh_counter_display;//  Status_check;
int i, j;  //, phase
unsigned int Tick_Timer;
unsigned int Crc_Counter;

//int Dim_Dib_100us;

eeprom unsigned int Walk_flash_setting, Walk_flash_setting_max, Start_flash_setting;
eeprom unsigned int Dimming_day_value, Dimming_night_value;
eeprom unsigned int Dimming_on_value, Dimming_off_value;
eeprom unsigned int Dimming_on_time, Dimming_off_time;
eeprom unsigned char Utc_to_Kst;
eeprom unsigned char CT_sensor;
eeprom unsigned char Direction;
int  Dimming_active; ////    New 2020-1005



// 1. EDIB 보드에서 수신한 빅 엔디안 4바이트 데이터를 32비트 정수로 병합
// 예시: 38 6D C8 32
//unsigned long timestamp; 
unsigned long total_days;
unsigned int  Year; //year;
unsigned char Month, Day, Hour, Minute, Second;// unsigned char// month, day, hour, minute, second;
unsigned char is_leap;
 // 각 달의 일수 배열 (평년 기준)
flash unsigned char days_in_month[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};


// HMI RXD 상태 정의 변수 (전역 또는 static)______________________2026-0819
typedef enum {
    STATE_WAIT_STX1,
    STATE_WAIT_STX2,
    STATE_WAIT_DATA
} RxState;

RxState hmi_state = STATE_WAIT_STX1;
unsigned char rx_packet[8];
unsigned char rx_data_cnt = 0;
// LCD 출력용 플래그 및 버퍼
volatile unsigned char packet_ready_flag = 0;
unsigned char print_buffer[8];
int i;

//unsigned char rx_data[46];//___EDIB Rx Data____________2026-0820

/*---------------------------------------*/
// Time Stamp serverice routine
/*---------------------------------------*/
void Time_Stamp(){
union {
    unsigned long dw;
    unsigned char b[4];
} time_convert;
unsigned long timestamp; 

// 바이트로 넣고
time_convert.b[0] = Time_t_4;
time_convert.b[1] = Time_t_3;
time_convert.b[2] = Time_t_2;
time_convert.b[3] = Time_t_1;
// 4바이트 한 번에 읽기
timestamp = time_convert.dw;
    // 1. EDIB 보드에서 수신한 빅 엔디안 4바이트 데이터를 32비트 정수로 병합
    // 예시: 38 6D C8 32
    //unsigned long timestamp  946718770UL; 
    //unsigned long total_days;
    //unsigned int year;
    //unsigned char month, day, hour, minute, second;
    //unsigned char is_leap;
    // --- [1단계] 시, 분, 초 계산 ---
    // 초 계산 (하루는 86400초)
    Second = (unsigned char)(timestamp % 60);
    timestamp /= 60; // 이제 분 단위로 변경
    Minute = (unsigned char)(timestamp % 60);
    timestamp /= 60; // 이제 시 단위로 변경
    // 한국 시간 반영 (KST = UTC + 9시간)
    // 24시간이 넘어가면 날짜 처리를 해야 하므로 전체 초에 미리 더하는 것이 안전하나,
    // EDIB 보드 자체가 이미 KST 시각 기준 타임스탬프를 전송하므로 별도 시차 연산 생략 가능.
    // 만약 순수 UTC 기준 타임스탬프라면 아래 주석 해제:
    // timestamp += 9; 
    Hour = (unsigned char)(timestamp % 24);
    total_days = timestamp / 24; // 1970년 1월 1일 이후 경과한 총 일수
    // --- [2단계] 년도(Year) 계산 ---
    Year = 1970;
    while (1) {
        // 윤년 조건 판단 (4로 나누어 떨어지고, 100으로 안 떨어지거나, 400으로 떨어짐)
        if ((Year % 4 == 0 && Year % 100 != 0) || (Year % 400 == 0)) {
            is_leap = 1; // 윤년 (366일)
        }
         
        else {
            is_leap = 0; // 평년 (365일)
        }

        if (total_days >= (365UL + is_leap)){ // (total_days >= ((long)365 + is_leap)){
            total_days -= (365UL + is_leap);  // total_days -= ((long)365 + is_leap);
            Year++;
        } 
        
        else {
            break; // 해당 년도에 정착
        }
    }

    // --- [3단계] 월(Month) 및 일(Day) 계산 ---
    Month = 0;
    for (Month = 0; Month < 12; Month++) {
        unsigned char days_this_month = days_in_month[Month];
        
        // 2월이고 윤년일 경우 29일로 처리
        if (Month == 1 && is_leap) {
            days_this_month = 29;
        }

        if (total_days >= days_this_month) {
            total_days -= days_this_month;
        } 
        
        else {
            break; // 해당 월에 정착
        }
    }

    Month += 1;                 // 0~11 배열 인덱스를 1~12월로 변환
    Day = (unsigned char)total_days + 1; // 0부터 시작된 일수를 1일부터 시작하도록 변환
    // --- [4단계] 결과 출력 또는 LCD 표시 ---
    // CodeVisionAVR의 printf는 표준 UART 출력을 활용합니다.
    //printf("EDIB TIME -> %04u-%02u-%02u %02u:%02u:%02u\r\n", year, month, day, hour, minute, second);
}

/*---------------------------------------*/
// Read my address service routine
/*---------------------------------------*/
void read_add(void){
unsigned char result;
    result = PIND;
    result = result >> 4;
    result ^= 0x0F;
    my_id = result;
}

/*---------------------------------------*/
// Read my address service routine
/*---------------------------------------*/
void eeprom_memory_reset(void){
    // EEPROM Start flash setting
    Start_flash_setting    = (Start_flash_setting    <= 1 || Start_flash_setting    >= 10000) ? 5000 : Start_flash_setting;
    // EEPROM Walk flash setting
    Walk_flash_setting     = (Walk_flash_setting     <= 1 || Walk_flash_setting     >  10000) ? 5000 : Walk_flash_setting;
    // EEPROM Max Walk flash setting
    Walk_flash_setting_max = (Walk_flash_setting_max <= 1 || Walk_flash_setting_max >  10000) ? 5000 : Walk_flash_setting_max;

    // Dimming_day_value 60 :   Dimming_night_value: 20
    Dimming_day_value   = (Dimming_day_value   <= 0 || Dimming_day_value   > 100) ? 60 : Dimming_day_value;
    Dimming_night_value = (Dimming_night_value <= 0 || Dimming_night_value > 100) ? 20 : Dimming_night_value;
    
    // 2026-0327 유효성 검사 및 기본값 설정
    //Dimming_On_value : 10% // Dimming Off value : 90%
    Dimming_on_value  = (Dimming_on_value  <= 0 || Dimming_on_value  > 100) ? 10 : Dimming_on_value;
    Dimming_off_value = (Dimming_off_value <= 0 || Dimming_off_value > 100) ? 90 : Dimming_off_value;    
    
    //Dimming_off_time = 6;   // Day - End of dimming : Dimming_on_time = 19  // Night - Start dimming
    Dimming_off_time = (Dimming_off_time <= 0 || Dimming_off_time > 23) ? 6  : Dimming_off_time;
    Dimming_on_time  = (Dimming_on_time  <= 0 || Dimming_on_time  > 23) ? 15 : Dimming_on_time;
    
    // Direction 1 to 8 Default 1
    Direction = (Direction  <= 1 || Direction  > 8) ? 1 : Direction; 

    // Utc_to_Kst 유효성 검사 (1: KST, 2: UTC / 외의 값은 기본값 1 설정)
    if (Utc_to_Kst != 1 && Utc_to_Kst != 2) Utc_to_Kst = 1;

    // CT_sensor 0과 1로 규격화 (0이면 0, 그 외의 모든 값은 1)
    CT_sensor = (CT_sensor == 0) ? 0 : 1;

    // EEPROM Dimming_night_value    Dimming_night_value   Dimming_night_value -- 2023-0627 Dimming Night 강제 0으로 설정시 전원 Off 후 On 시 강제로 켜지는 것 방지 위해 삭제
    //if((Dimming_night_value <= 0)||(10 < Dimming_night_value)){
    //    Dimming_night_value = 1;  // Default : 3 // 20%
   // }

}

/*---------------------------------------*/
// Power On Off
/*---------------------------------------*/
void power_on(void){
    POWER = 1;
}
void power_off(void){
    POWER = 0;
}

/*---------------------------------------*/
// LED ON OFF service routine
/*---------------------------------------*/
void red_on(void){
    G_DIM = 0;
    R_DIM = 1; 
}
void red_off(void){
    R_DIM = 0;
}

void green_on(void){
    R_DIM = 0;
    G_DIM = 1; 
}

void green_off(void){
    G_DIM = 0;
}

void all_off(void){
    R_DIM = 0;
    G_DIM = 0; 
}

/*---------------------------------------*/
// LCD Special charactor
/*---------------------------------------*/
typedef unsigned char byte;
flash byte char0[8]={
0b10000000,
0b10001111,
0b10000011,
0b10000101,
0b10001001,
0b10010000,
0b10100000,
0b11000000};
void define_char(byte flash *pc, byte char_code){
    byte i, a;
    a=(char_code<<3) | 0x40;
    for (i=0; i<8; i++) lcd_write_byte(a++, *pc++);
}
/*---------------------------------------*/
// CRC-16 Loock Up Table
// CodeVisionAVR에서 Flash 영역에 배열을 저장할 때는 flash 키워드 사용. 
/*---------------------------------------*/
flash unsigned int crc16_table[256] = {
    0x0000, 0x1189, 0x2312, 0x329B, 0x4624, 0x57AD, 0x6536, 0x74BF,
    0x8C48, 0x9DC1, 0xAF5A, 0xBED3, 0xCA6C, 0xDBE5, 0xE97E, 0xF8F7,
    0x1081, 0x0108, 0x3393, 0x221A, 0x56A5, 0x472C, 0x75B7, 0x643E,
    0x9CC9, 0x8D40, 0xBFDB, 0xAE52, 0xDAED, 0xCB64, 0xF9FF, 0xE876,
    0x2102, 0x308B, 0x0210, 0x1399, 0x6726, 0x76AF, 0x4434, 0x55BD,
    0xAD4A, 0xBCC3, 0x8E58, 0x9FD1, 0xEB6E, 0xFAE7, 0xC87C, 0xD9F5,
    0x3183, 0x200A, 0x1291, 0x0318, 0x77A7, 0x662E, 0x54B5, 0x453C,
    0xBDCB, 0xAC42, 0x9ED9, 0x8F50, 0xFBEF, 0xEA66, 0xD8FD, 0xC974,
    0x4204, 0x538D, 0x6116, 0x709F, 0x0420, 0x15A9, 0x2732, 0x36BB,
    0xCE4C, 0xDFC5, 0xED5E, 0xFCD7, 0x8868, 0x99E1, 0xAB7A, 0xBAF3,
    0x5285, 0x430C, 0x7197, 0x601E, 0x14A1, 0x0528, 0x37B3, 0x263A,
    0xDECD, 0xCF44, 0xFDDF, 0xEC56, 0x98E9, 0x8960, 0xBBFB, 0xAA72,
    0x6306, 0x728F, 0x4014, 0x519D, 0x2522, 0x34AB, 0x0630, 0x17B9,
    0xEF4E, 0xFEC7, 0xCC5C, 0xDDD5, 0xA96A, 0xB8E3, 0x8A78, 0x9BF1,
    0x7387, 0x620E, 0x5095, 0x411C, 0x35A3, 0x242A, 0x16B1, 0x0738,
    0xFFCF, 0xEE46, 0xDCDD, 0xCD54, 0xB9EB, 0xA862, 0x9AF9, 0x8B70,
    0x8408, 0x9581, 0xA71A, 0xB693, 0xC22C, 0xD3A5, 0xE13E, 0xF0B7,
    0x0840, 0x19C9, 0x2B52, 0x3ADB, 0x4E64, 0x5FED, 0x6D76, 0x7CFF,
    0x9489, 0x8500, 0xB79B, 0xA612, 0xD2AD, 0xC324, 0xF1BF, 0xE036,
    0x18C1, 0x0948, 0x3BD3, 0x2A5A, 0x5EE5, 0x4F6C, 0x7DF7, 0x6C7E,
    0xA50A, 0xB483, 0x8618, 0x9791, 0xE32E, 0xF2A7, 0xC03C, 0xD1B5,
    0x2942, 0x38CB, 0x0A50, 0x1BD9, 0x6F66, 0x7EEF, 0x4C74, 0x5DFD,
    0xB58B, 0xA402, 0x9699, 0x8710, 0xF3AF, 0xE226, 0xD0BD, 0xC134,
    0x39C3, 0x284A, 0x1AD1, 0x0B58, 0x7FE7, 0x6E6E, 0x5CF5, 0x4D7C,
    0xC60C, 0xD785, 0xE51E, 0xF497, 0x8028, 0x91A1, 0xA33A, 0xB2B3,
    0x4A44, 0x5BCD, 0x6956, 0x78DF, 0x0C60, 0x1DE9, 0x2F72, 0x3EFB,
    0xD68D, 0xC704, 0xF59F, 0xE416, 0x90A9, 0x8120, 0xB3BB, 0xA232,
    0x5AC5, 0x4B4C, 0x79D7, 0x685E, 0x1CE1, 0x0D68, 0x3FF3, 0x2E7A,
    0xE70E, 0xF687, 0xC41C, 0xD595, 0xA12A, 0xB0A3, 0x8238, 0x93B1,
    0x6B46, 0x7ACF, 0x4854, 0x59DD, 0x2D62, 0x3CEB, 0x0E70, 0x1FF9,
    0xF78F, 0xE606, 0xD49D, 0xC514, 0xB1AB, 0xA022, 0x92B9, 0x8330,
    0x7BC7, 0x6A4E, 0x58D5, 0x495C, 0x3DE3, 0x2C6A, 0x1ED1, 0x0F78 // 0x0F58 //0x0F78
};

/*---------------------------------------*/
//// CRC-16/MCRF4XX 계산 함수 
/*---------------------------------------*/
unsigned int crc16_mcrf4xx_fast(unsigned char *data, unsigned int length) {
    unsigned int crc = 0xFFFF; // 초기값
    unsigned int i;

    for (i = 0; i < length; i++) {
        crc = (crc >> 8) ^ crc16_table[(crc ^ data[i]) & 0xFF];
    }
    return crc;
}
/*---------------------------------------*/
//// CRC-Check Sub Routine 
/*---------------------------------------*/

void crc_check_sub_routine(void){
    unsigned char tx_data[41];
    //Start Code // unsigned char Stx_1, Stx_2, Len, Cpu_ver, Opt_ver, Ack_id, Vendor;
    tx_data[0] = Len;
    tx_data[1] = Cpu_ver;
    tx_data[2] = Opt_ver;
    tx_data[3] = Ack_id;
    tx_data[4] = Vendor;
    //방향별 신호등 출력 상태(8Byte) // unsigned char TL_North, TL_East, TL_South, TL_West, TL_Northeast, TL_Southeast, TL_Southwest, TL_Northwest;
    tx_data[5] = TL_North;
    tx_data[6] = TL_East;
    tx_data[7] = TL_South;
    tx_data[8] = TL_West;
    tx_data[9] = TL_Northeast;
    tx_data[10] = TL_Southeast;
    tx_data[11] = TL_Southwest;
    tx_data[12] = TL_Northwest;
    //보행 잔여시간(8Byte)//unsigned char WL_North, WL_East, WL_South, WL_West, WL_Northeast, WL_Southeast, WL_Southwest, WL_Northwest;
    tx_data[13] = WL_North;
    tx_data[14] = WL_East;
    tx_data[15] = WL_South;
    tx_data[16] = WL_West;
    tx_data[17] = WL_Northeast;
    tx_data[18] = WL_Southeast;
    tx_data[19] = WL_Southwest;
    tx_data[20] = WL_Northwest;
    //상태 변수 (8Byte)//unsigned char Current_Cycle_counter, Current_Number, A_Ring_Counter, B_Ring_Counter, A_Ring_Setting_Status, B_Ring_Setting_Status, Special_Control_Status_Bit, Divice_Anomaly_Status_Bit;
    tx_data[21] = Current_Cycle_counter;
    tx_data[22] = Current_Number;
    tx_data[23] = A_Ring_Counter;
    tx_data[24] = B_Ring_Counter;
    tx_data[25] = A_Ring_Setting_Status;
    tx_data[26] = B_Ring_Setting_Status;
    tx_data[27] = Special_Control_Status_Bit;
    tx_data[28] = Divice_Anomaly_Status_Bit;
    // 신호부가정보 (8Byte) //unsigned char   Sld_09, Sld_10, Psrt_09, Psrt_10, Sld_Spare_1, Sld_Spare_2, Psrt_Spare_1, Psrt_Spare_2;
    tx_data[29] = Sld_09;
    tx_data[30] = Sld_10;
    tx_data[31] = Psrt_09;
    tx_data[32] = Psrt_10;
    tx_data[33] = Sld_Spare_1;
    tx_data[34] = Sld_Spare_2;
    tx_data[35] = Psrt_Spare_1;
    tx_data[36] = Psrt_Spare_2;
    // Time_t (4Byte) //unsigned char Time_t_1,Time_t_2,Time_t_3,Time_t_4;
    tx_data[37] = Time_t_1;
    tx_data[38] = Time_t_2;
    tx_data[39] = Time_t_3;
    tx_data[40] = Time_t_4;
    
    Checksum = ((unsigned int)Check_Sum_2 << 8) | Check_Sum_1;
    crc_result = crc16_mcrf4xx_fast(tx_data, sizeof(tx_data)); // Crc Check
    
    if(Checksum == crc_result){// None Error
        Crc_Counter = 0;
        crc_check_bit = 1; // Crc Check Ok
        Run_time_counter = 0; // Run time out clear
    } 

    else{
    
        // 에러 카운터 증가 및 임계값 초과 시 처리 (오버플로우 방지 포함)
        if (Crc_Counter < CRC_ERROR_THRESHOLD) {
            Crc_Counter++;
        }
        
        if (Crc_Counter >= CRC_ERROR_THRESHOLD) {
            crc_check_bit = 0;  // CRC 에러 발생 상태로 전환
        }
    }
}

/*---------------------------------------*/
// Timer 0 overflow interrupt service routine
/*---------------------------------------*/
interrupt [TIM0_OVF] void timer0_ovf_isr(void){
    //TCNT0=0xF5; // 0xB8=1ms //TCNT0=0x4C; // 10ms // Reinitialize Timer 0 value 12=3ms    0xF5=152us 0xFG6=138.8us ==================================//
    TCNT0=0x1A; // 100us << Timer Period: 0.099826 ms
    //TCNT0=0x48; //10us << Timer Period: 9.9826 us
        
    Time_over_counter++;  // CPU Empty check counter
    Dimming_counter++;
    Tick_Timer++; // Tick Timer
    Run_time_counter++;
    
    if(Dimming_counter > 100)Dimming_counter=0; //Dimming Counter "100" -2024-0909
    if(Dimming_counter > Dimming_active)DIMMING = 1; // "0" is Dimming "1~10"  Lamp Off (Dimming 설정이 0이면 밤시간 OFF)
    //else DIMMING ^= 1; //else DIMMING = 0; 0 is none Dimming Lamp On // 2022-0124 50% Discount dimming
    else DIMMING = 0; //else DIMMING = 0; 0 is none Dimming Lamp On // 2022-0124 50% Discount dimming

    /*
    if(Run_time_counter >= 1000){ //100msec is over? RS 485 Check //500
        Run_time_counter = 1100;// Over time out repeat. //500
        Rs_485_error_flag = 1; // Rs 485 Error
        all_off(); ///////////////------------------
    }
    else{
        Rs_485_error_flag = 0; // None Error
    }
    */
    if (Run_time_counter >= RS485_TIMEOUT_LIMIT) {
        // 타임아웃 발생 및 카운터 오버플로우 방지 (상한선 고정)
        Run_time_counter = RS485_TIMEOUT_SATURATE; 
        
        Rs_485_error_flag = 1; // Time Out
        all_off(); 
    } 
    else {
        Rs_485_error_flag = 0; 
    }
    
    
    

    if(bit_flag_delay == 1){
        Walk_flsh_Counter++;

        if(Walk_flsh_Counter >= Start_flash_setting){
        Walk_flsh_Counter = 0;
        bit_flag_delay = 2;
        }
    }

    if(bit_flag_delay == 2){
        Walk_flsh_Run_Counter++; // Walk_flash_run counter

        if(Walk_flsh_Run_Counter >= Walk_flash_setting){
            Walk_flsh_Run_Counter = 0;
            bit_flag_delay = 3;
        }
    }
    if(bit_flag_delay == 3){
        Walk_flsh_max_Counter++; // Walk flash max counter
        if(Walk_flsh_max_Counter >= Walk_flash_setting_max){
        Walk_flsh_max_Counter = 0;
        bit_flag_delay = 2;
        }
    }
}
/*-------------------------------------------*/
//  FR Conflict check service routine  //GREEN
/*-------------------------------------------*/
void fr_check(void){ // Green 
    Walk_flsh_Counter = 0;
    Walk_flsh_Run_Counter = 0;
    Walk_flsh_max_Counter = 0;
    bit_flag_delay = 0;
    
    if(FR == 1){//(FG == 1){ //____________________________________((FR == 1)||(FG == 1)){ //____________________________________
        j = 0;
        for(i = 0; i < 1000; i++){//110
            if(FR == 1) j++;//((FR == 1)||(FG == 1)) //if(FG == 1) j++;
            else i = 1001;
            delay_us(1);
            if( i == 900){ //50 Dimming 6에서 동작 
                #asm("cli")
                while(1){ //____________________________________
                all_off();
                delay_ms(250);
                power_off();
                lcd_gotoxy(0,3);
                lcd_putsf("Conflict Err : Green  ");
                delay_ms(250);
                                
                }
            }
        }
    }
    
}

/*-------------------------------------------*/
//  FG Conflict check service routine // RED
/*-------------------------------------------*/
void fg_check(void){ // Red check
    Walk_flsh_Counter = 0;
    Walk_flsh_Run_Counter = 0;
    Walk_flsh_max_Counter = 0;
    bit_flag_delay = 0;
                
    if(FG == 1){//(FG == 1){ //____________________________________((FR == 1)||(FG == 1)){ //if((FG == 1)||(R_CON == 1)){
        j = 0;
        for(i = 0; i < 1000; i++){ //110
            if(FG == 1) j++;//((FR == 1)||(FG == 1)) //if(FG == 1) j++;
            else i = 1001;//120
            delay_us(1);
            if( i == 900){ // 50 Dimming 6에서 동작 50 
                #asm("cli")
                while(1){ //____________________________________
                all_off();
                delay_ms(250);
                power_off();
                lcd_gotoxy(0,3);
                lcd_putsf("Conflict Err : Red  ");
                delay_ms(250);
                                
                }
            }
        }
    }

}

/*-------------------------------------------*/
//  Output on off control service routine
/*-------------------------------------------*/
void on_off_control(void){
    if((Rs_485_error_flag == 0)&&(Special_error_flag == 0)&&(Status_error_flag == 0)&&(Dimming_active !=0 )){////////   2022-0606 Night Diimming Off  (Dimming 설정이 0이면 밤시간 OFF) 
        if (Status & WALK_FLASH){ // else if(Status & WALK_FLASH) Walk Flash 0x01
            green_check = 0; // Flicker
        }
        else if(Status & WALK_SIGNAL){// else if(Status & WALK_SIGNAL){
            green_check = 1; // Green On
        }
        else{ // Red light on // all green seeting reset
            green_check = 2; // Red On
        }
    }

    else{ // Fail and Error Mode
        green_check = 3; // Fail
     }
     
        switch (green_check){
            case 0: // Start counter
                if(CT_sensor == 1){ // CT Sensor used or not check
                    if((G_CON == 1)||(R_CON == 0)){
                        green_off();
                        red_off();
                    }
                    else{
                        green_on();
                        delay_ms(1);//_________________
                        //fr_check(); // Green Conflict check//____________________2026-0731
                    }
                }
                
                else{

                    if(bit_flag_delay == 0){
                        bit_flag_delay = 1;
                    }
                
                    if(bit_flag_delay == 1){ // Start Routine
                        green_off();
                    }  
            
                    if(bit_flag_delay == 2){  // Flicker 1
                        green_on();
                        //fr_check(); // Green Conflict check____________2026-0730
                    }
                    
                    if(bit_flag_delay == 3){ // Flicker 2
                        green_off();
                    }
                } 

            break;

            case 1: //  Always green on
                if(CT_sensor == 1){ // CT Sensor used or not check
                    if((G_CON == 1)||(R_CON == 0)){
                        green_off();
                        red_off();
                    }
                    else{
                        //BUZZER = 0;
                        green_on();
                        fr_check(); // Green Conflict check//____________________2026-0731
                    }
                }
                else{
                    green_on();
                    fr_check(); // Green Conflict check//____________________2026-0731
                }

            break;


            case 2: //  Always Red on
                if(CT_sensor == 1){
                    if((R_CON == 1)||(G_CON==0)){
                        red_off();
                        green_off();
                   
                    }
                    else{
                        red_on();
                        fg_check(); // Red Conflict check  //_____________2026-0731
                    }
                }
                
                else{ //_______________________2026-0628
                    red_on();
                    fg_check(); // Red Conflict check  //_____________2026-0731
                
                }
                
            break;

            default: // Default value
                all_off();
                Walk_flsh_Counter = 0;
                Walk_flsh_Run_Counter = 0;
                Walk_flsh_max_Counter = 0;
                bit_flag_delay = 0;
                
            break;

            }

}


/*---------------------------------------*/
// Error check sub routine
/*---------------------------------------*/
void error_check_sub_routine(void){
//------------ Option BD, CPU and RS 485 check
    
    if((Rs_485_error_flag == 1)||(crc_check_bit == 0)){

        lcd_gotoxy(0,0);
        sprintf(lcd_buffer,"Warning message!    ");
        lcd_puts(lcd_buffer);

        lcd_gotoxy(0,1);
        sprintf(lcd_buffer,"Option BD/CPU/RS485 ");
        lcd_puts(lcd_buffer);
    }
    
    /*
    if(crc_check_bit = 0){
        lcd_gotoxy(0,0);
        sprintf(lcd_buffer,"Warning message!    ");
        lcd_puts(lcd_buffer);

        lcd_gotoxy(0,1);
        sprintf(lcd_buffer,"Option BD, RS485    ");
        lcd_puts(lcd_buffer);
    }
    */

//------------ Special order error check
    if((Special_order & 0x02)||(Special_order & 0x04)){ // 0x02->Manual Flicker  0x04->Manual Blank//((Special_order == 0x02)||(Special_order == 0x04)) 2020-1127
        Special_error_flag = 1;

        lcd_gotoxy(0,0);
        sprintf(lcd_buffer,"Special order!      ");
        lcd_puts(lcd_buffer);

        if(Special_order & 0x02){ //Special_order == 0x02
            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"Flickering          ");
            lcd_puts(lcd_buffer);
        }

        if(Special_order & 0x04){ //Special_order == 0x04
            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"Turn off lights     ");
            lcd_puts(lcd_buffer);
        }
    }
    
    else{
        Special_error_flag = 0;
    }
//------------ CPU Empty check
    /*
    if(my_id != 2){
        if(Second_check != Second){// "LRC_check" CPU Empty check is Good
            Second_check = Second; // "LRC_check"
            Time_over_counter = 0;
            Time_out_error_flag = 0;
        }
        if(Time_over_counter > 20000){// CPU Empty check is Error! Bad   // 2024-0405 -------------------------------------------------------
            Time_out_error_flag = 1;

            lcd_gotoxy(0,0);
            sprintf(lcd_buffer,"Warning message!    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"Check the CPU.      ");
            lcd_puts(lcd_buffer);
        }
    }
    
    */                             
                           

//------------ Statu error check
    if((Status_error & 0x01)||(Status_error & 0x04)){  //if((Status_error == 0x01)||(Status_error == 0x04)||(Status_error == 0x06)){
        Status_error_flag = 1; // Status Error!

        lcd_gotoxy(0,0);
        sprintf(lcd_buffer,"Status error!       ");
        lcd_puts(lcd_buffer);

        if(Status_error & 0x01){ //if(Status_error == 0x01){
            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"System error.       ");
            lcd_puts(lcd_buffer);
            //while(1){}; //_________________________________________2026-0702
        }

        if(Status_error & 0x04){ //if(Status_error == 0x04){
            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"SCU communicaton    ");
            lcd_puts(lcd_buffer);
            //while(1){}; //_________________________________________2026-0702
        }

    }
    
    else{
        Status_error_flag = 0;
    }
}




/*---------------------------------------*/
// USART0 Transmitter buffer
/*---------------------------------------*/

#define DATA_REGISTER_EMPTY (1<<UDRE0)
#define RX_COMPLETE (1<<RXC0)
#define FRAMING_ERROR (1<<FE0)
#define PARITY_ERROR (1<<UPE0)
#define DATA_OVERRUN (1<<DOR0)

// USART0 Receiver buffer
#define RX_BUFFER_SIZE0 128 //8
char rx_buffer0[RX_BUFFER_SIZE0];

#if RX_BUFFER_SIZE0 <= 256
volatile unsigned char rx_wr_index0=0,rx_rd_index0=0;
#else
volatile unsigned int rx_wr_index0=0,rx_rd_index0=0;
#endif

#if RX_BUFFER_SIZE0 < 256
volatile unsigned char rx_counter0=0;
#else
volatile unsigned int rx_counter0=0;
#endif

// This flag is set on USART0 Receiver buffer overflow
bit rx_buffer_overflow0;

// USART0 Receiver interrupt service routine
interrupt [USART0_RXC] void usart0_rx_isr(void)
{
unsigned char status;
char data;
status=UCSR0A;
data=UDR0;
if ((status & (FRAMING_ERROR | PARITY_ERROR | DATA_OVERRUN))==0)
   {
   rx_buffer0[rx_wr_index0++]=data;
#if RX_BUFFER_SIZE0 == 256
   // special case for receiver buffer size=256
   if (++rx_counter0 == 0) rx_buffer_overflow0=1;
#else
   if (rx_wr_index0 == RX_BUFFER_SIZE0) rx_wr_index0=0;
   if (++rx_counter0 == RX_BUFFER_SIZE0)
      {
      rx_counter0=0;
      rx_buffer_overflow0=1;
      }
#endif
   }
}

// Get a character from the USART0 Receiver buffer
#define _ALTERNATE_GETCHAR_
#pragma used+
char getchar(void)
{
char data;
while (rx_counter0==0);
data=rx_buffer0[rx_rd_index0++];
#if RX_BUFFER_SIZE0 != 256
if (rx_rd_index0 == RX_BUFFER_SIZE0) rx_rd_index0=0;
#endif
#asm("cli")
--rx_counter0;
#asm("sei")
return data;
}
#pragma used-
/*---------------------------------------*/
// USART1  buffer
/*---------------------------------------*/
// UART1 수신 인터럽트 (HMI 전용)

// UART1 링 버퍼 제어 변수
volatile unsigned char rx_buffer1[RX_BUFFER_SIZE1];
volatile unsigned char rx_wr_index1 = 0, rx_rd_index1 = 0;
volatile unsigned char rx_counter1 = 0;

interrupt [USART1_RXC] void usart1_rx_isr(void) {

    unsigned char status, data;
    status = UCSR1A;
    data = UDR1;
    if ((status & (FE1 | DOR1 | UPE1)) == 0) {
        rx_buffer1[rx_wr_index1++] = data;
        if (rx_wr_index1 == RX_BUFFER_SIZE1) rx_wr_index1 = 0;
        if (++rx_counter1 == RX_BUFFER_SIZE1) {
            rx_counter1 = 0;
        }
    }
    

}

unsigned char uart1_getchar(void) {
    unsigned char data;
    if (rx_counter1 == 0) return 0;
    data = rx_buffer1[rx_rd_index1++];
    if (rx_rd_index1 == RX_BUFFER_SIZE1) rx_rd_index1 = 0;
    #asm("cli")
    rx_counter1--;
    #asm("sei")
    return data;
}

// UART1 문자열 전송 (HMI 데이터 송신용)
void uart1_putchar(unsigned char c) {
    while ((UCSR1A & (1 << UDRE1)) == 0);
    UDR1 = c;
}

void uart1_putstr(unsigned char *str, unsigned int len) {
    unsigned int i;
    for(i = 0; i < len; i++) {
        uart1_putchar(str[i]);
    }
}


// [UART1] HMI 통신 처리 및 마스터 명령 제어 루틴
void Process_HMI_Rx(void) {
    // 버퍼에 들어온 데이터가 있을 때만 1바이트씩 꺼내서 처리
    while (rx_counter1 > 0) {
        unsigned char ch = uart1_getchar();

        switch (hmi_state) {
            case STATE_WAIT_STX1:
                if (ch == 0x7F) {
                    rx_packet[0] = ch;
                    hmi_state = STATE_WAIT_STX2;
                }
                break;

            case STATE_WAIT_STX2:
                if (ch == 0x7F) {
                    rx_packet[1] = ch;
                    rx_data_cnt = 2; // 다음 들어올 데이터 인덱스 (3번째 바이트)
                    hmi_state = STATE_WAIT_DATA;
                } else {
                    // 0x7F 다음 바로 0x7F가 아니면 예외 처리
                    // 만약 이번 바이트가 다시 0x7F라면 STX2 대기 상태 유지, 아니면 초기화
                    if (ch != 0x7F) hmi_state = STATE_WAIT_STX1;
                }
                break;

            case STATE_WAIT_DATA:
                rx_packet[rx_data_cnt++] = ch;

                // 5바이트(STX 2개 + 데이터 3개)가 모두 수신 완료된 경우
                if (rx_data_cnt >= 8) {
                    // 1. 송신 응답 (Echo)
                    uart1_putchar(rx_packet[0]);
                    uart1_putchar(rx_packet[1]);
                    uart1_putchar(rx_packet[2]);
                    uart1_putchar(rx_packet[3]);
                    uart1_putchar(rx_packet[4]);
                    uart1_putchar(rx_packet[5]);
                    uart1_putchar(rx_packet[6]);
                    uart1_putchar(rx_packet[7]);

                    // 2. LCD 처리를 위해 패킷 복사 후 플래그 세팅
                    for ( i = 0; i < 8; i++) {
                        print_buffer[i] = rx_packet[i];
                    }
                    packet_ready_flag = 1;

                    // 3. 상태 초기화 (다음 패킷 수신 대기)
                    hmi_state = STATE_WAIT_STX1;
                }
                break;
        }
    }
}

/*---------------------------------------*/
// EDIB Rx data
/*---------------------------------------*/
void get_outdoor_info(void){   // UUU$276.800.2EE.2FF.0032.0.1095*QQQ
unsigned char c;
    c = getchar();
    if(c == 0x7e){ // Stx2 //7f
        c = getchar();
        if(c == 0x7e){ // Stx2 //7f
        
            //Start Code
            c = getchar(); Len = c;
            c = getchar(); Cpu_ver = c;
            c = getchar(); Opt_ver = c;
            c = getchar(); Ack_id = c;
            c = getchar(); Vendor = c;
            //방향별 신호등 출력 상태(8Byte)
            c = getchar(); TL_North = c;
            c = getchar(); TL_East = c;
            c = getchar(); TL_South = c;
            c = getchar(); TL_West = c;
            c = getchar(); TL_Northeast = c;
            c = getchar(); TL_Southeast = c;
            c = getchar(); TL_Southwest = c;
            c = getchar(); TL_Northwest = c;
            //보행 잔여시간(8Byte)
            c = getchar(); WL_North = c;
            c = getchar(); WL_East = c;
            c = getchar(); WL_South = c;
            c = getchar(); WL_West = c;
            c = getchar(); WL_Northeast = c;
            c = getchar(); WL_Southeast = c;
            c = getchar(); WL_Southwest = c;
            c = getchar(); WL_Northwest = c;
            //상태 변수 (8Byte)
            c = getchar(); Current_Cycle_counter = c;
            c = getchar(); Current_Number = c;
            c = getchar(); A_Ring_Counter = c;
            c = getchar(); B_Ring_Counter = c;
            c = getchar(); A_Ring_Setting_Status = c;
            c = getchar(); B_Ring_Setting_Status = c;
            c = getchar(); Special_Control_Status_Bit = c;
            c = getchar(); Divice_Anomaly_Status_Bit = c;
            // 신호부가정보 (8Byte)
            c = getchar(); Sld_09 = c;
            c = getchar(); Sld_10 = c;
            c = getchar(); Psrt_09 = c;
            c = getchar(); Psrt_10 = c;
            c = getchar(); Sld_Spare_1 = c;
            c = getchar(); Sld_Spare_2 = c;
            c = getchar(); Psrt_Spare_1 = c;
            c = getchar(); Psrt_Spare_2 = c;
            // Time_t (4Byte)
            c = getchar(); Time_t_1 = c;
            c = getchar(); Time_t_2 = c;
            c = getchar(); Time_t_3 = c;
            c = getchar(); Time_t_4 = c;
            // Check Sum (2Byte)
            c = getchar(); Check_Sum_2 = c;
            c = getchar(); Check_Sum_1 = c;

            crc_check_sub_routine();
            if (crc_check_bit == 1){//CRC CHECK OK
                Special_order = Special_Control_Status_Bit;
                Status_error = Divice_Anomaly_Status_Bit;

                switch (Direction) {
                    case 1:  Status = TL_North;     break;
                    case 2:  Status = TL_East;      break;
                    case 3:  Status = TL_South;     break;
                    case 4:  Status = TL_West;      break;
                    case 5:  Status = TL_Northeast; break;
                    case 6:  Status = TL_Southeast; break;
                    case 7:  Status = TL_Southwest; break;
                    case 8:  Status = TL_Northwest; break;
                    default: Status = TL_North;     break;
                }
                
                
                
               /* 
                
                switch (Direction){
                    case 1:
                        Status = TL_North;
                    break;

                    case 2:
                        Status = TL_East;
                    break;
                    
                    case 3:
                        Status = TL_South;
                    break;
                    
                    case 4:
                        Status = TL_West;
                    break;
                    
                    case 5:
                        Status = TL_Northeast;
                    break;
                    
                    case 6:
                        Status = TL_Southeast;
                    break;
                    
                    case 7:
                        Status = TL_Southwest;
                    break;
                    
                    case 8:
                        Status = TL_Northwest;
                    break;
                    
                    default:
                        Status = TL_North;
                    break;
                     
                    
                }   
                
                
                
                
                
                */
                 
            }
 
        }   
    }
    
    
  
/*---------------------------------------*/
// UTC to KST Checking sub routine
/*---------------------------------------*/
/*

    if (Utc_to_Kst == 2){ // UTC to KST Converter
        switch(Hour){
            case 1: // GMT + 9
                Hour = 10;
            break;
            case 2: // GMT + 9
                Hour = 11;
            break;
            case 3: // GMT + 9
                Hour = 12;
            break;
            case 4: // GMT + 9
                Hour = 13;
            break;
            case 5: // GMT + 9
                Hour = 14;
            break;
            case 6: // GMT + 9
                Hour = 15;
            break;
            case 7: // GMT + 9
                Hour = 16;
            break;
            case 8: // GMT + 9
                Hour = 17;
            break;
            case 9: // GMT + 9
                Hour = 18;
            break;
            case 10: // GMT + 9
                Hour = 19;
            break;
            case 11: // GMT + 9
                Hour = 20;
            break;
            case 12: // GMT + 9
                Hour = 21;
            break;
            case 13: // GMT + 9
                Hour = 22;
            break;
            case 14: // GMT + 9
                Hour = 23;
            break;
            case 15: // GMT + 9
                Hour = 0;
            break;
            case 16: // GMT + 9
                Hour = 1;
            break;
            case 17: // GMT + 9
                Hour = 2;
            break;
            case 18: // GMT + 9
                Hour = 3;
            break;
            case 19: // GMT + 9
                Hour = 4;
            break;
            case 20: // GMT + 9
                Hour = 5;
            break;
            case 21: // GMT + 9
                Hour = 6;
            break;
            case 22: // GMT + 9
                Hour = 7;
            break;
            case 23: // GMT + 9
                Hour = 8;
            break;
            case 0: // GMT + 9
                Hour = 9;
            break;
        
        } 
    }    
*/    
    /*

    if ((Hour < Dimming_on_time)&&(Hour >= Dimming_off_time)){ // PM 8Hour ~ AM06   for Dimming
        Dimming_active = Dimming_day_value; // Dimming_on_time ~ Dimming_off_time ---> "0"
    }
    
    else{
        Dimming_active = Dimming_night_value; // Dimming Off Time
    }
    
    */
    
    
  

}

/*---------------------------------------*/
// Dimming check sub routine
/*---------------------------------------*/

void dim_check_sub_routine(void){// Month check

switch (Month){
    case 1: // January
        Dimming_off_time = 6; Dimming_on_time = 19;  //Dimming_off_time = 6; Dimming_on_time = 18; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 2: // February
        Dimming_off_time = 6; Dimming_on_time = 19;  //Dimming_off_time = 6; Dimming_on_time = 19; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 3: // March
        Dimming_off_time = 5; Dimming_on_time = 19;  //Dimming_off_time = 5; Dimming_on_time = 19; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 4: // April
        Dimming_off_time = 5; Dimming_on_time = 20;  //Dimming_off_time = 5; Dimming_on_time = 20; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 5: // May
        Dimming_off_time = 5; Dimming_on_time = 20;  //Dimming_off_time = 5; Dimming_on_time = 20; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 6: // June
        Dimming_off_time = 5; Dimming_on_time = 21;  //Dimming_off_time = 5; Dimming_on_time = 21; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 7: // July
        Dimming_off_time = 6; Dimming_on_time = 19;  //Dimming_off_time = 6; Dimming_on_time = 19; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 8: // August
        Dimming_off_time = 6; Dimming_on_time = 19;  //Dimming_off_time = 6; Dimming_on_time = 19; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 9: // September
        Dimming_off_time = 7; Dimming_on_time = 18;  //Dimming_off_time = 7; Dimming_on_time = 18; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 10: // October
        Dimming_off_time = 7; Dimming_on_time = 18;  //Dimming_off_time = 7; Dimming_on_time = 18; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 11: // November
        Dimming_off_time = 8; Dimming_on_time = 18;  //Dimming_off_time = 8; Dimming_on_time = 18; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    case 12: // December
        Dimming_off_time = 8; Dimming_on_time = 18;  //Dimming_off_time = 8; Dimming_on_time = 18; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    default: // Default value
        Dimming_off_time = 6; Dimming_on_time = 17;  //Dimming_off_time = 6; Dimming_on_time = 17; // Dimming_off_time = 6; Dimming_on_time = 21; // 21hours ~ 06hours Lamp All off  2023-0523
    break;

    }

}

/*---------------------------------------*/
// On time setutp sub routine
/*---------------------------------------*/
void on_off_time_setup_routine(void){

    if(MODE ==0){ // On Time Set up
        all_off();/////// Led all off
        
//------------------------            
// Start Time Set Up
//------------------------    
            bit_flag_key = 1;

            lcd_gotoxy(0,0);
            sprintf(lcd_buffer,"Start Time Setup    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"Start Time:%4d      ",Start_flash_setting);
            lcd_puts(lcd_buffer);
            
            lcd_gotoxy(0,2);
            sprintf(lcd_buffer,"                    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,3);
            sprintf(lcd_buffer,"                    ");
            lcd_puts(lcd_buffer);
            
            while(!MODE){} // Wait Dode key off
            delay_ms(100);

            while(bit_flag_key){
                if(SET == 0){
                   bit_flag_key = 0;
                    delay_ms(200);//500

                    while(!SET){}

                }

                if((UP == 0)&&(DOWN == 1)){
                    if(Start_flash_setting >= 9990)Start_flash_setting = 9990;     // 2024-0405--------------
                    else Start_flash_setting +=10;  //else Start_flash_setting++;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Start Time:%4d      ",Start_flash_setting);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

                if((DOWN == 0)&&(UP == 1)){
                    if(Start_flash_setting <= 1)Start_flash_setting = 1;
                    else Start_flash_setting -= 10; // else Start_flash_setting--;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Start Time:%4d      ",Start_flash_setting);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

            }

//------------------------            
// On Time Set Up
//------------------------         

            bit_flag_key = 1;
            lcd_gotoxy(0, 0);
            lcd_puts("On Time Setup   "); // 문자열 상수는 sprintf 없이 바로 출력 가능

            // 초기에 한 번 LCD 업데이트 진행
            lcd_gotoxy(0, 1);
            sprintf(lcd_buffer, "On Time:%4d        ", Walk_flash_setting);
            lcd_puts(lcd_buffer);

            while (!MODE); // Wait MODE key off
            delay_ms(100);

            while (bit_flag_key) {
                bit lcd_update_req = 0; // LCD 갱신이 필요한지 체크하는 플래그
            
                // 1. SET 버튼 처리 (탈출)
                if (SET == 0) {
                    bit_flag_key = 0;
                    delay_ms(200);
                    while (!SET); // Wait SET key off
                }

                // 2. UP 버튼 처리
                if (UP == 0 && DOWN == 1) {
                    if (Walk_flash_setting >= 9990) Walk_flash_setting = 10000;
                    else Walk_flash_setting += 10;
        
                    lcd_update_req = 1;
                }

                // 3. DOWN 버튼 처리
                if (DOWN == 0 && UP == 1) {
                    if (Walk_flash_setting <= 10) Walk_flash_setting = 1; // 10 이하일 때 -10 하면 언더플로우 발생 위험 제어
                    else Walk_flash_setting -= 10;
        
                    lcd_update_req = 1;
                }           

                // 4. 버튼이 눌렸을 때만 LCD 갱신 및 디바운스 딜레이 수행
                if (lcd_update_req) {
                    lcd_gotoxy(0, 1);
                    sprintf(lcd_buffer, "On Time:%4d        ", Walk_flash_setting);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }
            }
            
//------------------------            
// Off Time Set Up
//------------------------            

            bit_flag_key = 1;
            lcd_gotoxy(0,0);
            sprintf(lcd_buffer,"Off Time Setup  ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"Off Time:%4d       ",Walk_flash_setting_max);
            lcd_puts(lcd_buffer);
            while(!SET){} // Wait MODE key off
            delay_ms(100);

            while(bit_flag_key){
                if(SET == 0){
                    bit_flag_key = 0;
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer," Exit Saved!        ");
                    lcd_puts(lcd_buffer);
                    delay_ms(500);

                    while(!SET){}
                }

                if((UP == 0)&&(DOWN == 1)){
                    if(Walk_flash_setting_max >= 9990)Walk_flash_setting_max = 9990;      // 2024-0405--------------
                    else Walk_flash_setting_max +=10; // Walk_flash_setting_max++;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Off Time:%4d       ",Walk_flash_setting_max);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

                if((DOWN == 0)&&(UP == 1)){
                    if(Walk_flash_setting_max <= 0x01)Walk_flash_setting_max = 0x01;
                    else Walk_flash_setting_max -=10; //Walk_flash_setting_max--;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Off Time:%4d       ",Walk_flash_setting_max);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }


        }
        

//------------------------            
// CT Sensor ON Off Set Up
//------------------------        
////________"12345678901234567890"        
        
            bit_flag_key = 1;
            lcd_gotoxy(0,0);
            //_________________"12345678901234567890")
            sprintf(lcd_buffer,"CT Sensor On Off    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,1);
            //_________________"12345678901234567890")
            sprintf(lcd_buffer,"Used or Not : %2d   ",CT_sensor);
            lcd_puts(lcd_buffer);
            while(!SET){} // Wait MODE key off
            delay_ms(100);

            while(bit_flag_key){
                if(SET == 0){
                    bit_flag_key = 0;
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer," Exit Saved!        ");
                    lcd_puts(lcd_buffer);
                    delay_ms(500);

                    while(!SET){}
                }

                if((UP == 0)&&(DOWN == 1)){
                    CT_sensor =0; // CT Sensor Not used

                    lcd_gotoxy(0,1);
                    //_________________"12345678901234567890")
                    sprintf(lcd_buffer,"Used or Not : %2d   ",CT_sensor);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

                if((DOWN == 0)&&(UP == 1)){
                    CT_sensor =1; // CT Sensor used

                    lcd_gotoxy(0,1);
                    //_________________"12345678901234567890")
                    sprintf(lcd_buffer,"Used or Not : %2d   ",CT_sensor);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }


        }        
        
        
//------------------------            
// UTC to KST Time Set Up   2025-0611
//------------------------            

            bit_flag_key = 1;
            lcd_gotoxy(0,0);
            sprintf(lcd_buffer,"UTC to KST Setup    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,1);
            
            if(Utc_to_Kst == 1) sprintf(lcd_buffer,"Time Setup is : KST ");
            else if(Utc_to_Kst == 2) sprintf(lcd_buffer,"Time Setup is : UTC ");
            else sprintf(lcd_buffer,"Time Setup is : NONE"); 
            
            lcd_puts(lcd_buffer);
            while(!SET){} // Wait MODE key off
            delay_ms(100);

            while(bit_flag_key){
                if(SET == 0){
                    bit_flag_key = 0;
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer," Exit Saved!        ");
                    lcd_puts(lcd_buffer);
                    delay_ms(500);

                    while(!SET){}
                }

                if((UP == 0)&&(DOWN == 1)){// UP Key On

                    Utc_to_Kst = 1;
                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Time Setup is : KST ");
                    lcd_puts(lcd_buffer);
                    delay_ms(200);
                }

                if((DOWN == 0)&&(UP == 1)){ // Down Key On

                    Utc_to_Kst = 2;
                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Time Setup is : UTC ");
                    lcd_puts(lcd_buffer);
                    delay_ms(200);
                }
        }        
        

/*---------------------------------------*/
// Direction time setutp sub routine
/*---------------------------------------*/   
            bit_flag_key = 1;
            lcd_gotoxy(0, 0);
            lcd_puts("Direction Setup     "); // 문자열 상수는 sprintf 없이 바로 출력 가능

            // 초기에 한 번 LCD 업데이트 진행
            lcd_gotoxy(0, 1);
            sprintf(lcd_buffer, "Direction :%4d     ", Direction);
            lcd_puts(lcd_buffer);

            while (!MODE); // Wait MODE key off
            delay_ms(100);

            while (bit_flag_key) {
                bit lcd_update_req = 0; // LCD 갱신이 필요한지 체크하는 플래그
            
                // 1. SET 버튼 처리 (탈출)
                if (SET == 0) {
                    bit_flag_key = 0;
                    delay_ms(200);
                    while (!SET); // Wait SET key off
                }

                // 2. UP 버튼 처리
                if (UP == 0 && DOWN == 1) {
                    if (Direction >= 8) Direction = 8;
                    else Direction += 1;
        
                    lcd_update_req = 1;
                }

                // 3. DOWN 버튼 처리
                if (DOWN == 0 && UP == 1) {
                    if (Direction <= 1) Direction = 1; // 10 이하일 때 -10 하면 언더플로우 발생 위험 제어
                    else Direction -= 1;
        
                    lcd_update_req = 1;
                }           

                // 4. 버튼이 눌렸을 때만 LCD 갱신 및 디바운스 딜레이 수행
                if (lcd_update_req) {
                    lcd_gotoxy(0, 1);
                    sprintf(lcd_buffer, "Direction :%4d     ", Direction);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }
            }

   }
}

/*---------------------------------------*/
// Dimming time setutp sub routine
/*---------------------------------------*/
void dimming_value_setup_sub_routine(void){// Dimming_day_value
            bit_flag_key = 1;
            
            lcd_gotoxy(0,0);
            sprintf(lcd_buffer,"Dimm Value Setup    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"Dim Day Val :%3d    ",Dimming_day_value);
            lcd_puts(lcd_buffer);
            
            lcd_gotoxy(0,2);
            sprintf(lcd_buffer,"                    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,3);
            sprintf(lcd_buffer,"                    ");
            lcd_puts(lcd_buffer);
            

            while(bit_flag_key){
                if(SET == 0){
                    bit_flag_key = 0;
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer," Exit Saved!        ");
                    lcd_puts(lcd_buffer);
                    delay_ms(500);

                    while(!SET){}

                }

                if((UP == 0)&&(DOWN == 1)){
                    if(Dimming_day_value >= 100)Dimming_day_value = 100; // 2024-0405 Dimming 10% ->100%
                    else Dimming_day_value++;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Dim Day Val :%3d    ",Dimming_day_value);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

                if((DOWN == 0)&&(UP == 1)){
                    if(Dimming_day_value <= 0)Dimming_day_value = 0;    ////2022-0606
                    else Dimming_day_value--;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Dim Day Val :%3d    ",Dimming_day_value);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

            }



            bit_flag_key = 1;
            delay_ms(200);
            lcd_gotoxy(0,0);
            sprintf(lcd_buffer,"Dimm Value Setup    ");
            lcd_puts(lcd_buffer);

            lcd_gotoxy(0,1);
            sprintf(lcd_buffer,"Dim Nigh Val:%3d    ",Dimming_night_value);
            lcd_puts(lcd_buffer);
            delay_ms(500);
            

            while(bit_flag_key){
                if(SET == 0){
                    bit_flag_key = 0;
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer," Exit Saved!        ");
                    lcd_puts(lcd_buffer);
                    delay_ms(500);

                    while(!SET){}

                }

                if((UP == 0)&&(DOWN == 1)){
                    if(Dimming_night_value >= 100)Dimming_night_value = 100;          // 2024-0405--------------
                    else Dimming_night_value++;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Dim Nigh Val:%3d    ",Dimming_night_value);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

                if((DOWN == 0)&&(UP == 1)){
                    if(Dimming_night_value <= 0)Dimming_night_value = 0; ////2022-0606
                    else Dimming_night_value--;

                    lcd_gotoxy(0,1);
                    sprintf(lcd_buffer,"Dim Nigh Val:%3d    ",Dimming_night_value);
                    lcd_puts(lcd_buffer);
                    delay_ms(100);
                }

            }
}



/*---------------------------------------*/
// Current timmer setting
/*---------------------------------------*/
void current_time_print(void){
    lcd_gotoxy(0,3);
    sprintf(lcd_buffer, "%2d %2d %2d %2d %2d %2d    ",  Rtc_Year,Rtc_Month,Rtc_Day,Rtc_Hour,Rtc_Minute,Rtc_Second);
    lcd_puts(lcd_buffer);
    //Rtc_Hour, Rtc_Minute, Rtc_Second,Rtc_Week_day, Rtc_Day, Rtc_Month,Rtc_Year;
}
/*---------------------------------------*/
// Current timmer setting
/*---------------------------------------*/
void rtc_timmer_setting(void){
                            if(MODE ==0){ // On Time Set up
                                all_off();/////// Led all off             
                               
                                rtc_get_time(&Rtc_Hour, &Rtc_Minute, &Rtc_Second);//(&Hour,&Minute,&Second);
                                rtc_get_date(&Rtc_Week_day, &Rtc_Day, &Rtc_Month, &Rtc_Year);//(&Week_day,&Day,&Month,&Year);
                                                                
                                //--------------------------1--- Year Setting
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer,"Year Setting :%3d   ",Rtc_Year);
                                lcd_puts(lcd_buffer);
                                current_time_print(); // Current time print for LCD

                                while(!MODE){} // Wait Dode key off
                                delay_ms(100);
                                
                                bit_flag_key = 1;
                                while(bit_flag_key){
                                    if(SET == 0){
                                        bit_flag_key = 0;
                                        delay_ms(200);
                                        while(!SET){}
                                    }

                                    if(UP == 0){
                                        if(Rtc_Year >= 99)Rtc_Year = 99;
                                        else Rtc_Year++;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }

                                    if(DOWN == 0){
                                        if(Rtc_Year <= 0x01)Rtc_Year = 0x01;
                                        else Rtc_Year--;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }
                                }
                                
                                //--------------------------2--- Month Setting
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer,"Month Setting :%3d  ",Rtc_Month);
                                lcd_puts(lcd_buffer);
                                current_time_print(); // Current time print for LCD

                                while(!MODE){} // Wait Dode key off
                                delay_ms(100);
                                
                                bit_flag_key = 1;
                                while(bit_flag_key){
                                    if(SET == 0){
                                        bit_flag_key = 0;
                                        delay_ms(200);
                                        while(!SET){}
                                    }

                                    if(UP == 0){
                                        if(Rtc_Month >= 12)Rtc_Month = 12;
                                        else Rtc_Month++;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }

                                    if(DOWN == 0){
                                        if(Rtc_Month <= 0x01)Rtc_Month = 0x01;
                                        else Rtc_Month--;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }
                                }
                                
                                //--------------------------3--- Day Setting
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer,"Day Setting :%3d    ",Rtc_Day);
                                lcd_puts(lcd_buffer);
                                current_time_print(); // Current time print for LCD

                                while(!MODE){} // Wait Dode key off
                                delay_ms(100);
                                
                                bit_flag_key = 1;
                                while(bit_flag_key){
                                    if(SET == 0){
                                        bit_flag_key = 0;
                                        delay_ms(200);
                                        while(!SET){}
                                    }

                                    if(UP == 0){
                                        if(Rtc_Day >= 31)Rtc_Day = 31;
                                        else Rtc_Day++;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }

                                    if(DOWN == 0){
                                        if(Rtc_Day <= 0x01)Rtc_Day = 0x01;
                                        else Rtc_Day--;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }
                                }
                                                               
                                 //--------------------------4--- Hour Setting
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer,"Hour Setting :%3d   ",Rtc_Hour);
                                lcd_puts(lcd_buffer);
                                current_time_print(); // Current time print for LCD

                                while(!MODE){} // Wait Dode key off
                                delay_ms(100);
                                
                                bit_flag_key = 1;
                                while(bit_flag_key){
                                    if(SET == 0){
                                        bit_flag_key = 0;
                                        delay_ms(200);
                                        while(!SET){}
                                    }

                                    if(UP == 0){
                                        if(Rtc_Hour >= 23)Rtc_Hour = 23;
                                        else Rtc_Hour++;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }

                                    if(DOWN == 0){
                                        if(Rtc_Hour <= 0x01)Rtc_Hour = 0x01;
                                        else Rtc_Hour--;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }
                                }

                                
                                 //--------------------------5--- Minute Setting
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer,"Minute Setting :%3d ",Rtc_Minute);
                                lcd_puts(lcd_buffer);
                                current_time_print(); // Current time print for LCD

                                while(!MODE){} // Wait Dode key off
                                delay_ms(100);
                                
                                bit_flag_key = 1;
                                while(bit_flag_key){
                                    if(SET == 0){
                                        bit_flag_key = 0;
                                        delay_ms(200);
                                        while(!SET){}
                                    }

                                    if(UP == 0){
                                        if(Rtc_Minute >= 59)Rtc_Minute = 59;
                                        else Rtc_Minute++;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }

                                    if(DOWN == 0){
                                        if(Rtc_Minute <= 0x01)Rtc_Minute = 0x01;
                                        else Rtc_Minute--;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }
                                }
                                
                                //--------------------------6--- Second Setting
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer,"Second Setting :%3d ",Rtc_Second);
                                lcd_puts(lcd_buffer);
                                current_time_print(); // Current time print for LCD

                                while(!MODE){} // Wait Dode key off
                                delay_ms(100);
                                
                                bit_flag_key = 1;
                                while(bit_flag_key){
                                    if(SET == 0){
                                        bit_flag_key = 0;
                                        delay_ms(200);
                                        while(!SET){}
                                    }

                                    if(UP == 0){
                                        if(Rtc_Second >= 59)Rtc_Second = 59;
                                        else Rtc_Second++;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }

                                    if(DOWN == 0){
                                        if(Rtc_Second <= 0x01)Rtc_Second = 0x01;
                                        else Rtc_Second--;
                                        current_time_print(); // Current time print for LCD
                                        delay_ms(100);
                                    }

                                }
                                
                                rtc_set_time(Rtc_Hour, Rtc_Minute, Rtc_Second); //Hour,Minute,Second
                                rtc_set_date(Rtc_Week_day, Rtc_Day, Rtc_Month, Rtc_Year); //Week_day,Day,Month,Year
                                current_time_print(); // Current time print for LCD
                                
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer, "Day:%3d  Night:%3d  ",Dimming_day_value, Dimming_night_value); // my_id read_add()
                                lcd_puts(lcd_buffer);
                                delay_ms(10);
                                current_time_print(); // Current time print for LCD 
                                delay_ms(500);
                            
                            }


}
/*---------------------------------------*/

/*---------------------------------------*/
// Short Protection Power Off
/*---------------------------------------*/
void short_protection(void){
    if(POWER_OUT_SEN == 0){ //POWER_OUT_SEN   //MAIN_POWER_SEN
        delay_us(10);
        if(POWER_OUT_SEN == 0){ //POWER_OUT_SEN   //MAIN_POWER_SEN
        
            #asm("cli")
        
            power_off();
            G_DIM = 0; // OFF
            R_DIM = 0; // OFF

            lcd_gotoxy(0,0);
            //________"12345678901234567890"
            lcd_putsf("POWER ON / OFF      ");

            lcd_gotoxy(0,1);
            //________"12345678901234567890"
            lcd_putsf("POWER OFF           ");
        
            lcd_gotoxy(0,2);
            //________"12345678901234567890"
            lcd_putsf("Short Protection    ");
        
            lcd_gotoxy(0,3);
            //_______("12345678901234567890")
            lcd_putsf("                    ");

            delay_ms(2500);
            while(1); //_____________while for Reset!!

        }
    }
}

/*---------------------------------------*/

void main(void)
{
// Crystal Oscillator division factor: 1
#pragma optsize-
CLKPR=(1<<CLKPCE);
CLKPR=(0<<CLKPCE) | (0<<CLKPS3) | (0<<CLKPS2) | (0<<CLKPS1) | (0<<CLKPS0);
#ifdef _OPTIMIZE_SIZE_
#pragma optsize+
#endif

// Input/Output Ports initialization
// Port A initialization
// Function: Bit7=Out Bit6=Out Bit5=Out Bit4=Out Bit3=In Bit2=In Bit1=In Bit0=In
DDRA=(1<<DDA7) | (1<<DDA6) | (1<<DDA5) | (1<<DDA4) | (0<<DDA3) | (0<<DDA2) | (0<<DDA1) | (0<<DDA0);
// State: Bit7=0 Bit6=0 Bit5=0 Bit4=0 Bit3=T Bit2=T Bit1=T Bit0=T
PORTA=(1<<PORTA7) | (1<<PORTA6) | (0<<PORTA5) | (0<<PORTA4) | (0<<PORTA3) | (0<<PORTA2) | (0<<PORTA1) | (0<<PORTA0);

// Port B initialization
// Function: Bit7=In Bit6=In Bit5=In Bit4=In Bit3=Out Bit2=Out Bit1=Out Bit0=Out
DDRB=(0<<DDB7) | (0<<DDB6) | (0<<DDB5) | (0<<DDB4) | (1<<DDB3) | (1<<DDB2) | (1<<DDB1) | (0<<DDB0);
// State: Bit7=T Bit6=T Bit5=T Bit4=T Bit3=0 Bit2=0 Bit1=0 Bit0=0
PORTB=(0<<PORTB7) | (0<<PORTB6) | (0<<PORTB5) | (0<<PORTB4) | (1<<PORTB3) | (1<<PORTB2) | (1<<PORTB1) | (0<<PORTB0);

// Port C initialization
// Function: Bit7=Out Bit6=Out Bit5=Out Bit4=Out Bit3=Out Bit2=Out Bit1=Out Bit0=Out
DDRC=(1<<DDC7) | (1<<DDC6) | (1<<DDC5) | (1<<DDC4) | (1<<DDC3) | (1<<DDC2) | (1<<DDC1) | (1<<DDC0);
// State: Bit7=0 Bit6=0 Bit5=0 Bit4=0 Bit3=0 Bit2=0 Bit1=0 Bit0=0
PORTC=(0<<PORTC7) | (0<<PORTC6) | (0<<PORTC5) | (0<<PORTC4) | (0<<PORTC3) | (0<<PORTC2) | (0<<PORTC1) | (0<<PORTC0);

// Port D initialization
// Function: Bit7=In Bit6=In Bit5=In Bit4=In Bit3=In Bit2=In Bit1=In Bit0=In
DDRD=(0<<DDD7) | (0<<DDD6) | (0<<DDD5) | (0<<DDD4) | (0<<DDD3) | (0<<DDD2) | (0<<DDD1) | (0<<DDD0);
// State: Bit7=T Bit6=T Bit5=T Bit4=T Bit3=T Bit2=T Bit1=T Bit0=T
PORTD=(0<<PORTD7) | (0<<PORTD6) | (0<<PORTD5) | (0<<PORTD4) | (0<<PORTD3) | (0<<PORTD2) | (0<<PORTD1) | (0<<PORTD0);

/*
// Timer/Counter 0 initialization
// Clock source: System Clock
// Clock value: 72.000 kHz // Clock value: 18.000 kHz // Clock value: Timer 0 Stopped
// Mode: Normal top=0xFF
// OC0A output: Disconnected
// Timer Period: 1 ms = 0xB8 // Timer Period: 10 ms // OC0B output: Disconnected
TCCR0A=(0<<COM0A1) | (0<<COM0A0) | (0<<COM0B1) | (0<<COM0B0) | (0<<WGM01) | (0<<WGM00);
TCCR0B=(0<<WGM02) | (1<<CS02) | (0<<CS01) | (0<<CS00); //(0<<WGM02) | (0<<CS02) | (0<<CS01) | (0<<CS00)
TCNT0=0xB8; //TCNT0=0x4C; // TCNT0=0x00;
OCR0A=0x00;
OCR0B=0x00;
*/


// 2024-0704  
// Timer/Counter 0 initialization
// Clock source: System Clock
// Clock value: 2304.000 kHz
// Mode: Normal top=0xFF
// OC0A output: Disconnected
// OC0B output: Disconnected
// Timer Period: 0.099826 ms
TCCR0A=(0<<COM0A1) | (0<<COM0A0) | (0<<COM0B1) | (0<<COM0B0) | (0<<WGM01) | (0<<WGM00);
TCCR0B=(0<<WGM02) | (0<<CS02) | (1<<CS01) | (0<<CS00);
TCNT0=0x1A;// 0.099826 ms (100us)
OCR0A=0x00;
OCR0B=0x00;


/*
// 2024-0910
// Timer/Counter 0 initialization
// Clock source: System Clock
// Clock value: 18432.000 kHz
// Mode: Normal top=0xFF
// OC0A output: Disconnected
// OC0B output: Disconnected
// Timer Period: 9.9826 us    (10us)
TCCR0A=(0<<COM0A1) | (0<<COM0A0) | (0<<COM0B1) | (0<<COM0B0) | (0<<WGM01) | (0<<WGM00);
TCCR0B=(0<<WGM02) | (0<<CS02) | (0<<CS01) | (1<<CS00);
TCNT0=0x48;
OCR0A=0x00;
OCR0B=0x00;
*/



// Timer/Counter 1 initialization
// Clock source: System Clock
// Clock value: Timer1 Stopped
// Mode: Normal top=0xFFFF
// OC1A output: Disconnected
// OC1B output: Disconnected
// Noise Canceler: Off
// Input Capture on Falling Edge
// Timer1 Overflow Interrupt: Off
// Input Capture Interrupt: Off
// Compare A Match Interrupt: Off
// Compare B Match Interrupt: Off
TCCR1A=(0<<COM1A1) | (0<<COM1A0) | (0<<COM1B1) | (0<<COM1B0) | (0<<WGM11) | (0<<WGM10);
TCCR1B=(0<<ICNC1) | (0<<ICES1) | (0<<WGM13) | (0<<WGM12) | (0<<CS12) | (0<<CS11) | (0<<CS10);
TCNT1H=0x00;
TCNT1L=0x00;
ICR1H=0x00;
ICR1L=0x00;
OCR1AH=0x00;
OCR1AL=0x00;
OCR1BH=0x00;
OCR1BL=0x00;

// Timer/Counter 2 initialization
// Clock source: System Clock
// Clock value: Timer2 Stopped
// Mode: Normal top=0xFF
// OC2A output: Disconnected
// OC2B output: Disconnected
ASSR=(0<<EXCLK) | (0<<AS2);
TCCR2A=(0<<COM2A1) | (0<<COM2A0) | (0<<COM2B1) | (0<<COM2B0) | (0<<WGM21) | (0<<WGM20);
TCCR2B=(0<<WGM22) | (0<<CS22) | (0<<CS21) | (0<<CS20);
TCNT2=0x00;
OCR2A=0x00;
OCR2B=0x00;

// Timer/Counter 0 Interrupt(s) initialization
TIMSK0=(0<<OCIE0B) | (0<<OCIE0A) | (1<<TOIE0); // (0<<TOIE0);
// Timer/Counter 1 Interrupt(s) initialization
TIMSK1=(0<<ICIE1) | (0<<OCIE1B) | (0<<OCIE1A) | (0<<TOIE1);
// Timer/Counter 2 Interrupt(s) initialization
TIMSK2=(0<<OCIE2B) | (0<<OCIE2A) | (0<<TOIE2);

// External Interrupt(s) initialization
// INT0: Off
// INT1: Off
// INT2: Off
// Interrupt on any change on pins PCINT0-7: On
// Interrupt on any change on pins PCINT8-15: Off
// Interrupt on any change on pins PCINT16-23: Off
// Interrupt on any change on pins PCINT24-31: Off
EICRA=(0<<ISC21) | (0<<ISC20) | (0<<ISC11) | (0<<ISC10) | (0<<ISC01) | (0<<ISC00);
EIMSK=(0<<INT2) | (0<<INT1) | (0<<INT0);
//PCMSK0=(0<<PCINT7) | (0<<PCINT6) | (0<<PCINT5) | (0<<PCINT4) | (1<<PCINT3) | (1<<PCINT2) | (0<<PCINT1) | (0<<PCINT0);
//PCICR=(0<<PCIE3) | (0<<PCIE2) | (0<<PCIE1) | (1<<PCIE0);
//PCIFR=(0<<PCIF3) | (0<<PCIF2) | (0<<PCIF1) | (1<<PCIF0);

// USART0 initialization
// Communication Parameters: 8 Data, 1 Stop, No Parity
// USART0 Receiver: On
// USART0 Transmitter: Off
// USART0 Mode: Asynchronous
// USART0 Baud Rate: 38400

//UCSR0A=(0<<RXC0) | (0<<TXC0) | (0<<UDRE0) | (0<<FE0) | (0<<DOR0) | (0<<UPE0) | (0<<U2X0) | (0<<MPCM0);
//UCSR0B=(1<<RXCIE0) | (0<<TXCIE0) | (0<<UDRIE0) | (1<<RXEN0) | (0<<TXEN0) | (0<<UCSZ02) | (0<<RXB80) | (0<<TXB80);
//UCSR0C=(0<<UMSEL01) | (0<<UMSEL00) | (0<<UPM01) | (0<<UPM00) | (0<<USBS0) | (1<<UCSZ01) | (1<<UCSZ00) | (0<<UCPOL0);
//UBRR0H=0x00;
//UBRR0L=0x1D;

    // 18.432MHz 크리스탈 기준 보레이트 38,400 bps 공식 계산식
    // UBRR = (18432000 / (16 * 38400)) - 1 = 29
    
    // UART0 초기화 (신호등 수신 전용 포트)
    UCSR0A = 0x00;
    UCSR0B = (1 << RXCIE0) | (1 << RXEN0);  // 수신 인터럽트 활성화, 수신 기능 활성화 (송신 불필요)
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // Async, 8 Data, 1 Stop, No Parity
    UBRR0H = 0x00;
    UBRR0L = 0x1D; // 29; 10진수


    // UART1 초기화 (HMI 송수신 전용 포트)
    UCSR1A = 0x00;
    UCSR1B = (1 << RXCIE1) | (1 << RXEN1) | (1 << TXEN1); // 수신 인터럽트 및 송수신 모두 활성화
    UCSR1C = (1 << UCSZ11) | (1 << UCSZ10); // Async, 8 Data, 1 Stop, No Parity
    UBRR1H = 0x00;
    UBRR1L = 0x1D; //29; 10진수






// Analog Comparator initialization
// Analog Comparator: Off
// The Analog Comparator's positive input is
// connected to the AIN0 pin
// The Analog Comparator's negative input is
// connected to the AIN1 pin
ACSR=(1<<ACD) | (0<<ACBG) | (0<<ACO) | (0<<ACI) | (0<<ACIE) | (0<<ACIC) | (0<<ACIS1) | (0<<ACIS0);
// Digital input buffer on AIN0: On
// Digital input buffer on AIN1: On
DIDR1=(0<<AIN0D) | (0<<AIN1D);

// ADC initialization
// ADC Clock frequency: 576.000 kHz
// ADC Voltage Reference: AVCC pin
// ADC Auto Trigger Source: ADC Stopped
// Digital input buffers on ADC0: Off, ADC1: Off, ADC2: On, ADC3: On
// ADC4: On, ADC5: On, ADC6: On, ADC7: On

/*
DIDR0=(0<<ADC7D) | (0<<ADC6D) | (0<<ADC5D) | (0<<ADC4D) | (0<<ADC3D) | (0<<ADC2D) | (1<<ADC1D) | (0<<ADC0D);
//ADMUX=ADC_VREF_TYPE;
ADCSRA=(1<<ADEN) | (0<<ADSC) | (0<<ADATE) | (0<<ADIF) | (0<<ADIE) | (1<<ADPS2) | (0<<ADPS1) | (1<<ADPS0);
ADCSRB=(0<<ADTS2) | (0<<ADTS1) | (0<<ADTS0);
*/

// SPI initialization
// SPI disabled
SPCR=(0<<SPIE) | (0<<SPE) | (0<<DORD) | (0<<MSTR) | (0<<CPOL) | (0<<CPHA) | (0<<SPR1) | (0<<SPR0);

// TWI initialization
// TWI disabled
TWCR=(0<<TWEA) | (0<<TWSTA) | (0<<TWSTO) | (0<<TWEN) | (0<<TWIE);

// Alphanumeric LCD initialization
// Connections are specified in the
// Project|Configure|C Compiler|Libraries|Alphanumeric LCD menu:
// RS - PORTC Bit 0
// RD - PORTC Bit 1
// EN - PORTC Bit 2
// D4 - PORTC Bit 4
// D5 - PORTC Bit 5
// D6 - PORTC Bit 6
// D7 - PORTC Bit 7
// Characters/line: 8
lcd_init(8);

// Watchdog Timer initialization
// Watchdog Timer Prescaler: OSC/2k
// Watchdog timeout action: Reset
#pragma optsize-
#asm("wdr")
//WDTCSR|=(1<<WDCE) | (1<<WDE);
WDTCSR|=(0<<WDCE) | (0<<WDE);
//WDTCSR=(0<<WDIF) | (0<<WDIE) | (0<<WDP3) | (0<<WDCE) | (1<<WDE) | (0<<WDP2) | (0<<WDP1) | (0<<WDP0);
WDTCSR=(0<<WDIF) | (0<<WDIE) | (0<<WDP3) | (0<<WDCE) | (0<<WDE) | (0<<WDP2) | (0<<WDP1) | (0<<WDP0);
#ifdef _OPTIMIZE_SIZE_
#pragma optsize+
#endif


DIMMING = 0;
all_off();/////// Led all on
power_on(); // System Power On
DIR_0 = 0; // RS485 0 Receive
DIR_1 = 0; // RS485 1 Transive

eeprom_memory_reset(); // eeprom_memory_reset
Run_time_counter = 0;
Walk_flsh_Counter = 0; // Walk_flsh_ start counter
Walk_flsh_Run_Counter = 0; // Walk flash counter
Walk_flsh_max_Counter = 0; // Salk flash max counter
//Dim_control = 1; // 1 = Day 0 = Night

Time_over_counter = 0;
Second_check = 0;
Special_error_flag = 0;
//Time_out_error_flag = 0;
Status_error_flag = 0;
bit_flag_delay = 0;
//bit_flag_green_check = 0;
green_check = 0;
bit_flag_status_check = 0;
Tick_Timer = 0;
Crc_Counter = 0;
//phase = 0;

lcd_init(20);  //initialize the LCD for 2 lines and  columns
define_char (char0,0);
read_add(); // ID Check


        switch(my_id){      // now print the payout results
                case    0: // Auto Running
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Free Run Mode!  ");
                    delay_ms(1000);

                    while(1){
                        red_on(); ///// R_DIM = 0; G_DIM = 1; // Red On
                        delay_ms(10000); //7000
                        green_on(); ///// R_DIM = 1; G_DIM = 0; // Green On
                        delay_ms(15000); // 7000
                        for(i = 0; i < 15; i++){ // 20
                            all_off(); ///// R_DIM = 1; G_DIM = 1; // All Off
                            delay_ms(500);
                            green_on(); ///// R_DIM = 1; G_DIM = 0; // Green On
                            delay_ms(500);
                        }
                    }
                    break;

                case    1: // Standard Mode

                    break;

                case    2: // Kostek, Reverse mode
                    //Walk_flash_setting = 500;   // Off and On Mode
                    //Walk_flash_setting_max = 1000;
                    //Start_flash_setting = 500;
                    
                    break;

                case    3: //if (my_id == 3){
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("TCP IP Test Mode");
                    delay_ms(1000);
                    while(1){
                    }
                    break;

                case    4: // Red Dimming Up Down
                    lcd_gotoxy(0,0);
                    //__________________"12345678901234567890"
                    sprintf(lcd_buffer, "My ID is : %2d      ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    //_________________"12345678901234567890"
                    sprintf(lcd_buffer,"Red Dim On Val :%3d ",Dimming_on_value);
                    lcd_puts(lcd_buffer);
                                    
                    Dimming_off_value = 100 - Dimming_on_value;
                    lcd_gotoxy(0,2);
                    //_________________"12345678901234567890"
                    sprintf(lcd_buffer,"Red Dim OFF Val :%3d",Dimming_off_value);
                    lcd_puts(lcd_buffer);
                    
                    delay_ms(1000);

                    while(1){
                        bit_flag_key = 1;
                        for(i = 0; i < Dimming_on_value; i++){
                            R_DIM = 1; /////
                            delay_us(1);
                        }
                        
                        
                        
                        bit_flag_key = 1;
                        for(i = 0; i < Dimming_off_value; i++){
                            R_DIM = 0; /////
                            delay_us(1);
                        }
                        

                        
                        if((UP == 0)||(DOWN == 0)){
                            while(bit_flag_key){
                                if(SET == 0){
                                    
                                    bit_flag_key = 0;
                                    lcd_gotoxy(0,0);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer," Exit Saved!        ");
                                    lcd_puts(lcd_buffer);
                                    
                                    delay_ms(1000);
                                    
                                    lcd_gotoxy(0,0);
                                    //__________________"12345678901234567890"
                                    sprintf(lcd_buffer, "My ID is : %2d      ",my_id); // my_id read_add()
                                    lcd_puts(lcd_buffer);


                                    while(!SET){}

                                }
                
                                if((UP == 0)&&(DOWN == 1)){
                                    if(Dimming_on_value >= 100)Dimming_on_value = 100; // 2024-0405 Dimming 10% ->100%
                                    else Dimming_on_value++;

                                    lcd_gotoxy(0,1);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Red Dim On Val :%3d ",Dimming_on_value);
                                    lcd_puts(lcd_buffer);
                                    
                                    Dimming_off_value = 100 - Dimming_on_value;
                                    lcd_gotoxy(0,2);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Red Dim OFF Val :%3d",Dimming_off_value);
                                    lcd_puts(lcd_buffer);
                        
                                    
                                    delay_ms(100);
                                }

                                if((DOWN == 0)&&(UP == 1)){
                                    if(Dimming_on_value <= 1)Dimming_on_value = 1;    ////2022-0606
                                    else Dimming_on_value--;

                                    lcd_gotoxy(0,1);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Red Dim On Val :%3d ",Dimming_on_value);
                                    lcd_puts(lcd_buffer);
                                    
                                    Dimming_off_value = 100 - Dimming_on_value;
                                    lcd_gotoxy(0,2);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Red Dim OFF Val :%3d",Dimming_off_value);
                                    lcd_puts(lcd_buffer);
                                    
                                    delay_ms(100);
                                }

                            }
                        }
                    }
                    break; /*_2026-0327________________________________________________________________________________*/

                    case    5: //Green Dimming Up Down
                    lcd_gotoxy(0,0);
                    //__________________"12345678901234567890"
                    sprintf(lcd_buffer, "My ID is : %2d      ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    //_________________"12345678901234567890"
                    sprintf(lcd_buffer,"Grn Dim On Val :%3d ",Dimming_on_value);
                    lcd_puts(lcd_buffer);
                                    
                    Dimming_off_value = 100 - Dimming_on_value;
                    lcd_gotoxy(0,2);
                    //_________________"12345678901234567890"
                    sprintf(lcd_buffer,"Grn Dim OFF Val :%3d",Dimming_off_value);
                    lcd_puts(lcd_buffer);
                    
                    delay_ms(1000);

                    while(1){
                        bit_flag_key = 1;
                        for(i = 0; i < Dimming_on_value; i++){
                            G_DIM = 1; /////
                            delay_us(1);
                        }
                        
                        
                        
                        bit_flag_key = 1;
                        for(i = 0; i < Dimming_off_value; i++){
                            G_DIM = 0; /////
                            delay_us(1);
                        }
                        

                        
                        if((UP == 0)||(DOWN == 0)){
                            while(bit_flag_key){
                                if(SET == 0){
                                    
                                    bit_flag_key = 0;
                                    lcd_gotoxy(0,0);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer," Exit Saved!        ");
                                    lcd_puts(lcd_buffer);
                                    
                                    delay_ms(1000);
                                    
                                    lcd_gotoxy(0,0);
                                    //__________________"12345678901234567890"
                                    sprintf(lcd_buffer, "My ID is : %2d      ",my_id); // my_id read_add()
                                    lcd_puts(lcd_buffer);


                                    while(!SET){}

                                }
                
                                if((UP == 0)&&(DOWN == 1)){
                                    if(Dimming_on_value >= 100)Dimming_on_value = 100; // 2024-0405 Dimming 10% ->100%
                                    else Dimming_on_value++;

                                    lcd_gotoxy(0,1);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Grn Dim On Val :%3d ",Dimming_on_value);
                                    lcd_puts(lcd_buffer);
                                    
                                    Dimming_off_value = 100 - Dimming_on_value;
                                    lcd_gotoxy(0,2);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Grn Dim OFF Val :%3d",Dimming_off_value);
                                    lcd_puts(lcd_buffer);
                        
                                    
                                    delay_ms(100);
                                }

                                if((DOWN == 0)&&(UP == 1)){
                                    if(Dimming_on_value <= 1)Dimming_on_value = 1;    ////2022-0606
                                    else Dimming_on_value--;

                                    lcd_gotoxy(0,1);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Grn Dim On Val :%3d ",Dimming_on_value);
                                    lcd_puts(lcd_buffer);
                                    
                                    Dimming_off_value = 100 - Dimming_on_value;
                                    lcd_gotoxy(0,2);
                                    //_________________"12345678901234567890"
                                    sprintf(lcd_buffer,"Grn Dim OFF Val :%3d",Dimming_off_value);
                                    lcd_puts(lcd_buffer);
                                    
                                    delay_ms(100);
                                }

                            }
                        }
                    }
                    break;


                    case    6:
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Green 100%      ");
                    delay_ms(1000);

                    R_DIM = 0; /////
                    G_DIM = 1;  // Always Green On
                    while(1){
                    R_DIM = 0; /////
                    G_DIM = 1;  // Always Green On
                        //G_DIM = 1;  // Always Green On
                        //delay_ms(1);
                        //DIMMING = 1;
                        //delay_ms(1);
                        //DIMMING = 0;
                    }
                    break;


                    case    7:
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Red 100%Dim      ");
                    delay_ms(1000);

                    R_DIM = 0; /////
                    while(1){
                    R_DIM = 1; /////
                    G_DIM = 0;  // Always Green On
                        //G_DIM = 0; /////         //
                        //delay_us(700);
                        //G_DIM = 1; /////
                        //delay_us(300);
                    }
                    break;


                    case    8: // Always Red On
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Dont Sign 10%Dim"); // 10%
                    delay_ms(1000);

                    G_DIM = 0; ///// Green Off
                    while(1){
                        R_DIM = 0; ///// On
                        delay_us(900);
                        R_DIM = 1; ///// Off
                        delay_us(100);
                    }
                    break;


                    case    9:// Always Green On
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Walk Sign  10%Dim"); // 10%
                    delay_ms(1000);

                    R_DIM = 0; ///// Red Off
                    while(1){
                        G_DIM = 0; /////
                        delay_us(900);
                        G_DIM = 1; /////
                        delay_us(100);
                    }
                    break;

////////////////////////////////////////////////////
                    case    10: // Always Red On
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Dnt Sign 20%Dim");
                    delay_ms(1000);

                    G_DIM = 0; ///// Green Off
                    while(1){
                        R_DIM = 0; /////
                        delay_us(800);
                        R_DIM = 1; /////
                        delay_us(200);
                    }
                    break;


                    case    11: // Always Green On
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Walk Sign 20%Dim");
                    delay_ms(1000);

                    R_DIM = 0; /////
                    //BACK_LIGHT  = 0;
                    while(1){
                        G_DIM = 0; /////70:30=>2.97W ///50:50=>3.4W  // 2022-0502  // 70:35 120
                        delay_us(800); //35  //2022-0603  RT
                        G_DIM = 1; /////  Green On
                        delay_us(200); //70 //2022-0603  RT
                    }
                    break;

////////////////////////////////////////
                    case    12: // Always Red On
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()   //   2022-0502
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Dnt Sign 70%Dim");
                    delay_ms(1000);

                    G_DIM = 0; /////
                    while(1){
                        R_DIM = 0; ///// Off
                        delay_us(700);//GT  60
                        R_DIM = 1; /////      on
                        delay_us(300);//GT 40
                    }
                    break;


                    case    13:// Always Green On
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Walk Sign 70%Dim");
                    delay_ms(1000);

                    R_DIM = 0; /////
                    while(1){
                        G_DIM = 0; /////
                        delay_us(700);
                        G_DIM = 1; /////
                        delay_us(300);
                    }
                    break; //)DIMMING = 1;

                    case    14: // Lamp Out mode
                        lcd_gotoxy(0,0);
                        sprintf(lcd_buffer, "My ID is : %2d       ",my_id); // my_id read_add()
                        lcd_clear();
                        lcd_puts(lcd_buffer);

                        lcd_gotoxy(0,1);
                        lcd_putsf("Lamp Output!        ");
                        delay_ms(10);
                    
                        lcd_gotoxy(0,2);
                        sprintf(lcd_buffer, "Day:%3d  Night:%3d  ",Dimming_day_value, Dimming_night_value); // my_id read_add()
                        lcd_puts(lcd_buffer);
                        
                        // Bit-Banged I2C Bus initialization
                        // SDA signal: PORTA bit: 7
                        // SCL signal: PORTC bit: 3
                        // Bit Rate: 100 kHz
                        // Note: I2C settings are specified in the
                        // Project|Configure|C Compiler|Libraries|I2C menu.
                        i2c_init();

                        // DS1307 Real Time Clock initialization for Bit-Banged I2C
                        // Square wave output on pin SQW/OUT: Off
                        // SQW/OUT pin state: 0
                        //rtc_init(0,0,0);
                        //rtc_set_time(12,0,0);
                        //rtc_set_date(2,1,2,11);        

                        while(1){ // Lamp Out Mode
                            int inc_cnt, Dimming_active_cnt;
                            //rtc_get_time(&Hour,&Minute,&Second); // Reload 
                            //rtc_get_date(&Week_day,&Day,&Month,&Year); // Reload
                            rtc_get_time(&Rtc_Hour, &Rtc_Minute, &Rtc_Second);//(&Hour,&Minute,&Second);
                            rtc_get_date(&Rtc_Week_day, &Rtc_Day, &Rtc_Month, &Rtc_Year);//(&Week_day,&Day,&Month,&Year);
                            current_time_print(); // Current time print for LCD
                            //dim_check_sub_routine(); // Dimming Time chart //--------------------- 2024-0710
                            
                            if(UP == 0){
                                dimming_value_setup_sub_routine();
                                
                                lcd_gotoxy(0,0);
                                sprintf(lcd_buffer, "My ID is : %2d       ",my_id); // my_id read_add()
                                lcd_clear();
                                lcd_puts(lcd_buffer);
                                
                                lcd_gotoxy(0,1);
                                lcd_putsf("Lamp Output!        ");
                                
                                delay_ms(10);
                                lcd_gotoxy(0,2);
                                sprintf(lcd_buffer, "Day:%3d  Night:%3d  ",Dimming_day_value, Dimming_night_value); // my_id read_add()
                                lcd_puts(lcd_buffer);
                            }
                                     
                            if(MODE ==0){
                                rtc_timmer_setting();
                            }
                            

                            if((G_CON == 0)&&(R_CON == 1)){ /// Dimming control Green "GREEN ON" if(G_CON == 0)//if((G_CON == 1)&&(R_CON == 0))
                                delay_ms(75); //-------100ms-------10 no---20 no----------------------- 2024-0806
                                for(inc_cnt = 0; inc_cnt < 100; inc_cnt++){//100
                                    if((Rtc_Hour < Dimming_on_time)&&(Rtc_Hour >= Dimming_off_time)){ //((Hour < Dimming_on_time)&&(Hour >= Dimming_off_time)){ // PM 8Hour ~ AM06   for Dimming ("Night time")
                                        Dimming_active = Dimming_day_value; // Dimming_on_time ~ Dimming_off_time ---> "0"
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            green_on();
                                            delay_us(1);
                                        }
                                        Dimming_active = 100 - Dimming_active;
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            green_off();
                                            
                                            delay_us(1);
                                        }
                                    }
                                    
                                    else{
                                        Dimming_active = Dimming_night_value; // Dimming_on_time ~ Dimming_off_time ---> "0"
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            green_on();
                                            delay_us(1);
                                        }
                                        Dimming_active = 100 - Dimming_active;
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            green_off();
                                            delay_us(1);
                                        }
                                    }
                                    
                                    if(G_CON == 0) inc_cnt = 0;//Reset Counterif(G_CON == 0)
                                    
                                    if(UP == 0){
                                        dimming_value_setup_sub_routine();
                                        lcd_gotoxy(0,1);
                                        lcd_putsf("Lamp Output!        ");
                                
                                        delay_ms(10);
                                        lcd_gotoxy(0,2);
                                        sprintf(lcd_buffer, "Day:%3d  Night:%3d  ",Dimming_day_value, Dimming_night_value); // my_id read_add()
                                        lcd_puts(lcd_buffer);
                                    }
                                     
                                    if(MODE ==0){
                                        rtc_timmer_setting();
                                    }
                                }
                            }
                            else green_off();
                        
                            if((R_CON ==0)&&(G_CON == 1)){ //  "RED ON" if(R_CON ==0)
                                for(inc_cnt = 0; inc_cnt < 100; inc_cnt++){ //100
                                
                                    if ((Hour < Dimming_on_time)&&(Hour >= Dimming_off_time)){ // PM 8Hour ~ AM06   for Dimming ("Night time")
                                        Dimming_active = Dimming_day_value; // Dimming_on_time ~ Dimming_off_time ---> "0"
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            red_on();
                                            delay_us(1);
                                        }
                                        Dimming_active = 100 - Dimming_active;
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            red_off();
                                            delay_us(1);
                                        }
                                    }
                                    
                                    else{
                                        Dimming_active = Dimming_night_value; // Dimming_on_time ~ Dimming_off_time ---> "0"
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            red_on();
                                            delay_us(1);
                                        }
                                        Dimming_active = 100 - Dimming_active;
                                        for(Dimming_active_cnt = 0; Dimming_active_cnt < Dimming_active; Dimming_active_cnt++){ // 100us
                                            red_off();
                                            delay_us(1);
                                        }
                                    }                                                  
                                    
                                    
                                    if(R_CON == 0) inc_cnt = 0; //Reset Counterif(R_CON == 0)
                                    
                                    if(UP == 0){
                                        dimming_value_setup_sub_routine();
                                        lcd_gotoxy(0,1);
                                        lcd_putsf("Lamp Output!        ");
                                
                                        delay_ms(10);
                                        lcd_gotoxy(0,2);
                                        sprintf(lcd_buffer, "Day:%3d  Night:%3d  ",Dimming_day_value, Dimming_night_value); // my_id read_add()
                                        lcd_puts(lcd_buffer);
                                    }
                                     
                                    if(MODE ==0){
                                        rtc_timmer_setting();
                                    }
                                }                                           
                                
                            }
                            else red_off();

                    }
                    break; //  end of case #14  
                    

                    case    15:
                    lcd_gotoxy(0,0);
                    sprintf(lcd_buffer, "My ID is : %2d   ",my_id); // my_id read_add()
                    lcd_puts(lcd_buffer);

                    lcd_gotoxy(0,1);
                    lcd_putsf("Stetup Mode!         ");
                    delay_ms(1000);

                    R_DIM = 0; /////
                    while(1){ // No operation mode

                        on_off_time_setup_routine();
                        dimming_value_setup_sub_routine();
                    }
                    break; //
        }


lcd_gotoxy(0,0);
sprintf(lcd_buffer, "ID:%2d  D:%2d  N:%2d   ",my_id,Dimming_day_value, Dimming_night_value); // my_id read_add()
lcd_puts(lcd_buffer);

lcd_gotoxy(0,1);
sprintf(lcd_buffer, "S:%3d W:%3d M:%4d ",Start_flash_setting,Walk_flash_setting,Walk_flash_setting_max);
lcd_puts(lcd_buffer);
delay_ms(1000); //delay_ms(5000); //

red_off();
green_off();

// Globally enable interrupts
#asm("sei")
while (1){

    if(rx_counter0 > 0){ // Stx1 //7f//if(c == 0x7e){ // Stx1 //7f /rx_counter0 != 0
        get_outdoor_info(); // EDIB
        error_check_sub_routine();
    }
    
    // 2. HMI 제어 명령 비동기 처리 및 데이터 송수신
    Process_HMI_Rx();

    on_off_control();
    //////short_protection();  //_____******___________2026-0818
    
    if(Tick_Timer > 10000){
        Tick_Timer = 0;                    //Special_error_flag   Status_error_flag

        lcd_gotoxy(0,0);
        sprintf(lcd_buffer, "Direction :  %2x     ", Direction);
        lcd_puts(lcd_buffer);

        lcd_gotoxy(0,1);
        sprintf(lcd_buffer, "%2x%2x%2x%2x  %2x%2x%2x%2x  ",TL_North, TL_East, TL_South,TL_West, TL_Northeast, TL_Southeast, TL_Southwest, TL_Northwest);
        lcd_puts(lcd_buffer);
            
        Time_Stamp();
        dim_check_sub_routine();   //--------------------- 2024-0710
            
        if ((Hour < Dimming_on_time)&&(Hour >= Dimming_off_time)){ // PM 8Hour ~ AM06   for Dimming
            Dimming_active = Dimming_day_value; // Dimming_on_time ~ Dimming_off_time ---> "0"
        }   
            
        else{
            Dimming_active = Dimming_night_value; // Dimming Off Time
        }
            
        lcd_gotoxy(0,3);
        sprintf(lcd_buffer, "%4d %2d %2d %2d %2d %2d ",Year, Month, Day, Hour, Minute, Second); // crc_result//Checksum
        lcd_puts(lcd_buffer);
            
        if(packet_ready_flag){ // HMI Data Print
            packet_ready_flag = 0; // 플래그 리셋
            lcd_gotoxy(0, 2);
            //sprintf(lcd_buffer, "R: %2X %2X %2X %2X %2X %2X", print_buffer[2], print_buffer[3], print_buffer[4], print_buffer[5], print_buffer[6], print_buffer[7]);
            sprintf(lcd_buffer, "CRC Test : %4X %4X", Checksum, crc_result);
            lcd_puts(lcd_buffer);
        }
            
        if(MODE ==0){// Dimming Check sub routine
            #asm("cli")
            on_off_time_setup_routine();
            dimming_value_setup_sub_routine();
            #asm("sei")
        }
    
    }





} // End of While
} // End of Main