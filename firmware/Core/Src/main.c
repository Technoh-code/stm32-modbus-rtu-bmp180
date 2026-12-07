/*
 * MODBUS RTU slave on STM32L0 NUCLEO with BMP180
 *
 * Application-layer firmware reproduced from Annexure B of the project report
 * "MODBUS RTU Slave Implementation on STM32 ARM NUCLEO using BMP180 Sensor"
 * (Nxumalo AP, [REDACTED], Durban University of Technology, June 2026).
 *
 * The original STM32CubeIDE project is not included. CubeMX-generated
 * initialisation (SystemClock_Config, MX_GPIO_Init, MX_I2C1_Init,
 * MX_USART1_UART_Init, Error_Handler) must come from the regenerated project;
 * see the repository README for the configuration used.
 */

/* USER CODE END Header */

#include "main.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

/* -- Peripheral Handles --------------------------------------------------- */
I2C_HandleTypeDef  hi2c1;
UART_HandleTypeDef huart1;

/* -- BMP180 Calibration Variables ----------------------------------------- */
short          AC1, AC2, AC3;
unsigned short AC4, AC5, AC6;
short          B1, B2;
short          MB, MC, MD;
double         B5;
unsigned char  oss = 2;
long           UP, UT;

/* -- Register Map --------------------------------------------------------- */
#define REG_TEMPERATURE           0
#define REG_PRESSURE              1
#define REG_HEIGHT                2
#define TOTAL_REGISTERS           3

/* -- MODBUS Defines ------------------------------------------------------- */
#define FC_READ_HOLDING_REGISTERS 0x03
#define SLAVE_ADDRESS             13
#define MODBUS_FRAME_SIZE         8
#define EX_ILLEGAL_FUNCTION       0x01
#define EX_ILLEGAL_DATA_ADDRESS   0x02
#define EX_ILLEGAL_DATA_VALUE     0x03

/* -- BMP180 Defines ------------------------------------------------------- */
#define BMP180_ADDRESS            0xEE
#define SEA_LEVEL_PRESSURE        101325.0f

/* -- Holding Registers ---------------------------------------------------- */
uint16_t holdingRegisters[TOTAL_REGISTERS];

/* -- UART / MODBUS State -------------------------------------------------- */
static int    index          = 0;
int           CompletePacket = 0;
unsigned char rec[2];
unsigned char Mod_buffer[20];

/* -- Extracted Frame Fields ----------------------------------------------- */
unsigned char AddressH, AddressL;
unsigned char NumRegH,  NumRegL;
unsigned char cSumH,    cSumL;

/* -- Address Decode Structure --------------------------------------------- */
typedef struct {
    uint16_t startAddress;
    uint16_t numRegisters;
    uint16_t endAddress;
} RegisterRequest;

RegisterRequest currentRequest;

/* -- Function Prototypes -------------------------------------------------- */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);

/* MODBUS */
void     DecodeMessage(void);
uint8_t  checkFunctionCodeSupported(uint8_t receivedFC);
void     sendExceptionResponse(uint8_t slaveID, uint8_t functionCode, uint8_t exceptionCode);
void     SendReadReply(void);
uint16_t calculate_modbus_crc(uint8_t *buf, int len);

/* BMP180 */
void  BMP180_ReadCalibration(void);
float BMP180_GetTemp(void);
float BMP180_GetPress(void);
void  updateHoldingRegisters(void);

/* Debug print */
void printSensorReadings(float temp, float press_hpa, float height);

/* -------------------------------------------------------------------------
   BMP180 Driver
   ------------------------------------------------------------------------- */

void BMP180_ReadCalibration(void) {
    uint8_t data[2];

    data[0] = 0xAA;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    AC1 = (data[0] << 8) | data[1];

    data[0] = 0xAC;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    AC2 = (data[0] << 8) | data[1];

    data[0] = 0xAE;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    AC3 = (data[0] << 8) | data[1];

    data[0] = 0xB0;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    AC4 = (data[0] << 8) | data[1];

    data[0] = 0xB2;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    AC5 = (data[0] << 8) | data[1];

    data[0] = 0xB4;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    AC6 = (data[0] << 8) | data[1];

    data[0] = 0xB6;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    B1 = (data[0] << 8) | data[1];

    data[0] = 0xB8;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    B2 = (data[0] << 8) | data[1];

    data[0] = 0xBA;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    MB = (data[0] << 8) | data[1];

    data[0] = 0xBC;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    MC = (data[0] << 8) | data[1];

    data[0] = 0xBE;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    MD = (data[0] << 8) | data[1];
}

float BMP180_GetTemp(void) {
    uint8_t data[2];
    long X1, X2;

    data[0] = 0xF4; data[1] = 0x2E;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 2, 100);
    HAL_Delay(5);

    data[0] = 0xF6;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 2, 100);
    UT = (data[0] << 8) | data[1];

    X1 = ((UT - AC6) * AC5) >> 15;
    X2 = (MC << 11) / (X1 + MD);
    B5 = X1 + X2;

    return (float)((B5 + 8) / 16.0) / 10.0f;
}

float BMP180_GetPress(void) {
    uint8_t data[3];
    long B3, B6, X1, X2, X3, p;
    unsigned long B4, B7;

    data[0] = 0xF4; data[1] = 0x34 + (oss << 6);
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 2, 100);
    HAL_Delay(26);

    data[0] = 0xF6;
    HAL_I2C_Master_Transmit(&hi2c1, BMP180_ADDRESS, data, 1, 100);
    HAL_I2C_Master_Receive( &hi2c1, BMP180_ADDRESS, data, 3, 100);
    UP = ((data[0] << 16) | (data[1] << 8) | data[2]) >> (8 - oss);

    B6 = B5 - 4000;
    X1 = (B2  * ((B6 * B6) >> 12)) >> 11;
    X2 = (AC2 * B6) >> 11;
    X3 = X1 + X2;
    B3 = (((AC1 * 4 + X3) << oss) + 2) / 4;
    X1 = (AC3 * B6) >> 13;
    X2 = (B1  * ((B6 * B6) >> 12)) >> 16;
    X3 = ((X1 + X2) + 2) >> 2;
    B4 = AC4 * (unsigned long)(X3 + 32768) >> 15;
    B7 = ((unsigned long)UP - B3) * (50000 >> oss);

    if (B7 < 0x80000000) p = (B7 * 2) / B4;
    else                  p = (B7 / B4) * 2;

    X1 = (p >> 8) * (p >> 8);
    X1 = (X1 * 3038) >> 16;
    X2 = (-7357 * p) >> 16;
    p  = p + ((X1 + X2 + 3791) >> 4);

    return (float)p;
}

/* -------------------------------------------------------------------------
   Holding Register Update
   ------------------------------------------------------------------------- */

void updateHoldingRegisters(void) {
    float temperature  = BMP180_GetTemp();
    float pressure_pa  = BMP180_GetPress();
    float pressure_hpa = pressure_pa / 100.0f;
    float height       = 44330.0f * (1.0f - powf(pressure_pa / SEA_LEVEL_PRESSURE, 0.1903f));

    holdingRegisters[REG_TEMPERATURE] = (uint16_t)(temperature   * 100.0f);
    holdingRegisters[REG_PRESSURE]    = (uint16_t)(pressure_hpa  * 10.0f);
    holdingRegisters[REG_HEIGHT]      = (uint16_t)(height        * 10.0f);

    /* Also print to terminal for debugging */
//    printSensorReadings(temperature, pressure_hpa, height);
}

/* -------------------------------------------------------------------------
   Debug UART Print
   ------------------------------------------------------------------------- */

void printSensorReadings(float temp, float press_hpa, float height) {
    char buf[128];
    int  len;

    int16_t  t = (int16_t)(temp      * 100.0f);
    uint16_t p = (uint16_t)(press_hpa * 10.0f);
    int16_t  a = (int16_t)(height     * 10.0f);

    len = sprintf(buf, "\r\nTemp:  %d.%02d C\r\n",   t / 100, abs(t % 100));
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, HAL_MAX_DELAY);

    len = sprintf(buf, "Press: %u.%u hPa\r\n",        p / 10,  p % 10);
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, HAL_MAX_DELAY);

    len = sprintf(buf, "Alt:   %d.%d m\r\n",          a / 10,  abs(a % 10));
    HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, HAL_MAX_DELAY);
}

/* -------------------------------------------------------------------------
   MODBUS
   ------------------------------------------------------------------------- */

uint16_t calculate_modbus_crc(uint8_t *buf, int len) {
    uint16_t crc = 0xFFFF;
    for (int pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        for (int i = 8; i != 0; i--) {
            if (crc & 0x0001) { crc >>= 1; crc ^= 0xA001; }
            else                crc >>= 1;
        }
    }
    return crc;
}

void sendExceptionResponse(uint8_t slaveID, uint8_t functionCode, uint8_t exceptionCode) {
    uint8_t  frame[5];
    uint16_t crc;

    frame[0] = slaveID;
    frame[1] = functionCode | 0x80;
    frame[2] = exceptionCode;

    crc      = calculate_modbus_crc(frame, 3);
    frame[3] = (crc >> 0) & 0xFF;
    frame[4] = (crc >> 8) & 0xFF;

    for (int i = 0; i < 5; i++)
        HAL_UART_Transmit(&huart1, &frame[i], 1, 1000);
}

uint8_t checkFunctionCodeSupported(uint8_t receivedFC) {
    switch (receivedFC) {
        case FC_READ_HOLDING_REGISTERS: return 1;
        case 0x01: case 0x02: case 0x04:
        case 0x05: case 0x06: case 0x0F:
        case 0x10: default:             return 0;
    }
}

void SendReadReply(void) {
    uint8_t  Reply_buffer[20];
    uint16_t crc;
    uint8_t  crcLo, crcHi;
    int      buf_ind = 0;
    uint16_t regValue;

    updateHoldingRegisters();

    Reply_buffer[buf_ind++] = Mod_buffer[0];
    Reply_buffer[buf_ind++] = Mod_buffer[1];
    Reply_buffer[buf_ind++] = (uint8_t)(currentRequest.numRegisters * 2);

    for (int i = 0; i < currentRequest.numRegisters; i++) {
        regValue = holdingRegisters[currentRequest.startAddress + i];
        Reply_buffer[buf_ind++] = (uint8_t)((regValue >> 8) & 0xFF);
        Reply_buffer[buf_ind++] = (uint8_t)( regValue       & 0xFF);
    }

    crc    = calculate_modbus_crc(Reply_buffer, buf_ind);
    crcLo  = (crc >> 0) & 0xFF;
    crcHi  = (crc >> 8) & 0xFF;
    Reply_buffer[buf_ind++] = crcLo;
    Reply_buffer[buf_ind++] = crcHi;

    for (int i = 0; i < buf_ind; i++)
        HAL_UART_Transmit(&huart1, &Reply_buffer[i], 1, 1000);
}

void DecodeMessage(void) {
    unsigned short CRC16;
    unsigned char  VcSumH, VcSumL;

    /* Check 1: Slave address */
    if (Mod_buffer[0] != SLAVE_ADDRESS) return;

    /* Check 2: Function code */
    if (!checkFunctionCodeSupported(Mod_buffer[1])) {
        sendExceptionResponse(Mod_buffer[0], Mod_buffer[1], EX_ILLEGAL_FUNCTION);
        return;
    }

    /* Extract fields */
    AddressH = Mod_buffer[2];
    AddressL = Mod_buffer[3];
    NumRegH  = Mod_buffer[4];
    NumRegL  = Mod_buffer[5];
    cSumH    = Mod_buffer[6];
    cSumL    = Mod_buffer[7];

    /* Check 3: CRC */
    CRC16   = calculate_modbus_crc(Mod_buffer, 6);
    VcSumH  = (CRC16 >> 0) & 0xFF;
    VcSumL  = (CRC16 >> 8) & 0xFF;
//    if ((cSumL != VcSumL) || (cSumH != VcSumH)) return;

    /* Check 4: Start address */
    uint16_t startAddr = (AddressH << 8) | AddressL;
    uint16_t numRegs   = (NumRegH  << 8) | NumRegL;

    if (startAddr >= TOTAL_REGISTERS) {
        sendExceptionResponse(Mod_buffer[0], Mod_buffer[1], EX_ILLEGAL_DATA_ADDRESS);
        return;
    }

    /* Check 5: Register count */
    if (numRegs == 0) {
        sendExceptionResponse(Mod_buffer[0], Mod_buffer[1], EX_ILLEGAL_DATA_VALUE);
        return;
    }
    if ((startAddr + numRegs) > TOTAL_REGISTERS) {
        sendExceptionResponse(Mod_buffer[0], Mod_buffer[1], EX_ILLEGAL_DATA_ADDRESS);
        return;
    }

    /* All checks passed */
    currentRequest.startAddress = startAddr;
    currentRequest.numRegisters = numRegs;
    currentRequest.endAddress   = startAddr + numRegs;

    SendReadReply();
}

/* -------------------------------------------------------------------------
   UART ISR Callback
   ------------------------------------------------------------------------- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &huart1) {
        Mod_buffer[index] = rec[0];
        index++;
        if (index >= MODBUS_FRAME_SIZE) {
            CompletePacket = 1;
            /* main() re-arms after processing */
        } else {
            HAL_UART_Receive_IT(&huart1, rec, 1);
        }
    }
}

/* -------------------------------------------------------------------------
   Main
   ------------------------------------------------------------------------- */

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();

    BMP180_ReadCalibration();
    HAL_UART_Receive_IT(&huart1, rec, 1);

    while (1) {
        if (CompletePacket) {
            DecodeMessage();
            index        = 0;
            CompletePacket = 0;
            HAL_UART_Receive_IT(&huart1, rec, 1);
        }
    }
}
