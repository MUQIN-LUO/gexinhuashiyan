/**
  ******************************************************************************
  * @file    rc522.h
  * @brief   MFRC522 / RC522 读卡模块驱动（STM32 HAL + 硬件 SPI）
  *          只做「读卡 + 读 UID」，够头盔锁用；没有实现读写块/密钥认证
  * @note    引脚在下面两个宏里改，必须与 CubeMX 中的配置一致
  ******************************************************************************
  */
#ifndef __RC522_H
#define __RC522_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* ---------------- 片选 / 复位（按 CubeMX 实际配置改） ---------------- */
#define RC522_CS_PORT        GPIOA
#define RC522_CS_PIN         GPIO_PIN_4      /* PA4，软件片选 */
#define RC522_RST_PORT       GPIOB
#define RC522_RST_PIN        GPIO_PIN_0      /* PB0，低电平复位 */

/* ---------------- 返回码 ---------------- */
#define MI_OK                0
#define MI_NOTAGERR          1
#define MI_ERR               2

/* ---------------- MFRC522 寄存器地址 ---------------- */
#define CommandReg           0x01
#define ComIEnReg            0x02
#define DivIEnReg            0x03
#define ComIrqReg            0x04
#define DivIrqReg            0x05
#define ErrorReg             0x06
#define Status1Reg           0x07
#define Status2Reg           0x08
#define FIFODataReg          0x09
#define FIFOLevelReg         0x0A
#define WaterLevelReg        0x0B
#define ControlReg           0x0C
#define BitFramingReg        0x0D
#define CollReg              0x0E
#define ModeReg              0x11
#define TxModeReg            0x12
#define RxModeReg            0x13
#define TxControlReg         0x14
#define TxASKReg             0x15
#define TxSelReg             0x16
#define RxSelReg             0x17
#define RxThresholdReg       0x18
#define DemodReg             0x19
#define MfTxReg              0x1C
#define MfRxReg              0x1D
#define SerialSpeedReg       0x1F
#define CRCResultRegH        0x21
#define CRCResultRegL        0x22
#define ModWidthReg          0x24
#define RFCfgReg             0x26
#define GsNReg               0x27
#define CWGsPReg             0x28
#define ModGsPReg            0x29
#define TModeReg             0x2A
#define TPrescalerReg        0x2B
#define TReloadRegH          0x2C
#define TReloadRegL          0x2D
#define TCounterValueRegH    0x2E
#define TCounterValueRegL    0x2F
#define VersionReg           0x37           /* 正常值 0x90 / 0x91 */

/* ---------------- 命令字 ---------------- */
#define PCD_IDLE             0x00
#define PCD_AUTHENT          0x0E
#define PCD_RECEIVE          0x08
#define PCD_TRANSMIT         0x04
#define PCD_TRANSCEIVE       0x0C
#define PCD_RESETPHASE       0x0F
#define PCD_CALCCRC          0x03

/* ---------------- 卡片命令字 ---------------- */
#define PICC_REQIDL          0x26
#define PICC_REQALL          0x52
#define PICC_ANTICOLL1       0x93
#define PICC_SELECTTAG       0x93
#define PICC_HALT            0x50

#define RC522_FIFO_MAX       32

/* ---------------- 对外接口 ---------------- */
void    RC522_Init(SPI_HandleTypeDef *hspi);
uint8_t RC522_ReadVersion(void);              /* 返回 0x90/0x91 表示通信正常 */
uint8_t RC522_ReadRaw(uint8_t reg);           /* 调试用：直接读任一寄存器 */
void    RC522_AntennaOn(void);
void    RC522_AntennaOff(void);
uint8_t RC522_ReadUID(uint8_t uid[4]);        /* MI_OK 表示读到 4 字节 UID */

#ifdef __cplusplus
}
#endif

#endif /* __RC522_H */
