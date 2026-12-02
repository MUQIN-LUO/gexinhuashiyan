/**
  ******************************************************************************
  * @file    rc522.c
  * @brief   RC522 驱动实现（HAL 硬件 SPI）
  ******************************************************************************
  */
#include "rc522.h"

#define RC522_TIMEOUT_MS   50U     /* 一次收发最长等待 */

static SPI_HandleTypeDef *s_spi = NULL;

/* ---------------- 引脚操作 ---------------- */
static void cs_low(void)   { HAL_GPIO_WritePin(RC522_CS_PORT, RC522_CS_PIN, GPIO_PIN_RESET); }
static void cs_high(void)  { HAL_GPIO_WritePin(RC522_CS_PORT, RC522_CS_PIN, GPIO_PIN_SET); }
static void rst_low(void)  { HAL_GPIO_WritePin(RC522_RST_PORT, RC522_RST_PIN, GPIO_PIN_RESET); }
static void rst_high(void) { HAL_GPIO_WritePin(RC522_RST_PORT, RC522_RST_PIN, GPIO_PIN_SET); }

/* ---------------- 寄存器读写 ----------------
 * MFRC522 的地址字节规则（可对照 51 例程 WriteRawRC / ReadRawRC）：
 *   写：(reg << 1) & 0x7E        bit0 = 0
 *   读：((reg << 1) & 0x7E) | 0x80   bit0 = 1
 * ------------------------------------------- */
static void WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2];
    buf[0] = (uint8_t)((reg << 1) & 0x7E);
    buf[1] = val;
    cs_low();
    HAL_SPI_Transmit(s_spi, buf, 2, 10);
    cs_high();
}

static uint8_t ReadReg(uint8_t reg)
{
    uint8_t addr = (uint8_t)(((reg << 1) & 0x7E) | 0x80);
    uint8_t val = 0;
    cs_low();
    HAL_SPI_Transmit(s_spi, &addr, 1, 10);
    HAL_SPI_Receive(s_spi, &val, 1, 10);
    cs_high();
    return val;
}

static void SetBitMask(uint8_t reg, uint8_t mask)
{
    uint8_t v = ReadReg(reg);
    WriteReg(reg, (uint8_t)(v | mask));
}

static void ClearBitMask(uint8_t reg, uint8_t mask)
{
    uint8_t v = ReadReg(reg);
    WriteReg(reg, (uint8_t)(v & (uint8_t)(~mask)));
}

/* ---------------- 与卡通信的公共收发 ---------------- */
static uint8_t PcdComMF522(uint8_t command, uint8_t *pIn, uint8_t inLen,
                           uint8_t *pOut, uint16_t *pOutLen)
{
    uint8_t  status = MI_ERR;
    uint8_t  irqEn = 0, waitFor = 0;
    uint8_t  n, err;
    uint16_t i;
    uint32_t start;

    if (command == PCD_AUTHENT)         { irqEn = 0x12; waitFor = 0x10; }
    else if (command == PCD_TRANSCEIVE) { irqEn = 0x77; waitFor = 0x30; }

    WriteReg(ComIEnReg, (uint8_t)(irqEn | 0x80));
    ClearBitMask(ComIrqReg, 0x80);
    WriteReg(CommandReg, PCD_IDLE);
    SetBitMask(FIFOLevelReg, 0x80);                      /* 清空 FIFO */
    for (i = 0; i < inLen; i++)
    {
        WriteReg(FIFODataReg, pIn[i]);
    }
    WriteReg(CommandReg, command);
    if (command == PCD_TRANSCEIVE)
    {
        SetBitMask(BitFramingReg, 0x80);                 /* StartSend */
    }

    /* 等 RxIRq / IdleIRq，或者超时中断 */
    n = 0;
    start = HAL_GetTick();
    do
    {
        n = ReadReg(ComIrqReg);
    } while (((HAL_GetTick() - start) < RC522_TIMEOUT_MS) &&
             !(n & 0x01) && !(n & waitFor));

    ClearBitMask(BitFramingReg, 0x80);

    if (!(n & 0x01))                                     /* 不是超时中断 */
    {
        err = ReadReg(ErrorReg);
        if (!(err & 0x1B))                               /* BufferOvfl/CollErr/ParityErr/ProtocolErr */
        {
            status = MI_OK;
            if (command == PCD_TRANSCEIVE)
            {
                n = ReadReg(FIFOLevelReg);
                if (n > RC522_FIFO_MAX) n = RC522_FIFO_MAX;
                for (i = 0; i < n; i++)
                {
                    pOut[i] = ReadReg(FIFODataReg);
                }
                *pOutLen = n;
            }
        }
    }
    return status;
}

/* ---------------- 硬件 CRC ---------------- */
static void CalulateCRC(const uint8_t *pIn, uint8_t len, uint8_t *pOut)
{
    uint16_t i;
    ClearBitMask(DivIrqReg, 0x04);
    WriteReg(CommandReg, PCD_IDLE);
    SetBitMask(FIFOLevelReg, 0x80);
    for (i = 0; i < len; i++)
    {
        WriteReg(FIFODataReg, pIn[i]);
    }
    WriteReg(CommandReg, PCD_CALCCRC);
    for (i = 0; i < 0xFF; i++)
    {
        if (ReadReg(DivIrqReg) & 0x04) break;
    }
    pOut[0] = ReadReg(CRCResultRegL);
    pOut[1] = ReadReg(CRCResultRegH);
}

/* ---------------- 寻卡 ---------------- */
static uint8_t PcdRequest(uint8_t reqCode, uint8_t *pTagType)
{
    uint8_t  status;
    uint8_t  buf[RC522_FIFO_MAX];
    uint16_t len = 0;

    ClearBitMask(Status2Reg, 0x08);
    WriteReg(BitFramingReg, 0x07);
    SetBitMask(TxControlReg, 0x03);

    buf[0] = reqCode;
    status = PcdComMF522(PCD_TRANSCEIVE, buf, 1, buf, &len);

    /* ATQA 应答是 2 个字节。注意：51 例程里判断的是 len==0x10（按位计），
       本实现按字节计，所以是 len==2 */
    if ((status == MI_OK) && (len == 2))
    {
        pTagType[0] = buf[0];
        pTagType[1] = buf[1];
    }
    else
    {
        status = MI_ERR;
    }
    return status;
}

/* ---------------- 防冲突，拿到 4 字节 UID ---------------- */
static uint8_t PcdAnticoll(uint8_t *pSnr)
{
    uint8_t  status;
    uint8_t  buf[RC522_FIFO_MAX];
    uint16_t len = 0;
    uint8_t  check = 0;
    uint8_t  i;

    ClearBitMask(Status2Reg, 0x08);
    WriteReg(BitFramingReg, 0x00);
    ClearBitMask(CollReg, 0x80);

    buf[0] = PICC_ANTICOLL1;
    buf[1] = 0x20;
    status = PcdComMF522(PCD_TRANSCEIVE, buf, 2, buf, &len);

    /* 应答是 5 个字节：UID0~UID3 + BCC 异或校验 */
    if ((status == MI_OK) && (len >= 5))
    {
        for (i = 0; i < 4; i++)
        {
            pSnr[i] = buf[i];
            check ^= buf[i];
        }
        if (check != buf[4]) status = MI_ERR;
    }
    else
    {
        status = MI_ERR;
    }

    SetBitMask(CollReg, 0x80);
    return status;
}

/* ---------------- 让卡片进入 HALT，方便下一轮重新寻卡 ---------------- */
static void PcdHalt(void)
{
    uint8_t  buf[RC522_FIFO_MAX];
    uint16_t len = 0;

    buf[0] = PICC_HALT;
    buf[1] = 0x00;
    CalulateCRC(buf, 2, &buf[2]);
    (void)PcdComMF522(PCD_TRANSCEIVE, buf, 4, buf, &len);
}

/* ---------------- 对外接口 ---------------- */
void RC522_Init(SPI_HandleTypeDef *hspi)
{
    s_spi = hspi;
    cs_high();

    rst_low();
    HAL_Delay(2);
    rst_high();
    HAL_Delay(50);

    WriteReg(CommandReg, PCD_RESETPHASE);
    HAL_Delay(50);

    WriteReg(TModeReg, 0x8D);          /* 定时器自动启动 */
    WriteReg(TPrescalerReg, 0x3E);     /* 预分频 */
    WriteReg(TReloadRegL, 30);         /* 重装值 = 30 */
    WriteReg(TReloadRegH, 0);
    WriteReg(TxASKReg, 0x40);          /* 100% ASK */
    WriteReg(ModeReg, 0x3D);           /* CRC 初值 0x6363 */

    RC522_AntennaOn();
}

uint8_t RC522_ReadVersion(void)
{
    return ReadReg(VersionReg);
}

uint8_t RC522_ReadRaw(uint8_t reg)
{
    return ReadReg(reg);
}

void RC522_AntennaOn(void)
{
    uint8_t v = ReadReg(TxControlReg);
    if ((v & 0x03) != 0x03)
    {
        WriteReg(TxControlReg, (uint8_t)(v | 0x03));
    }
}

void RC522_AntennaOff(void)
{
    uint8_t v = ReadReg(TxControlReg);
    WriteReg(TxControlReg, (uint8_t)(v & (uint8_t)(~0x03)));
}

uint8_t RC522_ReadUID(uint8_t uid[4])
{
    uint8_t tagType[2];
    uint8_t status;

    status = PcdRequest(PICC_REQALL, tagType);
    if (status != MI_OK)
    {
        /* 卡片可能停在 READY/ACTIVE 态，关一次天线让它复位 */
        RC522_AntennaOff();
        HAL_Delay(1);
        RC522_AntennaOn();
        return MI_NOTAGERR;
    }

    status = PcdAnticoll(uid);
    if (status == MI_OK)
    {
        PcdHalt();
    }
    return status;
}
