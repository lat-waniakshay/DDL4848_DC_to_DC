/**
 * @file    ddl4848_can.c
 * @brief   Production CAN driver for Querom DDL4848-48-C DC/DC converter.
 *
 * Reference: Manual-DDL4848-48-C V1.2, Section 9 (CAN-Interface)
 *
 * Transport model: polling (blocking with timeout).
 * No interrupts or callbacks are used.  HAL_CAN_ActivateNotification is NOT
 * called — FIFO0 is read directly via HAL_CAN_GetRxMessage.
 *
 * Factor convention:
 *   physical = raw * factor          (decode)
 *   raw      = physical / factor     (encode)
 */

#include "ddl4848_can.h"
#include <string.h>

/* ============================================================================
 * Private helpers – little-endian read / write macros
 * ========================================================================== */

/* Read unsigned 16-bit LE from byte array at offset o */
#define LE16(b, o)  ((uint16_t)((b)[(o)] | ((uint16_t)(b)[(o)+1] << 8)))

/* Read signed 16-bit LE */
#define LE16S(b, o) ((int16_t)LE16(b, o))

/* Read unsigned 32-bit LE */
#define LE32(b, o) \
    ((uint32_t)((b)[(o)]             | ((uint32_t)(b)[(o)+1] <<  8) | \
                ((uint32_t)(b)[(o)+2] << 16) | ((uint32_t)(b)[(o)+3] << 24)))

/* Read unsigned 64-bit LE */
#define LE64(b, o) \
    ((uint64_t)(b)[(o)]              | ((uint64_t)(b)[(o)+1] <<  8) | \
     ((uint64_t)(b)[(o)+2] << 16)    | ((uint64_t)(b)[(o)+3] << 24) | \
     ((uint64_t)(b)[(o)+4] << 32)    | ((uint64_t)(b)[(o)+5] << 40) | \
     ((uint64_t)(b)[(o)+6] << 48)    | ((uint64_t)(b)[(o)+7] << 56))

/* Write unsigned 16-bit LE into byte array at offset o */
#define WLE16(b, o, v) \
    do { (b)[(o)] = (uint8_t)(v); (b)[(o)+1] = (uint8_t)((v) >> 8); } while (0)

/* Write unsigned 32-bit LE */
#define WLE32(b, o, v) \
    do { (b)[(o)]   = (uint8_t)(v);          (b)[(o)+1] = (uint8_t)((v) >>  8); \
         (b)[(o)+2] = (uint8_t)((v) >> 16);  (b)[(o)+3] = (uint8_t)((v) >> 24); } while (0)

/* Integer clamp helpers */
#define CLAMP_U16(x)  ((uint16_t)((x) > 0xFFFFU ? 0xFFFFU : (x)))
#define CLAMP_I16(x)  ((int16_t) ((x) >  32767  ?  32767  : ((x) < -32768 ? -32768 : (x))))

/* Mailbox wait timeout (ms) */
#define MAILBOX_TIMEOUT_MS  10U

/* ============================================================================
 * DDL_CAN_Transmit
 * ========================================================================== */

/**
 * @brief Send a CAN data or remote frame.
 *
 * Pass tx_data = NULL to send a Remote Frame (RTR).  The function waits up to
 * MAILBOX_TIMEOUT_MS for a free transmit mailbox before failing.
 *
 * @param hdl     Driver handle
 * @param can_id  Standard 11-bit CAN ID
 * @param tx_data Pointer to data bytes, or NULL for RTR
 * @param dlc     Data length (0-8)
 * @return HAL_OK | HAL_TIMEOUT | HAL_ERROR
 */
HAL_StatusTypeDef DDL_CAN_Transmit(DDL4848_Handle_t *hdl,
                                    uint32_t can_id,
                                    uint8_t  *tx_data,
                                    uint8_t   dlc)
{
    CAN_TxHeaderTypeDef hdr;
    uint32_t            mailbox;
    uint8_t             dummy[8] = {0};
    uint32_t            start    = HAL_GetTick();

    hdr.StdId              = can_id;
    hdr.ExtId              = 0U;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = (tx_data == NULL) ? CAN_RTR_REMOTE : CAN_RTR_DATA;
    hdr.DLC                = dlc;
    hdr.TransmitGlobalTime = DISABLE;

    /* Wait for a free mailbox */
    while (HAL_CAN_GetTxMailboxesFreeLevel(hdl->hcan) == 0U)
    {
        if ((HAL_GetTick() - start) >= MAILBOX_TIMEOUT_MS)
            return HAL_TIMEOUT;
    }

    /* HAL always reads aData[] even for RTR; pass a zero dummy if needed */
    return HAL_CAN_AddTxMessage(hdl->hcan, &hdr,
                                (tx_data != NULL) ? tx_data : dummy,
                                &mailbox);
}

/* ============================================================================
 * DDL_CAN_Receive
 * ========================================================================== */

/**
 * @brief Poll FIFO0 until a frame matching expected_id is received.
 *
 * Frames with non-matching IDs are silently consumed and discarded so they do
 * not accumulate in the FIFO.  The function blocks for at most timeout_ms ms.
 *
 * @param hdl         Driver handle
 * @param expected_id StdId to wait for
 * @param rx_data     Output buffer (at least 8 bytes)
 * @param dlc         DLC of the received frame
 * @param timeout_ms  Maximum wait time in ms
 * @return HAL_OK | HAL_TIMEOUT
 */
HAL_StatusTypeDef DDL_CAN_Receive(DDL4848_Handle_t *hdl,
                                   uint32_t  expected_id,
                                   uint8_t  *rx_data,
                                   uint8_t  *dlc,
                                   uint32_t  timeout_ms)
{
    CAN_RxHeaderTypeDef rxHdr;
    uint8_t             buf[8];
    uint32_t            start = HAL_GetTick();

    do {
        if (HAL_CAN_GetRxFifoFillLevel(hdl->hcan, CAN_RX_FIFO0) > 0U)
        {
            if (HAL_CAN_GetRxMessage(hdl->hcan, CAN_RX_FIFO0, &rxHdr, buf) == HAL_OK)
            {
                if (rxHdr.StdId == expected_id)
                {
                    *dlc = (uint8_t)rxHdr.DLC;
                    memcpy(rx_data, buf, rxHdr.DLC);
                    hdl->last_rx_tick = HAL_GetTick();
                    return HAL_OK;
                }
                /* Wrong ID – discard and keep polling */
            }
        }
    } while ((HAL_GetTick() - start) < timeout_ms);

    return HAL_TIMEOUT;
}

/* ============================================================================
 * Read functions
 * ========================================================================== */

/**
 * @brief Read MEAS_1: heat-sink and ambient temperatures.
 *        Frame: 6 bytes, 3 × int16_t LE, factor 1, unit °C.
 */
HAL_StatusTypeDef DDL_CAN_Read_MEAS_1(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_MEAS_1, NULL, 6U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_MEAS_1, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 6U) return HAL_ERROR;

    hdl->data.MEAS_1.Temp_ABC = LE16S(buf, 0); /* factor 1, already °C */
    hdl->data.MEAS_1.Temp_D   = LE16S(buf, 2);
    hdl->data.MEAS_1.Temp_AMB = LE16S(buf, 4);

    return HAL_OK;
}

/**
 * @brief Read MEAS_2: LV voltage and current measurements.
 *        Frame: 8 bytes, 4 × 2-byte LE, factor 10, units mV / mA.
 */
HAL_StatusTypeDef DDL_CAN_Read_MEAS_2(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_MEAS_2, NULL, 8U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_MEAS_2, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 8U) return HAL_ERROR;

    hdl->data.MEAS_2.U_LV_ABC_Meas = (uint16_t)(LE16(buf,  0) * 10U);
    hdl->data.MEAS_2.I_LV_ABC_Meas = (int16_t) (LE16S(buf, 2) * 10);
    hdl->data.MEAS_2.U_LV_D_Meas   = (uint16_t)(LE16(buf,  4) * 10U);
    hdl->data.MEAS_2.I_LV_D_Meas   = (uint16_t)(LE16(buf,  6) * 10U);

    return HAL_OK;
}

/**
 * @brief Read MEAS_3: HV voltage and calculated HV current.
 *        Frame: 6 bytes, 3 × 2-byte LE, factor 10, units mV / mA.
 */
HAL_StatusTypeDef DDL_CAN_Read_MEAS_3(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_MEAS_3, NULL, 6U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_MEAS_3, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 6U) return HAL_ERROR;

    hdl->data.MEAS_3.U_HV_CHG_Meas = (uint16_t)(LE16(buf,  0) * 10U);
    hdl->data.MEAS_3.U_HV_BUS_Meas = (uint16_t)(LE16(buf,  2) * 10U);
    hdl->data.MEAS_3.I_HV_ABC_Calc = (int16_t) (LE16S(buf, 4) * 10);

    return HAL_OK;
}

/**
 * @brief Read SET_1: voltage/current setpoints currently active in the device.
 *        Frame: 8 bytes, 4 × 2-byte LE, factor 10, units mV / mA.
 */
HAL_StatusTypeDef DDL_CAN_Read_SET_1(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_SET_1, NULL, 8U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_SET_1, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 8U) return HAL_ERROR;

    hdl->data.SET_1.U_HV_BUS_Set = (uint16_t)(LE16(buf,  0) * 10U);
    hdl->data.SET_1.I_LV_Neg_Set = (int16_t) (LE16S(buf, 2) * 10);
    hdl->data.SET_1.U_LV_Set     = (uint16_t)(LE16(buf,  4) * 10U);
    hdl->data.SET_1.I_LV_Pos_Set = (int16_t) (LE16S(buf, 6) * 10);

    return HAL_OK;
}

/**
 * @brief Read SET_2: charge control setpoints currently active in the device.
 *        Frame: 8 bytes.
 *        Bytes 0-1: U_Chg_Hyst (f=10, mV), bytes 2-3: T_Chg_Del (f=10, ms),
 *        bytes 4-5: P_Chg (f=1, W), bytes 6-7: P_DisChg (f=1, W).
 */
HAL_StatusTypeDef DDL_CAN_Read_SET_2(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_SET_2, NULL, 8U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_SET_2, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 8U) return HAL_ERROR;

    hdl->data.SET_2.U_Chg_Hyst_Set = (uint16_t)(LE16(buf,  0) * 10U);
    hdl->data.SET_2.T_Chg_Del_Set  = (uint16_t)(LE16(buf,  2) * 10U);
    hdl->data.SET_2.P_Chg_Set      = LE16S(buf, 4); /* factor 1 */
    hdl->data.SET_2.P_DisChg_Set   = LE16S(buf, 6); /* factor 1 */

    return HAL_OK;
}

/**
 * @brief Read STAT_1: system and converter status/error bit fields.
 *        Frame: 6 bytes, each bit decoded individually.
 *
 *  Byte 0 (sys status) : bit4=Sleepmode, bit5=Inrush_OK, bit6=CHG
 *  Byte 1 (sys errors) : bit0=Overtemp, bit1=Undertemp, bit4=OVP_CAP,
 *                        bit5=UVP_CAP, bit6=OVP_HV
 *  Byte 2 (ABC status) : bit0=Run, bit1=Latchoff, bit2=Cycleoff, bit3=PG
 *  Byte 3 (ABC errors) : bit0=Overtemp
 *  Byte 4 (D status)   : bit0=Run, bit1=Latchoff, bit2=Cycleoff, bit3=PG
 *  Byte 5 (D errors)   : bit0=Overtemp, bit5=UVP_CAP
 */
HAL_StatusTypeDef DDL_CAN_Read_STAT_1(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_STAT_1, NULL, 6U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_STAT_1, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 6U) return HAL_ERROR;

    /* Byte 0 – system status */
    hdl->data.STAT_1.SYS_Sleepmode = (buf[0] >> 4) & 0x01U;
    hdl->data.STAT_1.SYS_Inrush_OK = (buf[0] >> 5) & 0x01U;
    hdl->data.STAT_1.SYS_CHG       = (buf[0] >> 6) & 0x01U;

    /* Byte 1 – system errors */
    hdl->data.STAT_1.SYS_Overtemp  = (buf[1] >> 0) & 0x01U;
    hdl->data.STAT_1.SYS_Undertemp = (buf[1] >> 1) & 0x01U;
    hdl->data.STAT_1.SYS_OVP_CAP   = (buf[1] >> 4) & 0x01U;
    hdl->data.STAT_1.SYS_UVP_CAP   = (buf[1] >> 5) & 0x01U;
    hdl->data.STAT_1.SYS_OVP_HV    = (buf[1] >> 6) & 0x01U;

    /* Byte 2 – ABC status */
    hdl->data.STAT_1.ABC_Run      = (buf[2] >> 0) & 0x01U;
    hdl->data.STAT_1.ABC_Latchoff = (buf[2] >> 1) & 0x01U;
    hdl->data.STAT_1.ABC_Cycleoff = (buf[2] >> 2) & 0x01U;
    hdl->data.STAT_1.ABC_PG       = (buf[2] >> 3) & 0x01U;

    /* Byte 3 – ABC errors */
    hdl->data.STAT_1.ABC_Overtemp = (buf[3] >> 0) & 0x01U;

    /* Byte 4 – D status */
    hdl->data.STAT_1.D_Run      = (buf[4] >> 0) & 0x01U;
    hdl->data.STAT_1.D_Latchoff = (buf[4] >> 1) & 0x01U;
    hdl->data.STAT_1.D_Cycleoff = (buf[4] >> 2) & 0x01U;
    hdl->data.STAT_1.D_PG       = (buf[4] >> 3) & 0x01U;

    /* Byte 5 – D errors */
    hdl->data.STAT_1.D_Overtemp = (buf[5] >> 0) & 0x01U;
    hdl->data.STAT_1.D_UVP_CAP  = (buf[5] >> 5) & 0x01U;

    return HAL_OK;
}

/**
 * @brief Read QUE_IDE: Querom device identification number.
 *        Frame: 8 bytes, uint64_t LE.
 */
HAL_StatusTypeDef DDL_CAN_Read_QUE_IDE(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_QUE_IDE, NULL, 8U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_QUE_IDE, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 8U) return HAL_ERROR;

    hdl->data.QUE_IDE.IDE = LE64(buf, 0);

    return HAL_OK;
}

/**
 * @brief Read EMS_SER: EMS serial number.
 *        Frame: 8 bytes, uint64_t LE.
 */
HAL_StatusTypeDef DDL_CAN_Read_EMS_SER(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_EMS_SER, NULL, 8U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_EMS_SER, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 8U) return HAL_ERROR;

    hdl->data.EMS_SER.EMS_SER = LE64(buf, 0);

    return HAL_OK;
}

/**
 * @brief Read FW_VERSION: firmware version.
 *        Frame: 8 bytes, uint64_t LE.
 */
HAL_StatusTypeDef DDL_CAN_Read_FW_VERSION(DDL4848_Handle_t *hdl)
{
    uint8_t buf[8] = {0};
    uint8_t dlc;

    if (DDL_CAN_Transmit(hdl, DDL_ID_FW_VERSION, NULL, 8U) != HAL_OK) return HAL_ERROR;
    if (DDL_CAN_Receive(hdl, DDL_ID_FW_VERSION, buf, &dlc, DDL_TIMEOUT_MS) != HAL_OK) return HAL_ERROR;
    if (dlc < 8U) return HAL_ERROR;

    hdl->data.FW_VERSION.FW_VERSION = LE64(buf, 0);

    return HAL_OK;
}

/* ============================================================================
 * DDL_CAN_Init
 * ========================================================================== */

/**
 * @brief Initialise the driver: configure pass-all filter, start CAN,
 *        then verify communication by reading FW_VERSION.
 *
 * @param hdl   Uninitialised handle; will be fully populated on return.
 * @param hcan  Pointer to a HAL CAN handle already configured by MX_CAN1_Init.
 * @return HAL_OK if FW_VERSION received, HAL_ERROR if device not responding.
 */
HAL_StatusTypeDef DDL_CAN_Init(DDL4848_Handle_t *hdl, CAN_HandleTypeDef *hcan)
{
    CAN_FilterTypeDef filter = {0};

    hdl->hcan         = hcan;
    hdl->com_verified = 0U;
    hdl->last_rx_tick = 0U;
    memset(&hdl->data, 0, sizeof(CAN_DDL4848_t));

    /*
     * Pass-all filter: bank 0, mask mode, 32-bit.
     * FilterId=0, FilterMask=0  →  every bit is don't-care  →  all IDs pass.
     */
    filter.FilterBank           = 0U;
    filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh         = 0x0000U;
    filter.FilterIdLow          = 0x0000U;
    filter.FilterMaskIdHigh     = 0x0000U;
    filter.FilterMaskIdLow      = 0x0000U;
    filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    filter.FilterActivation     = ENABLE;
    filter.SlaveStartFilterBank = 14U; /* CAN1 owns banks 0-13 */

    if (HAL_CAN_ConfigFilter(hcan, &filter) != HAL_OK) return HAL_ERROR;
    if (HAL_CAN_Start(hcan)                != HAL_OK) return HAL_ERROR;

    /* Verify communication; com_verified is set only on success */
    if (DDL_CAN_Read_FW_VERSION(hdl) == HAL_OK)
    {
        hdl->com_verified = 1U;
        return HAL_OK;
    }

    return HAL_ERROR;
}

/* ============================================================================
 * Write functions
 * ========================================================================== */

/**
 * @brief Write SET_1: voltage and current setpoints.
 *        Encodes physical mV/mA values with factor 10 → raw uint16_t/int16_t.
 *        Updates hdl->data.SET_1 with the quantised physical values sent.
 */
HAL_StatusTypeDef DDL_CAN_Write_SET_1(DDL4848_Handle_t *hdl,
                                       uint16_t u_hv_bus_mV,
                                       int16_t  i_lv_neg_mA,
                                       uint16_t u_lv_mV,
                                       int16_t  i_lv_pos_mA)
{
    uint8_t  tx[8] = {0};

    /* Encode: raw = physical / 10 */
    uint16_t r0 = (uint16_t)(u_hv_bus_mV / 10U);
    int16_t  r1 = (int16_t) (i_lv_neg_mA / 10);
    uint16_t r2 = (uint16_t)(u_lv_mV     / 10U);
    int16_t  r3 = (int16_t) (i_lv_pos_mA / 10);

    /* Clamp signed raws to int16_t range */
    r1 = CLAMP_I16((int32_t)i_lv_neg_mA / 10);
    r3 = CLAMP_I16((int32_t)i_lv_pos_mA / 10);

    WLE16(tx, 0, r0);
    WLE16(tx, 2, (uint16_t)r1);
    WLE16(tx, 4, r2);
    WLE16(tx, 6, (uint16_t)r3);

    if (DDL_CAN_Transmit(hdl, DDL_ID_SET_1, tx, 8U) != HAL_OK) return HAL_ERROR;

    /* Update local cache with quantised physical values */
    hdl->data.SET_1.U_HV_BUS_Set = (uint16_t)((uint32_t)r0 * 10U);
    hdl->data.SET_1.I_LV_Neg_Set = (int16_t) (r1 * 10);
    hdl->data.SET_1.U_LV_Set     = (uint16_t)((uint32_t)r2 * 10U);
    hdl->data.SET_1.I_LV_Pos_Set = (int16_t) (r3 * 10);

    return HAL_OK;
}

/**
 * @brief Write SET_2: charge control setpoints.
 *        U_Chg_Hyst and T_Chg_Del: factor 10 (mV, ms).
 *        P_Chg and P_DisChg: factor 1 (W) — passed directly as raw.
 *        Updates hdl->data.SET_2.
 */
HAL_StatusTypeDef DDL_CAN_Write_SET_2(DDL4848_Handle_t *hdl,
                                       uint16_t u_chg_hyst_mV,
                                       uint16_t t_chg_del_ms,
                                       int16_t  p_chg_W,
                                       int16_t  p_dischg_W)
{
    uint8_t tx[8] = {0};

    uint16_t r0 = (uint16_t)(u_chg_hyst_mV / 10U);
    uint16_t r1 = (uint16_t)(t_chg_del_ms  / 10U);
    int16_t  r2 = p_chg_W;    /* factor 1 — value is already raw */
    int16_t  r3 = p_dischg_W; /* factor 1 */

    WLE16(tx, 0, r0);
    WLE16(tx, 2, r1);
    WLE16(tx, 4, (uint16_t)r2);
    WLE16(tx, 6, (uint16_t)r3);

    if (DDL_CAN_Transmit(hdl, DDL_ID_SET_2, tx, 8U) != HAL_OK) return HAL_ERROR;

    hdl->data.SET_2.U_Chg_Hyst_Set = (uint16_t)((uint32_t)r0 * 10U);
    hdl->data.SET_2.T_Chg_Del_Set  = (uint16_t)((uint32_t)r1 * 10U);
    hdl->data.SET_2.P_Chg_Set      = r2;
    hdl->data.SET_2.P_DisChg_Set   = r3;

    return HAL_OK;
}

/**
 * @brief Write CONFIG: CAN baud rate and frame format.
 *        Changes take effect after a device save/reset cycle.
 *        Updates hdl->data.CONFIG.
 */
HAL_StatusTypeDef DDL_CAN_Write_CONFIG(DDL4848_Handle_t *hdl,
                                        uint8_t baudrate,
                                        uint8_t frame_format)
{
    uint8_t tx[2];

    tx[0] = baudrate;
    tx[1] = frame_format;

    if (DDL_CAN_Transmit(hdl, DDL_ID_CONFIG, tx, 2U) != HAL_OK) return HAL_ERROR;

    hdl->data.CONFIG.BAUDRATE     = baudrate;
    hdl->data.CONFIG.FRAME_FORMAT = frame_format;

    return HAL_OK;
}

/**
 * @brief Write CYCLE: configure cyclic message transmission.
 *        Updates hdl->data.CYCLE.
 *
 * @param can_id        CAN object ID to transmit cyclically
 * @param cycle_time_ms Period in ms (factor 1)
 */
HAL_StatusTypeDef DDL_CAN_Write_CYCLE(DDL4848_Handle_t *hdl,
                                       uint32_t can_id,
                                       uint16_t cycle_time_ms)
{
    uint8_t tx[6] = {0};

    WLE32(tx, 0, can_id);
    WLE16(tx, 4, cycle_time_ms);

    if (DDL_CAN_Transmit(hdl, DDL_ID_CYCLE, tx, 6U) != HAL_OK) return HAL_ERROR;

    hdl->data.CYCLE.CAN_ID     = can_id;
    hdl->data.CYCLE.CYCLE_TIME = cycle_time_ms;

    return HAL_OK;
}

/**
 * @brief Write ID_MAP: remap a default device ID to a new address.
 *        Updates hdl->data.ID_MAP.
 *
 * @param default_id  Factory default CAN ID (e.g. DDL_ID_MEAS_1)
 * @param new_id      Desired replacement CAN ID
 */
HAL_StatusTypeDef DDL_CAN_Write_ID_MAP(DDL4848_Handle_t *hdl,
                                        uint32_t default_id,
                                        uint32_t new_id)
{
    uint8_t tx[8] = {0};

    WLE32(tx, 0, default_id);
    WLE32(tx, 4, new_id);

    if (DDL_CAN_Transmit(hdl, DDL_ID_ID_MAP, tx, 8U) != HAL_OK) return HAL_ERROR;

    hdl->data.ID_MAP.Default_ID = default_id;
    hdl->data.ID_MAP.New_ID     = new_id;

    return HAL_OK;
}

/**
 * @brief Write RESET_ID_MAP: reset all ID remappings to factory defaults.
 *        Sends the fixed reset code 0x148A (little-endian: 0x8A, 0x14).
 */
HAL_StatusTypeDef DDL_CAN_Write_RESET_ID_MAP(DDL4848_Handle_t *hdl)
{
    uint8_t tx[2];

    WLE16(tx, 0, 0x148AU);

    if (DDL_CAN_Transmit(hdl, DDL_ID_RESET_MAP, tx, 2U) != HAL_OK) return HAL_ERROR;

    hdl->data.RESET_ID_MAP.CODE_RESET_MAP = 0x148AU;

    return HAL_OK;
}

/**
 * @brief Write SLEEP_MODE: activate device sleep for the given duration.
 *        Appends the fixed authorisation code 0xFEDC automatically.
 *        sleep_time_s is encoded with factor 10 (resolution: 10 s).
 *        Updates hdl->data.SLEEP_MODE.
 *
 * @param sleep_time_s  Sleep duration in seconds (multiples of 10 s).
 */
HAL_StatusTypeDef DDL_CAN_Write_SLEEP_MODE(DDL4848_Handle_t *hdl,
                                            uint16_t sleep_time_s)
{
    uint8_t  tx[4] = {0};
    uint16_t raw   = (uint16_t)(sleep_time_s / 10U); /* factor 10 */

    WLE16(tx, 0, raw);
    WLE16(tx, 2, 0xFEDCU);

    if (DDL_CAN_Transmit(hdl, DDL_ID_SLEEP_MODE, tx, 4U) != HAL_OK) return HAL_ERROR;

    hdl->data.SLEEP_MODE.SLEEP_TIME        = (uint16_t)((uint32_t)raw * 10U);
    hdl->data.SLEEP_MODE.CODE_SLEEP_MODE   = 0xFEDCU;

    return HAL_OK;
}

/* ============================================================================
 * DDL_CAN_Read_All
 * ========================================================================== */

/**
 * @brief Read all 9 data objects in sequence.
 *
 *  Order: MEAS_1 → MEAS_2 → MEAS_3 → SET_1 → SET_2 →
 *         STAT_1 → QUE_IDE → EMS_SER → FW_VERSION
 *
 * Individual failures do not abort the sequence.  Returns HAL_OK only if
 * every read succeeded, HAL_ERROR if one or more failed.
 */
HAL_StatusTypeDef DDL_CAN_Read_All(DDL4848_Handle_t *hdl)
{
    HAL_StatusTypeDef result = HAL_OK;

    if (DDL_CAN_Read_MEAS_1(hdl)      != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_MEAS_2(hdl)      != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_MEAS_3(hdl)      != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_SET_1(hdl)       != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_SET_2(hdl)       != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_STAT_1(hdl)      != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_QUE_IDE(hdl)     != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_EMS_SER(hdl)     != HAL_OK) result = HAL_ERROR;
    if (DDL_CAN_Read_FW_VERSION(hdl)  != HAL_OK) result = HAL_ERROR;

    return result;
}
