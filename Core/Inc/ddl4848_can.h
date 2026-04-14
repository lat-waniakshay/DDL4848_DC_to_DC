/**
 * @file    ddl4848_can.h
 * @brief   Production CAN driver for Querom DDL4848-48-C DC/DC converter.
 *
 * Reference: Manual-DDL4848-48-C V1.2, Section 9 (CAN-Interface)
 *   - All frames use standard 11-bit IDs
 *   - All multi-byte values are little-endian
 *   - Physical = raw * factor  /  raw = physical / factor
 */

#ifndef DDL4848_CAN_H
#define DDL4848_CAN_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * Default CAN IDs  (Table 18, Section 9.2)
 * ========================================================================== */
#define DDL_ID_MEAS_1       0x0771U
#define DDL_ID_MEAS_2       0x0772U
#define DDL_ID_MEAS_3       0x0773U
#define DDL_ID_SET_1        0x0776U
#define DDL_ID_SET_2        0x0777U
#define DDL_ID_STAT_1       0x0780U
#define DDL_ID_CONFIG       0x0785U
#define DDL_ID_CYCLE        0x0786U
#define DDL_ID_ID_MAP       0x0787U
#define DDL_ID_RESET_MAP    0x0788U
#define DDL_ID_SLEEP_MODE   0x0789U
#define DDL_ID_QUE_IDE      0x0791U
#define DDL_ID_EMS_SER      0x0792U
#define DDL_ID_FW_VERSION   0x0793U

/** Timeout for blocking RTR response polls (ms) */
#define DDL_TIMEOUT_MS      200U

/* ============================================================================
 * Data struct – one nested struct per CAN message, values in physical units
 * ========================================================================== */
typedef struct {

    /** MEAS_1 (0x0771) – Temperature measurements, factor 1, unit °C */
    struct {
        int16_t  Temp_ABC;      /* Port ABC heat-sink temperature, °C       */
        int16_t  Temp_D;        /* Port D heat-sink temperature, °C         */
        int16_t  Temp_AMB;      /* Ambient temperature, °C                  */
    } MEAS_1;

    /** MEAS_2 (0x0772) – LV measurements, factor 10, units mV / mA */
    struct {
        uint16_t U_LV_ABC_Meas; /* LV-ABC output voltage, mV (res. 10 mV)  */
        int16_t  I_LV_ABC_Meas; /* LV-ABC output current, mA (res. 10 mA)  */
        uint16_t U_LV_D_Meas;   /* LV-D output voltage, mV  (res. 10 mV)   */
        uint16_t I_LV_D_Meas;   /* LV-D output current, mA  (res. 10 mA)   */
    } MEAS_2;

    /** MEAS_3 (0x0773) – HV measurements, factor 10, units mV / mA */
    struct {
        uint16_t U_HV_CHG_Meas; /* HV charger voltage, mV   (res. 10 mV)   */
        uint16_t U_HV_BUS_Meas; /* HV bus voltage, mV       (res. 10 mV)   */
        int16_t  I_HV_ABC_Calc; /* HV-ABC current (calc.), mA (res. 10 mA) */
    } MEAS_3;

    /** SET_1 (0x0776) – Voltage/current setpoints, factor 10, mV/mA */
    struct {
        uint16_t U_HV_BUS_Set;  /* HV bus voltage setpoint, mV             */
        int16_t  I_LV_Neg_Set;  /* LV discharge current limit, mA (≤ 0)    */
        uint16_t U_LV_Set;      /* LV voltage setpoint, mV                 */
        int16_t  I_LV_Pos_Set;  /* LV charge current limit, mA (≥ 0)       */
    } SET_1;

    /** SET_2 (0x0777) – Charge control setpoints */
    struct {
        uint16_t U_Chg_Hyst_Set;/* Charge voltage hysteresis, mV (f=10)    */
        uint16_t T_Chg_Del_Set; /* Charge delay, ms             (f=10)      */
        int16_t  P_Chg_Set;     /* Charge power limit, W        (f=1)       */
        int16_t  P_DisChg_Set;  /* Discharge power limit, W     (f=1)       */
    } SET_2;

    /** STAT_1 (0x0780) – System and converter status/error bits */
    struct {
        /* Byte 0 – system status */
        uint8_t SYS_Sleepmode;  /* bit 4 */
        uint8_t SYS_Inrush_OK;  /* bit 5 */
        uint8_t SYS_CHG;        /* bit 6 */
        /* Byte 1 – system errors */
        uint8_t SYS_Overtemp;   /* bit 0 */
        uint8_t SYS_Undertemp;  /* bit 1 */
        uint8_t SYS_OVP_CAP;    /* bit 4 */
        uint8_t SYS_UVP_CAP;    /* bit 5 */
        uint8_t SYS_OVP_HV;     /* bit 6 */
        /* Byte 2 – ABC status */
        uint8_t ABC_Run;         /* bit 0 */
        uint8_t ABC_Latchoff;    /* bit 1 */
        uint8_t ABC_Cycleoff;    /* bit 2 */
        uint8_t ABC_PG;          /* bit 3 */
        /* Byte 3 – ABC errors */
        uint8_t ABC_Overtemp;    /* bit 0 */
        /* Byte 4 – D status */
        uint8_t D_Run;           /* bit 0 */
        uint8_t D_Latchoff;      /* bit 1 */
        uint8_t D_Cycleoff;      /* bit 2 */
        uint8_t D_PG;            /* bit 3 */
        /* Byte 5 – D errors */
        uint8_t D_Overtemp;      /* bit 0 */
        uint8_t D_UVP_CAP;       /* bit 5 */
    } STAT_1;

    /** CONFIG (0x0785) – CAN configuration (write-only via API) */
    struct {
        uint8_t BAUDRATE;       /* Baud-rate code (see datasheet §9.x)      */
        uint8_t FRAME_FORMAT;   /* 0 = standard 11-bit, 1 = extended 29-bit */
    } CONFIG;

    /** CYCLE (0x0786) – Cyclic transmission setup (write-only via API) */
    struct {
        uint32_t CAN_ID;        /* Object ID to transmit cyclically         */
        uint16_t CYCLE_TIME;    /* Cycle period, ms                         */
    } CYCLE;

    /** ID_MAP (0x0787) – Remap a default CAN ID to a new one */
    struct {
        uint32_t Default_ID;
        uint32_t New_ID;
    } ID_MAP;

    /** RESET_ID_MAP (0x0788) – Reset all ID remappings */
    struct {
        uint16_t CODE_RESET_MAP; /* Always 0x148A when sent                 */
    } RESET_ID_MAP;

    /** SLEEP_MODE (0x0789) – Configure and activate sleep */
    struct {
        uint16_t SLEEP_TIME;     /* Sleep duration, s (res. 10 s, f=10)     */
        uint16_t CODE_SLEEP_MODE;/* Always 0xFEDC when sent                 */
    } SLEEP_MODE;

    /** QUE_IDE (0x0791) – Querom device identification */
    struct {
        uint64_t IDE;
    } QUE_IDE;

    /** EMS_SER (0x0792) – EMS serial number */
    struct {
        uint64_t EMS_SER;
    } EMS_SER;

    /** FW_VERSION (0x0793) – Firmware version */
    struct {
        uint64_t FW_VERSION;
    } FW_VERSION;

} CAN_DDL4848_t;

/* ============================================================================
 * Driver handle
 * ========================================================================== */
typedef struct {
    CAN_HandleTypeDef *hcan;    /* STM32 HAL CAN peripheral handle          */
    CAN_DDL4848_t      data;    /* All decoded data                         */
    uint8_t  com_verified;      /* 1 after FW_VERSION read succeeds         */
    uint32_t last_rx_tick;      /* HAL_GetTick() timestamp of last good RX  */
} DDL4848_Handle_t;

/* ============================================================================
 * Core transport (low-level, usable directly if needed)
 * ========================================================================== */

/**
 * @brief Transmit a CAN frame.  Pass tx_data=NULL to send a Remote Frame (RTR).
 */
HAL_StatusTypeDef DDL_CAN_Transmit(DDL4848_Handle_t *hdl,
                                    uint32_t can_id,
                                    uint8_t  *tx_data,
                                    uint8_t   dlc);

/**
 * @brief Poll FIFO0 until a frame with expected_id arrives or timeout expires.
 *        Frames with non-matching IDs are discarded.
 */
HAL_StatusTypeDef DDL_CAN_Receive(DDL4848_Handle_t *hdl,
                                   uint32_t  expected_id,
                                   uint8_t  *rx_data,
                                   uint8_t  *dlc,
                                   uint32_t  timeout_ms);

/* ============================================================================
 * Initialisation
 * ========================================================================== */

/**
 * @brief Configure filter, start CAN, verify communication via FW_VERSION read.
 * @return HAL_OK if FW_VERSION was received, HAL_ERROR otherwise.
 *         hdl->com_verified reflects the result.
 */
HAL_StatusTypeDef DDL_CAN_Init(DDL4848_Handle_t *hdl, CAN_HandleTypeDef *hcan);

/* ============================================================================
 * Per-message read functions (send RTR → decode response → update hdl->data)
 * ========================================================================== */
HAL_StatusTypeDef DDL_CAN_Read_MEAS_1(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_MEAS_2(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_MEAS_3(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_SET_1(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_SET_2(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_STAT_1(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_QUE_IDE(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_EMS_SER(DDL4848_Handle_t *hdl);
HAL_StatusTypeDef DDL_CAN_Read_FW_VERSION(DDL4848_Handle_t *hdl);

/* ============================================================================
 * Per-message write functions (encode physical values → transmit data frame)
 * ========================================================================== */

/**
 * @brief Write voltage/current setpoints.
 * @param u_hv_bus_mV   HV bus setpoint, mV  [0 .. 65530]
 * @param i_lv_neg_mA   LV discharge limit, mA (≤ 0) [-327680 .. 0]
 * @param u_lv_mV       LV voltage setpoint, mV  [0 .. 65530]
 * @param i_lv_pos_mA   LV charge limit, mA (≥ 0) [0 .. 327670]
 */
HAL_StatusTypeDef DDL_CAN_Write_SET_1(DDL4848_Handle_t *hdl,
                                       uint16_t u_hv_bus_mV,
                                       int16_t  i_lv_neg_mA,
                                       uint16_t u_lv_mV,
                                       int16_t  i_lv_pos_mA);

/**
 * @brief Write charge control setpoints.
 * @param u_chg_hyst_mV  Charge voltage hysteresis, mV [0..65530]
 * @param t_chg_del_ms   Charge delay, ms              [0..65530]
 * @param p_chg_W        Charge power limit, W         [0..32767]
 * @param p_dischg_W     Discharge power limit, W      [-32768..0]
 */
HAL_StatusTypeDef DDL_CAN_Write_SET_2(DDL4848_Handle_t *hdl,
                                       uint16_t u_chg_hyst_mV,
                                       uint16_t t_chg_del_ms,
                                       int16_t  p_chg_W,
                                       int16_t  p_dischg_W);

/**
 * @brief Write CAN configuration (takes effect after device reset/save).
 * @param baudrate      Baud-rate code per datasheet §9.x
 * @param frame_format  0 = standard 11-bit, 1 = extended 29-bit
 */
HAL_StatusTypeDef DDL_CAN_Write_CONFIG(DDL4848_Handle_t *hdl,
                                        uint8_t baudrate,
                                        uint8_t frame_format);

/**
 * @brief Configure a CAN object for cyclic transmission.
 * @param can_id        Object CAN ID to transmit cyclically
 * @param cycle_time_ms Cycle period in ms
 */
HAL_StatusTypeDef DDL_CAN_Write_CYCLE(DDL4848_Handle_t *hdl,
                                       uint32_t can_id,
                                       uint16_t cycle_time_ms);

/**
 * @brief Remap a default CAN ID to a new address.
 * @param default_id  Original factory ID
 * @param new_id      Desired replacement ID
 */
HAL_StatusTypeDef DDL_CAN_Write_ID_MAP(DDL4848_Handle_t *hdl,
                                        uint32_t default_id,
                                        uint32_t new_id);

/**
 * @brief Reset all ID remappings to factory defaults.
 *        Automatically sends the required code 0x148A.
 */
HAL_StatusTypeDef DDL_CAN_Write_RESET_ID_MAP(DDL4848_Handle_t *hdl);

/**
 * @brief Activate sleep mode.
 * @param sleep_time_s  Sleep duration in seconds (10 s resolution).
 *                      Automatically appends the required code 0xFEDC.
 */
HAL_StatusTypeDef DDL_CAN_Write_SLEEP_MODE(DDL4848_Handle_t *hdl,
                                            uint16_t sleep_time_s);

/* ============================================================================
 * Bulk read
 * ========================================================================== */

/**
 * @brief Call all 9 read functions in sequence.
 *        Continues on individual failures; returns HAL_ERROR if any failed.
 *        Updates hdl->last_rx_tick on every successful individual read.
 */
HAL_StatusTypeDef DDL_CAN_Read_All(DDL4848_Handle_t *hdl);

#ifdef __cplusplus
}
#endif

#endif /* DDL4848_CAN_H */
