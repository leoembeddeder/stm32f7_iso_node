#include "can.h"
#include "app.h"
#include "syn_isotp.h"
#include "syn_uds.h"


extern CAN_HandleTypeDef hcan1;

static SYN_ISOTP_Link isotp_link;
static SYN_UDS_Server g_uds;

static uint8_t rx_buffer[512];
static uint8_t tx_buffer[512];

/* Register Data Identifiers (DIDs) */
static uint8_t g_vin_did[17] = "SYN1234567890ABCD";
static uint8_t g_battery_volts[2] = {0x00, 0x78}; /* 12.0 Volts */
static uint8_t g_Software_version[6] = "V1.0.0";  /* V1.0.0 */

static const uint8_t default_seed_16[16] = {0x12, 0x34, 0x56, 0x78, 0x90, 0xAB, 0xCD, 0xEF,
											0xFE, 0xDC, 0xBA, 0x98, 0x76, 0x54, 0x32, 0x10};


/////////////////////////////Default confication///////////////////////////////////////////////////
/* 1. Service 0x83 AccessTimingParameter Callback (#95) */
static bool on_access_timing(SYN_UDS_AccessTimingType timing_type, uint16_t *p2_max_ms,
                             uint16_t *p2_star_max_10ms, void *ctx)
{
    (void)ctx;
    switch (timing_type) {
    case SYN_UDS_TIMING_READ_EXTENDED:
    case SYN_UDS_TIMING_READ_ACTIVE:
        if (p2_max_ms != NULL) *p2_max_ms = 50U;
        if (p2_star_max_10ms != NULL) *p2_star_max_10ms = 500U;
        return true;
    case SYN_UDS_TIMING_SET_TO_DEFAULT:
        if (p2_max_ms != NULL) *p2_max_ms = 50U;
        if (p2_star_max_10ms != NULL) *p2_star_max_10ms = 500U;
        return true;
    case SYN_UDS_TIMING_SET_TO_GIVEN:
        return (p2_max_ms != NULL && *p2_max_ms >= 10U);
    default:
        return false;
    }
}

/* 2. Service 0x84 SecuredDataTransmission Callback (#101) */
static bool on_secured_data(const uint8_t *in_data, uint16_t in_len, uint8_t *out_buf,
                            uint16_t max_out_len, uint16_t *out_len, void *ctx)
{
    (void)ctx;
    if (in_len == 0 || max_out_len < in_len) {
        return false;
    }
    /* Basic payload decryption / processing */
    for (uint16_t i = 0; i < in_len; i++) {
        out_buf[i] = in_data[i] ^ 0xAA;
    }
    *out_len = in_len;
    return true;
}

/* 3. Service 0x31 RoutineControl Callback (#104) */
static bool on_routine_control(uint8_t subfunction, uint16_t routine_id, const uint8_t *in_data,
                               uint16_t in_len, uint8_t *out_buf, uint16_t max_out_len,
                               uint16_t *out_len, void *ctx)
{
    (void)in_data; (void)in_len; (void)ctx;
    if (routine_id == 0x0201) { /* Example #1-3: Wiring Harness Intermittent Test */
        if (subfunction == 0x01) { /* startRoutine */
            if (max_out_len < 1) return false;
            out_buf[0] = 0x32; /* routineStatusRecord: Started OK */
            *out_len = 1;
            return true;
        } else if (subfunction == 0x02) { /* stopRoutine */
            if (max_out_len < 1) return false;
            out_buf[0] = 0x30; /* routineStatusRecord: Stopped OK */
            *out_len = 1;
            return true;
        } else if (subfunction == 0x03) { /* requestRoutineResults */
            if (max_out_len < 2) return false;
            out_buf[0] = 0x30; /* routineStatusRecord: Test Finished */
            out_buf[1] = 0x33; /* Result code: All harness signals OK */
            *out_len = 2;
            return true;
        }
    } else if (routine_id == 0x0202) { /* Example #4: Transmission Gear Calibration */
        if (subfunction == 0x01) { /* startRoutine with routineControlOption */
            if (max_out_len < 1) return false;
            out_buf[0] = 0x00; /* Calibration started */
            *out_len = 1;
            return true;
        }
    }
    return false;
}

/* 4. Service 0x2F InputOutputControlByIdentifier Callback (#100) */
static bool on_io_control(uint16_t did, uint8_t control_opt, const uint8_t *in_data,
                          uint16_t in_len, uint8_t *out_buf, uint16_t max_out_len,
                          uint16_t *out_len, void *ctx)
{
    (void)ctx;
    if (did == 0x9B00) { /* Example #1: Air Inlet Door Position */
        if (control_opt == 0x03 && in_len >= 1 && max_out_len >= 2) { /* shortTermAdjustment */
            out_buf[0] = control_opt;
            out_buf[1] = in_data[0]; /* Apply requested door position % (e.g. 0x0A = 10%) */
            *out_len = 2;
            return true;
        } else if (control_opt == 0x00 && max_out_len >= 2) { /* returnControlToECU */
            out_buf[0] = control_opt;
            out_buf[1] = 0x50; /* ECU normal automatic mode (50%) */
            *out_len = 2;
            return true;
        } else if (control_opt == 0x01 && max_out_len >= 2) { /* resetToDefault */
            out_buf[0] = control_opt;
            out_buf[1] = 0x00; /* Default position 0% */
            *out_len = 2;
            return true;
        } else if (control_opt == 0x02 && max_out_len >= 2) { /* freezeCurrentState */
            out_buf[0] = control_opt;
            out_buf[1] = 0x1E; /* Frozen state 30% */
            *out_len = 2;
            return true;
        }
    } else if (did == 0x0155) { /* Example #2: EGR & IAC Composite Actuator Control */
        if (control_opt == 0x03 && in_len >= 5 && max_out_len >= 6) { /* shortTermAdjustment */
            out_buf[0] = control_opt;
            memcpy(&out_buf[1], in_data, 5); /* IAC Pintle, RPM, Pedal A/B, EGR Duty Cycle */
            *out_len = 6;
            return true;
        } else if (control_opt == 0x00 && max_out_len >= 6) { /* returnControlToECU */
            out_buf[0] = control_opt;
            out_buf[1] = 0x0A;
            out_buf[2] = 0x07;
            out_buf[3] = 0xD0;
            out_buf[4] = 0x11;
            out_buf[5] = 0x20;
            *out_len = 6;
            return true;
        }
    }
    return false;
}

/* 5. Service 0x87 LinkControl Callback (#103) */
static bool on_link_control(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                            uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len, void *ctx)
{
    (void)in_data; (void)in_len; (void)ctx;
    if (max_out_len < 1) return false;
    out_buf[0] = subfunction;
    *out_len = 1;

    if (subfunction == 0x01) { /* verifyModeTransitionWithFixedParameter (e.g. 0x05 = 115200 Baud) */
        return true;
    } else if (subfunction == 0x02) { /* verifyModeTransitionWithSpecificParameter (3-byte custom baud rate) */
        return true;
    } else if (subfunction == 0x03) { /* transitionMode: apply baud rate switch to hardware */
        return true;
    }
    return false;
}

/* 6. Service 0x86 ResponseOnEvent Callback (#102) */
static bool on_response_on_event(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                                 uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                                 void *ctx)
{
    (void)ctx;
    if (max_out_len < 2 + in_len) return false;
    out_buf[0] = 0x01; /* numberOfIdentifiedEvents = 1 */
    out_buf[1] = (in_len >= 1) ? in_data[0] : 0x02; /* eventWindowTime (e.g. 0x08 = 80s or 0x02 = infinite) */
    if (in_len > 1) {
        memcpy(&out_buf[2], &in_data[1], in_len - 1); /* Echo eventTypeRecord & serviceToRespondToRecord */
        *out_len = 1 + in_len;
    } else {
        *out_len = 2;
    }
    (void)subfunction;
    return true;
}

/* 7. Service 0x24 ReadScalingDataByIdentifier Callback (#97) */
static bool on_scaling_data(uint16_t did, uint8_t *out_buf, uint16_t max_out_len,
                            uint16_t *out_len, void *ctx)
{
    (void)ctx;
    if (did == 0xF190 && max_out_len >= 2) { /* Example #1: VIN (0xF190) ASCII scaling */
        out_buf[0] = 0x6F; /* ASCII, 15 data bytes */
        out_buf[1] = 0x62; /* ASCII, 2 data bytes */
        *out_len = 2;
        return true;
    } else if (did == 0x0105 && max_out_len >= 9) { /* Example #2: Vehicle Speed (0x0105) Formula */
        out_buf[0] = 0x01; /* Unsigned numeric, 1 data byte */
        out_buf[1] = 0x95; /* Formula, 5 data bytes */
        out_buf[2] = 0x00; /* FormulaIdentifier: C0 * x + C1 */
        out_buf[3] = 0xE0; /* C0 high byte (75 * 10^-2) */
        out_buf[4] = 0x4B; /* C0 low byte */
        out_buf[5] = 0x00; /* C1 high byte (30 * 10^0) */
        out_buf[6] = 0x1E; /* C1 low byte */
        out_buf[7] = 0xA1; /* Unit/Format, 1 data byte */
        out_buf[8] = 0x30; /* Unit ID: km/h */
        *out_len = 9;
        return true;
    } else if (did == 0x0967 && max_out_len >= 3) { /* Example #3: Bit-mapped record (0x0967) */
        out_buf[0] = 0x22; /* BitMappedReportedWithoutMask, 2 data bytes */
        out_buf[1] = 0x03; /* DataRecord#1 validity mask */
        out_buf[2] = 0x43; /* DataRecord#2 validity mask */
        *out_len = 3;
        return true;
    }
    return false;
}

/* 8. Service 0x2A ReadDataByPeriodicIdentifier Callback (#99) */
static bool on_periodic_data(uint8_t mode, const uint8_t *in_data, uint16_t in_len,
                             uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                             void *ctx)
{
    (void)ctx;
    if (mode == 0x04) { /* stopSending */
        *out_len = 0;
        return true;
    }
    /* Periodic transmission modes: 0x01 = Slow, 0x02 = Medium, 0x03 = Fast */
    if (mode >= 0x01 && mode <= 0x03 && in_len >= 1) {
        uint8_t pdid = in_data[0];
        if (pdid == 0xE3 && max_out_len >= 5) { /* Example #1: Periodic DID 0xE3 (Engine parameters) */
            out_buf[0] = 0xA6; /* Engine Coolant Temp (ECT) */
            out_buf[1] = 0x66; /* Throttle Position (TP) */
            out_buf[2] = 0x07; /* Engine Speed RPM high */
            out_buf[3] = 0x50; /* Engine Speed RPM low */
            out_buf[4] = 0x00; /* Vehicle Speed Sensor (VSS) */
            *out_len = 5;
            return true;
        } else if (pdid == 0x24 && max_out_len >= 5) { /* Example #2: Periodic DID 0x24 (Electrical/Pressure) */
            out_buf[0] = 0x78; /* Battery Positive Voltage */
            out_buf[1] = 0x64; /* Manifold Absolute Pressure (MAP) */
            out_buf[2] = 0x12; /* Mass Air Flow (MAF) */
            out_buf[3] = 0x60; /* Barometric Pressure */
            out_buf[4] = 0x32; /* Calculated Load */
            *out_len = 5;
            return true;
        }
    }
    *out_len = 0;
    return true;
}

/* 9. Service 0x2C DynamicallyDefineDataIdentifier Callback (#98) */
static bool on_dynamic_did(uint8_t subfunction, uint16_t dyn_did, const uint8_t *in_data,
                           uint16_t in_len, uint8_t *out_buf, uint16_t max_out_len,
                           uint16_t *out_len, void *ctx)
{
    (void)in_data; (void)in_len; (void)ctx;
    if (max_out_len < 3) return false;
    out_buf[0] = subfunction;
    out_buf[1] = (uint8_t)(dyn_did >> 8);
    out_buf[2] = (uint8_t)(dyn_did & 0xFF);
    *out_len = 3;

    if (subfunction == 0x01) { /* defineByIdentifier: DIDs 0x010A, 0x050B, 0x1234, 0x5678, 0x9ABC -> DDDDI 0xF301 */
        return (dyn_did == 0xF301 || dyn_did == 0xF302);
    } else if (subfunction == 0x02) { /* defineByMemoryAddress -> DDDDI 0xF302 */
        return (dyn_did == 0xF302);
    } else if (subfunction == 0x03) { /* clearDynamicallyDefinedDataIdentifier -> DDDDI 0xF303 */
        return (dyn_did == 0xF303 || dyn_did == 0xF301 || dyn_did == 0xF302);
    }
    return false;
}



/* Simulated Memory Region (RAM buffer at base address 0x20000000) */
#define RAM_BASE_ADDRESS  0x20000000U
#define RAM_BUFFER_SIZE   1024U
static uint8_t s_ram_buffer[RAM_BUFFER_SIZE];

/**
 * @brief Memory Read (0x23) and Write (0x3D) Callback Handler
 * @param is_write true for WriteMemoryByAddress (0x3D), false for ReadMemoryByAddress (0x23)
 * @param address Target memory address requested by client
 * @param size Byte count to read or write
 * @param data_buf Output buffer for read, or input buffer for write
 * @param ctx User context pointer
 * @return true to accept and send positive response, false to send NRC 0x22 (Conditions Not Correct)
 */
static bool my_memory_handler(bool is_write,
                               uint32_t address,
                               uint32_t size,
                               uint8_t *data_buf,
                               void *ctx)
{
    (void)ctx;

    /* Validate address range bounds */
    if (address < RAM_BASE_ADDRESS || (address + size) > (RAM_BASE_ADDRESS + RAM_BUFFER_SIZE)) {
        printf("Memory Error: Address 0x%08X (size %u) out of bounds!\n", address, size);
        return false; /* Returns NRC 0x22 (Conditions Not Correct) */
    }

    uint32_t offset = address - RAM_BASE_ADDRESS;

    if (is_write) {
        /* Service 0x3D (WriteMemoryByAddress): Copy incoming payload into RAM */
        memcpy(&s_ram_buffer[offset], data_buf, size);
        printf("Memory Write (0x3D): Wrote %u bytes to 0x%08X\n", size, address);
    } else {
        /* Service 0x23 (ReadMemoryByAddress): Copy requested RAM bytes into output buffer */
        memcpy(data_buf, &s_ram_buffer[offset], size);
        printf("Memory Read (0x23): Read %u bytes from 0x%08X\n", size, address);
    }

    return true; /* Send positive response */
}




/**
 * @brief UDS Service 0x23 (Read) & 0x3D (Write) Memory Handler for STM32F767 Flash & RAM
 */
static bool on_uds_memory_access(bool is_write, uint32_t address, uint32_t size,
                                 uint8_t *buffer, void *ctx)
{
    (void)ctx;

    /* RAM Range (0x20000000 - 0x20080000): Direct memcpy */
    if (address >= 0x20000000U && (address + size) <= 0x20080000U) {
        if (is_write) {
            memcpy((void *)address, buffer, size);
        } else {
            memcpy(buffer, (const void *)address, size);
        }
        return true;
    }

    /* STM32F767 Flash Range (0x08000000 - 0x08100000) */
    if (address >= 0x08000000U && (address + size) <= 0x08100000U) {
        if (is_write) {
            /* Erase Flash Sector if writing at sector boundary */
            uint32_t sector = get_stm32f767_sector(address);
            FLASH_EraseInitTypeDef erase_init = {
                .TypeErase = FLASH_TYPEERASE_SECTORS,
                .Sector = sector,
                .NbSectors = 1,
                .VoltageRange = FLASH_VOLTAGE_RANGE_3
            };
            uint32_t sector_error = 0;
            
            HAL_FLASH_Unlock();
            if (HAL_FLASHEx_Erase(&erase_init, &sector_error) != HAL_OK) {
                HAL_FLASH_Lock();
                return false;
            }
            HAL_FLASH_Lock();

            /* Write data using 32-bit Word Programming Mode */
            return (syn_port_flash_write_word(address, buffer, (size_t)size) == SYN_OK);
        } else {
            /* Read Flash Memory directly */
            memcpy(buffer, (const void *)address, size);
            return true;
        }
    }

    return false; /* Memory Address Out of Range */
}


static void on_ecu_reset(uint8_t reset_type, void *ctx)
{
    (void)ctx;
	switch(reset_type)
	{
		case SYN_UDS_RESET_HARD:
			printf("on hardReset\r\n");
    		NVIC_SystemReset(); /* Runs 50 ms after 0x51 frame is sent */
			break;
		case SYN_UDS_RESET_KEY_OFF_ON:
			printf("on keyOffOnReset\r\n");
    		NVIC_SystemReset(); /* Runs 50 ms after 0x51 frame is sent */
			break;
		case SYN_UDS_RESET_SOFT:
			printf("on softReset\r\n");
    		NVIC_SystemReset(); /* Runs 50 ms after 0x51 frame is sent */
			break;
		case SYN_UDS_RESET_ENABLE_RAPID_POWER_SHUTDOWN:
			printf("on enableRapidPowerShutDown\r\n");
    		NVIC_SystemReset(); /* Runs 50 ms after 0x51 frame is sent */
			break;
		case SYN_UDS_RESET_DISABLE_RAPID_POWER_SHUTDOWN:
			printf("on disableRapidPowerShutDown\r\n");
    		NVIC_SystemReset(); /* Runs 50 ms after 0x51 frame is sent */
			break;
		default:
        	NVIC_SystemReset();
        	break;
	}
}

/* Custom session transition guard callback */
static bool oem_session_transition_policy(SYN_UDS_Session from, SYN_UDS_Session to, void *ctx)
{
    (void)ctx;
    
    /* 1. Self-transitions (DEFAULT -> DEFAULT, PROGRAMMING -> PROGRAMMING, etc.) are allowed */
    if (from == to) {
        return true;
    }
    
    /* 2. Default Session cannot jump directly to Programming (must enter Extended first) */
    if (from == SYN_UDS_SESSION_DEFAULT && to == SYN_UDS_SESSION_PROGRAMMING) {
        return false;
    }
    
    /* 3. Programming Session cannot jump directly to Extended (must revert to Default first) */
    if (from == SYN_UDS_SESSION_PROGRAMMING && to == SYN_UDS_SESSION_EXTENDED) {
        return false;
    }
    
    return true; /* Allow all other session transitions */
}


static bool my_auth_handler(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                           uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                           void *ctx) 
{
	(void)ctx;
    switch (subfunction) 
	{
	    case 0x00: /* deAuthenticate */
	        *out_len = 0;
	        return true;
	    case 0x05: /* getChallenge */
	        /* Populate challenge bytes into out_buf */
	        out_buf[0] = 0xAA;
	        out_buf[1] = 0xBB;
	        *out_len = 2;
	        return true;
	    default:
	        return false;
    }
}



/* Option 2: Full Custom DTC Callback Engine for All 28 Subfunctions */
static bool my_custom_dtc_handler(uint8_t subfunction, const uint8_t *in_data, uint16_t in_len,
                                  uint8_t *out_buf, uint16_t max_out_len, uint16_t *out_len,
                                  void *ctx)
{
    SYN_UDS_Server *server = (SYN_UDS_Server *)ctx;
    uint16_t count = (server != NULL) ? server->dtc_count : 0U;

    switch (subfunction) {
    /* 0x01: reportNumberOfDTCByStatusMask */
    /* 0x11: reportNumberOfMirrorMemoryDTCByStatusMask */
    /* 0x12: reportNumberOfEmissionsOBDDTCByStatusMask */
    case SYN_UDS_DTC_REPORT_NUMBER_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_NUMBER_MIRROR_MEMORY_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_NUMBER_EMISSIONS_OBD_BY_STATUS_MASK: {
        if (max_out_len < 4) return false;
        uint8_t mask = (in_len >= 1) ? in_data[0] : 0xFFU;
        uint16_t match_cnt = 0;
        if (server != NULL) {
            for (uint8_t i = 0; i < server->dtc_count; i++) {
                if ((server->dtc_table[i].status & mask) != 0U) match_cnt++;
            }
        } else {
            match_cnt = count;
        }

        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK; /* 0xFF */
        out_buf[1] = SYN_UDS_DTC_FORMAT_ISO14229_1;        /* 0x00 */
        out_buf[2] = (uint8_t)(match_cnt >> 8);
        out_buf[3] = (uint8_t)(match_cnt & 0xFF);          /* Dynamic count from registered DTCs */
        *out_len = 4;
        return true;
    }

    /* 0x02: reportDTCByStatusMask */
    /* 0x0F: reportMirrorMemoryDTCByStatusMask */
    /* 0x13: reportEmissionsOBDDTCByStatusMask */
    case SYN_UDS_DTC_REPORT_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_MIRROR_MEMORY_BY_STATUS_MASK:
    case SYN_UDS_DTC_REPORT_EMISSIONS_OBD_BY_STATUS_MASK: {
        if (max_out_len < 3) return false;
        uint8_t mask = (in_len >= 1) ? in_data[0] : 0xFFU;
        uint16_t pos = 1;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK; /* 0xFF */

        if (server != NULL && server->dtc_count > 0) {
            for (uint8_t i = 0; i < server->dtc_count; i++) {
                if ((server->dtc_table[i].status & mask) != 0U) {
                    if (pos + 4 > max_out_len) break;
                    out_buf[pos] = (uint8_t)(server->dtc_table[i].dtc >> 16);
                    out_buf[pos + 1] = (uint8_t)(server->dtc_table[i].dtc >> 8);
                    out_buf[pos + 2] = (uint8_t)(server->dtc_table[i].dtc);
                    out_buf[pos + 3] = server->dtc_table[i].status;
                    pos += 4;
                }
            }
        } else {
            /* Fallback if table empty */
            if (pos + 4 <= max_out_len) {
                out_buf[1] = 0x12; out_buf[2] = 0x34; out_buf[3] = 0x56; out_buf[4] = 0x24;
                pos += 4;
            }
        }
        *out_len = pos;
        return true;
    }

    /* 0x03: reportDTCSnapshotIdentification */
    case SYN_UDS_DTC_REPORT_SNAPSHOT_IDENTIFICATION: {
        if (max_out_len < 4) return false;
        out_buf[0] = 0x12; out_buf[1] = 0x34; out_buf[2] = 0x56; out_buf[3] = 0x01; /* DTC 0x123456 rec #1 */
        *out_len = 4;
        return true;
    }

    /* 0x04: reportDTCSnapshotRecordByDTCNumber */
    case SYN_UDS_DTC_REPORT_SNAPSHOT_RECORD_BY_DTC: {
        if (max_out_len < 6) return false;
        uint8_t dtc_h = (in_len >= 1) ? in_data[0] : 0x12U;
        uint8_t dtc_m = (in_len >= 2) ? in_data[1] : 0x34U;
        uint8_t dtc_l = (in_len >= 3) ? in_data[2] : 0x56U;
        uint8_t rec_n = (in_len >= 4) ? in_data[3] : 0x01U;

        out_buf[0] = dtc_h; out_buf[1] = dtc_m; out_buf[2] = dtc_l; /* DTC */
        out_buf[3] = 0x24U;                                         /* DTC Status */
        out_buf[4] = rec_n;                                         /* Record Number */
        out_buf[5] = 0x00U;                                         /* Number of DIDs */
        *out_len = 6;
        return true;
    }

    /* 0x05: reportDTCStoredDataByRecordNumber */
    case SYN_UDS_DTC_REPORT_STORED_DATA_BY_RECORD_NUM: {
        if (max_out_len < 1) return false;
        out_buf[0] = (in_len >= 1) ? in_data[0] : 0x01U;
        *out_len = 1;
        return true;
    }

    /* 0x06: reportDTCExtDataRecordByDTCNumber */
    /* 0x10: reportMirrorMemoryDTCExtDataRecordByDTCNumber */
    case SYN_UDS_DTC_REPORT_EXT_DATA_RECORD_BY_DTC:
    case SYN_UDS_DTC_REPORT_MIRROR_MEMORY_EXT_DATA: {
        if (max_out_len < 6) return false;
        uint8_t dtc_h = (in_len >= 1) ? in_data[0] : 0x12U;
        uint8_t dtc_m = (in_len >= 2) ? in_data[1] : 0x34U;
        uint8_t dtc_l = (in_len >= 3) ? in_data[2] : 0x56U;
        uint8_t rec_n = (in_len >= 4) ? in_data[3] : 0x01U;

        out_buf[0] = dtc_h; out_buf[1] = dtc_m; out_buf[2] = dtc_l;
        out_buf[3] = 0x24U; out_buf[4] = rec_n; out_buf[5] = 0x01U;
        *out_len = 6;
        return true;
    }

    /* 0x07: reportNumberOfDTCBySeverityMaskRecord */
    case SYN_UDS_DTC_REPORT_NUMBER_BY_SEVERITY_MASK: {
        if (max_out_len < 4) return false;
        uint8_t sev_mask = (in_len >= 1) ? in_data[0] : 0xFFU;
        uint8_t stat_mask = (in_len >= 2) ? in_data[1] : 0xFFU;
        uint16_t match_cnt = 0;
        if (server != NULL) {
            for (uint8_t i = 0; i < server->dtc_count; i++) {
                if (((server->dtc_table[i].severity & sev_mask) != 0U) &&
                    ((server->dtc_table[i].status & stat_mask) != 0U)) match_cnt++;
            }
        } else {
            match_cnt = count;
        }

        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = SYN_UDS_DTC_FORMAT_ISO14229_1;
        out_buf[2] = (uint8_t)(match_cnt >> 8);
        out_buf[3] = (uint8_t)(match_cnt & 0xFF);
        *out_len = 4;
        return true;
    }

    /* 0x08: reportDTCBySeverityMaskRecord */
    case SYN_UDS_DTC_REPORT_BY_SEVERITY_MASK: {
        if (max_out_len < 7) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = 0x20U; out_buf[2] = 0x00U;
        out_buf[3] = 0x12U; out_buf[4] = 0x34U; out_buf[5] = 0x56U; out_buf[6] = 0x24U;
        *out_len = 7;
        return true;
    }

    /* 0x09: reportSeverityInformationOfDTC */
    case SYN_UDS_DTC_REPORT_SEVERITY_INFO: {
        if (max_out_len < 6) return false;
        uint8_t dtc_h = (in_len >= 1) ? in_data[0] : 0x12U;
        uint8_t dtc_m = (in_len >= 2) ? in_data[1] : 0x34U;
        uint8_t dtc_l = (in_len >= 3) ? in_data[2] : 0x56U;

        out_buf[0] = 0x20U; out_buf[1] = 0x00U;
        out_buf[2] = dtc_h; out_buf[3] = dtc_m; out_buf[4] = dtc_l;
        out_buf[5] = 0x24U;
        *out_len = 6;
        return true;
    }

    /* 0x0A: reportSupportedDTC */
    /* 0x15: reportDTCWithPermanentStatus */
    case SYN_UDS_DTC_REPORT_SUPPORTED:
    case SYN_UDS_DTC_REPORT_WITH_PERMANENT_STATUS: {
        if (max_out_len < 1) return false;
        uint16_t pos = 1;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;

        if (server != NULL && server->dtc_count > 0) {
            for (uint8_t i = 0; i < server->dtc_count; i++) {
                if (pos + 4 > max_out_len) break;
                out_buf[pos] = (uint8_t)(server->dtc_table[i].dtc >> 16);
                out_buf[pos + 1] = (uint8_t)(server->dtc_table[i].dtc >> 8);
                out_buf[pos + 2] = (uint8_t)(server->dtc_table[i].dtc);
                out_buf[pos + 3] = server->dtc_table[i].status;
                pos += 4;
            }
        } else {
            if (pos + 4 <= max_out_len) {
                out_buf[1] = 0x12; out_buf[2] = 0x34; out_buf[3] = 0x56; out_buf[4] = 0x24;
                pos += 4;
            }
        }
        *out_len = pos;
        return true;
    }

    /* 0x0B: reportFirstTestFailedDTC */
    /* 0x0C: reportFirstConfirmedDTC */
    /* 0x0D: reportMostRecentTestFailedDTC */
    /* 0x0E: reportMostRecentConfirmedDTC */
    case SYN_UDS_DTC_REPORT_FIRST_TEST_FAILED:
    case SYN_UDS_DTC_REPORT_FIRST_CONFIRMED:
    case SYN_UDS_DTC_REPORT_MOST_RECENT_TEST_FAILED:
    case SYN_UDS_DTC_REPORT_MOST_RECENT_CONFIRMED: {
        if (max_out_len < 5) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = 0x12U; out_buf[2] = 0x34U; out_buf[3] = 0x56U; out_buf[4] = 0x24U;
        *out_len = 5;
        return true;
    }

    /* 0x14: reportDTCFaultDetectionCounter */
    case SYN_UDS_DTC_REPORT_FAULT_DETECTION_COUNTER: {
        if (max_out_len < 4) return false;
        out_buf[0] = 0x12U; out_buf[1] = 0x34U; out_buf[2] = 0x56U; out_buf[3] = 0x10U;
        *out_len = 4;
        return true;
    }

    /* 0x16: reportDTCExtDataRecordByRecordNumber */
    case SYN_UDS_DTC_REPORT_EXT_DATA_RECORD_BY_RECORD_NUM: {
        if (max_out_len < 1) return false;
        out_buf[0] = (in_len >= 1) ? in_data[0] : 0x01U;
        *out_len = 1;
        return true;
    }

    /* 0x17: reportUserDefMemoryDTCByStatusMask */
    case SYN_UDS_DTC_REPORT_USER_DEF_MEMORY_BY_STATUS_MASK: {
        if (max_out_len < 2) return false;
        uint8_t mem_sel = (in_len >= 2) ? in_data[1] : 0x01U;
        out_buf[0] = mem_sel;
        out_buf[1] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        *out_len = 2;
        return true;
    }

    /* 0x18: reportUserDefMemoryDTCSnapshotRecordByDTCNumber */
    /* 0x19: reportUserDefMemoryDTCExtDataRecordByDTCNumber */
    case SYN_UDS_DTC_REPORT_USER_DEF_MEMORY_SNAPSHOT_BY_DTC:
    case SYN_UDS_DTC_REPORT_USER_DEF_MEMORY_EXT_DATA_BY_DTC: {
        if (max_out_len < 5) return false;
        uint8_t dtc_h = (in_len >= 1) ? in_data[0] : 0x12U;
        uint8_t dtc_m = (in_len >= 2) ? in_data[1] : 0x34U;
        uint8_t dtc_l = (in_len >= 3) ? in_data[2] : 0x56U;
        uint8_t mem_sel = (in_len >= 5) ? in_data[4] : 0x01U;

        out_buf[0] = mem_sel;
        out_buf[1] = dtc_h; out_buf[2] = dtc_m; out_buf[3] = dtc_l;
        out_buf[4] = 0x24U;
        *out_len = 5;
        return true;
    }

    /* 0x42: reportWWHOBDDTCByMaskRecord */
    case SYN_UDS_DTC_REPORT_WWH_OBD_BY_MASK_RECORD: {
        if (max_out_len < 2) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = (in_len >= 5) ? in_data[4] : 0x01U;
        *out_len = 2;
        return true;
    }

    /* 0x55: reportWWHOBDDTCWithPermanentStatus */
    case SYN_UDS_DTC_REPORT_WWH_OBD_WITH_PERMANENT_STATUS: {
        if (max_out_len < 5) return false;
        out_buf[0] = SYN_UDS_DTC_STATUS_AVAILABILITY_MASK;
        out_buf[1] = 0x12U; out_buf[2] = 0x34U; out_buf[3] = 0x56U; out_buf[4] = 0x24U;
        *out_len = 5;
        return true;
    }

    default:
        return false;
    }
}



/* Define the CommunicationControl (0x28) Callback Handler */
static bool my_comm_control_callback(SYN_UDS_CommControlType control_type,
                                      uint8_t comm_type,
                                      void *ctx)
{
    (void)ctx;

    printf("CommunicationControl Request Received: Subfunction=0x%02X, CommunicationType=0x%02X\n",
           control_type, comm_type);

    /*
     * CommunicationType Bitmask (ISO 14229-1 Table 57):
     * Bit 0..1: Normal Communication Messages (0x01 = normalCommunicationMessages)
     * Bit 2..3: Network Management Communication (0x02 = networkManagementCommunicationMessages)
     */

    switch (control_type) {
    case SYN_UDS_COMM_ENABLE_RX_AND_TX: /* Subfunction 0x00 */
        printf("Enabling Rx and Tx for CommunicationType 0x%02X\n", comm_type);
        /* Enable CAN Rx/Tx processing in application/driver */
        break;

    case SYN_UDS_COMM_ENABLE_RX_DISABLE_TX: /* Subfunction 0x01 */
        printf("Enabling Rx, Disabling Tx for CommunicationType 0x%02X\n", comm_type);
        /* Disable non-diagnostic CAN transmission */
        break;

    case SYN_UDS_COMM_DISABLE_RX_ENABLE_TX: /* Subfunction 0x02 */
        printf("Disabling Rx, Enabling Tx for CommunicationType 0x%02X\n", comm_type);
        /* Disable non-diagnostic CAN reception */
        break;

    case SYN_UDS_COMM_DISABLE_RX_AND_TX: /* Subfunction 0x03 */
        printf("Disabling Rx and Tx for CommunicationType 0x%02X\n", comm_type);
        /* Disable normal application CAN messages */
        break;

    case SYN_UDS_COMM_ENABLE_RX_TX_ENHANCED: /* Subfunction 0x04 */
    case SYN_UDS_COMM_ENABLE_RX_ENHANCED:    /* Subfunction 0x05 */
        printf("Enhanced CommunicationControl Subfunction 0x%02X\n", control_type);
        break;

    default:
        return false; /* Return false to reject request with NRC 0x22 (Conditions Not Correct) */
    }

    return true; /* Return true to send positive response (0x68 sub) */
}

/* Global DTC update flag (true = DTC updates ON, false = DTC updates OFF) */
static bool dtc_update_enabled = true;

/**
 * @brief UDS ControlDTCSetting (0x85) Handler
 * @param sub_function Subfunction byte (0x01 = DTC ON, 0x02 = DTC OFF)
 */
void uds_control_dtc_setting(uint8_t sub_function)
{
    /* 1. Verify if subfunction is valid according to ISO 14229-1 (0x01 = ON, 0x02 = OFF) */
    if (sub_function != 0x01U && sub_function != 0x02U) {
        printf("ControlDTCSetting Error: Subfunction 0x%02X not supported!\n", sub_function);
        return;
    }

    /* 2. Process Subfunction */
    if (sub_function == 0x01U) { /* DTCSettingType = ON */
        dtc_update_enabled = true;
        printf("ControlDTCSetting (0x85): DTC Updates ENABLED (ON)\n");
    } else if (sub_function == 0x02U) { /* DTCSettingType = OFF */
        dtc_update_enabled = false;
        printf("ControlDTCSetting (0x85): DTC Updates DISABLED (OFF)\n");
    }
}


/**
 * @brief Example function to record DTC fault (respects dtc_update_enabled state)
 */
void record_dtc_fault(uint32_t dtc_code, uint8_t status_byte)
{
    if (!dtc_update_enabled) {
        /* ControlDTCSetting is OFF: do not record or update DTC fault state */
        printf("DTC 0x%06X fault ignored (dtc_update_enabled = false)\n", dtc_code);
        return;
    }

    /* Process and store DTC fault when DTC setting is ON */
    printf("DTC 0x%06X logged with status 0x%02X\n", dtc_code, status_byte);
}



#if 0
		uint32_t dtc_val;
		if (syn_uds_dtc_from_str("B111717", &dtc_val)) //parses "B111717" to 0x911717U
		{
			//syn_uds_register_dtc(&g_uds, dtc_val, 0x09U, 0x00U);
			printf("dtc_val :0x%04x\r\n",dtc_val);
		}
		
		char buf[8];
		syn_uds_dtc_to_str(0x911717U, buf, sizeof(buf));//formats 0x911717U to "B111717"
		/* formatted is now "B111717" */
#endif


/**< set uds did */
void syn_uds_set_did(void)
{
    /* Register Data Identifiers (DIDs) */
    syn_uds_register_did(&g_uds, 0xF190U, g_vin_did, sizeof(g_vin_did), true); /* VIN (RO) */
    syn_uds_register_did(&g_uds, 0x0100U, g_battery_volts, sizeof(g_battery_volts),true); /* Batt Volts (RW) */
	syn_uds_register_did(&g_uds, 0xF180U, g_Software_version, sizeof(g_Software_version),true);/* Software version (RW) */
}


void isotp_app_init(void)
{
    CAN_Filter_Config();

    /* Rx CAN ID: 0x7E0 (tester request), Tx CAN ID: 0x7E8 (ECU response) */
    syn_isotp_init(&isotp_link, 0x7E0, 0x7E8,
                   rx_buffer, sizeof(rx_buffer),
                   tx_buffer, sizeof(tx_buffer));

    syn_isotp_set_timeouts(&isotp_link, 1000, 1000);
	syn_isotp_set_fc_params(&isotp_link, 8, 0);

    syn_uds_init(&g_uds);
	/* Register 0x10 session handler during initialization */
	syn_uds_set_session_transition_handler(&g_uds, oem_session_transition_policy, NULL);
    /* Register 0x11 ECU reset handler (50ms post-TX wait window) */
    syn_uds_set_reset_handler(&g_uds, on_ecu_reset, NULL);
    syn_uds_set_reset_wait_ms(&g_uds, 50);

	/* 0x27 Register security handler during initialization */
	syn_uds_enable_aes128_security(&g_uds, default_seed_16);
	/* Register CommunicationControl (0x28) Handler */
	syn_uds_register_comm_control(&g_uds, my_comm_control_callback, NULL);
	/* 0x29 Register auth handler during initialization */
	syn_uds_register_auth_handler(&g_uds, my_auth_handler, NULL);
	/* Register the 0x83 AccessTimingParameter callback handler */
    syn_uds_register_access_timing(&g_uds, on_access_timing, NULL);
    syn_uds_register_secured_data(&g_uds, on_secured_data, NULL);
    syn_uds_register_routine_control(&g_uds, on_routine_control, NULL);
    syn_uds_register_io_control(&g_uds, on_io_control, NULL);
    syn_uds_register_link_control(&g_uds, on_link_control, NULL);
    syn_uds_register_roe_handler(&g_uds, on_response_on_event, NULL);
    syn_uds_register_scaling_data_handler(&g_uds, on_scaling_data, NULL);
    syn_uds_register_periodic_data_handler(&g_uds, on_periodic_data, NULL);
    syn_uds_register_dynamic_did_handler(&g_uds, on_dynamic_did, NULL);


	/**< uds (0x23)Memory Read/Write (0x3D) services */
	g_uds.security_state = SYN_UDS_SECURITY_UNLOCKED;
	/* Register Memory Callback for 0x23 (Read) and 0x3D (Write) */
    syn_uds_register_memory_handler(&g_uds, on_uds_memory_access, NULL);

	
	/* 0x22 Register Data Identifiers (DIDs) */
	syn_uds_set_did();
	/* 0x14 (ClearDTC) & 0x19 (ReadDTCInformation) */
	syn_uds_set_dtc(&g_uds);
	syn_uds_register_dtc_handler(&g_uds, my_custom_dtc_handler, &g_uds);
	
	/**< set uds services session and sercurity mask */
	syn_uds_service_session_security();

}


/**< set uds services session and sercurity mask */
void syn_uds_service_session_security(void)
{
	/**< 0x10 DiagnosticSessionControl */
	syn_uds_set_service_session_mask(&g_uds, 0x10, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x10, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x11 ECUReset */
	syn_uds_set_service_session_mask(&g_uds, 0x11, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x11, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x14 ClearDiagnosticInformation */
	syn_uds_set_service_session_mask(&g_uds, 0x14, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x14, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x19 ReadDTCInformation */
	syn_uds_set_service_session_mask(&g_uds, 0x19, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x19, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x22 ReadDataByIdentifier */
	syn_uds_set_service_session_mask(&g_uds, 0x22, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x22, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x23 ReadMemoryByAddress */
	syn_uds_set_service_session_mask(&g_uds, 0x23, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x23, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x24 ReadScalingDataByIdentifier */
	syn_uds_set_service_session_mask(&g_uds, 0x24, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x24, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x27 SecurityAccess */
	syn_uds_set_service_session_mask(&g_uds, 0x27, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x27, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x28 CommunicationControl */
	syn_uds_set_service_session_mask(&g_uds, 0x28, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x28, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x29 Authentication */
	syn_uds_set_service_session_mask(&g_uds, 0x29, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x29, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x2A ReadDataByPeriodicIdentifier */
	syn_uds_set_service_session_mask(&g_uds, 0x2A, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x2A, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x2C DynamicallyDefineDataIdentifier */
	syn_uds_set_service_session_mask(&g_uds, 0x2C, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x2C, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x2E WriteDataByIdentifier */
	syn_uds_set_service_session_mask(&g_uds, 0x2E, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x2E, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x2F InputOutputControlByIdentifier */
	syn_uds_set_service_session_mask(&g_uds, 0x2F, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x2F, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x31 RoutineControl */
	syn_uds_set_service_session_mask(&g_uds, 0x31, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x31, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x34 RequestDownload */
	syn_uds_set_service_session_mask(&g_uds, 0x34, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x34, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x35 RequestUpload */
	syn_uds_set_service_session_mask(&g_uds, 0x35, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x35, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x36 TransferData */
	syn_uds_set_service_session_mask(&g_uds, 0x36, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x36, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x37 RequestTransferExit */
	syn_uds_set_service_session_mask(&g_uds, 0x37, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x37, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x38 RequestFileTransfer */
	syn_uds_set_service_session_mask(&g_uds, 0x38, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x38, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x3D WriteMemoryByAddress */
	syn_uds_set_service_session_mask(&g_uds, 0x3D, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x3D, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x3E TesterPresent */
	syn_uds_set_service_session_mask(&g_uds, 0x3E, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x3E, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x83 AccessTimingParameter */
	syn_uds_set_service_session_mask(&g_uds, 0x83, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x83, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x84 SecuredDataTransmission */
	syn_uds_set_service_session_mask(&g_uds, 0x84, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x84, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x85 ControlDTCSetting */
	syn_uds_set_service_session_mask(&g_uds, 0x85, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x85, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x86 ResponseOnEvent */
	syn_uds_set_service_session_mask(&g_uds, 0x86, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x86, SYN_UDS_SECURITY_MASK_ALL);
	/**< 0x87 LinkControl */
	syn_uds_set_service_session_mask(&g_uds, 0x87, SYN_UDS_SESSION_MASK_ALL);
	syn_uds_set_service_security_mask(&g_uds, 0x87, SYN_UDS_SECURITY_MASK_ALL);
}

void isotp_app_loop(uint32_t dt_ms)
{
    syn_isotp_step(&isotp_link, dt_ms);
    syn_uds_tick(&g_uds, dt_ms);

    /* 1. Process incoming ISO-TP diagnostic requests */
    uint8_t payload[256];
	SYN_UDS_AddrMode addr_mode;
    ssize_t len = syn_isotp_receive(&isotp_link, payload, sizeof(payload));
    if (len > 0) {
        uint8_t resp_buf[256];
        uint16_t resp_len = 0;
		if (isotp_link.rx_id == 0x7DF || isotp_link.rx_id == 0x7FF) 
		{
			/* Functional / Broadcast addressing */
			addr_mode = SYN_UDS_ADDR_FUNCTIONAL;
		} 
		else 
		{
			/* Physical point-to-point addressing (0x7E0, etc.) */
			addr_mode = SYN_UDS_ADDR_PHYSICAL;
		}

        if (syn_uds_process_request(&g_uds, payload, (uint16_t)len, resp_buf, sizeof(resp_buf), &resp_len, addr_mode)) 
        {
            syn_isotp_send(&isotp_link, resp_buf, resp_len);
        }
    }

    /* 2. Drain pending ISO-TP frames non-blocking (only pop if mailbox available) */
    SYN_CAN_Frame tx_frame;
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0 &&
           syn_isotp_get_tx_frame(&isotp_link, &tx_frame)) {
        CAN_TxHeaderTypeDef tx_hdr = {0};
        tx_hdr.StdId = tx_frame.id;
        tx_hdr.IDE   = CAN_ID_STD;
        tx_hdr.RTR   = CAN_RTR_DATA;
        tx_hdr.DLC   = tx_frame.dlc;

        uint32_t tx_mailbox;
        HAL_CAN_AddTxMessage(&hcan1, &tx_hdr, tx_frame.data, &tx_mailbox);
    }
}



void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef can1_filter = {0};
    can1_filter.FilterBank           = 0;
    can1_filter.FilterMode           = CAN_FILTERMODE_IDMASK;
    can1_filter.FilterScale          = CAN_FILTERSCALE_32BIT;
    can1_filter.FilterIdHigh         = 0x0000;
    can1_filter.FilterIdLow          = 0x0000;
    can1_filter.FilterMaskIdHigh     = 0x0000;
    can1_filter.FilterMaskIdLow      = 0x0000;
    can1_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    can1_filter.FilterActivation     = ENABLE;
    can1_filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan1, &can1_filter) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_Start(&hcan1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }
}

/**
 * @brief STM32 HAL CAN Rx FIFO 0 Interrupt Callback.
 *
 * Invoked by STM32 HAL whenever a raw CAN frame arrives on FIFO 0.
 * Ingests raw frame into SyntropicOS ISO-TP engine.
 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance == CAN1) {
        CAN_RxHeaderTypeDef rx_hdr;
        SYN_CAN_Frame frame;

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_hdr, frame.data) == HAL_OK) {
            frame.id  = (rx_hdr.IDE == CAN_ID_STD) ? rx_hdr.StdId : rx_hdr.ExtId;
            frame.dlc = (uint8_t)rx_hdr.DLC;
#if defined(SYN_USE_CAN_FD) && SYN_USE_CAN_FD
            frame.is_fd = false;
#endif
            /* Feed frame into ISO-TP state machine */
            syn_isotp_process_rx_frame(&isotp_link, &frame);
        }
    }
}


