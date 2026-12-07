#ifndef GPS_SERVICE_H
#define GPS_SERVICE_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/* Estado diagnostico compartido con la CLI. */
typedef struct
{
    uint32_t rmc_sentences;
    uint32_t gga_sentences;
    uint32_t checksum_errors;
    uint32_t malformed_sentences;
    uint32_t telemetry_dropped;
    bool has_fix;
    int32_t latitude_e7;
    int32_t longitude_e7;
    int32_t speed_centi_kmh;
    int32_t course_centi_deg;
    uint8_t satellites;
    int32_t hdop_centi;
    int64_t last_timestamp_us;
    char utc_time[16];
    char utc_date[8];
} GPS_Status_t;

/* Inicializa UART2 y arranca la tarea GNSS no bloqueante. */
esp_err_t GPS_ServiceStart(void);

/* Copia atomica-logica del ultimo estado GPS para diagnostico. */
void GPS_ServiceGetStatus(GPS_Status_t *status);

#endif
