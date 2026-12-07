#ifndef TRIP_BUTTON_H
#define TRIP_BUTTON_H

#include <stdbool.h>
#include "esp_err.h"

/* Inicializa el pulsador fisico y su tarea de antirrebote. */
esp_err_t TripButton_ServiceStart(void);

/* Sincroniza el estado desde la CLI o la aplicacion PC. */
void TripButton_SetActive(bool active, const char *source);

/* Alterna el estado de forma atomica; usado por el pulsador fisico. */
void TripButton_Toggle(void);

bool TripButton_IsActive(void);

#endif
