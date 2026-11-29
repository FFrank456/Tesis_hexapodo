#pragma once
/*
 * Prueba CAN paso a paso entre la maestra ESP32-S3 y una MOD_DRV.
 * El mismo codigo corre en las dos placas; solo cambia esta configuracion.
 */
#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"

typedef struct {
    const char *nombre;   /* texto que se imprime al arrancar */
    gpio_num_t pin_tx;    /* GPIO del ESP que va a CTX/TXD del transceptor */
    gpio_num_t pin_rx;    /* GPIO del ESP que viene de CRX/RXD del transceptor */
    bool es_maestra;      /* true en el ESP32-S3 */
    uint8_t pata_id;      /* 1..6: la pata responde a 0x100+id; la maestra le habla a ese id */
} prueba_can_cfg_t;

/* Arranca en modo ESCUCHA y atiende los comandos del monitor serie. No retorna. */
void prueba_can_ejecutar(const prueba_can_cfg_t *cfg);

/* Maestra: servicios del bus para robot_mov.c (secuencias). id = ID de pata, 1..6. */
bool maestra_bus_normal(void);
void maestra_latido(void);                          /* ESTADO a las patas armadas si toca (cada 100 ms) */
bool maestra_armada(int id);                        /* armada por la maestra y sin ID repetido */
bool maestra_leer(int id, float q[3]);              /* ESTADO ahora mismo: angulos de encoder (rad) */
/* Un punto SEGUIR. Devuelve 0 si la pata lo acepto (med = angulos medidos), 1 RECHAZADA
 * (*motivo = LEG_CAN_REASON_*), 2 DESARMADA, -1 sin respuesta. */
int maestra_seguir(int id, const float q[3], uint8_t ms, float med[3], uint8_t *motivo);
const char *maestra_motivo(uint8_t motivo);
