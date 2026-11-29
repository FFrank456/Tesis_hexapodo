#pragma once
#include <stdbool.h>

/* Secuencias de posturas del cuerpo (fase 2): SI mueven las patas armadas, con la
 * orden CAN SEGUIR. robot_mov_comando lee sus argumentos con strtok(NULL, " ,"). */
bool robot_mov_comando(const char *palabra);
void robot_mov_tick(void);
void robot_mov_ayuda(void);
bool robot_mov_activa(void);               /* hay una secuencia real en marcha */
void robot_mov_parar(const char *motivo);  /* PARO o desarmar: deja de mandar puntos */
