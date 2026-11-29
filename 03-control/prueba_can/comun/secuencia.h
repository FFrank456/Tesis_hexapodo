#pragma once
/*
 * Secuencias suaves de posturas del cuerpo (Unidad 2, fase 2). Calculo puro: no usa CAN.
 *
 * Una secuencia es una lista de poses clave del cuerpo. Los pies quedan fijos en el
 * suelo, sobre el circulo de radio "radio" alrededor de cada J0 (la postura de
 * robot.c), y el cuerpo se traslada y gira entre una pose y la siguiente con un
 * perfil de jerk minimo: velocidad y aceleracion nulas en cada pose clave, sin saltos.
 * Cada punto de la trayectoria pasa por la cinematica inversa de robot.c.
 *
 * Antes de la primera pose hay un tramo inicial en el espacio articular: de los
 * angulos que tiene cada pata ahora (encoder) a los de la primera pose, tambien con
 * jerk minimo. Su duracion sale de la mayor distancia articular (SEC_VINI de pico).
 *
 * Unidades: s, mm, rad. Marco del cuerpo el de robot.h. Los angulos q van en arreglos
 * planos de 18: q[pos*3 + j], pos = 0..5 (patas 1..6), j = coxa, femur, tibia, y son
 * los del encoder de CADA pata (con su signo, robot_signo): los que se le mandan.
 */
#include "robot.h"

#define SEC_MAX 24              /* poses clave */
#define SEC_HZ 50.0f            /* puntos por segundo que se mandan a las patas */
#define SEC_VMAX 1.0f           /* rad/s: velocidad articular maxima de toda la secuencia */
#define SEC_VINI 0.35f          /* rad/s: pico del tramo inicial */
#define SEC_TINI_MIN 2.0f       /* s: duracion minima del tramo inicial */

/* Motivo de rechazo: los de robot.h y este. */
enum { SEC_VELOCIDAD = ROBOT_CHOQUE + 1, SEC_VACIA };

typedef struct {
    float t;                    /* s para llegar a esta pose desde la anterior */
    float x, y, alt;            /* centro del cuerpo: adelante, lado 1-2-3, altura de J0 sobre el suelo (mm) */
    float roll, pitch, yaw;     /* rad: alabeo (+ baja el lado 4-5-6), cabeceo (+ baja el frente), giro (+ antihorario) */
} sec_pose_t;

typedef struct {
    int n;
    sec_pose_t k[SEC_MAX];
    float radio;                /* mm: J0 -> pie en planta, como robot_cfg_t.radio */
    float t_ini;                /* s: tramo inicial, articular */
    float q_ini[18];            /* encoder al empezar (ya recortado al rango del CAN) */
    float q_k0[18];             /* encoder en la primera pose */
    float recorte;              /* rad: lo que hubo que recortar de q_ini (0 = nada) */
    /* Se llama cada pocos puntos durante sec_validar (puede ser NULL). La maestra la usa
     * para seguir mandando el latido: validar tarda mas de 0,5 s y, sin latido, las patas
     * armadas se sueltan solas. */
    void (*espera)(void);
} sec_t;

typedef struct {
    int motivo;
    int pos;                    /* -1 si no es de una pata */
    float t;                    /* s donde falla */
    float dur;                  /* s: duracion total */
    float vmax;                 /* rad/s: velocidad articular maxima */
    float sep;                  /* mm: separacion minima entre patas vecinas */
    float margen;               /* mm: margen de estabilidad minimo (tras el tramo inicial) */
} sec_val_t;

float sec_suave(float u);                                   /* jerk minimo: 0..1 -> 0..1 */
int  sec_agregar(sec_t *s, float t, float x, float y, float alt, float roll_g, float pitch_g, float yaw_g);
void sec_demo(sec_t *s, float alt);                         /* levantarse, subir/bajar, alabeo, cabeceo, giro, traslacion, sentarse */
float sec_duracion(const sec_t *s);
void sec_pose(const sec_t *s, float t, sec_pose_t *b);      /* pose del cuerpo en t (t >= t_ini) */
void sec_pie(const sec_t *s, const sec_pose_t *b, int pos, float pie[3]);   /* pie en el marco del cuerpo */
int  sec_preparar(sec_t *s, const float q_ini[18], int conocidas);         /* bit pos de conocidas: q_ini real */
int  sec_eval(const sec_t *s, float t, float q[18], float pie[18]);
int  sec_validar(const sec_t *s, sec_val_t *v);
