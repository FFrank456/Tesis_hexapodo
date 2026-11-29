/*
 * Fase 2 de la maestra: secuencias suaves de posturas del cuerpo en las patas reales.
 * La trayectoria la calcula secuencia.c; aqui se manda a las patas armadas con la orden
 * CAN SEGUIR, SEC_HZ veces por segundo, y se vigila el seguimiento.
 *
 * Salida para la interfaz (robot_dashboard.html):
 *   SECK,i,t,x,y,alt,roll,pitch,yaw          una pose clave (s, mm, grados)
 *   SEC,LISTA,n
 *   SEC,VALIDA,dur,vmax,sep,margen,t_ini,recorte | SEC,RECHAZADA,motivo,id,t
 *   SEC,CORRE|SIM,t,dur,n_patas               10 por segundo
 *   SIMP,pos,1,avance_pct,q0,q1,q2,x,y,z      la consigna de cada pata (como en robot_sim.c)
 *   SEC,FIN,t | SEC,ABORTADA,motivo,id,t | SEC,DETENIDA,motivo
 *   SECR,id,emax_c,emax_f,emax_t,erms_c,erms_f,erms_t,puntos   error de seguimiento (mrad)
 */
#include "robot_mov.h"
#include "prueba_can.h"
#include "robot_sim.h"
#include "secuencia.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_timer.h"

#define PERIODO_US ((int64_t)(1e6f / SEC_HZ))
#define PRINT_US 100000
/* Corte por error de seguimiento: APAGADO por defecto desde el 27-nov (lo pidio el
 * usuario: con el stick-slip la pata 4 se atrasaba y abortaba la secuencia). Con
 * "sec error <rad>" se vuelve a encender: aborta si una articulacion pasa ese error
 * durante mas de ERR_MAX_US seguidos. Apagado solo avisa (una vez por pata). */
static float s_err_max_rad = 0.0f;
#define ERR_MAX_US 1000000
#define FALLOS_MAX 3           /* puntos sin respuesta seguidos */
#define GRADO_M 0.01745329f

typedef enum { MOV_LIBRE = 0, MOV_SIM, MOV_CORRE } mov_t;

static sec_t s_sec;
static mov_t s_mov;
static int64_t s_t0, s_ultimo_tx, s_ultimo_print;
static int s_activas;                      /* bit pos: la pata recibe puntos */
static int s_fallos[ROBOT_PATAS];
static int64_t s_err_desde[ROBOT_PATAS];
static float s_emax[ROBOT_PATAS][3];
static double s_esum[ROBOT_PATAS][3];
static uint32_t s_npts[ROBOT_PATAS];
static float s_q[18], s_pie[18];

static const char *const k_motivo[] = {"OK", "inalcanzable", "limite_coxa", "limite_femur", "limite_tibia",
                                       "inestable", "parametros", "choque_entre_patas", "velocidad", "sin_poses"};

bool robot_mov_activa(void) { return s_mov == MOV_CORRE; }

static bool num(float *v)
{
    char *t = strtok(NULL, " ,"), *fin = NULL;
    if (!t) return false;
    *v = strtof(t, &fin);
    return fin != t && *fin == '\0' && isfinite(*v);
}

static void listar(void)
{
    for (int i = 0; i < s_sec.n; i++) {
        const sec_pose_t *k = &s_sec.k[i];
        printf("SECK,%d,%.2f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f\n", i + 1, k->t, k->x, k->y, k->alt,
               k->roll / GRADO_M, k->pitch / GRADO_M, k->yaw / GRADO_M);
    }
    printf("SEC,LISTA,%d\n", s_sec.n);
}

static void resumen(void)
{
    for (int pos = 0; pos < ROBOT_PATAS; pos++) {
        if (!((s_activas >> pos) & 1) || !s_npts[pos]) continue;
        printf("SECR,%d", robot_sim_mapa(pos));
        for (int j = 0; j < 3; j++) printf(",%ld", lroundf(s_emax[pos][j] * 1000));
        for (int j = 0; j < 3; j++) printf(",%ld", lround(sqrt(s_esum[pos][j] / s_npts[pos]) * 1000));
        printf(",%lu\n", (unsigned long)s_npts[pos]);
    }
}

/* Lee la pose actual de las patas (todas las que responden; las armadas tienen que
 * responder), prepara la partida y valida la secuencia entera. real = para moverlas. */
static bool preparar(bool real)
{
    float q[18] = {0};
    int conocidas = 0;
    s_activas = 0;
    s_sec.radio = robot_sim_cfg()->radio;
    if (s_sec.n < 1) { puts("SEC,RECHAZADA,sin_poses,0,0.00"); return false; }
    for (int pos = 0; pos < ROBOT_PATAS; pos++) {
        int id = robot_sim_mapa(pos);
        bool armada = real && maestra_armada(id);
        if (maestra_leer(id, &q[pos * 3])) conocidas |= 1 << pos;
        else if (armada) {
            printf("SEC,RECHAZADA,la_pata_%d_no_responde,%d,0.00\n", id, id);
            return false;
        }
        if (armada) s_activas |= 1 << pos;
    }
    if (real && !s_activas) {
        puts("SEC,RECHAZADA,ninguna_pata_armada,0,0.00");
        puts("AVISO,arma las patas con 'armar todas' (bus en NORMAL con 'n' y antes 'escanear')");
        return false;
    }
    int r = sec_preparar(&s_sec, q, conocidas);
    sec_val_t v;
    s_sec.espera = maestra_latido;   /* validar tarda mas que los 0,5 s del latido */
    int64_t t0 = esp_timer_get_time();
    if (r == ROBOT_OK) r = sec_validar(&s_sec, &v);
    else { v.pos = -1; v.t = 0; }
    long ms_validar = (long)((esp_timer_get_time() - t0) / 1000);
    if (r != ROBOT_OK) {
        printf("SEC,RECHAZADA,%s,%d,%.2f\n", k_motivo[r < 10 ? r : 6], v.pos >= 0 ? robot_sim_mapa(v.pos) : 0, v.t);
        return false;
    }
    printf("SEC,VALIDA,%.1f,%.3f,%.0f,%.0f,%.1f,%.3f,%ld\n", v.dur, v.vmax, v.sep, v.margen, s_sec.t_ini, s_sec.recorte, ms_validar);
    for (int pos = 0; real && pos < ROBOT_PATAS; pos++) {   /* ninguna debe haberse soltado mientras se validaba */
        int id = robot_sim_mapa(pos);
        if (((s_activas >> pos) & 1) && !maestra_armada(id)) {
            printf("SEC,RECHAZADA,pata_desarmada,%d,0.00\n", id);
            return false;
        }
    }
    if (s_sec.recorte > 0.02f)
        printf("AVISO,una articulacion esta %.3f rad fuera del rango del CAN: el primer punto la acerca de golpe\n", s_sec.recorte);
    return true;
}

static void empezar(mov_t modo)
{
    robot_sim_detener();
    memset(s_fallos, 0, sizeof s_fallos);
    memset(s_err_desde, 0, sizeof s_err_desde);
    memset(s_emax, 0, sizeof s_emax);
    memset(s_esum, 0, sizeof s_esum);
    memset(s_npts, 0, sizeof s_npts);
    s_mov = modo;
    s_t0 = esp_timer_get_time();
    s_ultimo_tx = s_ultimo_print = 0;
    int n = 0;
    for (int pos = 0; pos < ROBOT_PATAS; pos++) n += (s_activas >> pos) & 1;
    printf("SEC,%s,0.00,%.1f,%d\n", modo == MOV_CORRE ? "CORRE" : "SIM", sec_duracion(&s_sec), n);
}

static void terminar(const char *linea)
{
    if (s_mov == MOV_LIBRE) return;
    bool real = s_mov == MOV_CORRE;
    s_mov = MOV_LIBRE;
    puts(linea);
    if (real) {
        resumen();
        puts("AVISO,las patas siguen armadas y sostienen la ultima pose; 'd todas' las suelta (el femur cae)");
    }
}

void robot_mov_parar(const char *motivo)
{
    char l[64];
    snprintf(l, sizeof l, "SEC,DETENIDA,%s", motivo);
    terminar(l);
}

static void abortar(const char *motivo, int pos, float t)
{
    char l[96];
    snprintf(l, sizeof l, "SEC,ABORTADA,%s,%d,%.2f", motivo, robot_sim_mapa(pos), t);
    terminar(l);
}

static void imprimir(float t, float dur)
{
    printf("SEC,%s,%.2f,%.1f,%d\n", s_mov == MOV_CORRE ? "CORRE" : "SIM", t, dur, __builtin_popcount(s_activas));
    int pct = dur > 0 ? (int)lroundf(100.0f * t / dur) : 100;
    for (int i = 0; i < ROBOT_PATAS; i++)
        printf("SIMP,%d,1,%d,%ld,%ld,%ld,%ld,%ld,%ld\n", i + 1, pct, lroundf(s_q[i * 3] * 1000),
               lroundf(s_q[i * 3 + 1] * 1000), lroundf(s_q[i * 3 + 2] * 1000), lroundf(s_pie[i * 3] * 10),
               lroundf(s_pie[i * 3 + 1] * 10), lroundf(s_pie[i * 3 + 2] * 10));
}

/* Manda el punto actual a cada pata activa y vigila su respuesta. */
static void mandar(int64_t ahora, float t)
{
    uint8_t ms = (uint8_t)((ahora / 1000) & 0xFF);
    for (int pos = 0; pos < ROBOT_PATAS && s_mov == MOV_CORRE; pos++) {
        if (!((s_activas >> pos) & 1)) continue;
        int id = robot_sim_mapa(pos);
        float med[3];
        uint8_t motivo = 0;
        int r = maestra_seguir(id, &s_q[pos * 3], ms, med, &motivo);
        if (r < 0) {
            if (++s_fallos[pos] >= FALLOS_MAX) abortar("sin_respuesta", pos, t);
            continue;
        }
        if (r == 2) { abortar("pata_desarmada", pos, t); return; }
        if (r == 1) {
            printf("AVISO,pata %d rechazo el punto: %s\n", id, maestra_motivo(motivo));
            abortar("rechazada", pos, t);
            return;
        }
        s_fallos[pos] = 0;
        float peor = 0;
        for (int j = 0; j < 3; j++) {
            float e = fabsf(med[j] - s_q[pos * 3 + j]);
            if (e > s_emax[pos][j]) s_emax[pos][j] = e;
            s_esum[pos][j] += (double)e * e;
            if (e > peor) peor = e;
        }
        s_npts[pos]++;
        float limite = s_err_max_rad > 0 ? s_err_max_rad : 0.30f;
        if (peor <= limite) s_err_desde[pos] = 0;
        else if (!s_err_desde[pos]) s_err_desde[pos] = ahora;
        else if (s_err_desde[pos] > 0 && ahora - s_err_desde[pos] > ERR_MAX_US) {
            if (s_err_max_rad > 0) abortar("no_sigue_la_trayectoria", pos, t);
            else {   /* corte apagado: solo se avisa una vez por pata (-1 = ya avisado) */
                printf("AVISO,pata %d a mas de %.2f rad de la consigna durante 1 s (t=%.1f s); sigo porque el corte esta apagado\n",
                       id, limite, t);
                s_err_desde[pos] = -1;
            }
        }
    }
}

void robot_mov_tick(void)
{
    if (s_mov == MOV_LIBRE) return;
    int64_t ahora = esp_timer_get_time();
    bool tx = s_mov == MOV_CORRE && ahora - s_ultimo_tx >= PERIODO_US;
    bool pr = ahora - s_ultimo_print >= PRINT_US;
    if (!tx && !pr) return;
    float dur = sec_duracion(&s_sec);
    float t = (float)(ahora - s_t0) / 1e6f;
    bool fin = t >= dur;
    if (fin) t = dur;
    int r = sec_eval(&s_sec, t, s_q, s_pie);
    if (r != ROBOT_OK) {   /* no deberia pasar: se valido antes */
        abortar(k_motivo[r < 10 ? r : 6], 0, t);
        return;
    }
    if (tx) {
        s_ultimo_tx = ahora;
        mandar(ahora, t);
        if (s_mov == MOV_LIBRE) return;
    }
    if (pr || fin) {
        s_ultimo_print = ahora;
        imprimir(t, dur);
    }
    if (fin) {
        char l[32];
        snprintf(l, sizeof l, "SEC,FIN,%.2f", t);
        terminar(l);
    }
}

void robot_mov_ayuda(void)
{
    puts("SECUENCIAS (fase 2: SI mueven las patas armadas, con la orden CAN SEGUIR):");
    puts("  sec                        lista de poses clave");
    puts("  sec demo                   carga la demostracion (agacharse, levantarse, inclinar, girar)");
    puts("  sec borrar                 lista vacia");
    puts("  sec k <t> <x> <y> <alt> <roll> <pitch> <yaw>   agrega una pose (s, mm, grados)");
    puts("  sec validar                desde la pose actual de las patas: alcance, limites, choques, velocidad");
    puts("  sec sim                    la recorre sin mover nada (para la interfaz)");
    puts("  sec 1                      la ejecuta en las patas armadas ('armar todas' antes)");
    puts("  sec 0                      la detiene: las patas sostienen la ultima pose");
    puts("  sec error <rad>            corte por error de seguimiento (0 = apagado, por defecto)");
}

bool robot_mov_comando(const char *w)
{
    if (strcmp(w, "sec") != 0) return false;
    char *t = strtok(NULL, " ,");
    if (!t) { listar(); return true; }
    if (s_mov != MOV_LIBRE && strcmp(t, "0") != 0) {
        puts("AVISO,hay una secuencia en marcha: 'sec 0' para detenerla");
        return true;
    }
    if (!strcmp(t, "demo")) {
        sec_demo(&s_sec, robot_sim_cfg()->altura);
        listar();
    } else if (!strcmp(t, "borrar")) {
        s_sec.n = 0;
        listar();
    } else if (!strcmp(t, "k")) {
        float v[7];
        bool ok = true;
        for (int i = 0; i < 7 && ok; i++) ok = num(&v[i]);
        if (!ok) puts("AVISO,uso: sec k <t_s> <x_mm> <y_mm> <altura_mm> <roll_g> <pitch_g> <yaw_g>");
        else if (!sec_agregar(&s_sec, v[0], v[1], v[2], v[3], v[4], v[5], v[6])) printf("AVISO,maximo %d poses\n", SEC_MAX);
        else printf("SEC,AGREGADA,%d\n", s_sec.n);
    } else if (!strcmp(t, "error")) {
        float e;
        if (num(&e) && e >= 0 && e <= 3) {
            s_err_max_rad = e;
            if (e > 0) printf("SEC,ERROR_MAX,%.2f (aborta si una articulacion pasa ese error 1 s)\n", e);
            else puts("SEC,ERROR_MAX,0 (apagado: solo avisa)");
        } else printf("SEC,ERROR_MAX,%.2f  uso: sec error <rad>, 0 = apagado\n", s_err_max_rad);
    } else if (!strcmp(t, "validar")) {
        preparar(false);
    } else if (!strcmp(t, "sim")) {
        if (preparar(false)) { s_activas = 0; empezar(MOV_SIM); }
    } else if (!strcmp(t, "1")) {
        if (!maestra_bus_normal()) puts("AVISO,primero pon la maestra en NORMAL con 'n'");
        else if (preparar(true)) empezar(MOV_CORRE);
    } else if (!strcmp(t, "0")) {
        if (s_mov == MOV_LIBRE) puts("SEC,DETENIDA,no_habia_secuencia");
        else robot_mov_parar("orden");
    } else puts("AVISO,uso: sec | sec demo | sec borrar | sec k ... | sec validar | sec sim | sec 1 | sec 0");
    return true;
}
