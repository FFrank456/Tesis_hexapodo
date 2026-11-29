/* Secuencias suaves de posturas del cuerpo. Ver secuencia.h. Calculo puro, sin ESP-IDF.
 * C sencillo a proposito: tests/test_secuencia.js lo traduce a JavaScript para probarlo
 * en la PC (no hay compilador de C en este PC). */
#include "secuencia.h"

#include <math.h>

#define GRADO_S 0.01745329f
#define MARGEN_CAN 0.005f

/* Rango que acepta la pata por CAN (can_protocol.h, LEG_CAN_MIN/MAX_MRAD), en rad. */
static const float k_can_lo[3] = {-0.5f, -1.8f, -2.0f};   /* 29-nov: femur +-1.8, tibia +-2.0 */
static const float k_can_hi[3] = {1.5f, 1.8f, 2.0f};

float sec_suave(float u)
{
    if (u <= 0.0f) return 0.0f;
    if (u >= 1.0f) return 1.0f;
    return u * u * u * (10.0f + u * (-15.0f + 6.0f * u));
}

int sec_agregar(sec_t *s, float t, float x, float y, float alt, float roll_g, float pitch_g, float yaw_g)
{
    if (s->n >= SEC_MAX) return 0;
    s->k[s->n].t = t;
    s->k[s->n].x = x;
    s->k[s->n].y = y;
    s->k[s->n].alt = alt;
    s->k[s->n].roll = roll_g * GRADO_S;
    s->k[s->n].pitch = pitch_g * GRADO_S;
    s->k[s->n].yaw = yaw_g * GRADO_S;
    s->n = s->n + 1;
    return 1;
}

/* Demostracion: parte agachado (cuerpo 18 mm mas bajo), se levanta, sube y baja,
 * alabea, cabecea, gira y se traslada, y vuelve a agacharse. alt = altura de pie.
 * Con radio 182 mm la altura solo puede ir de 55 a 90 mm (limite de la tibia, 0.7
 * rad), asi que con alt = 75 los movimientos son pequenos a proposito. De lado la
 * pata media se estira casi del todo (radio + desplazamiento): solo +-7 mm. */
void sec_demo(sec_t *s, float alt)
{
    float baja = alt - 18.0f;
    s->n = 0;
    sec_agregar(s, 3.0f, 0.0f, 0.0f, baja, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 4.0f, 0.0f, 0.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt + 12.0f, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 3.0f, 0.0f, 0.0f, alt - 12.0f, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt, 7.0f, 0.0f, 0.0f);
    sec_agregar(s, 3.5f, 0.0f, 0.0f, alt, -7.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt, 0.0f, 7.0f, 0.0f);
    sec_agregar(s, 3.5f, 0.0f, 0.0f, alt, 0.0f, -7.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt, 0.0f, 0.0f, 10.0f);
    sec_agregar(s, 3.5f, 0.0f, 0.0f, alt, 0.0f, 0.0f, -10.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 12.0f, 0.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 3.5f, -12.0f, 0.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 7.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 3.5f, 0.0f, -7.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 2.5f, 0.0f, 0.0f, alt, 0.0f, 0.0f, 0.0f);
    sec_agregar(s, 4.0f, 0.0f, 0.0f, baja, 0.0f, 0.0f, 0.0f);
}

float sec_duracion(const sec_t *s)
{
    float d = s->t_ini;
    for (int i = 1; i < s->n; i++) d = d + s->k[i].t;
    return d;
}

/* Pose del cuerpo en t, con t contado desde el inicio de la secuencia. Antes de
 * terminar el tramo inicial vale la primera pose; despues de la ultima, la ultima. */
void sec_pose(const sec_t *s, float t, sec_pose_t *b)
{
    float tau = t - s->t_ini;
    int j = 1;
    while (j < s->n && tau > s->k[j].t) {
        tau = tau - s->k[j].t;
        j = j + 1;
    }
    float u = 1.0f;
    if (j >= s->n) j = s->n - 1;
    else if (s->k[j].t > 0.0f) u = sec_suave(tau / s->k[j].t);
    int a = j - 1;
    if (a < 0) a = 0;
    if (t <= s->t_ini) {
        a = 0;
        j = 0;
    }
    b->t = 0.0f;
    b->x = s->k[a].x + (s->k[j].x - s->k[a].x) * u;
    b->y = s->k[a].y + (s->k[j].y - s->k[a].y) * u;
    b->alt = s->k[a].alt + (s->k[j].alt - s->k[a].alt) * u;
    b->roll = s->k[a].roll + (s->k[j].roll - s->k[a].roll) * u;
    b->pitch = s->k[a].pitch + (s->k[j].pitch - s->k[a].pitch) * u;
    b->yaw = s->k[a].yaw + (s->k[j].yaw - s->k[a].yaw) * u;
}

/* Pie de la posicion pos en el marco del cuerpo: el pie esta fijo en el suelo en
 * F = J0 + radio en la direccion de la pata (z = 0) y el cuerpo esta en T con giro
 * R = Rz(yaw) Ry(pitch) Rx(roll). En el cuerpo: R^T (F - T). */
void sec_pie(const sec_t *s, const sec_pose_t *b, int pos, float pie[3])
{
    float loc[3];
    float f[3];
    loc[0] = s->radio;
    loc[1] = 0.0f;
    loc[2] = 0.0f;
    robot_j0_a_cuerpo(pos, loc, f);
    float d0 = f[0] - b->x;
    float d1 = f[1] - b->y;
    float d2 = -b->alt;
    float cr = cosf(b->roll);
    float sr = sinf(b->roll);
    float cp = cosf(b->pitch);
    float sp = sinf(b->pitch);
    float cy = cosf(b->yaw);
    float sy = sinf(b->yaw);
    pie[0] = cy * cp * d0 + sy * cp * d1 - sp * d2;
    pie[1] = (cy * sp * sr - sy * cr) * d0 + (sy * sp * sr + cy * cr) * d1 + cp * sr * d2;
    pie[2] = (cy * sp * cr + sy * sr) * d0 + (sy * sp * cr - cy * sr) * d1 + cp * cr * d2;
}

/* Angulos del encoder de la pata pos (con su signo) en la pose b. */
static int sec_pose_q(const sec_t *s, const sec_pose_t *b, int pos, float q[3], float pie[3])
{
    float pj[3];
    sec_pie(s, b, pos, pie);
    robot_cuerpo_a_j0(pos, pie, pj);
    return robot_inversa_pata(pos, pj, q);
}

/* Fija la partida: los angulos actuales de las patas conocidas (recortados al rango
 * del CAN) y, para las demas, los de la primera pose. Calcula el tramo inicial. */
int sec_preparar(sec_t *s, const float q_ini[18], int conocidas)
{
    sec_pose_t b;
    float q[3];
    float pie[3];
    s->t_ini = SEC_TINI_MIN;
    s->recorte = 0.0f;
    if (s->n < 1) return SEC_VACIA;
    sec_pose(s, 0.0f, &b);
    float dmax = 0.0f;
    for (int i = 0; i < 6; i++) {
        int r = sec_pose_q(s, &b, i, q, pie);
        if (r != ROBOT_OK) return r;
        for (int j = 0; j < 3; j++) {
            float v = q[j];
            s->q_k0[i * 3 + j] = v;
            if ((conocidas >> i) & 1) {
                v = q_ini[i * 3 + j];
                float lo = k_can_lo[j] + MARGEN_CAN;
                float hi = k_can_hi[j] - MARGEN_CAN;
                float c = v;
                if (c < lo) c = lo;
                if (c > hi) c = hi;
                if (fabsf(c - v) > s->recorte) s->recorte = fabsf(c - v);
                v = c;
            }
            s->q_ini[i * 3 + j] = v;
            float d = fabsf(q[j] - v);
            if (d > dmax) dmax = d;
        }
    }
    float t = 1.875f * dmax / SEC_VINI;
    if (t < s->k[0].t) t = s->k[0].t;
    if (t > s->t_ini) s->t_ini = t;
    return ROBOT_OK;
}

/* Angulos y pies (marco del cuerpo) de las seis patas en t. */
int sec_eval(const sec_t *s, float t, float q[18], float pie[18])
{
    int res = ROBOT_OK;
    float qq[3];
    float pp[3];
    float pj[3];
    if (t < s->t_ini) {
        float u = sec_suave(t / s->t_ini);
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 3; j++) {
                qq[j] = s->q_ini[i * 3 + j] + (s->q_k0[i * 3 + j] - s->q_ini[i * 3 + j]) * u;
                q[i * 3 + j] = qq[j];
            }
            robot_directa_pata(i, qq, pj);
            robot_j0_a_cuerpo(i, pj, pp);
            for (int j = 0; j < 3; j++) pie[i * 3 + j] = pp[j];
        }
        return ROBOT_OK;
    }
    sec_pose_t b;
    sec_pose(s, t, &b);
    for (int i = 0; i < 6; i++) {
        int r = sec_pose_q(s, &b, i, qq, pp);
        if (res == ROBOT_OK) res = r;
        for (int j = 0; j < 3; j++) {
            q[i * 3 + j] = qq[j];
            pie[i * 3 + j] = pp[j];
        }
    }
    return res;
}

static int sec_pose_valida(const sec_pose_t *k)
{
    float lim = 20.0f * GRADO_S;
    if (!(k->t >= 0.0f && k->t <= 60.0f)) return 0;
    if (!(fabsf(k->x) <= 60.0f && fabsf(k->y) <= 60.0f)) return 0;
    if (!(k->alt >= 20.0f && k->alt <= 160.0f)) return 0;
    if (!(fabsf(k->roll) <= lim && fabsf(k->pitch) <= lim && fabsf(k->yaw) <= lim)) return 0;
    return 1;
}

/* Recorre la secuencia a SEC_HZ: alcance, limites, choques entre vecinas, estabilidad
 * (con los seis pies apoyados, despues del tramo inicial) y velocidad articular.
 * Llamar despues de sec_preparar. Se detiene en el primer fallo. */
int sec_validar(const sec_t *s, sec_val_t *v)
{
    static robot_pata_t p[6];
    float q[18];
    float pie[18];
    float ant[18];
    v->motivo = ROBOT_CONFIG;
    v->pos = -1;
    v->t = 0.0f;
    v->dur = 0.0f;
    v->vmax = 0.0f;
    v->sep = 1e9f;
    v->margen = 1e9f;
    if (s->n < 1) {
        v->motivo = SEC_VACIA;
        return v->motivo;
    }
    if (!(s->radio > 50.0f && s->radio < 215.0f)) return v->motivo;
    for (int i = 0; i < s->n; i++) {
        if (!sec_pose_valida(&s->k[i]) || (i > 0 && s->k[i].t < 0.2f)) {
            v->t = i;
            return v->motivo;
        }
    }
    v->dur = sec_duracion(s);
    float paso = 1.0f / SEC_HZ;
    int n = (int)ceilf(v->dur * SEC_HZ);
    for (int k = 0; k <= n; k++) {
        if (s->espera && k % 20 == 0) s->espera();
        float t = k * paso;
        if (t > v->dur) t = v->dur;
        int r = sec_eval(s, t, q, pie);
        for (int i = 0; i < 6; i++) {
            for (int j = 0; j < 3; j++) p[i].pie[j] = pie[i * 3 + j];
            p[i].apoyo = true;
        }
        if (r != ROBOT_OK) {
            v->motivo = r;
            v->t = t;
            for (int i = 0; i < 6; i++) {
                float pj[3];
                float qq[3];
                robot_cuerpo_a_j0(i, p[i].pie, pj);
                if (robot_inversa_pata(i, pj, qq) != ROBOT_OK && v->pos < 0) v->pos = i;
            }
            return r;
        }
        for (int i = 0; i < 6; i++) {
            float d = robot_separacion(p, i, (i + 1) % 6);
            if (d < v->sep) v->sep = d;
            if (d < ROBOT_SEP_MIN) {
                v->motivo = ROBOT_CHOQUE;
                v->pos = i;
                v->t = t;
                return v->motivo;
            }
        }
        if (t >= s->t_ini) {
            float m = robot_margen(p);
            if (m < v->margen) v->margen = m;
            if (m < 0.0f) {
                v->motivo = ROBOT_INESTABLE;
                v->t = t;
                return v->motivo;
            }
        }
        for (int i = 0; i < 18; i++) {
            if (k > 0) {
                float w = fabsf(q[i] - ant[i]) * SEC_HZ;
                if (w > v->vmax) v->vmax = w;
                if (w > SEC_VMAX) {
                    v->motivo = SEC_VELOCIDAD;
                    v->pos = (i - i % 3) / 3;
                    v->t = t;
                    return v->motivo;
                }
            }
            ant[i] = q[i];
        }
    }
    v->motivo = ROBOT_OK;
    return ROBOT_OK;
}
