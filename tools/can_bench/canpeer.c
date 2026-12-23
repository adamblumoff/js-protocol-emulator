// SPDX-License-Identifier: GPL-3.0-only
// MicroPython native module around can2040 (https://github.com/KevinOConnor/can2040), an
// independent CAN 2.0B implementation for the RP2350. Runs it from the PIO2 interrupt.
#include "py/dynruntime.h"
#include "can2040.h"
#define PIO_NUM 2
#define IRQN 19                         // PIO2_IRQ_0 on RP2350
#define VTOR (*(volatile uint32_t *)0xE000ED08)
#define NVIC_EN(n) (*(volatile uint32_t *)(0xE000E100 + 4 * ((n) / 32)) = 1u << ((n) % 32))
#define NVIC_DIS(n) (*(volatile uint32_t *)(0xE000E180 + 4 * ((n) / 32)) = 1u << ((n) % 32))
#define NVIC_PRI(n) (*(volatile uint8_t *)(0xE000E400 + (n)))
struct can2040 bus;
struct can2040_msg ring[64];
volatile uint32_t head, tail, errors, txdone, isrs;
uint32_t old_vector;
void *memcpy(void *d, const void *s, size_t n) { char *a = d; const char *b = s; while (n--) *a++ = *b++; return d; }
void *memset(void *d, int c, size_t n) { char *a = d; while (n--) *a++ = c; return d; }
int memcmp(const void *p, const void *q, size_t n) { const unsigned char *a = p, *b = q; for (; n--; a++, b++) if (*a != *b) return *a - *b; return 0; }
static void on_event(struct can2040 *cd, uint32_t notify, struct can2040_msg *msg) {
    if (notify & CAN2040_NOTIFY_ERROR) errors++;
    if (notify & CAN2040_NOTIFY_TX) txdone++;
    if (notify == CAN2040_NOTIFY_RX && head - tail < 64) { ring[head % 64] = *msg; head++; }
}
static void isr(void) { isrs++; can2040_pio_irq_handler(&bus); }
static mp_obj_t stop(void) {
    NVIC_DIS(IRQN); __asm volatile("dsb; isb");
    if (old_vector) { can2040_stop(&bus); ((volatile uint32_t *)VTOR)[16 + IRQN] = old_vector; old_vector = 0; }
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(stop_obj, stop);
static mp_obj_t start(size_t n, const mp_obj_t *a) {
    stop();
    head = tail = errors = txdone = isrs = 0;
    can2040_setup(&bus, PIO_NUM);
    can2040_callback_config(&bus, on_event);
    volatile uint32_t *vt = (volatile uint32_t *)VTOR;
    old_vector = vt[16 + IRQN];
    vt[16 + IRQN] = (uint32_t)isr | 1;
    __asm volatile("dsb; isb");
    NVIC_PRI(IRQN) = 0x00;
    can2040_start(&bus, mp_obj_get_int(a[0]), mp_obj_get_int(a[1]), mp_obj_get_int(a[2]), mp_obj_get_int(a[3]));
    NVIC_EN(IRQN);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(start_obj, 4, 4, start);
// send(id, flags, dlc, data): flags bit 0 extended, bit 1 remote. True if queued.
static mp_obj_t send(size_t n, const mp_obj_t *a) {
    struct can2040_msg m; mp_buffer_info_t b;
    uint32_t f = mp_obj_get_int(a[1]);
    mp_get_buffer_raise(a[3], &b, MP_BUFFER_READ);
    m.id = (uint32_t)mp_obj_get_int(a[0]) | (f & 1 ? CAN2040_ID_EFF : 0) | (f & 2 ? CAN2040_ID_RTR : 0);
    m.dlc = mp_obj_get_int(a[2]); m.data32[0] = m.data32[1] = 0;
    for (size_t i = 0; i < b.len && i < 8; i++) m.data[i] = ((uint8_t *)b.buf)[i];
    return mp_obj_new_bool(can2040_transmit(&bus, &m) == 0);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(send_obj, 4, 4, send);
static mp_obj_t recv(void) {
    if (head == tail) return mp_const_none;
    struct can2040_msg *m = &ring[tail % 64];
    uint32_t len = m->dlc > 8 ? 8 : m->dlc;
    int remote = (m->id & CAN2040_ID_RTR) != 0;
    mp_obj_t t[5] = { mp_obj_new_int(m->id & 0x1fffffff), mp_obj_new_bytes(m->data, remote ? 0 : len),
        mp_obj_new_bool((m->id & CAN2040_ID_EFF) != 0), mp_obj_new_bool(remote), mp_obj_new_int(m->dlc) };
    tail++;
    return mp_obj_new_tuple(5, t);
}
static MP_DEFINE_CONST_FUN_OBJ_0(recv_obj, recv);
static mp_obj_t stats(void) {   // rx, tx, attempts, parse errors, sent callbacks, interrupts
    struct can2040_stats s; can2040_get_statistics(&bus, &s);
    mp_obj_t t[6] = { mp_obj_new_int(s.rx_total), mp_obj_new_int(s.tx_total), mp_obj_new_int(s.tx_attempt),
        mp_obj_new_int(s.parse_error), mp_obj_new_int(txdone), mp_obj_new_int(isrs) };
    return mp_obj_new_tuple(6, t);
}
static MP_DEFINE_CONST_FUN_OBJ_0(stats_obj, stats);
mp_obj_t mpy_init(mp_obj_fun_bc_t *self, size_t n_args, size_t n_kw, mp_obj_t *args) {
    MP_DYNRUNTIME_INIT_ENTRY
    mp_store_global(MP_QSTR_start, MP_OBJ_FROM_PTR(&start_obj));
    mp_store_global(MP_QSTR_stop, MP_OBJ_FROM_PTR(&stop_obj));
    mp_store_global(MP_QSTR_send, MP_OBJ_FROM_PTR(&send_obj));
    mp_store_global(MP_QSTR_recv, MP_OBJ_FROM_PTR(&recv_obj));
    mp_store_global(MP_QSTR_stats, MP_OBJ_FROM_PTR(&stats_obj));
    MP_DYNRUNTIME_INIT_EXIT
}
