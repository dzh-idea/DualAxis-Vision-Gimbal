#include "board/platform.h"
#include "core/gimbal.h"
#include "../config/hardware.h"

static Gimbal app;
static bool motor_send(void *ctx, const uint8_t *p, size_t n)
{
    (void)ctx;
    return platform_tx(PORT_MOTOR,p,n);
}

static bool publish(unsigned port, const Packet *packet)
{
    uint8_t frame[FRAME_MAX];
    size_t n=wire_write(packet,frame);
    return platform_tx(port,frame,n);
}

int main(void)
{
    const bool sensor_present=platform_init();
    gimbal_init(&app,&hardware,platform_us(),platform_reset_flags());
    if (!sensor_present) ++app.sensor_errors;
    uint32_t telem_ms=0, io=0, cycle=app.controls, sensor_errors=0;
    Packet queue[8];
    unsigned head=0, count=0;
    for (;;) {
        ImuSample s;
        bool fresh=sensor_present && platform_imu(&s);
        gimbal_clock(&app,platform_us());
        uint32_t imu_errors=platform_imu_errors();
        app.sensor_errors+=imu_errors-sensor_errors;
        sensor_errors=imu_errors;
        if (fresh) {
            app.missed=s.missed;
            app.jitter_us=s.jitter_us;
            gimbal_sensor(&app,s.accel_g,s.gyro_dps,s.gyro_us,s.accel_us);
        }
        uint8_t v;
        for (unsigned i=0;i<32 && platform_rx(PORT_MOTOR,&v);++i)
            bus_byte(&app.bus,v,platform_us());
        gimbal_clock(&app,platform_us());
        for (unsigned i=0;i<48 && platform_rx(PORT_PI,&v);++i) {
            Packet ack;
            if (!gimbal_receive(&app,v,&ack)) continue;
            if (count<8) {
                queue[(head+count)%8]=ack;
                ++count;
            } else {
                ++app.io_errors;
                if (app.bus.enabled) gimbal_fault(&app,IO_ERROR);
            }
        }
        uint32_t errors=platform_errors(PORT_MOTOR)+platform_errors(PORT_PI);
        if (errors!=io) {
            app.io_errors+=errors-io;
            io=errors;
            if (app.bus.enabled) gimbal_fault(&app,IO_ERROR);
        }
        gimbal_tick(&app);
        bool idle=platform_tx_idle(PORT_MOTOR);
        bus_service(&app.bus,platform_us(),idle,motor_send,NULL);
        if (count && publish(PORT_PI,&queue[head])) {
            head=(head+1)%8;
            --count;
        }
        if (app.ms-telem_ms>=40 && !count && platform_tx_idle(PORT_PI)) {
            Packet t;
            telem_ms=app.ms;
            gimbal_telemetry(&app,&t);
            if (!publish(PORT_PI,&t)) ++app.io_errors;
            if (platform_tx_idle(PORT_DEBUG)) (void)publish(PORT_DEBUG,&t);
        }
        if (cycle!=app.controls) {
            cycle=app.controls;
            platform_watchdog();
        }
    }
}
