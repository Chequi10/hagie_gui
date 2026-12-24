#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

#include <boost/asio.hpp>

#include "protocol.h"


class stm32canbus_serialif :
    private protocol::packet_decoder,
    private protocol::packet_encoder
{
public:

    static constexpr std::size_t BODY_COUNT = 6;
    static constexpr std::size_t BUFSIZE = 64;

    /*
     * Mensaje propuesto 'P': 18 bytes, big-endian.
     * [0]     opcode
     * [1]     válido: 0 o 1
     * [2..9]  contador acumulado de pulsos
     * [10..13] frecuencia en milihertz
     * [14..17] tiempo STM32 en milisegundos
     */
    struct speed_pulse_state
    {
        bool valid = false;
        uint64_t total_pulses = 0;
        uint32_t frequency_millihz = 0;
        uint32_t uptime_ms = 0;
    };

    using speed_pulse_callback =
        std::function<void(const speed_pulse_state&)>;

    void set_speed_pulse_callback(speed_pulse_callback callback);



    // ============================================================
    // Estados recibidos desde STM32
    // ============================================================

    struct encoder_state
    {
        std::array<uint16_t, BODY_COUNT> height_mm {};
    };

        /*
     * Posición bruta acumulada de los encoders
     * recibida desde STM32 mediante OPCODE 'M'.
     *
     * Unidad: pulsos.
     */
    struct encoder_raw_state
    {
        std::array<int64_t, BODY_COUNT> position {};
    };

    /*
    * Posición relativa de los encoders respecto
    * del HOMING actual, recibida desde STM32
    * mediante OPCODE 'O'.
    *
    * Unidad: pulsos.
    */
    struct encoder_relative_state
    {
        std::array<int64_t, BODY_COUNT> position {};
    };

        /*
     * Estado de los sensores de límite
     * recibido desde STM32 mediante OPCODE 'N'.
     *
     * false = sensor libre
     * true  = sensor activo
     */
    struct limit_sensor_state
    {
        std::array<bool, BODY_COUNT> lower {};
        std::array<bool, BODY_COUNT> upper {};
        std::array<bool, BODY_COUNT> referenced {};
    };

    struct config_ack
    {
        uint8_t subcommand = 0;
        uint8_t body = 0xFF;
        uint8_t status = 0;

        uint32_t value1 = 0;
        uint32_t value2 = 0;
    };

    struct imu_state
    {
        bool valid = false;

        float roll_deg = 0.0f;
        float pitch_deg = 0.0f;
        float gravity_deg = 0.0f;

        float gyro_roll_dps = 0.0f;
        float gyro_pitch_dps = 0.0f;
        float gyro_yaw_dps = 0.0f;

        float accel_x_mps2 = 0.0f;
        float accel_y_mps2 = 0.0f;
        float accel_z_mps2 = 0.0f;
    };


    struct valve_state
    {
        std::array<int16_t, BODY_COUNT> command {};
    };


    struct diagnostic_state
    {
        uint32_t axiomatic_rx_dropped = 0;

        bool ax020800_connected = false;
        uint32_t ax020800_rx_count = 0;
        uint32_t ax020800_tx_count = 0;
        uint32_t ax020800_tx_errors = 0;

        bool ax020800_current_valid = false;
        bool ax020800_current_3to4_valid = false;
        bool ax020800_current_5to6_valid = false;
        uint16_t ax020800_current_1_raw = 0;
        uint16_t ax020800_current_2_raw = 0;
        uint16_t ax020800_current_3_raw = 0;
        uint16_t ax020800_current_4_raw = 0;
        uint16_t ax020800_current_5_raw = 0;
        uint16_t ax020800_current_6_raw = 0;
        uint32_t ax020800_current_rx_count = 0;
        
        uint32_t uart_error_count = 0;

        uint32_t jetson_tx_queue_dropped = 0;

        uint32_t jetson_tx_dma_errors = 0;

        bool jetson_connection_ok = false;

        uint8_t axiomatic_modules = 0;

        uint32_t system_faults = 0;

        std::array<uint32_t, BODY_COUNT> body_faults {};
    };


    struct stm32_state
    {
        bool jetson_connection_ok = false;

        uint32_t uptime_ticks = 0;

        uint8_t encoder_count = 0;

        uint8_t body_count = 0;

        uint8_t axiomatic_modules = 0;
    };


    // ============================================================
    // Callbacks
    // ============================================================

    using encoder_callback =
        std::function<void(const encoder_state&)>;

    using encoder_raw_callback =
        std::function<void(const encoder_raw_state&)>;

    using encoder_relative_callback =
        std::function<void(const encoder_relative_state&)>;

    using limit_sensor_callback =
        std::function<void(const limit_sensor_state&)>;

    using valve_callback =
        std::function<void(const valve_state&)>;

    using diagnostic_callback =
        std::function<void(const diagnostic_state&)>;

    using stm32_state_callback =
        std::function<void(const stm32_state&)>;

    using imu_callback =
        std::function<void(const imu_state&)>;

    using config_ack_callback =
        std::function<void(const config_ack&)>;


    // ============================================================
    // Constructor / destructor
    // ============================================================

    stm32canbus_serialif(
        const std::string& dev_name,
        unsigned int baudrate
    );

    ~stm32canbus_serialif();


    // ============================================================
    // Control de comunicación
    // ============================================================

    void start();

    void stop();

    bool is_running() const;


    // ============================================================
    // Callbacks de recepción
    // ============================================================

    void set_encoder_callback(
        encoder_callback callback
    );

    void set_encoder_raw_callback(
        encoder_raw_callback callback
    );

    void set_encoder_relative_callback(
        encoder_relative_callback callback
    );

    void set_limit_sensor_callback(
        limit_sensor_callback callback
    );

    void set_valve_callback(
        valve_callback callback
    );

    void set_diagnostic_callback(
        diagnostic_callback callback
    );

    void set_stm32_state_callback(
        stm32_state_callback callback
    );

    void set_imu_callback(
        imu_callback callback
    );

    void set_config_ack_callback(
        config_ack_callback callback
    );


    // ============================================================
    // Comandos Jetson -> STM32
    // ============================================================

    // OPCODE 'A'
    void send_heartbeat();


    // OPCODE 'B'
    // body: 0..5
    // command: -1000 .. +1000
    void set_valve_command(
        uint8_t body,
        int16_t command
    );


    // OPCODE 'C'
    void stop_all_valves();


    // OPCODE 'D'
    // body: 0..5
    // height_mm: altura objetivo en milímetros
    void set_target_height(
        uint8_t body,
        uint16_t height_mm
    );


    // OPCODE 'J'
    // body: 0..5
    // Reconoce y limpia la falla NO_MOVEMENT
    // del cuerpo indicado.
    void clear_body_fault(
        uint8_t body
    );

    // ============================================================
    // OPCODE 'K' - Configuración runtime STM32
    // ============================================================

    // K 0x01
    // Límites mínimo y máximo de un cuerpo.
    void set_body_limits(
        uint8_t body,
        uint16_t min_height_mm,
        uint16_t max_height_mm
    );


    // K 0x02
    // Umbral mínimo de comando para considerar movimiento.
    void set_move_command_threshold(
        uint16_t threshold
    );


    // K 0x03
    // Movimiento mínimo esperado, expresado en mm.
    void set_min_body_movement(
        float movement_mm
    );


    // K 0x04
    // Timeout NO_MOVEMENT en milisegundos.
    void set_no_movement_timeout(
        uint32_t timeout_ms
    );


    // K 0x05
    // Timeout de actualización de consigna AUTO, en ms.
    void set_target_timeout(
        uint32_t timeout_ms
    );


    // K 0x06
    // direction:
    // 0 = normal
    // 1 = invertido
    void set_encoder_direction(
        uint8_t body,
        uint8_t direction
    );


    // K 0x07
    // Escala del encoder en mm/pulso.
    void set_encoder_scale(
        uint8_t body,
        float mm_per_pulse
    );

    // K 0x08
    // Máximo de recorrido relativo del encoder.
    // maximum_count = 0 deshabilita la protección.
    void set_encoder_maximum(
        uint8_t body,
        uint32_t maximum_count
    );

    // K 0x09
    // Tabla de calibración posición relativa -> altura real.
    void set_encoder_calibration(
        uint8_t body,
        const int32_t *positions,
        const uint16_t *heights_mm,
        uint8_t point_count
    );

    // K 0x10
    // 0 = NORMAL
    // 1 = BÁSICO
    void set_hydraulic_management_mode(
        uint8_t mode
    );


    // K 0x11
    // Umbral de demanda hidráulica fuerte.
    void set_hydraulic_high_command_threshold(
        uint16_t threshold
    );


    // K 0x12
    // Máximo de cuerpos con demanda fuerte simultánea.
    void set_hydraulic_max_high_demand_bodies(
        uint8_t max_bodies
    );


    // K 0x13
    // Porcentaje aplicado a demandas fuertes secundarias.
    void set_hydraulic_secondary_percent(
        uint8_t percent
    );

    // K 0x14
    // Kp del control de altura, enviado x100.
    void set_height_control_kp(
        float kp
    );


    // K 0x15
    // Ki del control de altura, enviado x100.
    void set_height_control_ki(
        float ki
    );


    // K 0x16
    // Kd del control de altura, enviado x100.
    void set_height_control_kd(
        float kd
    );


    // K 0x17
    // Banda muerta en mm, enviada x100.
    void set_height_control_deadband(
        float deadband_mm
    );

        // K 0x18
    // Compensación hidráulica de subida por cuerpo, en porcentaje.
    void set_height_up_compensation_percent(
        uint8_t body,
        int8_t percent
    );


    // K 0x19
    // Compensación hidráulica de bajada por cuerpo, en porcentaje.
    void set_height_down_compensation_percent(
        uint8_t body,
        int8_t percent
    );


    // K 0x1A
    // Habilitación individual de cuerpo.
    void set_body_enabled(
        uint8_t body,
        bool enabled
    );

    // K 0x1B - Corriente minima de subida.
    void set_height_up_minimum_current(
        uint8_t body,
        uint16_t current_ma
    );

    // K 0x1C - Corriente minima de bajada.
    void set_height_down_minimum_current(
        uint8_t body,
        uint16_t current_ma
    );

private:

    // ============================================================
    // Boost.Asio
    // ============================================================

    boost::asio::io_context io;

    boost::asio::serial_port port;

    std::array<uint8_t, BUFSIZE> rx_buffer {};

    std::thread comm_thread;

    std::atomic<bool> running {false};

    config_ack_callback on_config_ack;

  


    // ============================================================
    // Callbacks
    // ============================================================

    encoder_callback on_encoder;

    speed_pulse_callback on_speed_pulse;


    encoder_raw_callback on_encoder_raw;

    encoder_relative_callback on_encoder_relative;

    limit_sensor_callback on_limit_sensor;

    valve_callback on_valve;

    diagnostic_callback on_diagnostic;

    stm32_state_callback on_stm32_state;

    imu_callback on_imu;


    // ============================================================
    // Comunicación serie
    // ============================================================

    void run();

    void read_some();

    void read_handler(
        const boost::system::error_code& error,
        std::size_t bytes_transferred
    );


    // ============================================================
    // protocol::packet_decoder
    // ============================================================

    void handle_packet(
        const uint8_t* payload,
        std::size_t n
    ) override;

    void set_error(
        protocol::packet_decoder::error_code ec
    ) override;


    // ============================================================
    // protocol::packet_encoder
    // ============================================================

    void send_impl(
        const uint8_t* buf,
        uint8_t n
    ) override;
};