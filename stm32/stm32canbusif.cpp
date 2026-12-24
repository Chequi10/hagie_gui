#include "stm32canbusif.h"

#include <algorithm>
#include <iostream>
#include <utility>


stm32canbus_serialif::stm32canbus_serialif(
    const std::string& dev_name,
    unsigned int baudrate)
    :
    io(),
    port(io)
{
    port.open(dev_name);

    port.set_option(
        boost::asio::serial_port_base::baud_rate(baudrate)
    );

    port.set_option(
        boost::asio::serial_port_base::character_size(8)
    );

    port.set_option(
        boost::asio::serial_port_base::parity(
            boost::asio::serial_port_base::parity::none
        )
    );

    port.set_option(
        boost::asio::serial_port_base::stop_bits(
            boost::asio::serial_port_base::stop_bits::one
        )
    );

    port.set_option(
        boost::asio::serial_port_base::flow_control(
            boost::asio::serial_port_base::flow_control::none
        )
    );
}


stm32canbus_serialif::~stm32canbus_serialif()
{
    stop();
}


// ============================================================
// Control
// ============================================================

void stm32canbus_serialif::start()
{
    if (running)
    {
        return;
    }

    running = true;

    comm_thread = std::thread(
        [this]()
        {
            run();
        }
    );
}


void stm32canbus_serialif::stop()
{
    if (!running)
    {
        return;
    }

    running = false;

    boost::system::error_code ec;

    port.cancel(ec);

    io.stop();

    if (comm_thread.joinable())
    {
        comm_thread.join();
    }

    if (port.is_open())
    {
        port.close(ec);
    }
}


bool stm32canbus_serialif::is_running() const
{
    return running;
}


// ============================================================
// Callbacks
// ============================================================

void stm32canbus_serialif::set_encoder_callback(
    encoder_callback callback)
{
    on_encoder = std::move(callback);
}

void stm32canbus_serialif::set_encoder_raw_callback(
    encoder_raw_callback callback)
{
    on_encoder_raw = std::move(callback);
}

void stm32canbus_serialif::set_encoder_relative_callback(
    encoder_relative_callback callback)
{
    on_encoder_relative = std::move(callback);
}

void stm32canbus_serialif::set_limit_sensor_callback(
    limit_sensor_callback callback)
{
    on_limit_sensor = std::move(callback);
}


void stm32canbus_serialif::set_valve_callback(
    valve_callback callback)
{
    on_valve = std::move(callback);
}


void stm32canbus_serialif::set_diagnostic_callback(
    diagnostic_callback callback)
{
    on_diagnostic = std::move(callback);
}


void stm32canbus_serialif::set_stm32_state_callback(
    stm32_state_callback callback)
{
    on_stm32_state = std::move(callback);
}

void stm32canbus_serialif::set_imu_callback(
    imu_callback callback)
{
    on_imu = std::move(callback);
}

void stm32canbus_serialif::set_config_ack_callback(
    config_ack_callback callback)
{
    on_config_ack =
        std::move(callback);
        
}


// ============================================================
// Recepción serie
// ============================================================

void stm32canbus_serialif::run()
{
    read_some();

    io.run();
}


void stm32canbus_serialif::read_some()
{
    if (!running)
    {
        return;
    }

    port.async_read_some(
        boost::asio::buffer(rx_buffer),

        [this](
            const boost::system::error_code& error,
            std::size_t bytes_transferred)
        {
            read_handler(error, bytes_transferred);
        }
    );
}


void stm32canbus_serialif::read_handler(
    const boost::system::error_code& error,
    std::size_t bytes_transferred)
{
    if (error)
    {
        if (running)
        {
            std::cerr
                << "Error puerto serie: "
                << error.message()
                << std::endl;
        }

        return;
    }

    for (std::size_t i = 0;
         i < bytes_transferred;
         ++i)
    {
        protocol::packet_decoder::feed(
            rx_buffer[i]
        );
    }

    read_some();
}


// ============================================================
// Decoder - STM32 -> Jetson
// ============================================================

void stm32canbus_serialif::handle_packet(
    const uint8_t* payload,
    std::size_t n)
{
    if (payload == nullptr || n == 0)
    {
        return;
    }

    const uint8_t opcode = payload[0];

    switch (opcode)
    {
        case 'P':
        {
            if (n != 18 || payload[1] > 1)
            {
                return;
            }

            speed_pulse_state speed;
            speed.valid = payload[1] == 1;

            for (std::size_t i = 2; i < 10; ++i)
            {
                speed.total_pulses =
                    (speed.total_pulses << 8) | uint64_t(payload[i]);
            }

            for (std::size_t i = 10; i < 14; ++i)
            {
                speed.frequency_millihz =
                    (speed.frequency_millihz << 8) |
                    uint32_t(payload[i]);
            }

            for (std::size_t i = 14; i < 18; ++i)
            {
                speed.uptime_ms =
                    (speed.uptime_ms << 8) | uint32_t(payload[i]);
            }

            if (on_speed_pulse)
            {
                on_speed_pulse(speed);
            }
            break;
        }


        // ----------------------------------------------------
        // 'E' - Estado de los 6 encoders
        // ----------------------------------------------------

        case 'E':
        {
            if (n != 13)
            {
                return;
            }

            encoder_state state;

            for (std::size_t i = 0;
                 i < BODY_COUNT;
                 ++i)
            {
                const std::size_t index =
                    1 + (i * 2);

                state.height_mm[i] =
                    static_cast<uint16_t>(
                        (static_cast<uint16_t>(
                            payload[index]
                        ) << 8) |
                        static_cast<uint16_t>(
                            payload[index + 1]
                        )
                    );
            }

            if (on_encoder)
            {
                on_encoder(state);
            }

            break;
        }

                // ----------------------------------------------------
        // 'M' - Posición bruta de los 6 encoders
        // ----------------------------------------------------

        case 'M':
        {
            /*
             * 1 byte opcode +
             * 6 encoders x 8 bytes = 49 bytes.
             */
            if (n != 49)
            {
                return;
            }

            encoder_raw_state state;

            for (std::size_t i = 0;
                 i < BODY_COUNT;
                 ++i)
            {
                const std::size_t index =
                    1 + (i * 8);

                uint64_t value = 0;

                for (std::size_t byte = 0;
                     byte < 8;
                     ++byte)
                {
                    value =
                        (value << 8) |
                        static_cast<uint64_t>(
                            payload[index + byte]
                        );
                }

                state.position[i] =
                    static_cast<int64_t>(value);
            }

            if (on_encoder_raw)
            {
                on_encoder_raw(state);
            }

            break;
        }

                // ----------------------------------------------------
        // 'O' - Posición relativa de los 6 encoders
        //       respecto del HOMING actual
        // ----------------------------------------------------

        case 'O':
        {
            /*
             * 1 byte opcode +
             * 6 encoders x 8 bytes = 49 bytes.
             */
            if (n != 49)
            {
                return;
            }

            encoder_relative_state state;

            for (std::size_t i = 0;
                 i < BODY_COUNT;
                 ++i)
            {
                const std::size_t index =
                    1 + (i * 8);

                uint64_t value = 0;

                for (std::size_t byte = 0;
                     byte < 8;
                     ++byte)
                {
                    value =
                        (value << 8) |
                        static_cast<uint64_t>(
                            payload[index + byte]
                        );
                }

                state.position[i] =
                    static_cast<int64_t>(value);
            }

            if (on_encoder_relative)
            {
                on_encoder_relative(state);
            }

            break;
        }


                // ----------------------------------------------------
        // 'N' - Sensores de límite de los 6 cuerpos
        // ----------------------------------------------------

        case 'N':
        {
            /*
             * [0] = 'N'
             * [1] = sensores inferiores, bits 0..5
             * [2] = sensores superiores, bits 0..5
             */
            if (n != 4)
            {
                return;
            }

            limit_sensor_state state;

            const uint8_t lowerMask = payload[1];
            const uint8_t upperMask = payload[2];
            const uint8_t referencedMask = payload[3];

            for (std::size_t body = 0;
                 body < BODY_COUNT;
                 ++body)
            {
                const uint8_t mask =
                    static_cast<uint8_t>(
                        1U << body
                    );

                state.lower[body] =
                    (lowerMask & mask) != 0;

                state.upper[body] =
                    (upperMask & mask) != 0;
                state.referenced[body] =
                    (referencedMask & mask) != 0;    
            }

            if (on_limit_sensor)
            {
                on_limit_sensor(state);
            }

            break;
        }


        // ----------------------------------------------------
        // 'F' - Estado de las 6 válvulas
        // ----------------------------------------------------

        case 'F':
        {
            if (n != 13)
            {
                return;
            }

            valve_state state;

            for (std::size_t i = 0;
                 i < BODY_COUNT;
                 ++i)
            {
                const std::size_t index =
                    1 + (i * 2);

                uint16_t raw =
                    static_cast<uint16_t>(
                        (static_cast<uint16_t>(
                            payload[index]
                        ) << 8) |
                        static_cast<uint16_t>(
                            payload[index + 1]
                        )
                    );

                state.command[i] =
                    static_cast<int16_t>(raw);
            }

            if (on_valve)
            {
                on_valve(state);
            }

            break;
        }


        // ----------------------------------------------------
        // 'G' - Diagnóstico
        // ----------------------------------------------------

        case 'G':
        {
            if (n != 47 && n != 60 && n != 69 && n != 77 && n != 78)
            {
                return;
            }

            diagnostic_state state;

            if (n == 60 || n == 69 || n == 77 || n == 78)
            {
                state.ax020800_connected = payload[47] != 0;

                auto read32 = [&](int index) -> uint32_t
                {
                    return
                        (static_cast<uint32_t>(payload[index]) << 24) |
                        (static_cast<uint32_t>(payload[index + 1]) << 16) |
                        (static_cast<uint32_t>(payload[index + 2]) << 8) |
                         static_cast<uint32_t>(payload[index + 3]);
                };

                state.ax020800_rx_count = read32(48);
                state.ax020800_tx_count = read32(52);
                state.ax020800_tx_errors = read32(56);
            }

            if (n == 69 || n == 77 || n == 78)
            {
                state.ax020800_current_valid =
                    payload[60] != 0;

                state.ax020800_current_1_raw =
                    (static_cast<uint16_t>(payload[61]) << 8) |
                     static_cast<uint16_t>(payload[62]);

                state.ax020800_current_2_raw =
                    (static_cast<uint16_t>(payload[63]) << 8) |
                     static_cast<uint16_t>(payload[64]);

                state.ax020800_current_rx_count =
                    (static_cast<uint32_t>(payload[65]) << 24) |
                    (static_cast<uint32_t>(payload[66]) << 16) |
                    (static_cast<uint32_t>(payload[67]) << 8) |
                     static_cast<uint32_t>(payload[68]);

            if (n == 77 || n == 78)
            {
                state.ax020800_current_3to4_valid =
                    state.ax020800_current_valid;

                state.ax020800_current_5to6_valid =
                    (n == 78)
                    ? (payload[77] != 0)
                    : state.ax020800_current_valid;

                auto read16 = [&](int index) -> uint16_t
                {
                    return (static_cast<uint16_t>(payload[index]) << 8) |
                            static_cast<uint16_t>(payload[index + 1]);
                };

                state.ax020800_current_3_raw = read16(69);
                state.ax020800_current_4_raw = read16(71);
                state.ax020800_current_5_raw = read16(73);
                state.ax020800_current_6_raw = read16(75);
            }

            }

            state.axiomatic_rx_dropped =
                (static_cast<uint32_t>(payload[1]) << 24) |
                (static_cast<uint32_t>(payload[2]) << 16) |
                (static_cast<uint32_t>(payload[3]) << 8)  |
                 static_cast<uint32_t>(payload[4]);

            state.jetson_connection_ok =
                payload[5] != 0;

            state.axiomatic_modules =
                payload[6];
            state.uart_error_count =
                (static_cast<uint32_t>(payload[7]) << 24) |
                (static_cast<uint32_t>(payload[8]) << 16) |
                (static_cast<uint32_t>(payload[9]) << 8)  |
                static_cast<uint32_t>(payload[10]);    

                state.jetson_tx_queue_dropped =
                (static_cast<uint32_t>(payload[11]) << 24) |
                (static_cast<uint32_t>(payload[12]) << 16) |
                (static_cast<uint32_t>(payload[13]) << 8)  |
                static_cast<uint32_t>(payload[14]);

                state.jetson_tx_dma_errors =
                (static_cast<uint32_t>(payload[15]) << 24) |
                (static_cast<uint32_t>(payload[16]) << 16) |
                (static_cast<uint32_t>(payload[17]) << 8)  |
                static_cast<uint32_t>(payload[18]);

                state.system_faults =
                (static_cast<uint32_t>(payload[19]) << 24) |
                (static_cast<uint32_t>(payload[20]) << 16) |
                (static_cast<uint32_t>(payload[21]) << 8)  |
                static_cast<uint32_t>(payload[22]);


            for (std::size_t body = 0;
                body < BODY_COUNT;
                ++body)
            {
                std::size_t index =
                    23 + (body * 4);

                state.body_faults[body] =
                    (static_cast<uint32_t>(payload[index]) << 24) |
                    (static_cast<uint32_t>(payload[index + 1]) << 16) |
                    (static_cast<uint32_t>(payload[index + 2]) << 8) |
                    static_cast<uint32_t>(payload[index + 3]);
            }

            if (on_diagnostic)
            {
                on_diagnostic(state);
            }

            break;
        }


        // ----------------------------------------------------
        // 'H' - Estado general STM32
        // ----------------------------------------------------

        case 'H':
        {
            if (n != 9)
            {
                return;
            }

            stm32_state state;

            state.jetson_connection_ok =
                payload[1] != 0;

            state.uptime_ticks =
                (static_cast<uint32_t>(payload[2]) << 24) |
                (static_cast<uint32_t>(payload[3]) << 16) |
                (static_cast<uint32_t>(payload[4]) << 8)  |
                 static_cast<uint32_t>(payload[5]);

            state.encoder_count =
                payload[6];

            state.body_count =
                payload[7];

            state.axiomatic_modules =
                payload[8];

            if (on_stm32_state)
            {
                on_stm32_state(state);
            }

            break;
        }

        // ----------------------------------------------------
        // 'I' - Estado IMU
        // ----------------------------------------------------

        case 'I':
        {
            if (n != 20)
            {
                return;
            }

            imu_state state;

            state.valid =
                payload[1] != 0;

            auto read_int16_be =
                [payload](std::size_t index) -> int16_t
            {
                uint16_t raw =
                    static_cast<uint16_t>(
                        (static_cast<uint16_t>(payload[index]) << 8) |
                        static_cast<uint16_t>(payload[index + 1])
                    );

                return static_cast<int16_t>(raw);
            };

            state.roll_deg =
                static_cast<float>(
                    read_int16_be(2)
                ) / 100.0f;

            state.pitch_deg =
                static_cast<float>(
                    read_int16_be(4)
                ) / 100.0f;

            state.gravity_deg =
                static_cast<float>(
                    read_int16_be(6)
                ) / 100.0f;

            state.gyro_roll_dps=
                static_cast<float>(
                    read_int16_be(8)
                ) / 100.0f;

            state.gyro_pitch_dps =
                static_cast<float>(
                    read_int16_be(10)
                ) / 100.0f;

            state.gyro_yaw_dps=
                static_cast<float>(
                    read_int16_be(12)
                ) / 100.0f;

            state.accel_x_mps2 =
                static_cast<float>(
                    read_int16_be(14)
                ) / 1000.0f;

            state.accel_y_mps2 =
                static_cast<float>(
                    read_int16_be(16)
                ) / 1000.0f;

            state.accel_z_mps2 =
                static_cast<float>(
                    read_int16_be(18)
                ) / 1000.0f;

            if (on_imu)
            {
                on_imu(state);
            }

            break;
        }

        // ----------------------------------------------------
        // 'L' - ACK de configuración STM32
        // ----------------------------------------------------

        case 'L':
        {
            if (n != 12)
            {
                return;
            }

            config_ack ack;

            ack.subcommand =
                payload[1];

            ack.body =
                payload[2];

            ack.status =
                payload[3];

            ack.value1 =
                (static_cast<uint32_t>(payload[4]) << 24) |
                (static_cast<uint32_t>(payload[5]) << 16) |
                (static_cast<uint32_t>(payload[6]) << 8)  |
                static_cast<uint32_t>(payload[7]);

            ack.value2 =
                (static_cast<uint32_t>(payload[8]) << 24) |
                (static_cast<uint32_t>(payload[9]) << 16) |
                (static_cast<uint32_t>(payload[10]) << 8) |
                static_cast<uint32_t>(payload[11]);

            if (on_config_ack)
            {
                on_config_ack(
                    ack
                );
            }

            break;
        }

        default:
        {
            set_error(
                protocol::packet_decoder::error_code::
                    unknown_opcode
            );

            break;
        }
    }
}


void stm32canbus_serialif::set_error(
    protocol::packet_decoder::error_code ec)
{
    std::cerr
        << "Error protocolo: "
        << static_cast<int>(ec)
        << std::endl;
}


// ============================================================
// Encoder - Jetson -> STM32
// ============================================================

// 'A' - Heartbeat

void stm32canbus_serialif::send_heartbeat()
{
    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'A';

    protocol::packet_encoder::send(1);
}


// 'B' - Comando de válvula

void stm32canbus_serialif::set_valve_command(
    uint8_t body,
    int16_t command)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    command =
        std::clamp<int16_t>(
            command,
            -1000,
            1000
        );

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'B';
    payload[1] = body;

    const uint16_t raw =
        static_cast<uint16_t>(command);

    payload[2] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            raw & 0xFF
        );

    protocol::packet_encoder::send(4);
}


// 'C' - Detener todas las válvulas

void stm32canbus_serialif::stop_all_valves()
{
    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'C';

    protocol::packet_encoder::send(1);
}


// 'D' - Altura objetivo

void stm32canbus_serialif::set_target_height(
    uint8_t body,
    uint16_t height_mm)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'D';
    payload[1] = body;

    payload[2] =
        static_cast<uint8_t>(
            (height_mm >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            height_mm & 0xFF
        );

    protocol::packet_encoder::send(4);
}

// 'J' - Reconocer / limpiar falla NO_MOVEMENT

void stm32canbus_serialif::clear_body_fault(
    uint8_t body)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'J';
    payload[1] = body;

    protocol::packet_encoder::send(2);
}

// ============================================================
// OPCODE 'K' - Configuración runtime STM32
// ============================================================


// ------------------------------------------------------------
// K 0x01 - Límites de altura por cuerpo
// ------------------------------------------------------------

void stm32canbus_serialif::set_body_limits(
    uint8_t body,
    uint16_t min_height_mm,
    uint16_t max_height_mm)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    if (min_height_mm >= max_height_mm)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x01;
    payload[2] = body;

    payload[3] =
        static_cast<uint8_t>(
            (min_height_mm >> 8) & 0xFF
        );

    payload[4] =
        static_cast<uint8_t>(
            min_height_mm & 0xFF
        );

    payload[5] =
        static_cast<uint8_t>(
            (max_height_mm >> 8) & 0xFF
        );

    payload[6] =
        static_cast<uint8_t>(
            max_height_mm & 0xFF
        );

    protocol::packet_encoder::send(7);
}


// ------------------------------------------------------------
// K 0x02 - Umbral de comando
// ------------------------------------------------------------

void stm32canbus_serialif::set_move_command_threshold(
    uint16_t threshold)
{
    if (threshold == 0 ||
        threshold > 1000)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x02;

    payload[2] =
        static_cast<uint8_t>(
            (threshold >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            threshold & 0xFF
        );

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x03 - Movimiento mínimo en mm
// ------------------------------------------------------------

void stm32canbus_serialif::set_min_body_movement(
    float movement_mm)
{
    if (movement_mm <= 0.0f)
    {
        return;
    }

    uint32_t scaled =
        static_cast<uint32_t>(
            movement_mm * 100.0f + 0.5f
        );

    if (scaled == 0 ||
        scaled > 65535)
    {
        return;
    }

    uint16_t raw =
        static_cast<uint16_t>(scaled);

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x03;

    payload[2] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            raw & 0xFF
        );

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x04 - Timeout NO_MOVEMENT
// ------------------------------------------------------------

void stm32canbus_serialif::set_no_movement_timeout(
    uint32_t timeout_ms)
{
    if (timeout_ms < 100 ||
        timeout_ms > 60000)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x04;

    payload[2] =
        static_cast<uint8_t>(
            (timeout_ms >> 24) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            (timeout_ms >> 16) & 0xFF
        );

    payload[4] =
        static_cast<uint8_t>(
            (timeout_ms >> 8) & 0xFF
        );

    payload[5] =
        static_cast<uint8_t>(
            timeout_ms & 0xFF
        );

    protocol::packet_encoder::send(6);
}


// ------------------------------------------------------------
// K 0x05 - Timeout de consigna AUTO
// ------------------------------------------------------------

void stm32canbus_serialif::set_target_timeout(
    uint32_t timeout_ms)
{
    if (timeout_ms < 100 ||
        timeout_ms > 60000)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x05;

    payload[2] =
        static_cast<uint8_t>(
            (timeout_ms >> 24) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            (timeout_ms >> 16) & 0xFF
        );

    payload[4] =
        static_cast<uint8_t>(
            (timeout_ms >> 8) & 0xFF
        );

    payload[5] =
        static_cast<uint8_t>(
            timeout_ms & 0xFF
        );

    protocol::packet_encoder::send(6);
}


// ------------------------------------------------------------
// K 0x06 - Sentido del encoder
// ------------------------------------------------------------

void stm32canbus_serialif::set_encoder_direction(
    uint8_t body,
    uint8_t direction)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    if (direction > 1)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x06;
    payload[2] = body;
    payload[3] = direction;

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x07 - Escala encoder en mm/pulso
// ------------------------------------------------------------

void stm32canbus_serialif::set_encoder_scale(
    uint8_t body,
    float mm_per_pulse)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    if (mm_per_pulse <= 0.0f)
    {
        return;
    }

    double scaled =
        static_cast<double>(
            mm_per_pulse
        ) * 100000.0;

    if (scaled < 1.0 ||
        scaled > 4294967295.0)
    {
        return;
    }

    uint32_t raw =
        static_cast<uint32_t>(
            scaled + 0.5
        );

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x07;
    payload[2] = body;

    payload[3] =
        static_cast<uint8_t>(
            (raw >> 24) & 0xFF
        );

    payload[4] =
        static_cast<uint8_t>(
            (raw >> 16) & 0xFF
        );

    payload[5] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );

    payload[6] =
        static_cast<uint8_t>(
            raw & 0xFF
        );

    protocol::packet_encoder::send(7);
}
// ------------------------------------------------------------
// K 0x08 - Máximo de recorrido relativo del encoder
// ------------------------------------------------------------

void stm32canbus_serialif::set_encoder_maximum(
    uint8_t body,
    uint32_t maximum_count)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x08;
    payload[2] = body;

    payload[3] =
        static_cast<uint8_t>(
            (maximum_count >> 24) & 0xFF
        );

    payload[4] =
        static_cast<uint8_t>(
            (maximum_count >> 16) & 0xFF
        );

    payload[5] =
        static_cast<uint8_t>(
            (maximum_count >> 8) & 0xFF
        );

    payload[6] =
        static_cast<uint8_t>(
            maximum_count & 0xFF
        );

    protocol::packet_encoder::send(7);
}

// ------------------------------------------------------------
// K 0x09 - Tabla de calibración del encoder
// ------------------------------------------------------------

void stm32canbus_serialif::set_encoder_calibration(
    uint8_t body,
    const int32_t *positions,
    const uint16_t *heights_mm,
    uint8_t point_count)
{
    constexpr uint8_t MAX_POINTS =
        15;

    if (body >= BODY_COUNT ||
        point_count > MAX_POINTS)
    {
        return;
    }

    if (point_count > 0 &&
        (positions == nullptr ||
         heights_mm == nullptr))
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x09;
    payload[2] = body;
    payload[3] = point_count;

    for (uint8_t point = 0;
         point < point_count;
         ++point)
    {
        const std::size_t index =
            4U +
            static_cast<std::size_t>(
                point
            ) * 6U;

        const uint32_t rawPosition =
            static_cast<uint32_t>(
                positions[point]
            );

        payload[index] =
            static_cast<uint8_t>(
                (rawPosition >> 24) & 0xFF
            );

        payload[index + 1] =
            static_cast<uint8_t>(
                (rawPosition >> 16) & 0xFF
            );

        payload[index + 2] =
            static_cast<uint8_t>(
                (rawPosition >> 8) & 0xFF
            );

        payload[index + 3] =
            static_cast<uint8_t>(
                rawPosition & 0xFF
            );

        payload[index + 4] =
            static_cast<uint8_t>(
                (heights_mm[point] >> 8) & 0xFF
            );

        payload[index + 5] =
            static_cast<uint8_t>(
                heights_mm[point] & 0xFF
            );
    }

    protocol::packet_encoder::send(
        4U +
        static_cast<std::size_t>(
            point_count
        ) * 6U
    );
}
// ------------------------------------------------------------
// K 0x10 - Modo gestión hidráulica
// ------------------------------------------------------------

void stm32canbus_serialif::set_hydraulic_management_mode(
    uint8_t mode)
{
    if (mode > 1)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x10;
    payload[2] = mode;

    protocol::packet_encoder::send(3);
}


// ------------------------------------------------------------
// K 0x11 - Umbral demanda hidráulica fuerte
// ------------------------------------------------------------

void stm32canbus_serialif::
    set_hydraulic_high_command_threshold(
        uint16_t threshold)
{
    if (threshold == 0 ||
        threshold > 1000)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x11;

    payload[2] =
        static_cast<uint8_t>(
            (threshold >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            threshold & 0xFF
        );

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x12 - Máximo de demandas fuertes
// ------------------------------------------------------------

void stm32canbus_serialif::
    set_hydraulic_max_high_demand_bodies(
        uint8_t max_bodies)
{
    if (max_bodies == 0 ||
        max_bodies > BODY_COUNT)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x12;
    payload[2] = max_bodies;

    protocol::packet_encoder::send(3);
}


// ------------------------------------------------------------
// K 0x13 - Porcentaje demandas secundarias
// ------------------------------------------------------------

void stm32canbus_serialif::
    set_hydraulic_secondary_percent(
        uint8_t percent)
{
    if (percent > 100)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x13;
    payload[2] = percent;

    protocol::packet_encoder::send(3);
}

// ------------------------------------------------------------
// K 0x14 - Ganancia proporcional Kp
// ------------------------------------------------------------

void stm32canbus_serialif::set_height_control_kp(
    float kp)
{
    if (kp < 0.0f ||
        kp > 100.0f)
    {
        return;
    }

    uint16_t raw =
        static_cast<uint16_t>(
            kp * 100.0f + 0.5f
        );

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x14;

    payload[2] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            raw & 0xFF
        );

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x15 - Ganancia integral Ki
// ------------------------------------------------------------

void stm32canbus_serialif::set_height_control_ki(
    float ki)
{
    if (ki < 0.0f ||
        ki > 100.0f)
    {
        return;
    }

    uint16_t raw =
        static_cast<uint16_t>(
            ki * 100.0f + 0.5f
        );

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x15;

    payload[2] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            raw & 0xFF
        );

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x16 - Ganancia derivativa Kd
// ------------------------------------------------------------

void stm32canbus_serialif::set_height_control_kd(
    float kd)
{
    if (kd < 0.0f ||
        kd > 100.0f)
    {
        return;
    }

    uint16_t raw =
        static_cast<uint16_t>(
            kd * 100.0f + 0.5f
        );

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x16;

    payload[2] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            raw & 0xFF
        );

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x17 - Banda muerta control de altura
// ------------------------------------------------------------

void stm32canbus_serialif::set_height_control_deadband(
    float deadband_mm)
{
    if (deadband_mm < 0.0f ||
        deadband_mm > 500.0f)
    {
        return;
    }

    uint16_t raw =
        static_cast<uint16_t>(
            deadband_mm * 100.0f + 0.5f
        );

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x17;

    payload[2] =
        static_cast<uint8_t>(
            (raw >> 8) & 0xFF
        );

    payload[3] =
        static_cast<uint8_t>(
            raw & 0xFF
        );

    protocol::packet_encoder::send(4);
}

// ------------------------------------------------------------
// K 0x18 - Compensación hidráulica de SUBIDA por cuerpo
// ------------------------------------------------------------

void stm32canbus_serialif::set_height_up_compensation_percent(
    uint8_t body,
    int8_t percent)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    if (percent < -20 ||
        percent > 20)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x18;
    payload[2] = body;

    /*
     * int8_t -> byte crudo en complemento a dos.
     *
     * Ejemplo:
     *  +10 -> 10
     *  -10 -> 246
     */
    payload[3] =
        static_cast<uint8_t>(
            percent
        );

    protocol::packet_encoder::send(4);
}


// ------------------------------------------------------------
// K 0x19 - Compensación hidráulica de BAJADA por cuerpo
// ------------------------------------------------------------

void stm32canbus_serialif::set_height_down_compensation_percent(
    uint8_t body,
    int8_t percent)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    if (percent < -20 ||
        percent > 20)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x19;
    payload[2] = body;

    payload[3] =
        static_cast<uint8_t>(
            percent
        );

    protocol::packet_encoder::send(4);
}

// ------------------------------------------------------------
// K 0x1A - Habilitación individual de cuerpo
// ------------------------------------------------------------


void stm32canbus_serialif::set_height_up_minimum_current(
    uint8_t body,
    uint16_t current_ma)
{
    if (body >= BODY_COUNT ||
        current_ma > 3000)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x1B;
    payload[2] = body;

    payload[3] =
        static_cast<uint8_t>(
            (current_ma >> 8) & 0xFF
        );

    payload[4] =
        static_cast<uint8_t>(
            current_ma & 0xFF
        );

    protocol::packet_encoder::send(5);
}


void stm32canbus_serialif::set_height_down_minimum_current(
    uint8_t body,
    uint16_t current_ma)
{
    if (body >= BODY_COUNT ||
        current_ma > 3000)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x1C;
    payload[2] = body;

    payload[3] =
        static_cast<uint8_t>(
            (current_ma >> 8) & 0xFF
        );

    payload[4] =
        static_cast<uint8_t>(
            current_ma & 0xFF
        );

    protocol::packet_encoder::send(5);
}

void stm32canbus_serialif::set_body_enabled(
    uint8_t body,
    bool enabled)
{
    if (body >= BODY_COUNT)
    {
        return;
    }

    uint8_t* payload =
        protocol::packet_encoder::
            get_payload_buffer();

    payload[0] = 'K';
    payload[1] = 0x1A;
    payload[2] = body;
    payload[3] =
        enabled ? 1 : 0;

    protocol::packet_encoder::send(4);
}


// ============================================================
// Envío físico por Boost.Asio
// ============================================================

void stm32canbus_serialif::send_impl(
    const uint8_t* buf,
    uint8_t n)
{
    if (!port.is_open())
    {
        return;
    }

    boost::asio::write(
        port,
        boost::asio::buffer(buf, n)
    );
}

void stm32canbus_serialif::set_speed_pulse_callback(
    speed_pulse_callback callback)
{
    on_speed_pulse = std::move(callback);
}
