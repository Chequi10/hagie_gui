#include "stm32_worker.h"

#include <chrono>
#include <exception>
#include <iostream>
#include <utility>


STM32Worker::STM32Worker(
    HagieState *state,
    const std::string& port,
    uint32_t baudrate)
    : state(state),
      port(port),
      baudrate(baudrate),
      stm32(nullptr),
      running(false)
{
}


STM32Worker::~STM32Worker()
{
    stop();
}


// ============================================================
// START / STOP
// ============================================================

bool STM32Worker::start()
{
    if (running)
    {
        return true;
    }


    try
    {
        stm32 =
            std::make_unique<
                stm32canbus_serialif
            >(
                port,
                baudrate
            );


        configureCallbacks();


        stm32->start();


        running = true;


        workerThread =
            std::thread(
                &STM32Worker::workerLoop,
                this
            );


        /*
         * La interfaz fue creada correctamente.
         *
         * El estado real de comunicación seguirá
         * siendo actualizado por STM32.
         */
        notifyConnectionState(
            true
        );


        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr
            << "STM32Worker start error: "
            << e.what()
            << std::endl;


        stm32.reset();


        running = false;


        if (state != nullptr)
        {
            HagieState::SystemState system =
                state->getSystemState();


            system.stm32_connected =
                false;


            state->setSystemState(
                system
            );
        }


        notifyConnectionState(
            false
        );


        return false;
    }
}


void STM32Worker::stop()
{
    if (!running)
    {
        if (stm32)
        {
            stm32->stop();

            stm32.reset();
        }


        notifyConnectionState(
            false
        );


        return;
    }


    running = false;


    /*
     * Primero intentar dejar el sistema seguro.
     */
    if (stm32)
    {
        try
        {
            stm32->stop_all_valves();
        }
        catch (...)
        {
        }
    }


    if (workerThread.joinable())
    {
        workerThread.join();
    }


    if (stm32)
    {
        stm32->stop();

        stm32.reset();
    }


    if (state != nullptr)
    {
        HagieState::SystemState system =
            state->getSystemState();


        system.stm32_connected =
            false;


        state->setSystemState(
            system
        );
    }


    notifyConnectionState(
        false
    );
}


bool STM32Worker::isRunning() const
{
    return running;
}


// ============================================================
// CALLBACK DE CONEXIÓN
// ============================================================

void STM32Worker::setConnectionCallback(
    connection_callback callback)
{
    onConnection =
        std::move(callback);
}


void STM32Worker::notifyConnectionState(
    bool connected)
{
    /*
     * ========================================================
     * PÉRDIDA DE STM32
     * ========================================================
     *
     * Nunca conservar órdenes de movimiento pendientes.
     */
    if (!connected)
    {
        {
            std::lock_guard<std::mutex> lock(
                txMutex
            );

            txQueue.clear();
        }

        /*
         * La representación local también queda
         * inmediatamente en MANUAL.
         */
        if (state != nullptr)
        {
            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                state->setBodyAutoMode(
                    body,
                    false
                );

                state->setBodyValveCommand(
                    body,
                    0
                );
            }
        }
    }


    /*
     * Avisar a MainWindow.
     *
     * Este callback puede ejecutarse desde el
     * hilo STM32. MainWindow lo pasará al hilo Qt.
     */
    if (onConnection)
    {
        onConnection(
            connected
        );
    }
}


// ============================================================
// COLA TX
// ============================================================

void STM32Worker::enqueueCommand(
    const Command& command)
{
    std::lock_guard<std::mutex> lock(txMutex);

    const auto isMotion = [](const Command& c)
    {
        return c.type == CommandType::SET_TARGET_HEIGHT ||
               c.type == CommandType::SET_VALVE_COMMAND;
    };

    // PARADA TOTAL: eliminar movimientos pendientes.
    if (command.type == CommandType::STOP_ALL_VALVES)
    {
        for (auto it = txQueue.begin();
             it != txQueue.end();)
        {
            if (isMotion(*it) ||
                it->type == CommandType::STOP_ALL_VALVES)
            {
                it = txQueue.erase(it);
            }
            else
            {
                ++it;
            }
        }

        txQueue.push_front(command);
        return;
    }

    // PARADA INDIVIDUAL.
    if (command.type == CommandType::SET_VALVE_COMMAND &&
        command.value == 0)
    {
        for (auto it = txQueue.begin();
             it != txQueue.end();)
        {
            if (isMotion(*it) &&
                it->body == command.body)
            {
                it = txQueue.erase(it);
            }
            else
            {
                ++it;
            }
        }

        // Mantener prioridad de una parada total pendiente.
        auto position = txQueue.begin();

        while (position != txQueue.end() &&
               position->type == CommandType::STOP_ALL_VALVES)
        {
            ++position;
        }

        txQueue.insert(position, command);
        return;
    }

    // Evitar acumulacion de consignas consecutivas.
    if (command.type == CommandType::SET_TARGET_HEIGHT)
    {
        for (auto it = txQueue.rbegin();
             it != txQueue.rend(); ++it)
        {
            if (it->type != CommandType::SET_TARGET_HEIGHT)
                break;

            if (it->body == command.body)
            {
                *it = command;
                return;
            }
        }
    }

    txQueue.push_back(command);
}


void STM32Worker::processTxQueue()
{
    if (!stm32)
    {
        return;
    }


    while (true)
    {
        std::lock_guard<std::mutex> motionLock(
            motionMutex);

        Command command;


        {
            std::lock_guard<std::mutex> lock(
                txMutex
            );


            if (txQueue.empty())
            {
                break;
            }


            command =
                txQueue.front();


            txQueue.pop_front();
        }




        if (playbackInterlocked.load() &&
            (command.type == CommandType::SET_TARGET_HEIGHT ||
             command.type == CommandType::SET_VALVE_COMMAND))
        {
            continue;
        }

        switch (command.type)
        {
            case CommandType::SET_TARGET_HEIGHT:
            {
                


                stm32->set_target_height(
                    command.body,
                    static_cast<uint16_t>(
                        command.value
                    )
                );


                break;
            }


            case CommandType::SET_VALVE_COMMAND:
            {
                stm32->set_valve_command(
                    command.body,
                    command.value
                );


                break;
            }


            case CommandType::STOP_ALL_VALVES:
            {
                stm32->stop_all_valves();


                break;
            }


            case CommandType::CLEAR_BODY_FAULT:
            {
                stm32->clear_body_fault(
                    command.body
                );


                break;
            }


            case CommandType::SET_BODY_LIMITS:
            {
                stm32->set_body_limits(
                    command.body,
                    command.value_u16_1,
                    command.value_u16_2
                );


                break;
            }


            case CommandType::SET_MOVE_COMMAND_THRESHOLD:
            {
                stm32->set_move_command_threshold(
                    command.value_u16_1
                );


                break;
            }


            case CommandType::SET_MIN_BODY_MOVEMENT:
            {
                stm32->set_min_body_movement(
                    command.value_float
                );


                break;
            }


            case CommandType::SET_NO_MOVEMENT_TIMEOUT:
            {
                stm32->set_no_movement_timeout(
                    command.value_u32
                );


                break;
            }


            case CommandType::SET_TARGET_TIMEOUT:
            {
                stm32->set_target_timeout(
                    command.value_u32
                );


                break;
            }


            case CommandType::SET_ENCODER_DIRECTION:
            {
                stm32->set_encoder_direction(
                    command.body,
                    static_cast<uint8_t>(
                        command.value
                    )
                );


                break;
            }


            case CommandType::SET_ENCODER_SCALE:
            {
                stm32->set_encoder_scale(
                    command.body,
                    command.value_float
                );


                break;
            }
    
            case CommandType::SET_HYDRAULIC_MANAGEMENT_MODE:
            {
                stm32->set_hydraulic_management_mode(
                    static_cast<uint8_t>(
                        command.value
                    )
                );

                break;
            }


            case CommandType::SET_HYDRAULIC_HIGH_COMMAND_THRESHOLD:
            {
                stm32->set_hydraulic_high_command_threshold(
                    command.value_u16_1
                );

                break;
            }


            case CommandType::SET_HYDRAULIC_MAX_HIGH_DEMAND_BODIES:
            {
                stm32->set_hydraulic_max_high_demand_bodies(
                    static_cast<uint8_t>(
                        command.value
                    )
                );

                break;
            }


            case CommandType::SET_HYDRAULIC_SECONDARY_PERCENT:
            {
                stm32->set_hydraulic_secondary_percent(
                    static_cast<uint8_t>(
                        command.value
                    )
                );

                break;
            }

            case CommandType::SET_HEIGHT_CONTROL_KP:
            {
                stm32->set_height_control_kp(
                    command.value_float
                );

                break;
            }


            case CommandType::SET_HEIGHT_CONTROL_KI:
            {
                stm32->set_height_control_ki(
                    command.value_float
                );

                break;
            }


            case CommandType::SET_HEIGHT_CONTROL_KD:
            {
                stm32->set_height_control_kd(
                    command.value_float
                );

                break;
            }


            case CommandType::SET_HEIGHT_CONTROL_DEADBAND:
            {
                stm32->set_height_control_deadband(
                    command.value_float
                );

                break;
            }
        }
    }
}


// ============================================================
// COMANDOS HACIA STM32
// ============================================================

void STM32Worker::setTargetHeight(
    uint8_t body,
    uint16_t height_mm)
{

    std::lock_guard<std::mutex> motionLock(
        motionMutex);

    if (playbackInterlocked.load())
        return;

    if (!running)
    {
        return;
    }

    
    enqueueCommand(
        {
            CommandType::SET_TARGET_HEIGHT,
            body,
            static_cast<int16_t>(
                height_mm
            )
        }
    );


    if (state != nullptr &&
        body < HagieState::BODY_COUNT)
    {
        state->setBodyTarget(
            body,
            height_mm
        );


        state->setBodyAutoMode(
            body,
            true
        );
    }
}


void STM32Worker::setValveCommand(
    uint8_t body,
    int16_t command)
{

    std::lock_guard<std::mutex> motionLock(
        motionMutex);

    if (playbackInterlocked.load())
        return;

    if (!running)
    {
        return;
    }


    enqueueCommand(
        {
            CommandType::SET_VALVE_COMMAND,
            body,
            command
        }
    );


    if (state != nullptr &&
        body < HagieState::BODY_COUNT)
    {
        state->setBodyAutoMode(
            body,
            false
        );
    }
}


void STM32Worker::setPlaybackInterlock(bool enabled)
{
    std::lock_guard<std::mutex> motionLock(
        motionMutex);

    playbackInterlocked.store(enabled);

    {
        std::lock_guard<std::mutex> lock(txMutex);

        for (auto it = txQueue.begin();
             it != txQueue.end();)
        {
            if (it->type == CommandType::SET_TARGET_HEIGHT ||
                it->type == CommandType::SET_VALVE_COMMAND)
            {
                it = txQueue.erase(it);
            }
            else
            {
                ++it;
            }
        }

        if (enabled)
        {
            txQueue.push_front(
                {CommandType::STOP_ALL_VALVES, 0, 0});
        }
    }

    if (state != nullptr)
    {
        for (std::size_t body = 0;
             body < HagieState::BODY_COUNT;
             ++body)
        {
            state->setBodyAutoMode(body, false);
        }
    }
}

void STM32Worker::stopAllValves()
{
    std::lock_guard<std::mutex> motionLock(
        motionMutex);

    if (!running)
    {
        return;
    }


    enqueueCommand(
        {
            CommandType::STOP_ALL_VALVES,
            0,
            0
        }
    );


    if (state != nullptr)
    {
        for (std::size_t body = 0;
             body < HagieState::BODY_COUNT;
             ++body)
        {
            state->setBodyAutoMode(
                body,
                false
            );
        }
    }
}


void STM32Worker::clearBodyFault(
    uint8_t body)
{
    if (!running)
    {
        return;
    }


    enqueueCommand(
        {
            CommandType::CLEAR_BODY_FAULT,
            body,
            0
        }
    );
}


// ============================================================
// CONFIGURACIÓN RUNTIME
// ============================================================

void STM32Worker::setBodyLimits(
    uint8_t body,
    uint16_t min_height_mm,
    uint16_t max_height_mm)
{
    if (body >=
        HagieState::BODY_COUNT)
    {
        return;
    }


    std::lock_guard<std::mutex> lock(
        configMutex
    );


    runtimeConfig.min_height_mm[body] =
        min_height_mm;


    runtimeConfig.max_height_mm[body] =
        max_height_mm;


    runtimeConfig.valid =
        true;
}


void STM32Worker::setMoveCommandThreshold(
    uint16_t threshold)
{
    std::lock_guard<std::mutex> lock(
        configMutex
    );


    runtimeConfig.move_command_threshold =
        threshold;


    runtimeConfig.valid =
        true;
}


void STM32Worker::setMinBodyMovement(
    float movement_mm)
{
    std::lock_guard<std::mutex> lock(
        configMutex
    );


    runtimeConfig.min_body_movement_mm =
        movement_mm;


    runtimeConfig.valid =
        true;
}


void STM32Worker::setNoMovementTimeout(
    uint32_t timeout_ms)
{
    std::lock_guard<std::mutex> lock(
        configMutex
    );


    runtimeConfig.no_movement_timeout_ms =
        timeout_ms;


    runtimeConfig.valid =
        true;
}


void STM32Worker::setTargetTimeout(
    uint32_t timeout_ms)
{
    std::lock_guard<std::mutex> lock(
        configMutex
    );


    runtimeConfig.target_timeout_ms =
        timeout_ms;


    runtimeConfig.valid =
        true;
}


void STM32Worker::setEncoderDirection(
    uint8_t body,
    uint8_t direction)
{
    if (body >=
        HagieState::BODY_COUNT)
    {
        return;
    }


    std::lock_guard<std::mutex> lock(
        configMutex
    );


    runtimeConfig.encoder_direction[body] =
        direction;


    runtimeConfig.valid =
        true;
}


void STM32Worker::setEncoderScale(
    uint8_t body,
    float mm_per_pulse)
{
    if (body >=
        HagieState::BODY_COUNT)
    {
        return;
    }


    std::lock_guard<std::mutex> lock(
        configMutex
    );


    runtimeConfig.encoder_scale[body] =
        mm_per_pulse;


    runtimeConfig.valid =
        true;
}

void STM32Worker::setEncoderMaximum(
    uint8_t body,
    uint32_t maximum_count)
{
    if (body >=
        HagieState::BODY_COUNT)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.encoder_maximum[body] =
        maximum_count;

    runtimeConfig.valid =
        true;
}

void STM32Worker::setEncoderCalibration(
    uint8_t body,
    const int32_t *positions,
    const uint16_t *heights_mm,
    uint8_t point_count)
{
    if (body >= HagieState::BODY_COUNT ||
        point_count >
            MAX_ENCODER_CALIBRATION_POINTS)
    {
        return;
    }

    if (point_count > 0 &&
        (positions == nullptr ||
         heights_mm == nullptr))
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    /*
     * Invalidar temporalmente la tabla mientras
     * se reemplazan sus puntos.
     */
    runtimeConfig
        .encoder_calibration_count[body] =
        0;

    for (std::size_t point = 0;
         point <
            MAX_ENCODER_CALIBRATION_POINTS;
         ++point)
    {
        runtimeConfig
            .encoder_calibration_position
                [body][point] =
            0;

        runtimeConfig
            .encoder_calibration_height_mm
                [body][point] =
            0;
    }

    for (uint8_t point = 0;
         point < point_count;
         ++point)
    {
        runtimeConfig
            .encoder_calibration_position
                [body][point] =
            positions[point];

        runtimeConfig
            .encoder_calibration_height_mm
                [body][point] =
            heights_mm[point];
    }

    runtimeConfig
        .encoder_calibration_count[body] =
        point_count;

    runtimeConfig.valid =
        true;
}

void STM32Worker::setHydraulicManagementMode(
    uint8_t mode)
{
    if (mode > 1)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.hydraulic_management_mode =
        mode;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHydraulicHighCommandThreshold(
    uint16_t threshold)
{
    if (threshold == 0 ||
        threshold > 1000)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.hydraulic_high_command_threshold =
        threshold;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHydraulicMaxHighDemandBodies(
    uint8_t max_bodies)
{
    if (max_bodies == 0 ||
        max_bodies >
            HagieState::BODY_COUNT)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.hydraulic_max_high_demand_bodies =
        max_bodies;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHydraulicSecondaryPercent(
    uint8_t percent)
{
    if (percent > 100)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.hydraulic_secondary_percent =
        percent;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHeightControlKp(
    float kp)
{
    if (kp < 0.0f ||
        kp > 100.0f)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.height_control_kp =
        kp;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHeightControlKi(
    float ki)
{
    if (ki < 0.0f ||
        ki > 100.0f)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.height_control_ki =
        ki;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHeightControlKd(
    float kd)
{
    if (kd < 0.0f ||
        kd > 100.0f)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.height_control_kd =
        kd;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHeightControlDeadband(
    float deadband_mm)
{
    if (deadband_mm < 0.0f ||
        deadband_mm > 500.0f)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.height_control_deadband_mm =
        deadband_mm;

    runtimeConfig.valid =
        true;
}

void STM32Worker::setHeightUpCompensationPercent(
    uint8_t body,
    int8_t percent)
{
    if (body >= HagieState::BODY_COUNT)
    {
        return;
    }

    if (percent < -20 ||
        percent > 20)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig
        .height_up_compensation_percent[body] =
        percent;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHeightDownCompensationPercent(
    uint8_t body,
    int8_t percent)
{
    if (body >= HagieState::BODY_COUNT)
    {
        return;
    }

    if (percent < -20 ||
        percent > 20)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig
        .height_down_compensation_percent[body] =
        percent;

    runtimeConfig.valid =
        true;
}


// ============================================================
// SINCRONIZACIÓN CONFIGURACIÓN
// ============================================================


void STM32Worker::setHeightUpMinimumCurrent(
    uint8_t body,
    uint16_t current_ma)
{
    if (body >= HagieState::BODY_COUNT ||
        current_ma > 3000)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig
        .height_up_minimum_current_ma[body] =
        current_ma;

    runtimeConfig.valid =
        true;
}


void STM32Worker::setHeightDownMinimumCurrent(
    uint8_t body,
    uint16_t current_ma)
{
    if (body >= HagieState::BODY_COUNT ||
        current_ma > 3000)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig
        .height_down_minimum_current_ma[body] =
        current_ma;

    runtimeConfig.valid =
        true;
}

void STM32Worker::enqueueRuntimeConfiguration()
{
    {
        std::lock_guard<std::mutex> lock(
            configMutex
        );


        if (!runtimeConfig.valid)
        {
            return;
        }
    }


    beginConfigurationSync();
}


void STM32Worker::setBodyEnabled(
    uint8_t body,
    bool enabled)
{
    if (body >= HagieState::BODY_COUNT)
    {
        return;
    }

    std::lock_guard<std::mutex> lock(
        configMutex
    );

    runtimeConfig.body_enabled[body] =
        enabled;
}


void STM32Worker::beginConfigurationSync()
{
    {
        std::lock_guard<std::mutex> lock(
            configAckMutex
        );


        configAckLimits.fill(
            false
        );


        configAckDirection.fill(
            false
        );


        configAckScale.fill(
            false
        );


        configAckMoveThreshold =
            false;


        configAckMinMovement =
            false;


        configAckNoMovementTimeout =
            false;


        configAckTargetTimeout =
            false;


        configSyncStatus =
            ConfigSyncStatus::PENDING;
    }


    configSyncStep =
        0;


    configCommandPending =
        false;


    configRetryCount =
        0;


    sendCurrentConfigurationCommand();
}


STM32Worker::ConfigSyncStatus
STM32Worker::getConfigSyncStatus() const
{
    std::lock_guard<std::mutex> lock(
        configAckMutex
    );


    return configSyncStatus;
}


void STM32Worker::sendCurrentConfigurationCommand()
{
    RuntimeConfiguration configCopy;


    {
        std::lock_guard<std::mutex> lock(
            configMutex
        );


        if (!runtimeConfig.valid)
        {
            std::lock_guard<std::mutex> ackLock(
                configAckMutex
            );


            configSyncStatus =
                ConfigSyncStatus::ERROR;


            return;
        }


        configCopy =
            runtimeConfig;
    }


    if (!stm32)
    {
        return;
    }


    if (configSyncStep >=
        CONFIG_SYNC_COMMAND_COUNT)
    {
        std::lock_guard<std::mutex> lock(
            configAckMutex
        );


        configSyncStatus =
            ConfigSyncStatus::SYNCHRONIZED;


        configCommandPending =
            false;


        return;
    }


    /*
     * 0..5 -> K01
     */
    if (configSyncStep <= 5)
    {
        uint8_t body =
            configSyncStep;


        stm32->set_body_limits(
            body,
            configCopy.min_height_mm[body],
            configCopy.max_height_mm[body]
        );
    }


    /*
     * 6 -> K02
     */
    else if (configSyncStep == 6)
    {
        stm32->set_move_command_threshold(
            configCopy.move_command_threshold
        );
    }


    /*
     * 7 -> K03
     */
    else if (configSyncStep == 7)
    {
        stm32->set_min_body_movement(
            configCopy.min_body_movement_mm
        );
    }


    /*
     * 8 -> K04
     */
    else if (configSyncStep == 8)
    {
        stm32->set_no_movement_timeout(
            configCopy.no_movement_timeout_ms
        );
    }


    /*
     * 9 -> K05
     */
    else if (configSyncStep == 9)
    {
        stm32->set_target_timeout(
            configCopy.target_timeout_ms
        );
    }


    /*
     * 10..15 -> K06
     */
    else if (configSyncStep <= 15)
    {
        uint8_t body =
            configSyncStep - 10;


        stm32->set_encoder_direction(
            body,
            configCopy.encoder_direction[body]
        );
    }


       /*
     * 16..21 -> K07
     */
    else if (configSyncStep <= 21)
    {
        uint8_t body =
            configSyncStep - 16;

        stm32->set_encoder_scale(
            body,
            configCopy.encoder_scale[body]
        );
    }


    /*
     * 22 -> K10
     */
    else if (configSyncStep == 22)
    {
        stm32->set_hydraulic_management_mode(
            configCopy.hydraulic_management_mode
        );
    }


    /*
     * 23 -> K11
     */
    else if (configSyncStep == 23)
    {
        stm32->set_hydraulic_high_command_threshold(
            configCopy.hydraulic_high_command_threshold
        );
    }


    /*
     * 24 -> K12
     */
    else if (configSyncStep == 24)
    {
        stm32->set_hydraulic_max_high_demand_bodies(
            configCopy.hydraulic_max_high_demand_bodies
        );
    }


    /*
     * 25 -> K13
     */
    else if (configSyncStep == 25)
    {
        stm32->set_hydraulic_secondary_percent(
            configCopy.hydraulic_secondary_percent
        );
    }

    else if (configSyncStep == 26)
    {
        stm32->set_height_control_kp(
            configCopy.height_control_kp
        );
    }


    else if (configSyncStep == 27)
    {
        stm32->set_height_control_ki(
            configCopy.height_control_ki
        );
    }


    else if (configSyncStep == 28)
    {
        stm32->set_height_control_kd(
            configCopy.height_control_kd
        );
    }


    else if (configSyncStep == 29)
    {
        stm32->set_height_control_deadband(
            configCopy.height_control_deadband_mm
        );
    }

        /*
     * 30..35 -> K18
     * Compensación hidráulica SUBIDA
     */
    else if (configSyncStep <= 35)
    {
        uint8_t body =
            configSyncStep - 30;

        stm32->set_height_up_compensation_percent(
            body,
            configCopy
                .height_up_compensation_percent[body]
        );
    }


    /*
     * 36..41 -> K19
     * Compensación hidráulica BAJADA
     * 42..47  -> K08 máximo encoder cuerpos 0..5
    */
    else if (configSyncStep <= 41)
    {
        uint8_t body =
            configSyncStep - 36;

        stm32->set_height_down_compensation_percent(
            body,
            configCopy
                .height_down_compensation_percent[body]
        );
    }

    /*
    * 42..47 -> K08
    * Máximo relativo del encoder.
    */
    else if (configSyncStep <= 47)
    {
        uint8_t body =
            configSyncStep - 42;

        stm32->set_encoder_maximum(
            body,
            configCopy.encoder_maximum[body]
        );
    }

        /*
     * 48..53 -> K09
     * Tabla de calibración del encoder.
     */
    else if (configSyncStep <= 53)
    {
        const uint8_t body =
            configSyncStep - 48;

        stm32->set_encoder_calibration(
            body,
            configCopy
                .encoder_calibration_position[body]
                .data(),
            configCopy
                .encoder_calibration_height_mm[body]
                .data(),
            configCopy
                .encoder_calibration_count[body]
        );
    }


    /*
     * 54..59 -> K1A
     * Habilitación individual de cuerpos.
     */
    else if (configSyncStep <= 59)
    {
        const uint8_t body =
            configSyncStep - 54;

        stm32->set_body_enabled(
            body,
            configCopy.body_enabled[body]
        );
    }

    /*
     * 60..65 -> K1B
     * Corriente minima de subida.
     */
    else if (configSyncStep <= 65)
    {
        const uint8_t body =
            configSyncStep - 60;

        stm32->set_height_up_minimum_current(
            body,
            configCopy.height_up_minimum_current_ma[body]
        );
    }

    /*
     * 66..71 -> K1C
     * Corriente minima de bajada.
     */
    else if (configSyncStep <= 71)
    {
        const uint8_t body =
            configSyncStep - 66;

        stm32->set_height_down_minimum_current(
            body,
            configCopy.height_down_minimum_current_ma[body]
        );
    }


    configCommandPending =
        true;


    configCommandSentTime =
        std::chrono::steady_clock::now();
}


void STM32Worker::processConfigurationSync()
{
    if (!configCommandPending)
    {
        return;
    }


    auto now =
        std::chrono::steady_clock::now();


    auto elapsed =
        std::chrono::duration_cast<
            std::chrono::milliseconds
        >(
            now -
            configCommandSentTime
        ).count();


    if (elapsed < 250)
    {
        return;
    }


    /*
     * Timeout esperando ACK.
     */
    if (configRetryCount < 3)
    {
        configRetryCount++;


        configCommandPending =
            false;


        sendCurrentConfigurationCommand();


        return;
    }


    /*
     * Demasiados intentos.
     */
    {
        std::lock_guard<std::mutex> lock(
            configAckMutex
        );


        configSyncStatus =
            ConfigSyncStatus::ERROR;
    }


    configCommandPending =
        false;
}


// ============================================================
// CALLBACKS RX
// ============================================================

void STM32Worker::configureCallbacks()
{
    if (!stm32)
    {
        return;
    }


    // --------------------------------------------------------
    // ENCODERS
    // --------------------------------------------------------

    stm32->set_speed_pulse_callback(
        [this](const stm32canbus_serialif::speed_pulse_state& speed)
        {
            if (state == nullptr)
            {
                return;
            }

            HagieState::SpeedState value;
            value.valid = speed.valid;
            value.total_pulses = speed.total_pulses;
            value.frequency_millihz = speed.frequency_millihz;
            value.uptime_ms = speed.uptime_ms;
            state->setSpeedState(value);
        }
    );

    stm32->set_encoder_callback(
        [this](
            const stm32canbus_serialif::encoder_state&
                encoderState)
        {
            if (state == nullptr)
            {
                return;
            }


            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                state->setBodyHeight(
                    body,
                    encoderState.height_mm[body]
                );
            }
        }
    );

        // --------------------------------------------------------
    // ENCODERS - POSICIÓN BRUTA
    // --------------------------------------------------------

    stm32->set_encoder_raw_callback(
        [this](
            const stm32canbus_serialif::encoder_raw_state&
                encoderRawState)
        {
            if (state == nullptr)
            {
                return;
            }

            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                state->setBodyEncoderRawCount(
                    body,
                    encoderRawState.position[body]
                );
            }
        }
    );

        // --------------------------------------------------------
    // ENCODERS - POSICIÓN RELATIVA AL HOMING
    // --------------------------------------------------------

    stm32->set_encoder_relative_callback(
        [this](
            const stm32canbus_serialif::encoder_relative_state&
                encoderRelativeState)
        {
            if (state == nullptr)
            {
                return;
            }

            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                state->setBodyEncoderRelativeCount(
                    body,
                    encoderRelativeState.position[body]
                );
            }
        }
    );


        // --------------------------------------------------------
    // SENSORES DE LÍMITE
    // --------------------------------------------------------

    stm32->set_limit_sensor_callback(
        [this](
            const stm32canbus_serialif::limit_sensor_state&
                limitState)
        {
            if (state == nullptr)
            {
                return;
            }

            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                state->setBodyLowerLimitActive(
                    body,
                    limitState.lower[body]
                );

                state->setBodyUpperLimitActive(
                    body,
                    limitState.upper[body]
                );
                state->setBodyEncoderReferenced(
                    body,
                    limitState.referenced[body]
                );
            }
        }
    );


    // --------------------------------------------------------
    // VÁLVULAS
    // --------------------------------------------------------

    stm32->set_valve_callback(
        [this](
            const stm32canbus_serialif::valve_state&
                valveState)
        {
            if (state == nullptr)
            {
                return;
            }


            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                state->setBodyValveCommand(
                    body,
                    valveState.command[body]
                );
            }
        }
    );


    // --------------------------------------------------------
    // DIAGNÓSTICO
    // --------------------------------------------------------

    stm32->set_diagnostic_callback(
        [this](
            const stm32canbus_serialif::diagnostic_state&
                diagnostic)
        {
            if (state == nullptr)
            {
                return;
            }


            HagieState::SystemState system =
                state->getSystemState();


            system.stm32_connected =
                diagnostic.jetson_connection_ok;


            system.can_ok =
                (
                    (
                        diagnostic.system_faults
                        & 0x10U
                    ) == 0
                );


            system.system_faults =
                diagnostic.system_faults;


            system.axiomatic_modules =
                diagnostic.axiomatic_modules;

            system.axiomatic_rx_dropped =
                diagnostic.axiomatic_rx_dropped;

            system.ax020800_connected =
                diagnostic.ax020800_connected;

            system.ax020800_rx_count =
                diagnostic.ax020800_rx_count;

            system.ax020800_tx_count =
                diagnostic.ax020800_tx_count;

            system.ax020800_tx_errors =
                diagnostic.ax020800_tx_errors;

            system.ax020800_current_valid =
                diagnostic.ax020800_current_valid;

            system.ax020800_current_3to4_valid =
                diagnostic.ax020800_current_3to4_valid;

            system.ax020800_current_5to6_valid =
                diagnostic.ax020800_current_5to6_valid;

            system.ax020800_current_1_raw =
                diagnostic.ax020800_current_1_raw;

            system.ax020800_current_2_raw =
                diagnostic.ax020800_current_2_raw;

            system.ax020800_current_3_raw =
                diagnostic.ax020800_current_3_raw;

            system.ax020800_current_4_raw =
                diagnostic.ax020800_current_4_raw;

            system.ax020800_current_5_raw =
                diagnostic.ax020800_current_5_raw;

            system.ax020800_current_6_raw =
                diagnostic.ax020800_current_6_raw;

            system.ax020800_current_rx_count =
                diagnostic.ax020800_current_rx_count;

            system.uart_error_count =
                diagnostic.uart_error_count;

            system.jetson_tx_queue_dropped =
                diagnostic.jetson_tx_queue_dropped;


            state->setSystemState(
                system
            );


            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                state->setBodyFaults(
                    body,
                    diagnostic.body_faults[body]
                );
            }
        }
    );


    // --------------------------------------------------------
    // ESTADO GENERAL STM32
    // --------------------------------------------------------

    stm32->set_stm32_state_callback(
        [this](
            const stm32canbus_serialif::stm32_state&
                stm32State)
        {
            if (state == nullptr)
            {
                return;
            }


            HagieState::SystemState system =
                state->getSystemState();


            system.stm32_connected =
                stm32State.jetson_connection_ok;


            system.stm32_uptime_ticks =
                stm32State.uptime_ticks;


            system.axiomatic_modules =
                stm32State.axiomatic_modules;


            state->setSystemState(
                system
            );
        }
    );


    // --------------------------------------------------------
    // IMU
    // --------------------------------------------------------

    stm32->set_imu_callback(
        [this](
            const stm32canbus_serialif::imu_state& imu)
        {
            if (state == nullptr)
            {
                return;
            }


            HagieState::ImuState imuState;


            imuState.valid =
                imu.valid;


            imuState.roll_deg =
                imu.roll_deg;


            imuState.pitch_deg =
                imu.pitch_deg;


            imuState.gravity_deg =
                imu.gravity_deg;


            imuState.gyro_roll_dps =
                imu.gyro_roll_dps;


            imuState.gyro_pitch_dps =
                imu.gyro_pitch_dps;


            imuState.gyro_yaw_dps =
                imu.gyro_yaw_dps;


            imuState.accel_x_mps2 =
                imu.accel_x_mps2;


            imuState.accel_y_mps2 =
                imu.accel_y_mps2;


            imuState.accel_z_mps2 =
                imu.accel_z_mps2;


            state->setImuState(
                imuState
            );


            HagieState::SystemState system =
                state->getSystemState();


            system.imu_valid =
                imu.valid;


            state->setSystemState(
                system
            );
        }
    );


    // --------------------------------------------------------
    // ACK CONFIGURACIÓN
    // --------------------------------------------------------

    stm32->set_config_ack_callback(
        [this](
            const stm32canbus_serialif::config_ack& ack)
        {
            std::cout
                << "CONFIG ACK"
                << " K="
                << static_cast<int>(
                    ack.subcommand
                )
                << " body="
                << static_cast<int>(
                    ack.body
                )
                << " status="
                << static_cast<int>(
                    ack.status
                )
                << " value1="
                << ack.value1
                << " value2="
                << ack.value2
                << std::endl;


            RuntimeConfiguration expected;


            {
                std::lock_guard<std::mutex> lock(
                    configMutex
                );


                expected =
                    runtimeConfig;
            }


            bool validAck =
                false;


            /*
             * STM32 rechazó el parámetro.
             */
            if (ack.status != 0)
            {
                std::lock_guard<std::mutex> lock(
                    configAckMutex
                );


                configSyncStatus =
                    ConfigSyncStatus::ERROR;


                configCommandPending =
                    false;


                return;
            }


            switch (configSyncStep)
            {
                case 0:
                case 1:
                case 2:
                case 3:
                case 4:
                case 5:
                {
                    uint8_t body =
                        configSyncStep;


                    if (
                        ack.subcommand == 0x01 &&
                        ack.body == body &&
                        ack.value1 ==
                            expected
                                .min_height_mm[body] &&
                        ack.value2 ==
                            expected
                                .max_height_mm[body]
                    )
                    {
                        validAck =
                            true;
                    }


                    break;
                }


                case 6:
                {
                    if (
                        ack.subcommand == 0x02 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expected
                                .move_command_threshold
                    )
                    {
                        validAck =
                            true;
                    }


                    break;
                }


                case 7:
                {
                    uint32_t expectedValue =
                        static_cast<uint32_t>(
                            expected
                                .min_body_movement_mm
                            * 100.0f
                            + 0.5f
                        );


                    if (
                        ack.subcommand == 0x03 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expectedValue
                    )
                    {
                        validAck =
                            true;
                    }


                    break;
                }


                case 8:
                {
                    if (
                        ack.subcommand == 0x04 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expected
                                .no_movement_timeout_ms
                    )
                    {
                        validAck =
                            true;
                    }


                    break;
                }


                case 9:
                {
                    if (
                        ack.subcommand == 0x05 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expected
                                .target_timeout_ms
                    )
                    {
                        validAck =
                            true;
                    }


                    break;
                }


                case 10:
                case 11:
                case 12:
                case 13:
                case 14:
                case 15:
                {
                    uint8_t body =
                        configSyncStep - 10;


                    if (
                        ack.subcommand == 0x06 &&
                        ack.body == body &&
                        ack.value1 ==
                            expected
                                .encoder_direction[body]
                    )
                    {
                        validAck =
                            true;
                    }


                    break;
                }


                case 16:
                case 17:
                case 18:
                case 19:
                case 20:
                case 21:
                {
                    uint8_t body =
                        configSyncStep - 16;


                    uint32_t expectedValue =
                        static_cast<uint32_t>(
                            expected
                                .encoder_scale[body]
                            * 100000.0f
                            + 0.5f
                        );


                    if (
                        ack.subcommand == 0x07 &&
                        ack.body == body &&
                        ack.value1 ==
                            expectedValue
                    )
                    {
                        validAck =
                            true;
                    }


                    break;
                }

                                case 22:
                {
                    if (
                        ack.subcommand == 0x10 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expected
                                .hydraulic_management_mode
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 23:
                {
                    if (
                        ack.subcommand == 0x11 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expected
                                .hydraulic_high_command_threshold
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 24:
                {
                    if (
                        ack.subcommand == 0x12 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expected
                                .hydraulic_max_high_demand_bodies
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 25:
                {
                    if (
                        ack.subcommand == 0x13 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expected
                                .hydraulic_secondary_percent
                    )
                    {
                        validAck = true;
                    }

                    break;
                }

                                case 26:
                {
                    uint32_t expectedValue =
                        static_cast<uint32_t>(
                            expected
                                .height_control_kp
                            * 100.0f
                            + 0.5f
                        );

                    if (
                        ack.subcommand == 0x14 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 27:
                {
                    uint32_t expectedValue =
                        static_cast<uint32_t>(
                            expected
                                .height_control_ki
                            * 100.0f
                            + 0.5f
                        );

                    if (
                        ack.subcommand == 0x15 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 28:
                {
                    uint32_t expectedValue =
                        static_cast<uint32_t>(
                            expected
                                .height_control_kd
                            * 100.0f
                            + 0.5f
                        );

                    if (
                        ack.subcommand == 0x16 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 29:
                {
                    uint32_t expectedValue =
                        static_cast<uint32_t>(
                            expected
                                .height_control_deadband_mm
                            * 100.0f
                            + 0.5f
                        );

                    if (
                        ack.subcommand == 0x17 &&
                        ack.body == 0xFF &&
                        ack.value1 ==
                            expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }

                                /*
                 * 30..35 -> ACK K18
                 * Compensación hidráulica SUBIDA
                 */
                case 30:
                case 31:
                case 32:
                case 33:
                case 34:
                case 35:
                {
                    uint8_t body =
                        configSyncStep - 30;

                    uint32_t expectedValue =
                        static_cast<uint8_t>(
                            expected
                                .height_up_compensation_percent[body]
                        );

                    if (
                        ack.subcommand == 0x18 &&
                        ack.body == body &&
                        ack.value1 == expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                /*
                 * 36..41 -> ACK K19
                 * Compensación hidráulica BAJADA
                 */
                case 36:
                case 37:
                case 38:
                case 39:
                case 40:
                case 41:
                {
                    uint8_t body =
                        configSyncStep - 36;

                    uint32_t expectedValue =
                        static_cast<uint8_t>(
                            expected
                                .height_down_compensation_percent[body]
                        );

                    if (
                        ack.subcommand == 0x19 &&
                        ack.body == body &&
                        ack.value1 == expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }

                /*
                * 42..47 -> ACK K08
                * Máximo relativo del encoder.
                */
                case 42:
                case 43:
                case 44:
                case 45:
                case 46:
                case 47:
                {
                    uint8_t body =
                        configSyncStep - 42;

                    uint32_t expectedValid =
                        expected.encoder_maximum[body] > 0
                            ? 1U
                            : 0U;

                    if (
                        ack.subcommand == 0x08 &&
                        ack.body == body &&
                        ack.value1 ==
                            expected.encoder_maximum[body] &&
                        ack.value2 == expectedValid
                    )
                    {
                        validAck = true;
                    }

                    break;
                }

                                /*
                 * 48..53 -> ACK K09
                 * Tabla de calibración del encoder.
                 */
                case 48:
                case 49:
                case 50:
                case 51:
                case 52:
                case 53:
                {
                    const uint8_t body =
                        configSyncStep - 48;

                    if (
                        ack.subcommand == 0x09 &&
                        ack.body == body &&
                        ack.value1 ==
                            expected
                                .encoder_calibration_count[body]
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                /*
                 * 54..59 -> ACK K1A
                 * Habilitación individual de cuerpos.
                 */
                case 54:
                case 55:
                case 56:
                case 57:
                case 58:
                case 59:
                {
                    const uint8_t body =
                        configSyncStep - 54;

                    const uint32_t expectedValue =
                        expected.body_enabled[body]
                            ? 1U
                            : 0U;

                    if (
                        ack.subcommand == 0x1A &&
                        ack.body == body &&
                        ack.value1 == expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 60:
                case 61:
                case 62:
                case 63:
                case 64:
                case 65:
                {
                    const uint8_t body =
                        configSyncStep - 60;

                    const uint32_t expectedValue =
                        expected.height_up_minimum_current_ma[body];

                    if (
                        ack.subcommand == 0x1B &&
                        ack.body == body &&
                        ack.value1 == expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                case 66:
                case 67:
                case 68:
                case 69:
                case 70:
                case 71:
                {
                    const uint8_t body =
                        configSyncStep - 66;

                    const uint32_t expectedValue =
                        expected.height_down_minimum_current_ma[body];

                    if (
                        ack.subcommand == 0x1C &&
                        ack.body == body &&
                        ack.value1 == expectedValue
                    )
                    {
                        validAck = true;
                    }

                    break;
                }


                default:
                {
                    return;
                }
            }


            /*
             * ACK incorrecto.
             */
            if (!validAck)
            {
                std::lock_guard<std::mutex> lock(
                    configAckMutex
                );


                configSyncStatus =
                    ConfigSyncStatus::ERROR;


                configCommandPending =
                    false;


                return;
            }


            /*
             * ACK correcto.
             */
            configCommandPending =
                false;


            configRetryCount =
                0;


            configSyncStep++;


            /*
             * Fin de la sincronizacion de configuracion.
             */
            if (
                configSyncStep >=
                CONFIG_SYNC_COMMAND_COUNT
            )
            {
                std::lock_guard<std::mutex> lock(
                    configAckMutex
                );


                configSyncStatus =
                    ConfigSyncStatus::SYNCHRONIZED;


                return;
            }


            /*
             * Siguiente comando.
             */
            sendCurrentConfigurationCommand();
        }
    );
}


// ============================================================
// HILO STM32
// ============================================================

void STM32Worker::workerLoop()
{
    using namespace std::chrono;


    auto lastHeartbeat =
        steady_clock::now();


    while (running)
    {
        /*
         * ====================================================
         * Si no tenemos interfaz, intentar reconectar.
         * ====================================================
         */
        if (!stm32)
        {
            try
            {
                std::cout
                    << "Intentando reconectar STM32..."
                    << std::endl;


                stm32 =
                    std::make_unique<
                        stm32canbus_serialif
                    >(
                        port,
                        baudrate
                    );


                configureCallbacks();


                stm32->start();


                lastHeartbeat =
                    steady_clock::now();


                /*
                 * =================================================
                 * SEGURIDAD DE RECONEXIÓN
                 * =================================================
                 *
                 * Antes de:
                 *
                 * - avisar a GUI
                 * - sincronizar configuración
                 * - aceptar nuevas consignas
                 *
                 * mandar PARADA TOTAL directamente.
                 *
                 * De esta manera una STM32 que vuelve
                 * a aparecer nunca retoma un AUTO anterior.
                 */
                stm32->stop_all_valves();


                /*
                 * También reflejar localmente MANUAL.
                 */
                if (state != nullptr)
                {
                    for (std::size_t body = 0;
                         body < HagieState::BODY_COUNT;
                         ++body)
                    {
                        state->setBodyAutoMode(
                            body,
                            false
                        );

                        state->setBodyValveCommand(
                            body,
                            0
                        );
                    }
                }


                /*
                 * Ahora sí informar que volvió.
                 */
                notifyConnectionState(
                    true
                );


                /*
                 * Reenviar configuración runtime.
                 */
                enqueueRuntimeConfiguration();


                std::cout
                    << "STM32 reconectada."
                    << std::endl;
            }
            catch (const std::exception& e)
            {
                std::cerr
                    << "STM32 aun no disponible: "
                    << e.what()
                    << std::endl;


                /*
                 * Si la interfaz llegó a crearse,
                 * cerrarla antes de destruirla.
                 */
                if (stm32)
                {
                    try
                    {
                        stm32->stop();
                    }
                    catch (...)
                    {
                    }
                }


                stm32.reset();


                notifyConnectionState(
                    false
                );


                std::this_thread::sleep_for(
                    seconds(1)
                );


                continue;
            }
        }


        /*
         * ====================================================
         * Comunicación normal
         * ====================================================
         */

        auto now =
            steady_clock::now();


        auto elapsed =
            duration_cast<
                milliseconds
            >(
                now -
                lastHeartbeat
            );


        /*
         * ----------------------------------------------------
         * HEARTBEAT
         * ----------------------------------------------------
         */
        if (elapsed.count() >= 100)
        {
            try
            {
                stm32->send_heartbeat();


                lastHeartbeat =
                    now;
            }
            catch (const std::exception& e)
            {
                std::cerr
                    << "STM32 desconectada durante heartbeat: "
                    << e.what()
                    << std::endl;


                /*
                 * Estado global.
                 */
                if (state != nullptr)
                {
                    HagieState::SystemState system =
                        state->getSystemState();


                    system.stm32_connected =
                        false;


                    system.can_ok =
                        false;


                    system.imu_valid =
                        false;


                    state->setSystemState(
                        system
                    );
                }


                /*
                 * Cancela AUTO y elimina órdenes
                 * pendientes antes de reconectar.
                 */
                notifyConnectionState(
                    false
                );


                /*
                 * Cerrar interfaz dañada.
                 */
                try
                {
                    stm32->stop();
                }
                catch (...)
                {
                }


                stm32.reset();


                std::this_thread::sleep_for(
                    seconds(1)
                );


                continue;
            }
        }


        /*
         * ----------------------------------------------------
         * COLA TX
         * ----------------------------------------------------
         */
        try
        {
            processTxQueue();


            processConfigurationSync();
        }
        catch (const std::exception& e)
        {
            std::cerr
                << "Error TX STM32: "
                << e.what()
                << std::endl;


            /*
             * Estado global.
             */
            if (state != nullptr)
            {
                HagieState::SystemState system =
                    state->getSystemState();


                system.stm32_connected =
                    false;


                system.can_ok =
                    false;


                system.imu_valid =
                    false;


                state->setSystemState(
                    system
                );
            }


            /*
             * Cancela AUTO y vacía la cola.
             */
            notifyConnectionState(
                false
            );


            /*
             * Cerrar interfaz.
             */
            try
            {
                stm32->stop();
            }
            catch (...)
            {
            }


            stm32.reset();


            std::this_thread::sleep_for(
                seconds(1)
            );


            continue;
        }


        /*
         * Ciclo aproximadamente 100 Hz.
         */
        std::this_thread::sleep_for(
            milliseconds(10)
        );
    }
}