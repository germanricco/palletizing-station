/**
 * @file StationController.hpp
 * @brief Controlador central y Máquina de Estados (FSM) de la Estación de Paletizado.
 * @details Este módulo concentra la lógica principal de la estación:
 *          - Interpretación de comandos UART.
 *          - Máquina de Estados Finitos (FSM).
 *          - Ejecución de trayectorias (Streaming) y telemetría.
 *          - Respuestas ACK/ERR del protocolo.
 */

#ifndef STATION_CONTROLLER_HPP
#define STATION_CONTROLLER_HPP

#include "Joystick.hpp"
#include "Pulsador.hpp"
#include "Servo.hpp"
#include "Actuador.hpp"
#include "Cinta.hpp"
#include "TerminalSerial.hpp"
#include <cstdint>



namespace Station {

/**
 * @enum GlobalState
 * @brief Estados operativos de la Máquina de Estados Finita (FSM).
 */
enum class GlobalState {
    Boot,			/**< Arranque del sistema y configuración de periféricos. */
    Init,			/**< Estado seguro de espera inicial. Actuadores bloqueados. */
    Idle,			/**< Estación en reposo, lista para recibir comandos operativos. */
    Manual,			/**< Control directo teleoperado por el usuario mediante Joystick. */
    Recording,		/**< Modo de enseñanza (Teach-in). Guarda puntos de trayectoria. */
    AutoReady,		/**< Preparado para recibir y ejecutar trayectoria G-Code. */
    AutoRunning,	/**< Ejecución activa de trayectoria en tiempo real (Streaming). */
    AutoPaused,		/**< Pausa de trayectoria. Mantiene posición sin vaciar la FIFO. */
    PickRecovery,	/**< Pick fallido: trayectoria abortada, efector purgado, regreso a Home. Decide reintento o alarma. */
    PickAlarm,		/**< Pick fallido sin reintentos disponibles: espera la decision del operador (M115/M113). */
    Fault,			/**< Falla recuperable del sistema. */
    Emergency		/**< Parada de emergencia (E-Stop). Requiere reinicio físico. */
};


/**
 * @enum UartCommand
 * @brief Comandos de control estructurados reconocidos por el protocolo UART.
 */
enum class UartCommand {
    None,
    Unknown,

    M98_GoInit,				/**< Retorno forzado al estado seguro (Init). */
    M99_GoIdle,				/**< Transición al estado de reposo operativo (Idle). */
    M100_ManualMode,		/**< Habilita el control por joystick. */
    M101_AutoMode,			/**< Prepara el buffer para ejecución automática. */
    M110_StartRecording,	/**< Inicia el streaming de telemetría para guardado. */
    M111_StopRecording,		/**< Finaliza el guardado y retorna a Manual. */
    M112_StartPlayback,		/**< Inicia el consumo de la FIFO de trayectoria. */
    M113_StopPausePlayback,	/**< Pausa la ejecución (desde AutoRunning) o cancela (desde AutoPaused). */
    M114_ResumePlayback,	/**< Reanuda la trayectoria pausada. */
    M115_ContinuarCiclo,	/**< Desde PickAlarm: retoma el ciclo (re-pick si hay caja, si no libera la cinta). */
    M116_EndOfTrajectory,	/**< Marca que no llegarán más puntos: drenar FIFO y pasar a AutoReady al vaciarse. */
    M120_ArmarCinta,		/**< Habilita el ciclo automatico de la cinta (solo AutoReady). */
    M121_DesarmarCinta,		/**< Detiene y deshabilita la cinta. Valido en cualquier estado. */
    M122_CintaManual,		/**< Marcha manual de la cinta (M122 [S<v>]). Solo Idle/Manual. */
    M999_ResetError,		/**< Salida controlada de Fault/Emergency. Solo valido desde esos dos estados. */
    M00_EStop,				/**< Parada de emergencia. Corta potencia inmediatamente. */

    Status					/**< Solicita el estado actual de la FSM. */
};


/**
 * @struct CommandResult
 * @brief Empaqueta el resultado del procesamiento de un comando UART.
 */
struct CommandResult {
    bool handled;			/**< True si la FSM procesó el comando (incluso si falló). */
    bool success;			/**< True si la transición o acción fue exitosa. */
    char response[48];		/**< Buffer con el mensaje ACK/ERR a transmitir. */
};

/**
 * @struct PendingAutoCommand
 * @brief Estructura de Waypoint (Punto de trayectoria) parseado desde G-Code.
 */
struct PendingAutoCommand {
    bool valid;				/**< Bandera de integridad estructural del comando. */
    float q1;				/**< Consigna articular 1 (Base). */
    float q2;				/**< Consigna articular 2 (Hombro). */
    float q3;				/**< Consigna articular 3 (Codo). */
    uint8_t a1;				/**< Estado del actuador. */
};


/**
 * @enum FasePick
 * @brief Fase del pick segun la secuencia esperada del sensor IR y del efector (a1).
 * @details Secuencia normal: Aproximacion (a1=0, IR ocupado) -> Agarre (a1 0->1, brazo quieto)
 *          -> Elevacion (primer movimiento; el IR debe liberarse antes de PICK_T_LIBERACION_MS)
 *          -> Traslado (IR libre con a1=1: pick confirmado) -> Liberada (a1 1->0 en el place).
 */
enum class FasePick : uint8_t {
    Inactiva,		/**< Sin supervision (trayectoria fuera del ciclo o sin caja frente al IR). */
    Aproximacion,
    Agarre,
    Elevacion,
    Traslado,
    Liberada
};

/**
 * @enum CausaFallaPick
 * @brief Desvio de la secuencia esperada que aborta el pick.
 */
enum class CausaFallaPick : uint8_t {
    Ninguna,
    CajaMovida,				/**< El IR dejo de ver la caja antes de levantarla (bajada o succion): se movio o la sacaron. */
    CajaNoLevantada,		/**< El IR siguio ocupado PICK_T_LIBERACION_MS despues de empezar a subir: la ventosa no la tomo. */
    PlaceSinPick,			/**< Se apago el efector (place) con el IR ocupado y sin pick confirmado. */
    CajaCaidaEnCinta,		/**< Pick confirmado y el IR volvio a ocuparse en el traslado: la caja cayo frente al sensor. */
    TrayectoriaSinSuccion	/**< La trayectoria termino sin encender nunca el efector con una caja esperando. Sin reintento. */
};


/**
 * @class Controller
 * @brief Director de orquesta del sistema. Gestiona dependencias, FSM y comunicaciones.
 */
class Controller {
public:
	/**
	 * @brief Constructor mediante Inyección de Dependencias.
	 * @param terminal Enlace de comunicación UART.
	 * @param joystickIzquierdo Periférico de entrada analógica.
	 * @param servoBase Actuador principal del primer grado de libertad.
	 * @param efectorFinal Controlador del circuito neumático (Bomba y Válvula).
	 * @param cinta Sub-maquina de la cinta transportadora (Motor DC + Sensor IR de fin de cinta).
	 * @param pulsadorStop Pulsador de panel STOP (equivalente fisico de M00).
	 * @param pulsadorReset Pulsador de panel RESET (equivalente fisico de M999).
	 */
    Controller(TerminalSerial& terminal,
               Joystick& joystickIzquierdo, Joystick& joystickDerecho,
               Servo& servoBase, Servo& servoHombro, Servo& servoCodo,
			   Actuador& efectorFinal, Cinta& cinta,
			   Pulsador& pulsadorStop, Pulsador& pulsadorReset);

    /**
     * @brief Inicializa el estado del controlador y prepara la FSM.
     */
    void init(void);

    /**
     * @brief Bucle principal de resolución de la máquina de estados y tareas asíncronas.
     * @param nowMs Marca de tiempo del sistema (HAL_GetTick).
     */
    void update(uint32_t nowMs);

    // --- Getters de Estado ---
    GlobalState getState(void) const;
    GlobalState getPreviousState(void) const;
    const char* getStateName(void) const;
    static const char* stateToString(GlobalState state);

    // --- Gestión de Banderas de Transición ---
    bool didStateChange(void) const;
    void clearStateChangeFlag(void);

    // --- Forzado de Estados Críticos ---
    void forceFault(uint32_t nowMs);
    void forceEmergency(uint32_t nowMs);

private:
    // --- Dependencias Fisicas Inyectadas ---
    TerminalSerial& _terminal;

    Joystick& _joystickIzquierdo;
    Joystick& _joystickDerecho;

    Servo& _servoBase;
    Servo& _servoHombro;
    Servo& _servoCodo;

    Actuador& _efectorFinal;

    Cinta& _cinta;

    Pulsador& _pulsadorStop;
    Pulsador& _pulsadorReset;

    // --- Variables de Estado Interno del Controlador ---
    GlobalState _state;
    GlobalState _previousState;

    bool _stateChanged;
    bool _initialized;
    bool _primerIngresoIdle;

    uint32_t _stateEntryTick;
    uint32_t _tiempoUltimoEnvioTelemetria;
    uint32_t _tiempoInicioSuccion;			/**< Control del timeout de sujeción neumática. */

    /* ====================================================================
     * MEMORIA DINÁMICA: BUFFER CIRCULAR PARA TRAYECTORIAS (AUTO)
     * ==================================================================== */
    static constexpr uint8_t AUTO_FIFO_CAPACITY = 64U;
    static constexpr uint32_t AUTO_FIFO_STARVATION_TIMEOUT_MS = 3000U;	/**< Sin datos nuevos por este lapso en AutoRunning (sin EOF) -> Fault. */
    static constexpr uint32_t M999_MIN_DWELL_MS = 1000U;					/**< Ventana minima en Fault/Emergency antes de aceptar M999 (anti-reflejo). */
    static constexpr uint32_t CHUNK_REQUEST_TIMEOUT_MS = 500U;			/**< Libera _chunkRequestPending por tiempo si nunca cruza el watermark superior (chunk final chico). */
    PendingAutoCommand _autoFifo[AUTO_FIFO_CAPACITY];

    uint8_t _autoFifoHead;
    uint8_t _autoFifoTail;
    uint8_t _autoFifoCount;

    bool _chunkRequestPending;
    uint32_t _chunkRequestTick;			/**< Tick en que se envio el ultimo REQ_CHUNK (ver CHUNK_REQUEST_TIMEOUT_MS). */
    bool _endOfTrajectoryPending;			/**< true tras M116: drenar FIFO restante y pasar a AutoReady al vaciarse. */

    bool _homingActive;					/**< true mientras dura el regreso a Home disparado por el pulsador izquierdo (Manual/Recording). */

    // --- Cinta transportadora (sub-maquina ortogonal) ---
    bool _pickCompletado;					/**< EOF de trayectoria: liberar la cinta tras CINTA_RETARDO_LIBERACION_MS en AutoReady. */
    uint32_t _tiempoFinTrayectoria;			/**< Tick del EOF (base del retardo de liberacion de la cinta). */
    bool _eventoSensorPendiente;			/**< EVT:SENSOR a emitir en este ciclo (siempre despues del ACK del comando procesado). */
    EstadoCinta _ultimoEstadoCintaReportado;	/**< Ultimo estado informado por EVT:CINTA (deteccion de cambios). */

    // --- Supervision del pick con el sensor IR ---
    FasePick _fasePick;					/**< Fase de la secuencia IR/efector del pick en curso. */
    CausaFallaPick _causaFallaPick;		/**< Ultima causa de falla (para EVT:PICK_FAIL / EVT:PICK_ALARM). */
    uint8_t _intentosPick;				/**< Fallas consecutivas de la caja actual (0 tras un pick confirmado). */
    uint32_t _tickInicioElevacion;		/**< Primer movimiento despues del agarre (base del plazo de CAJA_NO_LEVANTADA). */
    bool _anomaliaPickActiva;			/**< Desvio del IR en curso (CAJA_MOVIDA / CAJA_CAIDA_EN_CINTA), pendiente de persistencia. */
    uint32_t _tickAnomaliaPick;			/**< Inicio del desvio del IR en curso. */
    float _consignaAgarre[3];			/**< Consigna articular en el agarre [grados de firmware]. */
    bool _homeRecuperacionAlcanzado;	/**< PickRecovery: los 3 servos llegaron a Home. */
    uint32_t _tickHomeRecuperacion;		/**< PickRecovery: instante de llegada a Home (asentamiento). */

    // Control de Metrónomo Estricto 50Hz
    uint32_t _lastTrajectoryTick;
    uint32_t _lastFifoDataTick;			/**< Ultimo tick en que se desencolo un punto real (ver AUTO_FIFO_STARVATION_TIMEOUT_MS). */

    // Metodos Utilitarios
    static const char* toString(GlobalState state);
    static const char* toString(UartCommand command);
    static void normalizeToUpperNoSpaces(const char* src, char* dst, uint16_t dstSize);
    static UartCommand parseUartCommand(const char* text);

    CommandResult makeAck(const char* ackText);
    CommandResult makeErr(const char* errText);
    CommandResult makeHandledNoReply(void);
    CommandResult makeNotHandled(void);
    bool tryParseGCommand(const char* rawLine, PendingAutoCommand& outCmd);

    // Gestion de Cola FIFO
    bool enqueueAutoPoint(const PendingAutoCommand& cmd);
    bool dequeueAutoPoint(PendingAutoCommand& cmd);
    bool isAutoFifoEmpty(void) const;
    bool isAutoFifoFull(void) const;
    void clearAutoFifo(void);
    void clearAutoRuntimeState(void);

    // Motor Principal de Trayectoria
    void requestNextChunkIfNeeded(void);
    void gestionarActuadorAuto(uint8_t a1, uint32_t nowMs);

    // Maquina de Estados
    void transitionTo(GlobalState newState, uint32_t nowMs);
    void onEnterState(GlobalState state);
    void runCurrentState(void);
    CommandResult handleUartLine(const char* rawLine, uint32_t nowMs);
    void processStateLocalCommand(const char* rawLine);
    const char* intentarResetDeFalla(uint32_t nowMs);

    // Pulsadores de panel (STOP / RESET)
    void procesarPulsadoresPanel(uint32_t nowMs);

    // Rutinas de Accion
    void detenerActuadoresManuales(void);
    void realizarServoInitInicial(void);
    void realizarGoHomeNormal(void);
    bool robotEnHome(void) const;
    void enviarTelemetria(void);
    void enviarEstadoActualPorUart(void);
    void procesarTeleoperacion(void);

    // Cinta transportadora
    CommandResult procesarComandoCintaManual(const char* rawCommand, uint32_t nowMs);
    void reportarEstadoCinta(void);
    void enviarEstadoCintaPorUart(void);

    // Supervision del pick (sensor IR + flancos de a1)
    void iniciarSupervisionPick(void);
    void supervisarPickPunto(const PendingAutoCommand& punto, uint32_t nowMs);
    void supervisarPickSensor(uint32_t nowMs);
    void confirmarPick(uint32_t nowMs);
    void fallarPick(CausaFallaPick causa);
    void continuarCicloTrasPick(void);
    static const char* toString(CausaFallaPick causa);

    // Callbacks On-Enter
    void onEnterBoot(void);
    void onEnterInit(void);
    void onEnterIdle(void);
    void onEnterManual(void);
    void onEnterRecording(void);
    void onEnterAutoReady(void);
    void onEnterAutoRunning(void);
    void onEnterAutoPaused(void);
    void onEnterPickRecovery(void);
    void onEnterPickAlarm(void);
    void onEnterFault(void);
    void onEnterEmergency(void);

    // Callbacks On-Update
    void onUpdateInit(void);
    void onUpdateIdle(void);
    void onUpdateManual(void);
    void onUpdateRecording(void);
    void onUpdateAutoReady(void);
    void onUpdateAutoRunning(void);
    void onUpdateAutoPaused(void);
    void onUpdatePickRecovery(void);
    void onUpdatePickAlarm(void);
    void onUpdateFault(void);
    void onUpdateEmergency(void);

    // Callbacks locales
    void onManualCommand(const char* rawCommand);
    void onRecordingCommand(const char* rawCommand);
    void onAutoReadyCommand(const char* rawCommand);
    void onAutoRunningCommand(const char* rawCommand);
    void onAutoPausedCommand(const char* rawCommand);
    void onIdleCommand(const char* rawCommand);
};

} // namespace Station

#endif	/* STATION_CONTROLLER_HPP */
