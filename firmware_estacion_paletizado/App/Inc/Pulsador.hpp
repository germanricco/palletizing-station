/**
 * @file Pulsador.hpp
 * @brief Pulsador fisico activo en bajo (pull-up, cierra a GND) con antirrebote no bloqueante.
 * @note La ISR (EXTI por flanco descendente) solo arranca la ventana de antirrebote con
 * NotificarInterrupcion(); el bucle principal la cierra con HayPulsacionValida(), que lee el
 * pin una vez vencida la ventana. Reutilizado por el click de los joysticks (JoystickInput) y
 * por los pulsadores de panel STOP/RESET.
 */

#ifndef PULSADOR_HPP
#define PULSADOR_HPP

#include <stdint.h>
#include "stm32f1xx_hal.h"

class Pulsador {
private:
	GPIO_TypeDef* puerto;						/**< Puerto GPIO asignado al boton fisico */
	uint16_t pin;								/**< Pin GPIO asignado al boton fisico */
	uint32_t retardo_antirrebote_ms;			/**< Ventana de estabilizacion tras el flanco */

	// Control Antirrebote
	volatile uint32_t tiempo_inicio_debounce;	/**< Marca de tiempo (ms) en que se detecto la interrupcion inicial */
	volatile bool en_proceso_debounce;			/**< Bandera que indica si existe una evaluacion de pulsacion en curso */

public:
	/**
	 * @brief Constructor del pulsador.
	 * @param puerto_asignado Puerto GPIO del microcontrolador conectado al boton.
	 * @param pin_asignado Numero de pin conectado al boton.
	 * @param antirrebote_ms Ventana de antirrebote en ms (Por defecto: 50).
	 */
	Pulsador(GPIO_TypeDef* puerto_asignado, uint16_t pin_asignado, uint32_t antirrebote_ms = 50U);

	/**
	 * @brief Inicia el temporizador de la FSM de antirrebote.
	 * @param pin_disparado El identificador del pin que genero la interrupcion EXTI.
	 * @note Esta funcion no bloquea el sistema. Debe llamarse al detectar la interrupcion.
	 */
	void NotificarInterrupcion(uint16_t pin_disparado);

	/**
	 * @brief Evalua el estado del boton tras expirar la ventana de tiempo.
	 * @return true si la pulsacion es legitima y estable, false si esta rebotando o inactiva.
	 * @note Esta funcion no bloquea el sistema. Debe sondearse continuamente en el bucle principal.
	 */
	bool HayPulsacionValida();

	/**
	 * @brief Lectura instantanea del nivel del pin (sin antirrebote).
	 * @return true si el boton esta presionado en este momento (pin en bajo).
	 */
	bool EstaPresionado() const;

	/**
	 * @brief Indica si el pin de una interrupcion EXTI corresponde a este pulsador.
	 */
	bool PinCoincide(uint16_t pin_disparado) const;
};

#endif /* PULSADOR_HPP */
