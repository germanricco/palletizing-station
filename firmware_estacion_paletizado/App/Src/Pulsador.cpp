/**
 * @file Pulsador.cpp
 * @brief Implementacion del pulsador con antirrebote no bloqueante.
 */

#include "Pulsador.hpp"

Pulsador::Pulsador(GPIO_TypeDef* puerto_asignado, uint16_t pin_asignado, uint32_t antirrebote_ms)
    : puerto(puerto_asignado), pin(pin_asignado), retardo_antirrebote_ms(antirrebote_ms),
	  tiempo_inicio_debounce(0), en_proceso_debounce(false) {
}

void Pulsador::NotificarInterrupcion(uint16_t pin_disparado) {
	// FSM: Transicion iniciada exclusivamente por la ISR (Flujo unidireccional)
	if (PinCoincide(pin_disparado) && !en_proceso_debounce) {
		tiempo_inicio_debounce = HAL_GetTick();
		en_proceso_debounce = true;
	}
}

bool Pulsador::HayPulsacionValida() {
    if (en_proceso_debounce) {
    	// Evaluacion no bloqueante de la ventana temporal
        if ((HAL_GetTick() - tiempo_inicio_debounce) >= retardo_antirrebote_ms) {

        	// FSM: Transicion finalizada exclusivamente por el bucle principal
            en_proceso_debounce = false;

            // Validacion del estado electrico post-ventana
            if (EstaPresionado()) {
            	return true;
            }
        }
    }
    return false;
}

bool Pulsador::EstaPresionado() const {
	return HAL_GPIO_ReadPin(puerto, pin) == GPIO_PIN_RESET;
}

bool Pulsador::PinCoincide(uint16_t pin_disparado) const {
	return pin_disparado == pin;
}
