# Prueba: pulsadores físicos STOP y RESET del panel

Guía para validar en el hardware real la rama `feature/pulsadores-stop-reset`. La secuencia lleva unos 10 minutos.

## Qué cambió

- **Firmware: dos pulsadores de panel** (normal abierto, pull-up externo, cierran a GND):

  | Pin | Pulsador | Equivale a | Efecto |
  |---|---|---|---|
  | PB13 | STOP | `M00` | Cualquier estado → `Emergency`: bomba y válvula apagadas, cinta frenada, FIFO vaciada. Emite `EVT:EMERGENCY`. |
  | PB14 | RESET | `M999` | `Fault`/`Emergency` → `Init`, con las mismas reglas que `M999`. Emite `EVT:STATE,Init,<previo>`. |

- **El RESET se rechaza** (y el sistema sigue bloqueado) si:
  - pasó menos de 1 s desde que se entró a `Fault`/`Emergency`;
  - el STOP sigue apretado;
  - el sistema no está en `Fault`/`Emergency`.

  En esos casos el firmware emite `EVT:RESET_RECHAZADO,<RESET_TOO_SOON|STOP_PRESSED|INVALID_STATE>` y la app muestra el motivo en el log.
- **Igual que con `M999`, el RESET nunca reanuda movimiento:** después de `INIT` hay que pasar a `IDLE` con `M99` y elegir el modo.
- **Firmware: clase `Pulsador`.** El antirrebote (50 ms, `Config::PULSADOR_ANTIRREBOTE_MS`) es el mismo para el click de los joysticks y para STOP/RESET.
- **GUI:** no hay pantallas nuevas. STOP y RESET llevan a los mismos estados que el E-STOP y el RESET de la app.

> STOP es un paro funcional por software sobre un contacto NA. No reemplaza a un paro de emergencia cableado (contacto NC que corte la potencia).

## Preparación

1. Cableado:
   - Cada pulsador va entre el pin y GND, con su pull-up externo (a 3,3 V, por ejemplo 10 kΩ).
   - En reposo el pin tiene que leer alto.
2. Traer la rama y compilar:
   - CubeIDE: clic derecho en el proyecto → **Refresh**, después **Project → Clean** y **Build**, y **Run** para flashear.
   - El `.ioc` ya tiene PB13 = `BTN_STOP` y PB14 = `BTN_RESET`. Si se regenera código con CubeMX, no debería aparecer ningún cambio.
3. Ejecutar `python main.py` y conectar.

## Secuencia de prueba

Si un paso falla, anotar el número y copiar el panel de logs.

| # | Acción | Resultado esperado |
|---|---|---|
| 1 | En `MANUAL`, con el actuador encendido, apretar **STOP** | El firmware pasa a `EMERGENCY` y la bomba se apaga. La app muestra `SISTEMA BLOQUEADO (EMERGENCIA)`, el gemelo digital en rojo y los modos bloqueados. |
| 2 | Apretar **RESET** antes de 1 s | Log: `RESET fisico rechazado: espere al menos 1 s...`. Sigue en `EMERGENCY`. |
| 3 | Esperar más de 1 s y apretar **RESET** | El firmware pasa a `INIT`. La app muestra `Sistema en modo: INIT` y se destraba. Con `M99` (IDLE) se puede volver a operar. |
| 4 | Ciclo AUTO con la cinta avanzando: apretar **STOP** | La cinta frena en el acto y la app termina el ciclo y queda en `EMERGENCY`. RESET (> 1 s) → `INIT`, con la cinta `DESHABILITADA`. |
| 5 | Mantener **STOP apretado** y, mientras tanto, apretar **RESET** | Log: `RESET fisico rechazado: suelte el pulsador STOP...`. Soltar STOP y apretar RESET → `INIT`. |
| 6 | En `IDLE`, apretar **RESET** | Log: `RESET fisico rechazado: el sistema no esta en FAULT/EMERGENCY`. No cambia nada. |
| 7 | STOP físico y después **RESET desde la app** | Funciona igual que antes (`M999` → `ACK_M999` → `INIT`). E-STOP de la app y RESET físico, también. |
| 8 | En `MANUAL`: click del **joystick izquierdo** y del **derecho** | El izquierdo hace Homing y el derecho conmuta el actuador, igual que antes (regresión del refactor). |
| 9 | Ciclo AUTO normal con una caja | El sensor IR (PB12, que comparte la interrupción con los pulsadores) detecta y frena la cinta como siempre. |
| 10 | Mantener STOP apretado unos 5 s | No hay reinicio por watchdog (no aparece `EVT:BOOT,WATCHDOG`). |
