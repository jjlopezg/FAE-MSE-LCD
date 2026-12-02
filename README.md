# EMU MSE + FAE con LCD

![Pantalla del emulador MSE y FAE, proyecto UpPic](docs/images/equipo-uppic.png)

Proyecto experimental para Arduino Mega 2560 y pantalla 4D Systems, con succiÃƒÆ’Ã‚Â³n MSE, opciÃƒÆ’Ã‚Â³n neumÃƒÆ’Ã‚Â¡tica MVE y extracciÃƒÆ’Ã‚Â³n FAE.

- **EMU:** firmware Arduino R023.
- **LCD:** proyecto Workshop y firmware LCD L055.
- **Caja:** piezas y recursos de la caja.

Permite consultar el estado de los mÃƒÆ’Ã‚Â³dulos, activar su funcionamiento manual desde los iconos y configurar potencia, extracciÃƒÆ’Ã‚Â³n, sensor de vacÃƒÆ’Ã‚Â­o, filtros, contadores y preferencias de pantalla.

La fotografÃƒÆ’Ã‚Â­a muestra el equipo real; las lecturas pertenecen al momento de la captura.

## GuÃƒÆ’Ã‚Â­a de uso

[Descargar la guÃƒÆ’Ã‚Â­a de uso EMU (PDF)](Documentacion/Guia_Uso_EMU_M005.pdf)

## AutorÃƒÆ’Ã‚Â­a y alcance

Basado en el cÃƒÆ’Ã‚Â³digo original **by IceCube20**. Adaptaciones del emulador: **UpPic**.

Software experimental, sin garantÃƒÆ’Ã‚Â­as. Verificar montaje y funcionamiento antes de utilizarlo. No validado para uso crÃƒÆ’Ã‚Â­tico. Se conservan las licencias y atribuciones del cÃƒÆ’Ã‚Â³digo original.

## Prueba de redetección

Arduino R023 incluye el ensayo por consola `reconectar 10`. No aplica cambios automáticos en caliente desde el menú ni confirma reconocimiento OEM. [Pasos y diagnóstico](EMU/PRUEBA_REDETECCION.txt).
