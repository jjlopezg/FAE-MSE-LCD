# EMU MSE + FAE con LCD

![Pantalla del emulador MSE y FAE, proyecto UpPic](docs/images/equipo-uppic.png)

Proyecto experimental para Arduino Mega 2560 y pantalla 4D Systems, con succiÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â³n MSE, opciÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â³n neumÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â¡tica MVE y extracciÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â³n FAE.

- **EMU:** firmware Arduino R024.
- **LCD:** proyecto Workshop y firmware LCD L055.
- **Caja:** piezas y recursos de la caja.

Permite consultar el estado de los mÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â³dulos, activar su funcionamiento manual desde los iconos y configurar potencia, extracciÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â³n, sensor de vacÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â­o, filtros, contadores y preferencias de pantalla.

La fotografÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â­a muestra el equipo real; las lecturas pertenecen al momento de la captura.

## GuÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â­a de uso

[Descargar la guÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â­a de uso EMU (PDF)](Documentacion/Guia_Uso_EMU_M005.pdf)

## AutorÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â­a y alcance

Basado en el cÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â³digo original **by IceCube20**. Adaptaciones del emulador: **UpPic**.

Software experimental, sin garantÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â­as. Verificar montaje y funcionamiento antes de utilizarlo. No validado para uso crÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â­tico. Se conservan las licencias y atribuciones del cÃƒÆ’Ã†â€™Ãƒâ€šÃ‚Â³digo original.

## Prueba de redetecciÃ³n

Desde Arduino R023 se incluye el ensayo por consola `reconectar 10`. No aplica cambios automÃ¡ticos en caliente desde el menÃº ni confirma reconocimiento OEM. [Pasos y diagnÃ³stico](EMU/PRUEBA_REDETECCION.txt).

## Diagnóstico del gatillo

Arduino R024 añade una captura limitada de paquetes alrededor del watchdog. Mantiene el límite de seguridad y todavía no corrige el OFF ausente. [Instrucciones para recoger TRG y PKT](EMU/LEEME_CAPTURA_OFF.txt).
