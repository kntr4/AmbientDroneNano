# Ambient Drone Synth for Arduino Nano

Este repositorio guarda un bosquejo de sintetizador ambiental generativo para Arduino Nano, pensado para generar drones lush con secuencias largas y cambios de escala suaves.

## Archivo principal
- `AmbientDrone_Lush.ino`

## Qué hace
- 8 potenciómetros como interfaz de performance.
- Salida de audio por PWM en D3.
- Drones con sobreposición de grains, enveloping suave y glide.
- Secuenciador largo con transiciones por escalas.
- Sin bitcrush ni glitches de resolución.

## Conexión sugerida
- Potenciómetros en A0..A7 con 5V/GND.
- Salida PWM en D3 -> filtro RC / op-amp -> jack.

## Próximo paso
- Probar en Nano.
- Ajustar ataque/decay/textura en cada pot.
- Añadir botón de modo/preset si se desea.
