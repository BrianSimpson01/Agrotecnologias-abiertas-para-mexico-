# Cambios V7.2 — 24/11/2026

1. Comparación CSC/CCC Dubins y búsqueda híbrida que mejora una candidata;
   conservación de radio mínimo, geocerca y márgenes. Mínimo entre candidatas,
   no garantía de óptimo global continuo. Cancelación de trabajo al descartar meta.
2. Bloqueos de estado diferenciados por causa y registro JSON del último bloqueo.
   No se cambia.5s de estado, .30rad de seguimiento ni el freno manual.
3. Firmware coordinado Pico4+ATtinyCRC: cabecera, secuencia y CRC16, integridad
   antes de aceptar raw. Mismos pines, velocidades, homing y umbrales. No es un
   filtro que acepte saltos: con CRC válido el salto sigue bloqueando. No se
   demuestra que el fallo inicial fuese transporte: el cambio permite distinguirlo.
4. Caso real: inicio[-21.873095572768467,11.589139973270491,3.1102779561505116],
   meta[-31.484041686694994,4.003462347882959], radio10, ruta anterior76.8389798377m.
   Resultados locales:65.304m a10m;13.299m a9.5m;12.964m a8m. Todos con envolvente3,
   margen.75 y reserva.5. No se utiliza un radio menor de forma oculta.

Modelo de llanta heredado: las nuevas posiciones/curvaturas requieren medición
física. El protocolo y las rutas tienen pruebas nativas/ideales; no compilación
con toolchain real de las placas ni validación de campo de esta actualización.
