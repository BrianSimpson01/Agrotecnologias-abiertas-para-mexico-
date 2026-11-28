# V7.1-sentido — 24/11/2026

Observación del usuario: centro aproximado target_pos=-0.2; disminuir la
posición gira volante horario y llantas a derecha desde el asiento.

Cambio limitado al controlador ROS y documentación. Firmware, RTK, mapa,
planificador de rutas y geocerca se conservan. El checkpoint V7 del 21/11
permanece sin modificación. El ZIP principal pasa a versión V7.1.

Se parametrizan centro/sentido, se generaliza conversión ida/vuelta y se
ordenan límites independientemente del sentido. No se refleja current_pos:
el encoder conserva su referencia absoluta. Se transportan las pendientes
angulares antiguas sin afirmar que fueron medidas de nuevo. El home del
firmware puede seguir terminando en +0.055 y requiere comprobación del centro
físico; no se promete que el home termine automáticamente en -0.2.

Validación: 44 pruebas locales. La regresión del escenario aproximado
inicio(-25.5348,-4.2404,yaw141.995°), meta(-27.248544504158374,5.64073101850554),
radio12m, GPS1Hz y planta ideal con eje creciente=izquierda reproduce un
bloqueo con la referencia V7 y alcanza la meta con la nueva conversión,
sin ampliar los márgenes. No es validación física ni instalación real ROS.
La ruta sigue siendo larga: la optimización del planificador queda pendiente.
