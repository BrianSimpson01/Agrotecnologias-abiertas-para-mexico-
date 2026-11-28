---
icon: material/chart-line
---

# Resultados

El prototipo **cumple el objetivo de orientación** (0.81° contra 2° permitidos), pero **queda cerca y aún no alcanza** los objetivos de error lateral: 10.75 cm en el P95 (objetivo de 10 cm) y 6.54 cm de RMSE (objetivo de 5 cm). Los cálculos de los actuadores quedaron validados con factores de seguridad de 2.5 a 32.

<div class="stats" markdown>
<div class="stat"><span class="stat__num">10.75 cm</span><span class="stat__label">error lateral P95 (objetivo ≤ 10 cm)</span></div>
<div class="stat"><span class="stat__num">6.54 cm</span><span class="stat__label">RMSE lateral (objetivo ≤ 5 cm)</span></div>
<div class="stat"><span class="stat__num">0.81°</span><span class="stat__label">error angular (objetivo ≤ 2°)</span></div>
<div class="stat"><span class="stat__num">−6.5 cm</span><span class="stat__label">sesgo medio del RTK en 10 m</span></div>
</div>

---

## Navegación

Los criterios se basan en proyectos de navegación agrícola y en la norma ISO 12188-2 para pruebas de autoguiado GNSS.

| Métrica | Objetivo | Obtenido | Resultado |
|---|---|---|---|
| Error lateral P95 (desviación lateral) | ≤ 10 cm | 10.75 cm | :material-close-circle:{ style="color:#E00034" } No alcanza; hay que mejorar el seguimiento lateral |
| RMSE lateral (error cuadrático medio) | ≤ 5 cm | 6.54 cm | :material-close-circle:{ style="color:#E00034" } Persiste un desplazamiento lateral; revisar calibración y control |
| Error angular (orientación) | ≤ 2° | 0.81° | :material-check-circle:{ style="color:#2E7D32" } Cumple |

<figure markdown="span">
  ![Prueba de navegación autónoma en la Ibero Puebla.](recursos/fotos/uso_campo.jpg){ width="650" }
  <figcaption>Prueba de navegación autónoma en la Ibero Puebla.</figcaption>
</figure>

---

## Precisión del RTK

Se recorrió una distancia real de **10 m** once veces y se comparó con la distancia que midió el GNSS-RTK. En promedio, el RTK mide **6.5 cm de menos**, con una dispersión de 5.9 cm.

| Medición | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 | 11 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Distancia RTK (m) | 9.866 | 10.003 | 9.998 | **9.822** | 9.961 | 9.992 | 9.919 | 9.886 | 9.921 | 9.943 | 9.974 |

| Estadístico | Valor |
|---|---|
| Media | 9.935 m |
| Error medio (sesgo) | −0.65 % (≈ −6.5 cm) |
| Desviación estándar | ≈ 5.9 cm |
| Mínimo / máximo | 9.822 m / 10.003 m (rango de ≈ 18 cm) |
| Peor medición | La 4, con −17.8 cm |

---

## Posición del volante

Se mandaron cuatro posiciones al volante, con **10 mediciones** por posición: 2.3, 1.0, 0.5 y 0.2 rad. El **error promedio fue de 0.81°**, dentro del límite de 2°.

| Parámetro | Requerimiento | Resultado | Comparación |
|---|---|---|---|
| Torque | 3.58 N·m | 9 N·m | 2.51 veces el torque requerido |
| Recorrido angular | 450° del volante | 1,350° del motor | 3 vueltas del motor por cada vuelta del volante |
| Engranes | — | 40 mm y 120 mm | Reducción 3:1 |

---

## Actuadores

| Subsistema | Actuador | Torque | Fuerza requerida | Empuje calculado | Factor de seguridad | Resultado |
|---|---|---|---|---|---|---|
| Freno y embrague | NEMA 23 (OK57H18112A) | 2.80 N·m | 300 N | 3,958.4 N (403.6 kgf) | 13.2 | Validado |
| Acelerador | NEMA 17 (US-17HS4401) | 0.45 N·m | 29.43 N | 636.1 N (64.8 kgf) | 21.6 | Validado |
| Palanca de cambios | NEMA 17 (US-17HS4401) | 0.45 N·m | 19.62 N | 636.1 N (64.8 kgf) | 32.42 | Validado |

---

## Conclusiones

Se desarrolló e integró un prototipo mecatrónico **no invasivo** para el tractor Kubota B2401, con mecanismos externos, un tablero de control y geolocalización RTK. Los cálculos respaldaron el dimensionamiento de los actuadores, y las pruebas físicas confirmaron el desplazamiento requerido de la palanca de cambios.

La principal contribución es integrar diseño CAD, manufactura aditiva, electrónica y control en ROS 2 en una **plataforma modular**: una base para soluciones desmontables que aprovechen tractores existentes.

- [x] Error de seguimiento del RTK menor al esperado.
- [x] Error angular menor al esperado.
- [ ] Error lateral P95 ligeramente superior al esperado.
- [ ] RMSE lateral superior al esperado.

## Recomendaciones

1. Hacer las pruebas en un espacio con condiciones mejor controladas, para escalar el proyecto.
2. Hacer pruebas de campo para comprobar los subsistemas en condiciones reales de trabajo.
3. Ampliar la evaluación del funcionamiento conjunto y documentar la fabricación, la instalación y la operación.
