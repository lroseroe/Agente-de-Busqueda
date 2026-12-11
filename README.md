# Robot Autónomo Resolutor de Laberinto 4×4 (Arduino UNO)

Proyecto de robótica móvil autónoma basado en **Arduino UNO** capaz de planificar la ruta más corta en un laberinto físico de $4 \times 4$ celdas mediante el algoritmo **A\*** y ejecutar la navegación física combinando **sensores infrarrojos digitales (FC-51)** y **encoders ópticos de ranura (H206 + LM393)**.

---

## 1. Filosofía de Control

* **A\* decide la ruta:** Calcula la secuencia óptima de celdas desde el inicio hasta la meta y agrupa avances consecutivos en un mismo rumbo.
* **Sensores y encoders ejecutan y confirman:**
  * Los **encoders H206** mantienen la trayectoria recta por odometría diferencial, miden distancias en pulsos y controlan el ángulo base de los giros de $90^\circ$.
  * Los **sensores FC-51** detectan muros/cintas negras en el suelo, aplican correcciones laterales continuas y rectifican la orientación si el chasis toca o cruza una línea.
* **Límites de tiempo como seguridad:** Los timeouts solo detienen el robot ante fallos de lectura; nunca se usan como criterio normal para dar una maniobra por completada.

---

## 2. Especificaciones Físicas del Robot y Pista

| Parámetro | Valor | Equivalencia Cinemática |
| :--- | :---: | :--- |
| **Diámetro de ruedas** | $65\text{ mm}$ ($20.42\text{ cm}$ perímetro) | $\approx 1.021\text{ cm/pulso}$ (disco de 20 ranuras) |
| **Ancho de vía (entre ruedas)** | $19.5\text{ cm}$ | $90^\circ \approx 15\text{–}20\text{ pulsos}$ (ajustado por fricción) |
| **Posición del eje motriz** | $8\text{ cm}$ atrás del centro | Rueda loca delantera (mayor barrido frontal) |
| **Tamaño de celda** | $22.0\text{ cm} \times 22.0\text{ cm}$ | $\approx 21.5\text{ pulsos/celda}$ |
| **Ancho de cinta negra** | $1.7\text{ cm}$ | $\approx 1.7\text{ pulsos}$ |

---

## 3. Hardware y Esquema de Conexiones

### Componentes
* 1× Arduino UNO
* 1× Puente H L298N (retirar jumpers de `ENA` y `ENB`)
* 2× Motores DC con caja reductora + rueda loca delantera
* 3× Sensores infrarrojos FC-51 (salida digital)
* 2× Encoders ópticos H206 con comparador LM393

### Pinout Arduino UNO

| Módulo | Pin del Módulo | Pin Arduino UNO | Función |
| :--- | :---: | :---: | :--- |
| **L298N** | `IN1` | `D8` | Dirección Motor A |
| **L298N** | `IN2` | `D7` | Dirección Motor A |
| **L298N** | `IN3` | `D6` | Dirección Motor B |
| **L298N** | `IN4` | `D5` | Dirección Motor B |
| **L298N** | `ENA` | `D9` (PWM) | Velocidad Motor A |
| **L298N** | `ENB` | `D10` (PWM) | Velocidad Motor B |
| **FC-51 Izquierdo** | `OUT` | `A1` | Corrección lateral y giro izquierdo |
| **FC-51 Central** | `OUT` | `A2` | Detección de pared frontal |
| **FC-51 Derecho** | `OUT` | `A0` | Corrección lateral y giro derecho |
| **Encoder H206 Izq** | `OUT` | `D2` (`INT0`) | Interrupción conteo pulsos rueda izquierda |
| **Encoder H206 Der** | `OUT` | `D3` (`INT1`) | Interrupción conteo pulsos rueda derecha |
| **Alimentación** | `5V` / `GND` | `5V` / `GND` | Bus común de sensores; batería aparte para motores |

> **Recomendación eléctrica:** Compartir `GND` entre la batería de motores y el Arduino UNO. Si el ruido de los motores genera pulsos fantasma en los encoders, añadir un capacitor cerámico de $100\text{ nF}$ entre `OUT` y `GND` en cada H206.

---

## 4. Mapa del Laberinto (4×4) y Ruta A*

Las 16 celdas están numeradas de `0` a `15`:

```text
+----+----+----+----+
| 0  | 1  | 2  | 3  |   Fila 1  (Meta: celda 1)
+----+----+----+----+
| 4  | 5  | 6  | 7  |   Fila 2
+----+----+----+----+
| 8  | 9  | 10 | 11 |   Fila 3
+----+----+----+----+
| 12 | 13 | 14 | 15 |   Fila 4  (Inicio: celda 14, mirando al Norte)
+----+----+----+----+
