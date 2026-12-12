# Robot Autónomo Resolutor de Laberinto 4×4 (Arduino UNO)

Proyecto de robótica móvil autónoma basado en **Arduino UNO** capaz de planificar la ruta más corta en un laberinto físico de $4 \times 4$ celdas mediante el algoritmo **A\*** y ejecutar la navegación física combinando **sensores infrarrojos digitales (FC-51)** y **encoders ópticos de ranura (H206 + LM393)**.

---

## 1. Filosofía de Control

- **A\* decide la ruta:** Calcula la secuencia óptima de celdas desde el inicio hasta la meta y agrupa avances consecutivos en un mismo rumbo.
- **Sensores y encoders ejecutan y confirman:**
  - Los **encoders H206** mantienen la trayectoria recta por odometría diferencial, miden distancias en pulsos y controlan el ángulo base de los giros de $90^\circ$.
  - Los **sensores FC-51** detectan muros/cintas negras en el suelo, aplican correcciones laterales continuas y rectifican la orientación si el chasis toca o cruza una línea.
- **Límites de tiempo como seguridad:** Los timeouts solo detienen el robot ante fallos de lectura; nunca se usan como criterio normal para dar una maniobra por completada.

---

## 2. Especificaciones Físicas del Robot y Pista

| Parámetro | Valor | Equivalencia Cinemática |
| :--- | :---: | :--- |
| **Diámetro de ruedas** | $65\text{ mm}$ ($20.42\text{ cm}$ perímetro) | $\approx 1.021\text{ cm/pulso}$ (disco de 20 ranuras) |
| **Ancho de vía (entre ruedas)** | $19.5\text{ cm}$ | $90^\circ \approx 15\text{–}20\text{ pulsos}$ (ajustado por fricción) |
| **Posición del eje motriz** | $8\text{ cm}$ atrás del centro | Rueda loca delantera (mayor barrido frontal) |
| **Tamaño de celda** | $25.0\text{ cm} \times 25.0\text{ cm}$ | $\approx 22\text{ pulsos/celda}$ |
| **Ancho de cinta negra** | $1.8\text{ cm}$ | $\approx 1.7\text{ pulsos}$ |

---

## 3. Hardware y Esquema de Conexiones

### Componentes
- 1× Arduino UNO
- 1× Puente H L298N (retirar jumpers de `ENA` y `ENB`)
- 2× Motores DC con caja reductora + rueda loca delantera
- 3× Sensores infrarrojos FC-51 (salida digital)
- 2× Encoders ópticos H206 con comparador LM393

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

Las 16 celdas están numeradas de `0` a `15` (fila por fila de izquierda a derecha). El robot inicia en la **celda `14`** mirando al **Norte** (flecha azul) y debe alcanzar la **celda `1`** (equis roja):

<p align="center">
  <img src="https://github.com/user-attachments/assets/a09690fb-e4fd-4e36-9bcf-920286071904" alt="Mapa del laberinto 4x4 con inicio en celda 14 y meta en celda 1" width="380"/>
</p>

- **Ruta óptima calculada por A\* (costo 6):**
  `14 -> 13 -> 9 -> 5 -> 6 -> 2 -> 1`
- **Secuencia compactada de acciones (10 acciones):**
  `GIRAR_IZQ` → `AVANZAR (1)` → `GIRAR_DER` → `AVANZAR (2)` → `GIRAR_DER` → `AVANZAR (1)` → `GIRAR_IZQ` → `AVANZAR (1)` → `GIRAR_IZQ` → `AVANZAR (1)`

---

## 5. Instalación y Uso

### Requisitos previos
Antes de clonar y cargar el proyecto, se debe contar con:
- **Git** instalado en el sistema (opcional si prefiere descargar el repositorio como archivo `.zip` desde GitHub).
- **Arduino IDE** (versión 1.8.x o 2.x) o **PlatformIO** (extensión de Visual Studio Code).
- **Librerías:** No requiere librerías externas de terceros; utiliza únicamente el núcleo estándar (`Arduino.h`).
- **Hardware de programación:** Placa **Arduino UNO** (ATmega328P), cable **USB Tipo A a Tipo B** y los controladores USB-Serial correspondientes (drivers oficiales de Arduino o **CH340/CH341** en caso de usar una placa compatible).

### 1. Clonar el repositorio
Abra una terminal en su computadora y ejecute:

```bash
git clone [https://github.com/lroseroe/Agente-de-Busqueda.git](https://github.com/lroseroe/Agente-de-Busqueda.git)
cd Agente-de-Busqueda
