/*
 ROBOT LABERINTO 4x4 - GIRO HIBRIDO (90 DEG POR ENCODER + PROTECCION DE CINTA)
 =============================================================================
 Logica unificada en GIROS (solo sensor del lado del giro: A1 izq, A0 der):
 - Caso 1 (Pasillo abierto / sin cinta): el encoder alcanza PULSOS_GIRO_90 sin
   que el sensor toque negro -> frena, MANTIENE ese angulo (NO se devuelve)
   y pasa directo a avanzar.
 - Caso 2 (Toca cinta negra): frena de inmediato, espera 280 ms con motores
   apagados (PAUSA_VERIFICAR_GIRO) para eliminar inercia:
     * Si quedo sobre NEGRO -> retrocede hasta liberar el borde BLANCO.
     * Si cruzo a BLANCO (se paso) -> rectifica hacia atras hasta reencontrar
       NEGRO y luego libera el borde BLANCO.

 Pines Arduino UNO:
 - L298N: IN1 D8, IN2 D7, IN3 D6, IN4 D5, ENA D9, ENB D10 (PWM)
 - FC-51: Izquierda A1, Central A2, Derecha A0
 - H206:  Izquierdo D2 (INT0), Derecho D3 (INT1)
*/

#include <Arduino.h>

enum TipoAccion : uint8_t { GIRAR_IZQ, GIRAR_DER, AVANZAR };

enum FaseMovimiento : uint8_t {
  DESPEGAR_NEGRO_INICIAL, // Si arranca pisando cinta, salir a blanco primero
  BUSCAR_LINEA_NEGRA,     // Avanzar hasta pared o girar hasta 90 deg / cinta negra
  PAUSA_VERIFICAR_GIRO,   // Solo si toco negro al girar: esperar y verificar en reposo
  RECTIFICAR_PASADO,      // Si en reposo esta en blanco (se paso), volver hasta negro
  RETROCEDER_A_BLANCO,    // Retroceder suavemente hasta liberar la cinta negra
  COMPLETO
};

// ===================== HARDWARE ==============================
const uint8_t IN1 = 8, IN2 = 7, IN3 = 6, IN4 = 5, ENA = 9, ENB = 10;
const uint8_t IR_IZQ = A1, IR_CEN = A2, IR_DER = A0;
const uint8_t ENC_IZQ = 2, ENC_DER = 3;

const bool MOTOR_A_ES_IZQUIERDO = true;
const bool INVERTIR_MOTOR_A = false, INVERTIR_MOTOR_B = false;
const uint8_t NIVEL_NEGRO = HIGH; // Cambiar a LOW si el FC-51 entrega 0V en negro

// ===================== PARAMETROS CINEMATICOS =================
const uint16_t PULSOS_POR_CELDA = 22;
const uint16_t PULSOS_GIRO_90 = 20;      // Pulsos exactos para completar 90 deg sin cinta
const uint16_t PULSOS_ARRANQUE_GIRO = 4; // Impulso corto para romper inercia
const uint16_t PULSOS_GIRO_MIN = 10;     // Ignora lecturas falsas al arrancar el giro
const uint16_t PULSOS_RETRO_PARED = 5;   // ~5.1 cm de separacion tras pared frontal
const uint16_t PULSOS_MARGEN_GIRO = 0;

const float KP_ENCODER_RECTO = 3.5f;
const unsigned long DEBOUNCE_ENCODER_US = 800UL;

// ===================== ENCODERS H206 =========================
volatile unsigned long pulsosIzq = 0;
volatile unsigned long pulsosDer = 0;
volatile unsigned long ultimoPulsoIzqUs = 0;
volatile unsigned long ultimoPulsoDerUs = 0;

void isrEncoderIzq() {
  unsigned long ahora = micros();
  if ((unsigned long)(ahora - ultimoPulsoIzqUs) >= DEBOUNCE_ENCODER_US) {
    pulsosIzq++;
    ultimoPulsoIzqUs = ahora;
  }
}

void isrEncoderDer() {
  unsigned long ahora = micros();
  if ((unsigned long)(ahora - ultimoPulsoDerUs) >= DEBOUNCE_ENCODER_US) {
    pulsosDer++;
    ultimoPulsoDerUs = ahora;
  }
}

void resetEncoders() {
  noInterrupts();
  pulsosIzq = 0;
  pulsosDer = 0;
  interrupts();
}

void leerEncoders(unsigned long &izq, unsigned long &der) {
  noInterrupts();
  izq = pulsosIzq;
  der = pulsosDer;
  interrupts();
}

unsigned long promedioPulsos() {
  unsigned long i, d;
  leerEncoders(i, d);
  return (i + d) / 2UL;
}

// ===================== CONFIGURACION CONTROL =================
const uint8_t PWM_AVANCE = 100;
const uint8_t PWM_GIRO_ARRANQUE = 122; // Impulso corto para romper inercia
const uint8_t PWM_GIRO_LENTO = 94;     // Velocidad lenta y controlada
const uint8_t PWM_ENDEREZAR = 88;      // Velocidad suave solo si toco cinta negra
const uint8_t PWM_RETORNO_RECTO = 100;
const int8_t COMPENSA_DER = 0;
const uint8_t CONTROL_MS = 6;

const uint8_t CONFIRMAR_NEGRO_GIRO = 1;
const uint8_t CONFIRMAR_NEGRO_AVANCE = 2;
const uint8_t CONFIRMAR_BLANCO = 2;

// Tiempo con motores completamente apagados tras tocar cinta negra en giro
const unsigned long ESPERA_ESTABILIZAR_GIRO_MS = 280UL;

// Limites de seguridad por fase (solo proteccion ante fallos)
const unsigned long LIMITE_DESPEGUE_INICIAL_MS = 1200UL;
const unsigned long LIMITE_BUSCAR_GIRO_MS = 9500UL;
const unsigned long LIMITE_BUSCAR_PARED_MS = 11000UL;
const unsigned long LIMITE_RECTIFICAR_MS = 3000UL;
const unsigned long LIMITE_VOLVER_BLANCO_MS = 2200UL;
const unsigned long LIMITE_TOTAL_MS = 150000UL;
const unsigned long LIMITE_CORRECCION_LATERAL_MS = 2500UL;

// PID digital para correccion lateral
const float KP = 33.0f, KI = 0.35f, KD = 14.0f;
const int16_t CORRECCION_MINIMA = 55;
const int16_t CORRECCION_FUERTE = 78;
const int16_t CORRECCION_MAXIMA = 90;
const uint16_t ESCALAR_CORRECCION_MS = 350;
const uint8_t PWM_BASE_CORRECCION = 120;

// 0=laberinto completo; 1=avance recto; 2=giro izq; 3=giro der; 4=giro der + avance; 5=test encoders
const uint8_t MODO_PRUEBA = 0;

// ===================== MAPA 4x4 / A* ========================
const uint8_t N_CELDAS = 16, MN = 1, ME = 2, MS = 4, MW = 8;
const uint8_t BIT_MURO[4] = {MN, ME, MS, MW};
const int8_t DR[4] = {-1, 0, 1, 0}, DC[4] = {0, 1, 0, -1};
const uint8_t INICIO = 14, META = 1;
uint8_t muros[N_CELDAS];
uint8_t rumbo = 0; // 0=N, 1=E, 2=S, 3=W
unsigned long inicioGlobal = 0;

void ponerMuro(uint8_t f, uint8_t c, uint8_t d) {
  muros[f * 4 + c] |= BIT_MURO[d];
  const int8_t nf = (int8_t)f + DR[d], nc = (int8_t)c + DC[d];
  if (nf >= 0 && nf < 4 && nc >= 0 && nc < 4)
    muros[nf * 4 + nc] |= BIT_MURO[(d + 2) % 4];
}

void cargarMapa() {
  for (uint8_t i = 0; i < N_CELDAS; i++) muros[i] = 0;
  for (uint8_t i = 0; i < 4; i++) {
    ponerMuro(0, i, 0); ponerMuro(3, i, 2);
    ponerMuro(i, 0, 3); ponerMuro(i, 3, 1);
  }
  ponerMuro(0, 0, 1); ponerMuro(0, 1, 2);
  ponerMuro(0, 2, 1); ponerMuro(1, 2, 1);
  ponerMuro(1, 0, 2); ponerMuro(1, 2, 2);
  ponerMuro(2, 1, 1); ponerMuro(3, 0, 1);
  ponerMuro(2, 3, 2);
}

uint8_t heuristica(uint8_t a, uint8_t b) {
  return abs((int)a / 4 - (int)b / 4) + abs((int)a % 4 - (int)b % 4);
}

uint8_t aEstrella(uint8_t inicio, uint8_t meta, uint8_t camino[]) {
  uint8_t g[N_CELDAS], tmp[N_CELDAS];
  int8_t padre[N_CELDAS];
  bool abierto[N_CELDAS], cerrado[N_CELDAS];
  for (uint8_t i = 0; i < N_CELDAS; i++) {
    g[i] = 255; padre[i] = -1; abierto[i] = false; cerrado[i] = false;
  }
  g[inicio] = 0; abierto[inicio] = true;
  while (true) {
    int8_t actual = -1; uint16_t mejor = 65535;
    for (uint8_t i = 0; i < N_CELDAS; i++) {
      if (abierto[i] && (uint16_t)g[i] + heuristica(i, meta) < mejor) {
        mejor = (uint16_t)g[i] + heuristica(i, meta);
        actual = i;
      }
    }
    if (actual < 0) return 0;
    if ((uint8_t)actual == meta) break;
    abierto[actual] = false; cerrado[actual] = true;
    for (uint8_t d = 0; d < 4; d++) {
      if (muros[actual] & BIT_MURO[d]) continue;
      const int8_t f = (int8_t)(actual / 4) + DR[d];
      const int8_t c = (int8_t)(actual % 4) + DC[d];
      if (f < 0 || f > 3 || c < 0 || c > 3) continue;
      const uint8_t v = (uint8_t)(f * 4 + c);
      if (cerrado[v]) continue;
      if (g[actual] + 1 < g[v]) {
        g[v] = g[actual] + 1;
        padre[v] = actual;
        abierto[v] = true;
      }
    }
  }
  uint8_t n = 0;
  for (int8_t u = (int8_t)meta; u != -1; u = padre[u]) {
    if (n >= N_CELDAS) return 0;
    tmp[n++] = (uint8_t)u;
  }
  for (uint8_t i = 0; i < n; i++) camino[i] = tmp[n - 1 - i];
  return n;
}

// =============== COLA DE ACCIONES ATOMICAS ===================
struct Accion {
  TipoAccion tipo;
  uint8_t desde, hasta;
  uint8_t celdas;
};

const uint8_t MAX_ACCIONES = 32;
Accion acciones[MAX_ACCIONES];
uint8_t totalAcciones = 0, accionActual = 0;

uint8_t direccionPaso(uint8_t a, uint8_t b) {
  int8_t d = (int8_t)b - (int8_t)a;
  return (d == -4) ? 0 : (d == 1) ? 1 : (d == 4) ? 2 : 3;
}

uint8_t distanciaCeldas(uint8_t a, uint8_t b) {
  return (uint8_t)(abs((int)(a / 4) - (int)(b / 4)) + abs((int)(a % 4) - (int)(b % 4)));
}

bool agregarAccion(TipoAccion tipo, uint8_t desde, uint8_t hasta) {
  if (totalAcciones >= MAX_ACCIONES) return false;
  acciones[totalAcciones].tipo = tipo;
  acciones[totalAcciones].desde = desde;
  acciones[totalAcciones].hasta = hasta;
  acciones[totalAcciones].celdas = (tipo == AVANZAR) ? distanciaCeldas(desde, hasta) : 0;
  ++totalAcciones;
  return true;
}

bool planificarAcciones(const uint8_t camino[], uint8_t n) {
  totalAcciones = 0; accionActual = 0;
  uint8_t rumboPlan = rumbo;
  for (uint8_t i = 0; i + 1 < n;) {
    const uint8_t dir = direccionPaso(camino[i], camino[i + 1]);
    uint8_t fin = i + 1;
    while (fin + 1 < n && direccionPaso(camino[fin], camino[fin + 1]) == dir) ++fin;
    const uint8_t giro = (dir + 4 - rumboPlan) % 4;
    if (giro == 1 && !agregarAccion(GIRAR_DER, camino[i], camino[i])) return false;
    if (giro == 3 && !agregarAccion(GIRAR_IZQ, camino[i], camino[i])) return false;
    if (giro == 2) {
      if (!agregarAccion(GIRAR_DER, camino[i], camino[i])) return false;
      if (!agregarAccion(GIRAR_DER, camino[i], camino[i])) return false;
    }
    if (!agregarAccion(AVANZAR, camino[i], camino[fin])) return false;
    rumboPlan = dir; i = fin;
  }
  return true;
}

const __FlashStringHelper* nombreAccion(TipoAccion t) {
  if (t == GIRAR_IZQ) return F("GIRAR IZQUIERDA");
  if (t == GIRAR_DER) return F("GIRAR DERECHA");
  return F("AVANZAR HASTA PARED");
}

// ========================== MOTORES ==========================
void canalMotor(uint8_t a, uint8_t b, uint8_t en, int16_t pwm, bool invertir) {
  pwm = (int16_t)constrain((int)pwm, -255, 255);
  if (invertir) pwm = -pwm;
  if (pwm > 0) { digitalWrite(a, HIGH); digitalWrite(b, LOW); }
  else if (pwm < 0) { digitalWrite(a, LOW); digitalWrite(b, HIGH); }
  else { digitalWrite(a, LOW); digitalWrite(b, LOW); }
  analogWrite(en, (uint8_t)abs(pwm));
}

void motores(int16_t izq, int16_t der) {
  const int16_t a = MOTOR_A_ES_IZQUIERDO ? izq : der;
  const int16_t b = MOTOR_A_ES_IZQUIERDO ? der : izq;
  canalMotor(IN1, IN2, ENA, a, INVERTIR_MOTOR_A);
  canalMotor(IN3, IN4, ENB, b, INVERTIR_MOTOR_B);
}

void detener() {
  // Frenado electrico firme (60 ms) y luego motores totalmente apagados (0,0)
  analogWrite(ENA, 255); analogWrite(ENB, 255);
  digitalWrite(IN1, HIGH); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, HIGH);
  delay(60);
  motores(0, 0);
}

void pivot(int8_t signo, uint8_t pwm) {
  // +1: derecha; -1: izquierda
  motores((int16_t)signo * pwm, -(int16_t)signo * pwm);
}

bool tiempoGlobalAgotado() {
  return (unsigned long)(millis() - inicioGlobal) > LIMITE_TOTAL_MS;
}

// =================== LECTURAS FILTRADAS =====================
struct Sens { bool izq, cen, der; };

struct Sens leerSensores() {
  uint8_t izq = 0, cen = 0, der = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (digitalRead(IR_IZQ) == NIVEL_NEGRO) ++izq;
    if (digitalRead(IR_CEN) == NIVEL_NEGRO) ++cen;
    if (digitalRead(IR_DER) == NIVEL_NEGRO) ++der;
    delay(1);
  }
  return { izq >= 2, cen >= 2, der >= 2 };
}

// Lee EXCLUSIVAMENTE el sensor lateral del lado del giro (A0 der o A1 izq)
bool leerLateralNegro(bool derecha, uint8_t muestras = 3) {
  const uint8_t pin = derecha ? IR_DER : IR_IZQ;
  uint8_t cuenta = 0;
  for (uint8_t i = 0; i < muestras; i++) {
    if (digitalRead(pin) == NIVEL_NEGRO) ++cuenta;
    delay(1);
  }
  return cuenta > (muestras / 2);
}

// ============ CORRECCION LATERAL + ENCODERS =================
struct Correccion {
  int8_t sentido;
  int8_t previo;
  uint8_t blancos;
  float integral;
  unsigned long inicio;
  unsigned long refPulsoIzq;
  unsigned long refPulsoDer;
};

void reiniciarCorreccion(struct Correccion &c) {
  c.sentido = 0; c.previo = 0; c.blancos = 0; c.integral = 0; c.inicio = millis();
  leerEncoders(c.refPulsoIzq, c.refPulsoDer);
}

bool conducirRectoConCorreccion(bool retrocediendo, Correccion &c) {
  const Sens s = leerSensores();
  const unsigned long ahora = millis();

  if (s.izq && s.der) {
    reiniciarCorreccion(c);
    const int16_t base = PWM_BASE_CORRECCION;
    if (retrocediendo) motores(-base, -base - COMPENSA_DER);
    else motores(base, base + COMPENSA_DER);
    return true;
  }

  int8_t nuevo = 0;
  if (s.izq && !s.der) nuevo = +1;
  if (s.der && !s.izq) nuevo = -1;

  if (nuevo != 0 && nuevo != c.sentido) {
    c.sentido = nuevo; c.blancos = 0; c.integral = 0; c.previo = 0; c.inicio = ahora;
    Serial.println(nuevo > 0 ? F("Lateral IZQ negro: corregir DERECHA")
                             : F("Lateral DER negro: corregir IZQUIERDA"));
  } else if (c.sentido != 0) {
    if (s.izq || s.der) c.blancos = 0;
    else if (c.blancos < CONFIRMAR_BLANCO) ++c.blancos;

    if (c.blancos >= CONFIRMAR_BLANCO) {
      reiniciarCorreccion(c);
      Serial.println(F("Laterales blancos: retomar recto con encoders"));
    }
  }

  if (c.sentido != 0 && (s.izq || s.der) &&
      (unsigned long)(ahora - c.inicio) > LIMITE_CORRECCION_LATERAL_MS) {
    return false;
  }

  int16_t base = retrocediendo ? PWM_RETORNO_RECTO : PWM_AVANCE;
  int16_t ajuste = 0;

  if (c.sentido != 0) {
    c.integral = constrain(c.integral + c.sentido, -8.0f, 8.0f);
    const float u = KP * c.sentido + KI * c.integral + KD * (c.sentido - c.previo);
    int16_t mag = (int16_t)abs((int)u);
    if (mag < CORRECCION_MINIMA) mag = CORRECCION_MINIMA;
    if ((unsigned long)(ahora - c.inicio) > ESCALAR_CORRECCION_MS && mag < CORRECCION_FUERTE)
      mag = CORRECCION_FUERTE;
    if (mag > CORRECCION_MAXIMA) mag = CORRECCION_MAXIMA;
    ajuste = c.sentido * mag;
    base = PWM_BASE_CORRECCION;
    c.previo = c.sentido;
  } else {
    unsigned long pIzq, pDer;
    leerEncoders(pIzq, pDer);
    long dIzq = (long)(pIzq - c.refPulsoIzq);
    long dDer = (long)(pDer - c.refPulsoDer);
    long errorEnc = dIzq - dDer;
    int16_t compEnc = (int16_t)constrain((int)(errorEnc * KP_ENCODER_RECTO), -30, 30);
    ajuste = -compEnc;
  }

  if (retrocediendo) {
    motores(-base + ajuste, -base - ajuste - COMPENSA_DER);
  } else {
    motores(base + ajuste, base - ajuste + COMPENSA_DER);
  }
  return true;
}

// ======= MAQUINA DE ESTADOS: CONTACTO Y RECTIFICACION =======
struct EstadoAccion {
  FaseMovimiento fase;
  uint8_t repetidas;
  unsigned long faseDesde;
};

void cambiarFase(struct EstadoAccion &e, FaseMovimiento fase) {
  e.fase = fase;
  e.repetidas = 0;
  e.faseDesde = millis();
}

bool ejecutarAccion(TipoAccion tipo, uint8_t celdasEsperadas = 1) {
  const bool giro = (tipo != AVANZAR);
  const bool derecha = (tipo == GIRAR_DER);
  const int8_t signoGiro = derecha ? +1 : -1;

  const uint16_t pulsosObjetivo = (uint16_t)celdasEsperadas * PULSOS_POR_CELDA;
  const uint16_t pulsosMinPared = (celdasEsperadas <= 1)
                                  ? (uint16_t)(PULSOS_POR_CELDA * 0.30f)
                                  : (uint16_t)(pulsosObjetivo * 0.55f);

  resetEncoders();
  Correccion lateral;
  reiniciarCorreccion(lateral);

  // En giros SOLO se lee el sensor del lado hacia donde gira
  bool negro = giro ? leerLateralNegro(derecha) : leerSensores().cen;
  EstadoAccion e;
  cambiarFase(e, negro ? DESPEGAR_NEGRO_INICIAL : BUSCAR_LINEA_NEGRA);
  bool enReversa = false;

  if (giro) {
    Serial.print(F("Giro 90 deg (~")); Serial.print(PULSOS_GIRO_90);
    Serial.print(F(" pulsos) vigilando solo sensor "));
    Serial.println(derecha ? F("DER (A0)") : F("IZQ (A1)"));
  } else {
    Serial.print(F("Avance ")); Serial.print(celdasEsperadas);
    Serial.println(F(" celda(s): buscar cinta frontal con CEN (A2)"));
  }

  while (!tiempoGlobalAgotado()) {
    delay(CONTROL_MS);
    unsigned long pulsosAct = promedioPulsos();

    // FASE ESPECIAL EN GIRO (SOLO SI TOCO CINTA NEGRA): motores apagados esperando estabilizacion
    if (e.fase == PAUSA_VERIFICAR_GIRO) {
      motores(0, 0);
      if ((unsigned long)(millis() - e.faseDesde) >= ESPERA_ESTABILIZAR_GIRO_MS) {
        // Comprobacion en reposo usando SOLO el sensor del lado del giro (5 muestras)
        bool sigueEnNegro = leerLateralNegro(derecha, 5);
        if (sigueEnNegro) {
          Serial.println(F("En reposo sigue en NEGRO -> retrocediendo hasta borde BLANCO"));
          enReversa = true;
          resetEncoders();
          cambiarFase(e, RETROCEDER_A_BLANCO);
        } else {
          Serial.println(F("En reposo esta en BLANCO (se paso) -> RECTIFICANDO hacia NEGRO"));
          enReversa = true;
          resetEncoders();
          cambiarFase(e, RECTIFICAR_PASADO);
        }
      }
      continue;
    }

    // Lectura de sensor segun tipo de accion (en giro SOLO el lateral correspondiente)
    negro = giro ? leerLateralNegro(derecha) : leerSensores().cen;

    // 1. GIRO COMPLETADO LIMPIAMENTE POR ENCODER (90 deg sin tocar ninguna cinta negra)
    if (giro && e.fase == BUSCAR_LINEA_NEGRA && !negro && pulsosAct >= PULSOS_GIRO_90) {
      detener();
      Serial.print(F("Giro 90 deg completado en BLANCO ("));
      Serial.print(pulsosAct);
      Serial.println(F(" pulsos) -> manteniendo angulo y avanzando."));
      return true;
    }

    // 2. DETECCION DE CINTA NEGRA O RETORNO A BLANCO
    bool buscandoNegro = (e.fase == BUSCAR_LINEA_NEGRA || e.fase == RECTIFICAR_PASADO);

    if (negro == buscandoNegro) {
      if (e.repetidas < 255) ++e.repetidas;
    } else {
      e.repetidas = 0;
    }

    uint8_t reqMuestras = buscandoNegro
                          ? (giro ? CONFIRMAR_NEGRO_GIRO : CONFIRMAR_NEGRO_AVANCE)
                          : CONFIRMAR_BLANCO;
    bool confirmado = (e.repetidas >= reqMuestras);

    // Filtro por encoders solo en la busqueda inicial
    if (confirmado && e.fase == BUSCAR_LINEA_NEGRA) {
      if (giro && pulsosAct < PULSOS_GIRO_MIN) confirmado = false;
      if (!giro && pulsosAct < pulsosMinPared) confirmado = false;
    }

    if (confirmado) {
      switch (e.fase) {
        case DESPEGAR_NEGRO_INICIAL:
          Serial.println(F("Despegado a BLANCO: iniciando busqueda"));
          resetEncoders();
          reiniciarCorreccion(lateral);
          cambiarFase(e, BUSCAR_LINEA_NEGRA);
          break;

        case BUSCAR_LINEA_NEGRA:
          detener();
          Serial.print(F("NEGRO detectado a los "));
          Serial.print(pulsosAct);
          Serial.println(F(" pulsos -> motores apagados, esperando para verificar..."));
          if (giro) {
            cambiarFase(e, PAUSA_VERIFICAR_GIRO);
          } else {
            enReversa = true;
            resetEncoders();
            reiniciarCorreccion(lateral);
            cambiarFase(e, RETROCEDER_A_BLANCO);
          }
          break;

        case RECTIFICAR_PASADO:
          detener();
          Serial.println(F("Cinta NEGRA recuperada tras rectificar -> saliendo a borde BLANCO"));
          enReversa = true;
          resetEncoders();
          cambiarFase(e, RETROCEDER_A_BLANCO);
          break;

        case RETROCEDER_A_BLANCO:
          if (!giro) {
            resetEncoders();
            const unsigned long tExtra = millis();
            while ((unsigned long)(millis() - tExtra) < 800UL && !tiempoGlobalAgotado()) {
              if (promedioPulsos() >= PULSOS_RETRO_PARED) break;
              motores(-PWM_RETORNO_RECTO, -PWM_RETORNO_RECTO - COMPENSA_DER);
              delay(8);
            }
          } else if (PULSOS_MARGEN_GIRO > 0) {
            resetEncoders();
            const unsigned long tMargen = millis();
            while ((unsigned long)(millis() - tMargen) < 300UL && !tiempoGlobalAgotado()) {
              if (promedioPulsos() >= PULSOS_MARGEN_GIRO) break;
              pivot(-signoGiro, PWM_ENDEREZAR);
              delay(8);
            }
          }
          detener();
          Serial.println(F("BLANCO recuperado: carro enderezado y accion COMPLETA."));
          return true;

        case PAUSA_VERIFICAR_GIRO:
        case COMPLETO:
          break;
      }
    }

    // Verificacion de limites de tiempo de seguridad
    unsigned long limite = 0;
    switch (e.fase) {
      case DESPEGAR_NEGRO_INICIAL: limite = LIMITE_DESPEGUE_INICIAL_MS; break;
      case BUSCAR_LINEA_NEGRA:     limite = giro ? LIMITE_BUSCAR_GIRO_MS : LIMITE_BUSCAR_PARED_MS; break;
      case PAUSA_VERIFICAR_GIRO:   limite = ESPERA_ESTABILIZAR_GIRO_MS + 500UL; break;
      case RECTIFICAR_PASADO:      limite = LIMITE_RECTIFICAR_MS; break;
      case RETROCEDER_A_BLANCO:    limite = LIMITE_VOLVER_BLANCO_MS; break;
      case COMPLETO:               limite = 0; break;
    }

    if ((unsigned long)(millis() - e.faseDesde) > limite) {
      detener();
      Serial.print(F("ERROR: timeout en fase "));
      Serial.println((int)e.fase);
      return false;
    }

    // Ejecucion del movimiento segun fase
    if (giro) {
      if (enReversa) {
        pivot(-signoGiro, PWM_ENDEREZAR);
      } else {
        uint8_t pwmActual = (pulsosAct < PULSOS_ARRANQUE_GIRO) ? PWM_GIRO_ARRANQUE : PWM_GIRO_LENTO;
        pivot(signoGiro, pwmActual);
      }
    } else {
      if (!conducirRectoConCorreccion(enReversa, lateral)) {
        detener();
        Serial.println(F("ERROR: lateral no libera negro"));
        return false;
      }
    }
  }

  detener();
  Serial.println(F("ERROR: limite global de navegacion"));
  return false;
}

// ========================= PROGRAMA ===========================
void mostrarPlan() {
  Serial.print(F("ACCIONES PROGRAMADAS: ")); Serial.println(totalAcciones);
  for (uint8_t i = 0; i < totalAcciones; i++) {
    Serial.print(i + 1); Serial.print(F("/")); Serial.print(totalAcciones);
    Serial.print(F(" ")); Serial.print(nombreAccion(acciones[i].tipo));
    Serial.print(F(" [")); Serial.print(acciones[i].desde);
    Serial.print(F(" -> ")); Serial.print(acciones[i].hasta);
    if (acciones[i].tipo == AVANZAR) {
      Serial.print(F(" | ")); Serial.print(acciones[i].celdas); Serial.print(F(" celdas"));
    }
    Serial.println(F("]"));
  }
}

bool ejecutarPlan() {
  while (accionActual < totalAcciones) {
    const Accion &a = acciones[accionActual];

    Serial.print(F("INICIA ACCION ")); Serial.print(accionActual + 1);
    Serial.print(F("/")); Serial.print(totalAcciones);
    Serial.print(F(" ")); Serial.println(nombreAccion(a.tipo));

    if (!ejecutarAccion(a.tipo, a.celdas)) {
      detener();
      Serial.print(F("DETENIDO: accion NO consumida: "));
      Serial.println(accionActual + 1);
      return false;
    }

    ++accionActual;
    Serial.print(F("ACCION CONSUMIDA: ")); Serial.print(accionActual);
    Serial.print(F("/")); Serial.println(totalAcciones);
    delay(100);
  }
  return true;
}

void probarEncoders() {
  Serial.println(F("MODO 5: Gira las ruedas (1 celda = ~22 pulsos, 90 deg = ~20 pulsos)"));
  unsigned long prevI = 9999, prevD = 9999;
  while (true) {
    unsigned long i, d;
    leerEncoders(i, d);
    if (i != prevI || d != prevD) {
      Serial.print(F("Pulsos IZQ (D2): ")); Serial.print(i);
      Serial.print(F(" | DER (D3): ")); Serial.println(d);
      prevI = i; prevD = d;
    }
    delay(50);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(ENA, OUTPUT); pinMode(ENB, OUTPUT);

  pinMode(IR_IZQ, INPUT);
  pinMode(IR_CEN, INPUT);
  pinMode(IR_DER, INPUT);

  pinMode(ENC_IZQ, INPUT_PULLUP);
  pinMode(ENC_DER, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_IZQ), isrEncoderIzq, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_DER), isrEncoderDer, RISING);

  motores(0, 0);

  if (MODO_PRUEBA == 5) {
    probarEncoders();
  }

  cargarMapa();
  uint8_t camino[N_CELDAS];
  const uint8_t n = aEstrella(INICIO, META, camino);
  if (n == 0 || !planificarAcciones(camino, n)) {
    Serial.println(F("ERROR: no se pudo calcular el plan"));
    return;
  }

  Serial.print(F("A*: "));
  for (uint8_t i = 0; i < n; i++) {
    Serial.print(camino[i]);
    if (i + 1 < n) Serial.print(F(" -> "));
  }
  Serial.println();

  mostrarPlan();
  Serial.println(F("INICIO en celda 14 mirando al NORTE. Arranca en 3s."));
  delay(3000);

  inicioGlobal = millis();
  bool ok = false;
  if (MODO_PRUEBA == 1) ok = ejecutarAccion(AVANZAR, 1);
  else if (MODO_PRUEBA == 2) ok = ejecutarAccion(GIRAR_IZQ, 0);
  else if (MODO_PRUEBA == 3) ok = ejecutarAccion(GIRAR_DER, 0);
  else if (MODO_PRUEBA == 4) {
    ok = ejecutarAccion(GIRAR_DER, 0) && ejecutarAccion(AVANZAR, 2);
  } else {
    ok = ejecutarPlan();
  }

  detener();
  Serial.println(ok ? F("LISTO: todas las acciones confirmadas.")
                    : F("PARADA DE SEGURIDAD: revisar fase y cinta."));
}

void loop() {}