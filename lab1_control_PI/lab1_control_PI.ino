/* =====================================================================
   LABORATORIO 1 - NUMERAL 2.c)
   CONTROLADOR PI DISCRETIZADO EN LA ESP32, PLANTA ANALOGICA EXTERNA

   Planta (numeral 1):       P(s) = 1.4 / (0.7 s + 1)
   Controlador (numeral 1b): Kp = 2.0   Ki = 2.8571   Ti = 0.7 s
   Discretizacion por Tustin con Tm = 25 ms:

       u[k] = u[k-1] + b0*e[k] + b1*e[k-1]
       b0 =  Kp + Ki*Tm/2 =  2.035714
       b1 = -Kp + Ki*Tm/2 = -1.964286

   ===================================================================== */

// ============ SELECCION AUTOMATICA DE PINES Y SALIDA ============
#if defined(SOC_DAC_SUPPORTED) && SOC_DAC_SUPPORTED
  #define USA_DAC 1
  const int pin_sensor     = 34;   // ADC  <- salida de la planta y(t)
  const int pin_salida_PID = 25;   // DAC1 -> accion de control u(t)
  const int pin_ref_DAC    = 26;   // DAC2 -> referencia r(t)
#else
  #define USA_DAC 0
  const int pin_sensor     = 1;    // ADC  <- salida de la planta y(t)
  const int pin_salida_PID = 4;    // PWM + RC -> accion de control u(t)
  const int pin_ref_DAC    = 5;    // PWM + RC -> referencia r(t)
#endif

// Escribe una tension de 0 a 3.3 V en el pin indicado.
static inline void escribirVoltaje(int pin, float v) {
  if (v < 0.0f) v = 0.0f;
  if (v > 3.3f) v = 3.3f;
  uint8_t n = (uint8_t)((v / 3.3f) * 255.0f + 0.5f);
#if USA_DAC
  dacWrite(pin, n);
#else
  analogWrite(pin, n);
#endif
}

// ================= TIEMPOS Y PARAMETROS ==============
const float Tm_seg = 0.025;             // 25 ms
const unsigned long Tm_ms = 25;

float Kp = 2.0;
float Ki = 2.8571;
float Kd = 0.0;                         // el controlador del numeral 1.b es un PI

float alpha0, alpha1, alpha2;           // coeficientes discretos

unsigned long tiempo_previo = 0;
const unsigned long periodo_ref = 2000; // 2 s alto + 2 s bajo

// Amplitud de la referencia.
// En el primer instante tras el escalon el controlador exige u = b0*r.
// Como la salida solo llega a 3.3 V, para NO saturar se requiere
//     r < 3.3 / 2.035714 = 1.621 V
const float amplitud_ref = 1.5;

// ================ VARIABLES Y ESTADOS ================
float referencia = 0.0;
float y = 0.0;
float y_anterior_lectura = 0.0;
float e = 0.0, e_anterior = 0.0, e_anterior2 = 0.0;
float u = 0.0, u_anterior = 0.0;

float alpha_filtro = 0.7;
float u_max = 3.3;
float u_min = 0.0;

// ======================= SETUP =======================
void setup() {
  Serial.begin(115200);

#if !USA_DAC
  analogWriteResolution(pin_salida_PID, 8);
  analogWriteResolution(pin_ref_DAC, 8);
  analogWriteFrequency(pin_salida_PID, 20000);
  analogWriteFrequency(pin_ref_DAC, 20000);
#endif

  // Coeficientes discretos (Tustin en el termino integral)
  alpha2 =  Kp + (Ki * Tm_seg / 2.0) + (Kd / Tm_seg);
  alpha1 = -Kp + (Ki * Tm_seg / 2.0) - (2.0 * Kd / Tm_seg);
  alpha0 =  (Kd / Tm_seg);

  Serial.println("--- Coeficientes Calculados ---");
#if USA_DAC
  Serial.println("Salidas por DAC de 8 bits (ESP32 clasico)");
#else
  Serial.println("Salidas por PWM: se requiere filtro RC de 1k + 1uF");
#endif
  Serial.print("alpha2 (b0): "); Serial.println(alpha2, 6);
  Serial.print("alpha1 (b1): "); Serial.println(alpha1, 6);
  Serial.print("alpha0     : "); Serial.println(alpha0, 6);
  Serial.print("ADC = GPIO");      Serial.print(pin_sensor);
  Serial.print(" | u = GPIO");     Serial.print(pin_salida_PID);
  Serial.print(" | ref = GPIO");   Serial.println(pin_ref_DAC);
  Serial.println("-------------------------------");
}

// ======================= LOOP ========================
void loop() {
  unsigned long t = millis();

  // REFERENCIA: onda cuadrada 0 V <-> amplitud_ref
  referencia = ((t / periodo_ref) % 2 == 0) ? amplitud_ref : 0.0;
  escribirVoltaje(pin_ref_DAC, referencia);

  // CONTROL PI DISCRETO
  if (t - tiempo_previo >= Tm_ms) {
    tiempo_previo = t;

    // --- Lectura y filtrado ---
    int suma = 0;
    for (int i = 0; i < 5; i++) {
      suma += analogRead(pin_sensor);
    }
    float y_cruda = (suma / 5.0 / 4095.0) * 3.3;

    y = (alpha_filtro * y_anterior_lectura) + ((1.0 - alpha_filtro) * y_cruda);
    y_anterior_lectura = y;

    // --- Error ---
    e = referencia - y;

    // --- Ecuacion de recurrencia del PI ---
    u = u_anterior + (alpha2 * e) + (alpha1 * e_anterior) + (alpha0 * e_anterior2);

    // --- Saturacion (evita el windup del integrador) ---
    if (u > u_max) u = u_max;
    if (u < u_min) u = u_min;

    // --- Salida de control ---
    escribirVoltaje(pin_salida_PID, u);

    // --- Actualizacion de estados ---
    e_anterior2 = e_anterior;
    e_anterior  = e;
    u_anterior  = u;

    // Monitoreo serial
    Serial.print("Ref: ");    Serial.print(referencia, 3);
    Serial.print(" V,  Y: "); Serial.print(y, 3);
    Serial.print(" V,  U: "); Serial.print(u, 3);
    Serial.println(" V");
  }
}
