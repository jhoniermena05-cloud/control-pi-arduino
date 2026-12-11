/* =====================================================================
   LABORATORIO 1 - NUMERAL 2.c)
   CONTROLADOR PI DISCRETIZADO EN LA ESP32, PLANTA ANALOGICA EXTERNA

   Planta (numeral 1):       P(s) = 1.4 / (0.7 s + 1)
     -> Sistema de primer orden: ganancia DC = 1.4, constante de tiempo = 0.7 s.

   Controlador (numeral 1b): Kp = 2.0   Ki = 2.8571   Ti = 0.7 s
     -> Ti = Kp/Ki = 0.7 s, igual a la constante de tiempo de la planta,
        por eso el cero del PI cancela el polo de la planta.

   Discretizacion por Tustin (bilineal) con Tm = 25 ms:

       u[k] = u[k-1] + b0*e[k] + b1*e[k-1]
       b0 =  Kp + Ki*Tm/2 =  2.035714
       b1 = -Kp + Ki*Tm/2 = -1.964286

     -> u[k]   : accion de control en el instante actual
     -> u[k-1] : accion de control en el instante anterior
     -> e[k]   : error actual (referencia - salida)
     -> e[k-1] : error del instante anterior
   ===================================================================== */


// ============ SELECCION AUTOMATICA DE PINES Y SALIDA ============

// El compilador pregunta: "¿este chip tiene DAC (convertidor digital-analogico)?"
// SOC_DAC_SUPPORTED lo define el propio core de ESP32 segun el modelo de chip.
#if defined(SOC_DAC_SUPPORTED) && SOC_DAC_SUPPORTED

  // Si SI tiene DAC (ESP32 clasico), activamos la bandera USA_DAC = 1.
  #define USA_DAC 1

  // GPIO34: pin de entrada analogica (ADC). Aqui llega la salida de la planta y(t).
  const int pin_sensor     = 34;

  // GPIO25: es el DAC1. Por aqui sale la accion de control u(t) hacia la planta.
  const int pin_salida_PID = 25;

  // GPIO26: es el DAC2. Por aqui sale la referencia r(t) (para verla en el osciloscopio).
  const int pin_ref_DAC    = 26;

#else

  // Si NO tiene DAC (ESP32-S3, C3, etc.), la bandera queda USA_DAC = 0.
  #define USA_DAC 0

  // GPIO1: pin ADC donde se lee la salida de la planta y(t).
  const int pin_sensor     = 1;

  // GPIO4: salida PWM para u(t). Necesita un filtro RC externo para volverse tension continua.
  const int pin_salida_PID = 4;

  // GPIO5: salida PWM para r(t). Tambien necesita su filtro RC.
  const int pin_ref_DAC    = 5;

#endif  // Fin de la seleccion condicional de pines.


// ---------------------------------------------------------------------
// Funcion auxiliar: escribe una tension entre 0 y 3.3 V en el pin indicado.
// "static inline" le dice al compilador que puede copiar la funcion donde
// se llama (mas rapido) y que solo se usa en este archivo.
// ---------------------------------------------------------------------
static inline void escribirVoltaje(int pin, float v) {

  // Si piden una tension negativa, la limitamos a 0 V (la ESP32 no puede sacar negativos).
  if (v < 0.0f) v = 0.0f;

  // Si piden mas de 3.3 V, la limitamos a 3.3 V (es el maximo de la ESP32).
  if (v > 3.3f) v = 3.3f;

  // Convertimos voltios a un numero de 8 bits (0 a 255):
  //   v/3.3    -> fraccion entre 0 y 1
  //   *255     -> escala al rango del DAC/PWM de 8 bits
  //   +0.5     -> redondea al entero mas cercano (en vez de truncar)
  // Resolucion: 3.3/255 = 12.9 mV por paso.
  uint8_t n = (uint8_t)((v / 3.3f) * 255.0f + 0.5f);

#if USA_DAC
  // Con DAC: escribe el valor y el pin entrega directamente una tension analogica.
  dacWrite(pin, n);
#else
  // Sin DAC: genera una señal PWM cuyo ciclo util es n/255.
  // El filtro RC promedia el PWM y lo convierte en tension continua.
  analogWrite(pin, n);
#endif
}


// ================= TIEMPOS Y PARAMETROS ==============

// Periodo de muestreo en segundos. Se usa en las formulas de los coeficientes.
const float Tm_seg = 0.025;             // 25 ms

// El mismo periodo en milisegundos. Se usa para comparar con millis().
const unsigned long Tm_ms = 25;

// Ganancia proporcional del PI (calculada en el numeral 1.b).
float Kp = 2.0;

// Ganancia integral del PI: Ki = Kp/Ti = 2.0/0.7 = 2.8571.
float Ki = 2.8571;

// Ganancia derivativa. Vale 0 porque el controlador es solo PI.
// Se deja en el codigo para que la misma formula sirva para un PID.
float Kd = 0.0;

// Coeficientes de la ecuacion en diferencias. Se calculan en setup().
//   alpha2 multiplica a e[k]
//   alpha1 multiplica a e[k-1]
//   alpha0 multiplica a e[k-2]
float alpha0, alpha1, alpha2;

// Guarda el instante (en ms) de la ultima vez que se ejecuto el control.
// Sirve para saber cuando han pasado 25 ms y tomar la siguiente muestra.
unsigned long tiempo_previo = 0;

// Duracion de cada mitad de la onda cuadrada de referencia (en ms).
// 2 s en alto + 2 s en bajo = periodo total de 4 s.
const unsigned long periodo_ref = 2000;

// Amplitud de la referencia (valor "alto" de la onda cuadrada), en voltios.
// Justo despues del escalon el error es e = r, entonces el controlador pide
// u = b0*r. Como la salida maxima es 3.3 V, para NO saturar se necesita:
//     r < 3.3 / 2.035714 = 1.621 V
// Por eso se elige 1.5 V, que deja un margen de seguridad.
const float amplitud_ref = 1.5;


// ================ VARIABLES Y ESTADOS ================

// Valor actual de la referencia r[k] en voltios.
float referencia = 0.0;

// Salida de la planta YA FILTRADA, y[k], en voltios. Es la que usa el controlador.
float y = 0.0;

// Salida filtrada del instante anterior, y[k-1]. La necesita el filtro exponencial.
float y_anterior_lectura = 0.0;

// Errores: e[k] (actual), e[k-1] (anterior) y e[k-2] (dos muestras atras).
// Se inician en 0 porque al arrancar no hay historia.
float e = 0.0, e_anterior = 0.0, e_anterior2 = 0.0;

// Accion de control: u[k] (actual) y u[k-1] (anterior).
float u = 0.0, u_anterior = 0.0;

// Coeficiente del filtro pasabajos exponencial (entre 0 y 1).
// y[k] = 0.7*y[k-1] + 0.3*y_cruda[k]
// Es el polo del filtro en z = 0.7 -> constante de tiempo aprox. 71 ms.
// Mas cerca de 1 = filtra mas pero responde mas lento.
float alpha_filtro = 0.7;

// Limite superior de la accion de control (maximo que puede sacar la ESP32).
float u_max = 3.3;

// Limite inferior de la accion de control (no puede sacar tensiones negativas).
float u_min = 0.0;


// ======================= SETUP =======================
// setup() se ejecuta UNA sola vez al encender o reiniciar la ESP32.
void setup() {

  // Inicia la comunicacion serial a 115200 baudios para ver datos en el PC.
  Serial.begin(115200);

#if !USA_DAC
  // Solo si se usa PWM (chip sin DAC):

  // PWM de 8 bits en la salida de control: valores de 0 a 255.
  analogWriteResolution(pin_salida_PID, 8);

  // PWM de 8 bits en la salida de referencia.
  analogWriteResolution(pin_ref_DAC, 8);

  // Frecuencia del PWM de control a 20 kHz. Al ser mucho mayor que la
  // frecuencia de corte del filtro RC (~160 Hz), el rizado queda pequeño.
  analogWriteFrequency(pin_salida_PID, 20000);

  // Frecuencia del PWM de referencia a 20 kHz.
  analogWriteFrequency(pin_ref_DAC, 20000);
#endif

  // ---- Calculo de los coeficientes discretos (Tustin en el termino integral) ----

  // Coeficiente de e[k]: parte proporcional + mitad del area integral + derivativo.
  // Con Kd = 0: alpha2 = 2.0 + 2.8571*0.025/2 = 2.035714
  alpha2 =  Kp + (Ki * Tm_seg / 2.0) + (Kd / Tm_seg);

  // Coeficiente de e[k-1]: resta la proporcional anterior + otra mitad del area integral.
  // Con Kd = 0: alpha1 = -2.0 + 0.035714 = -1.964286
  alpha1 = -Kp + (Ki * Tm_seg / 2.0) - (2.0 * Kd / Tm_seg);

  // Coeficiente de e[k-2]: solo aparece si hay parte derivativa. Aqui vale 0.
  alpha0 =  (Kd / Tm_seg);

  // ---- Mensajes informativos por el monitor serial ----

  // Titulo del bloque de informacion.
  Serial.println("--- Coeficientes Calculados ---");

#if USA_DAC
  // Informa que se estan usando los DAC reales del ESP32 clasico.
  Serial.println("Salidas por DAC de 8 bits (ESP32 clasico)");
#else
  // Informa que se usa PWM y recuerda que hace falta el filtro RC.
  Serial.println("Salidas por PWM: se requiere filtro RC de 1k + 1uF");
#endif

  // Imprime alpha2 (b0) con 6 decimales, para comparar con el calculo a mano.
  Serial.print("alpha2 (b0): "); Serial.println(alpha2, 6);

  // Imprime alpha1 (b1) con 6 decimales.
  Serial.print("alpha1 (b1): "); Serial.println(alpha1, 6);

  // Imprime alpha0 (debe salir 0.000000 porque Kd = 0).
  Serial.print("alpha0     : "); Serial.println(alpha0, 6);

  // Muestra que pines quedaron asignados, para verificar el cableado.
  Serial.print("ADC = GPIO");      Serial.print(pin_sensor);
  Serial.print(" | u = GPIO");     Serial.print(pin_salida_PID);
  Serial.print(" | ref = GPIO");   Serial.println(pin_ref_DAC);

  // Linea separadora antes de que empiecen los datos del loop.
  Serial.println("-------------------------------");

}  // <-- Llave que CIERRA setup(). No se debe comentar nunca.


// ======================= LOOP ========================
// loop() se repite indefinidamente, lo mas rapido que puede la ESP32.
void loop() {

  // Lee el tiempo transcurrido desde que encendio la ESP32, en milisegundos.
  unsigned long t = millis();

  // ---- REFERENCIA: onda cuadrada 0 V <-> amplitud_ref ----
  // t/periodo_ref cuenta cuantos bloques de 2 s han pasado (division entera).
  // % 2 mira si ese numero es par o impar:
  //   par   -> referencia = 1.5 V (semiciclo alto)
  //   impar -> referencia = 0 V   (semiciclo bajo)
  referencia = ((t / periodo_ref) % 2 == 0) ? amplitud_ref : 0.0;

  // Saca la referencia por su pin (DAC2 o PWM) para poder verla en el osciloscopio.
  escribirVoltaje(pin_ref_DAC, referencia);

  // ---- CONTROL PI DISCRETO ----
  // Solo entra si ya pasaron 25 ms desde la ultima muestra.
  // Esto fija el periodo de muestreo Tm. Todo lo de adentro es "un instante k".
  if (t - tiempo_previo >= Tm_ms) {

    // Guarda el instante actual para medir los proximos 25 ms desde aqui.
    tiempo_previo = t;

    // --- Lectura y filtrado ---

    // Acumulador para sumar varias lecturas del ADC.
    int suma = 0;

    // Toma 5 lecturas seguidas del ADC y las suma.
    // Promediar reduce el ruido aleatorio aprox. en un factor raiz(5) = 2.2.
    for (int i = 0; i < 5; i++) {
      // analogRead devuelve un numero de 0 a 4095 (ADC de 12 bits).
      suma += analogRead(pin_sensor);
    }

    // Convierte el promedio a voltios:
    //   suma/5.0  -> promedio en cuentas (el .0 obliga a dividir con decimales)
    //   /4095.0   -> normaliza entre 0 y 1
    //   *3.3      -> escala a voltios (0 a 3.3 V)
    float y_cruda = (suma / 5.0 / 4095.0) * 3.3;

    // Filtro pasabajos exponencial (IIR de primer orden):
    //   y[k] = 0.7*y[k-1] + 0.3*y_cruda[k]
    // Mezcla 70% del valor anterior con 30% de la medida nueva.
    // Suaviza el ruido; tiene ganancia DC = 1, asi que no cambia el valor final.
    y = (alpha_filtro * y_anterior_lectura) + ((1.0 - alpha_filtro) * y_cruda);

    // Guarda la salida filtrada para usarla como y[k-1] en la proxima muestra.
    y_anterior_lectura = y;

    // --- Error ---
    // Comparador del lazo cerrado: e[k] = r[k] - y[k].
    // Positivo -> la salida esta por debajo de la referencia (hay que subir u).
    // Negativo -> la salida esta por encima (hay que bajar u).
    e = referencia - y;

    // --- Ecuacion de recurrencia del PI (forma incremental) ---
    // u[k] = u[k-1] + b0*e[k] + b1*e[k-1] + alpha0*e[k-2]
    // Calcula cuanto debe CAMBIAR la accion de control y lo suma al valor anterior.
    u = u_anterior + (alpha2 * e) + (alpha1 * e_anterior) + (alpha0 * e_anterior2);

    // --- Saturacion (evita el windup del integrador) ---

    // Si el controlador pide mas de 3.3 V, se limita a 3.3 V.
    if (u > u_max) u = u_max;

    // Si pide menos de 0 V, se limita a 0 V.
    if (u < u_min) u = u_min;

    // Como mas abajo se guarda la u YA saturada en u_anterior, el integrador
    // no sigue acumulando mientras la salida esta en el limite (anti-windup).

    // --- Salida de control ---
    // Envia u[k] a la planta por DAC1 (o PWM + RC).
    escribirVoltaje(pin_salida_PID, u);

    // --- Actualizacion de estados (se "corre" la historia un paso) ---

    // Lo que era e[k-1] pasa a ser e[k-2].
    e_anterior2 = e_anterior;

    // Lo que era e[k] pasa a ser e[k-1].
    e_anterior  = e;

    // Lo que era u[k] pasa a ser u[k-1].
    u_anterior  = u;

    // --- Monitoreo serial ---
    // Imprime referencia, salida y accion de control con 3 decimales.
    // Sirve para ver los datos en el Monitor Serial o graficarlos en el Serial Plotter.
    Serial.print("Ref: ");    Serial.print(referencia, 3);
    Serial.print(" V,  Y: "); Serial.print(y, 3);
    Serial.print(" V,  U: "); Serial.print(u, 3);
    Serial.println(" V");

  }  // Fin del bloque de control (se ejecuta cada 25 ms).

}  // Fin de loop(). Vuelve a empezar desde arriba.
