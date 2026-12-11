# Controlador PI digital en ESP32 (Laboratorio 1 de Control)

Controlador PI discretizado con el método de Tustin e implementado en un ESP32 para controlar una planta de primer orden. Incluye los modelos de Simulink usados en el diseño.

*English summary: digital PI controller discretized with the Tustin (bilinear) method and running on an ESP32 every 25 ms. The first-order plant is P(s) = 1.4/(0.7s+1). The project uses a square-wave reference, a filtered ADC measurement, output saturation as anti-windup, and a DAC or PWM output, plus Simulink models for design, root locus and stability analysis.*

## Diseño

- **Planta:** P(s) = 1.4 / (0.7 s + 1)
- **Controlador:** C(s) = Kp + Ki/s, con Kp = 2 y Ki = 2.8571
- **Periodo de muestreo:** Tm = 25 ms
- **Ecuación en diferencias (Tustin):**
  u[k] = u[k−1] + b0·e[k] + b1·e[k−1], con b0 = 2.035714 y b1 = −1.964286

## Implementación en el ESP32

- La referencia es una onda cuadrada de 1.5 V.
- La salida de la planta se lee por el ADC y se suaviza con un filtro exponencial (α = 0.7).
- La salida del controlador se satura, lo que actúa como anti-windup.
- La salida va por el **DAC** (GPIO25/26) si el chip lo tiene. Si no, usa **PWM + filtro RC**. Se elige sola en la compilación con `SOC_DAC_SUPPORTED`.
- Al arrancar, el monitor serie muestra los coeficientes calculados y los pines usados. Después muestra la medida y la acción de control u en cada periodo.

## Estructura

| Archivo | Descripción |
|---|---|
| `lab1_control_PI/lab1_control_PI.ino` | Código del controlador |
| `lab1_control_PI_comentado/lab1_control_PI_comentado.ino` | El mismo código, explicado línea a línea |
| `simulink/PRIMER_PUNTO_LAB_1_CONTROL_SIMULINK.slx` | Simulación del lazo cerrado |
| `simulink/rlocus.slx` | Lugar de las raíces |
| `simulink/sistema_inestable_mayor_60.slx` | Caso inestable para comparar |

## Requisitos

- Arduino IDE con el core ESP32.
- MATLAB / Simulink para los archivos `.slx`.

## Autor

Jhonier Antonio Mena Walteros, Ingeniería Electrónica, UPTC Sogamoso.
