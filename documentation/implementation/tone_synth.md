# Sintetizador de tono: diseño y validación

Implementación `dsp::tone_synth<float>`

## 1. Objetivo y alcance

El módulo genera una señal senoidal a la frecuencia fundamental entregada por el detector de tono y permite mezclarla con su entrada de audio. Conserva la fase entre bloques y suaviza los cambios de frecuencia, mezcla y activación.

La implementación funcional utiliza muestras `float` y estado del oscilador en `double`. La especialización Q15 conserva únicamente la estructura y copia la entrada a la salida: todavía no implementa síntesis en punto fijo. La conexión y validación final con YIN debe completarse al integrar las ramas.

## 2. Generación senoidal

### 2.1. De una señal continua a muestras de audio

Una senoide de frecuencia constante se describe mediante:

$$
s(t)=A\sin(2\pi f t+\phi_0).
$$

$A$ es la amplitud pico; $f$, la frecuencia en Hz; $t$, el tiempo en segundos; y $\phi_0$, la fase inicial en radianes. El factor $2\pi$ aparece porque una vuelta completa equivale a $2\pi$ radianes. Así, $ft$ cuenta ciclos y $2\pi ft$ los convierte en ángulo.

Al muestrear a $f_s$ muestras por segundo, transcurren $1/f_s$ segundos entre muestras. La fase avanza entonces $2\pi f/f_s$ radianes por muestra. Para permitir cambios de frecuencia se acumula ese avance:

$$
s[n]=A\sin(\phi[n]),
\qquad
\phi[n+1]=\operatorname{wrap}_{2\pi}\left(\phi[n]+\frac{2\pi}{f_s}f[n]\right).
$$

$n$ identifica la muestra; $f[n]$ es la frecuencia suavizada utilizada en ese paso; $\phi[n]$ es la fase almacenada. La función $\operatorname{wrap}_{2\pi}$ devuelve el ángulo al intervalo $[0,2\pi)$ sin cambiar el valor de la senoide.

`on_prepare()` calcula `radians_per_hz_ = 2π / sample_rate`. `next_sample()` evalúa el seno de la fase actual y después suma el incremento. Cambiar la frecuencia modifica el avance, pero no reinicia la fase. El estado persiste entre llamadas a `process()`, evitando reiniciar la onda al comenzar cada bloque.

La fase y sus incrementos se mantienen en `double` para reducir la acumulación de error numérico; la muestra final se convierte a `float`. Mantener la fase acotada también evita que su magnitud crezca indefinidamente.

### 2.2. Elección de `std::sin`

Se calcula cada muestra con `std::sin`. Una wavetable requeriría definir su tamaño, almacenar un ciclo y resolver posiciones fraccionarias mediante interpolación. La evaluación directa simplifica el diseño y evita introducir ese error de interpolación; sigue estando sujeta al redondeo de punto flotante.

Esta elección es adecuada para un único oscilador y está respaldada por el costo medido del módulo. No se realizó una comparación de rendimiento contra una wavetable, por lo que no se afirma que `std::sin` sea siempre más rápido.

La amplitud pico nominal es `TONE_SYNTH_AMPLITUDE = 0.2`: una decisión de diseño que utiliza el 20 % de la escala normalizada de amplitud unitaria. No procede de la fórmula del seno ni sigue automáticamente el volumen de la entrada.

### 2.3. Validación de frecuencia

`read_frequency()` consulta el callback del detector una vez por bloque no vacío. Acepta únicamente valores finitos que cumplen:

$$
0<f<\frac{f_s}{2}.
$$

El cero representa ausencia de tono. El límite $f_s/2$ es la frecuencia de Nyquist: corresponde a dos muestras por ciclo y delimita el intervalo utilizado para la síntesis. Se rechazan también los valores negativos, infinitos y `NaN`. Si no existe callback, se considera que no hay tono.

Esta condición mantiene cada incremento de fase por debajo de $\pi$. Como la fase previa es menor que $2\pi$, basta restar una sola vuelta cuando se alcanza ese límite. El sintetizador no impone el rango de búsqueda específico de YIN; esa responsabilidad pertenece al detector.

## 3. Rampas y mezcla

### 3.1. Rampa lineal común

`linear_ramp` conserva el valor actual, el objetivo, el incremento y las muestras restantes. La duración elegida es `TONE_SYNTH_TRANSITION_SECONDS = 0.005` segundos, es decir, 5 ms. Es un compromiso de diseño entre respuesta rápida y suavizado, no una constante del algoritmo senoidal.

`on_prepare()` convierte esa duración a muestras:

$$
L=\max\left(1,\left\lceil T_r f_s\right\rceil\right).
$$

$T_r$ es la duración en segundos y $L$ la longitud de la rampa. El producto convierte segundos a muestras; el techo redondea hacia arriba para no acortar la duración solicitada. El mínimo de una muestra evita una división entre cero. A 48 000 muestras/s, la elección produce $L=0.005\cdot48000=240$ muestras.

Al establecer un objetivo nuevo $v_{obj}$ desde el valor actual $v_0$, se calcula:

$$
\Delta v=\frac{v_{obj}-v_0}{L},
\qquad
v_k=v_0+k\Delta v,\quad k=1,\ldots,L.
$$

La diferencia total se distribuye en $L$ pasos iguales. `next()` avanza antes de devolver el valor y fija exactamente el objetivo en el último paso para evitar residuos de redondeo. `set_target()` no reinicia una rampa si su objetivo permanece igual; si cambia durante la transición, recalcula el incremento desde el valor actual. `reset()` fija un valor inmediatamente y elimina la transición pendiente.

| Rampa | Comportamiento |
|---|---|
| Frecuencia | Suaviza cambios entre frecuencias válidas. La primera frecuencia válida se asigna directamente, evitando barrer desde cero. |
| Mezcla | Se dirige a la mezcla solicitada al habilitar y a cero al deshabilitar. También suaviza movimientos del control de mezcla. |
| Amplitud | Sube de cero a uno cuando aparece un tono válido, reduciendo el salto al comenzar o recuperar la síntesis. |

Las rampas conservan su estado entre bloques. Cuando la mezcla efectiva ya está en cero y su objetivo también es cero, el módulo copia el audio y no avanza el oscilador. Por tanto, durante ese bypass la fase queda pausada.

### 3.2. Combinación con la entrada

La salida se obtiene mediante:

$$
y[n]=(1-m[n])x[n]+m[n]g[n]A\sin(\phi[n]).
$$

$x[n]$ es la entrada al módulo; $y[n]$, su salida; $m[n]$, la mezcla suavizada entre cero y uno; y $g[n]$, la rampa de amplitud, también entre cero y uno. $A$ y $\phi[n]$ corresponden al oscilador descrito anteriormente.

Los pesos $1-m$ y $m$ suman uno: con $m=0$ se conserva la entrada; con $m=1$ queda únicamente el tono. Es una mezcla lineal, sin compensación de sonoridad. La entrada “original” aquí es la recibida por el sintetizador, después de los efectos anteriores de la cadena.

El valor solicitado inicial es `TONE_SYNTH_DEFAULT_MIX = 0.5`, elección que reparte los pesos por igual, pero el módulo comienza deshabilitado y su mezcla efectiva es cero. `set_mix()` limita los valores finitos al intervalo permitido e ignora los no finitos. La GUI convierte el porcentaje del deslizador a ese intervalo dividiendo entre su máximo, 100.

Durante el arranque con mezcla solicitada igual a uno, tanto mezcla como amplitud suben linealmente. Si su progreso común es $p=k/L$, el peso del seno es $p\cdot p=p^2$. Este comportamiento deriva de aplicar ambas rampas y está cubierto por las pruebas.

### 3.3. Ausencia de tono y reinicio

Cuando no hay frecuencia válida, `update_targets()` pone inmediatamente en cero las rampas de frecuencia y amplitud; conserva la fase y continúa gestionando la mezcla. El componente sintetizado es cero, por lo que la salida queda en $(1-m[n])x[n]$. Solo con mezcla efectiva igual a uno se obtiene silencio completo para una entrada finita.

Este corte inmediato prioriza silenciar el oscilador al perder la detección: no aplica una rampa de salida y puede producir una discontinuidad. Es distinto de deshabilitar desde la GUI, que sí lleva gradualmente la mezcla al bypass.

`reset()` lleva fase y rampas a cero, pero conserva los controles solicitados de habilitación y mezcla. Debe ejecutarse fuera del procesamiento concurrente; el siguiente bloque reconstruye los objetivos a partir de esos controles.

## 4. Organización y flujo

| Elemento | Responsabilidad |
|---|---|
| Constructor y `pitch_reader` | Recibir y conservar el callback que entrega la frecuencia; permitir construcción sin detector. |
| `on_prepare()` y `validate_geometry()` | Rechazar frecuencia de muestreo o tamaño máximo de bloque nulos, calcular constantes y reiniciar el estado. |
| `read_frequency()` y `update_targets()` | Validar el tono y actualizar los objetivos de las tres rampas. |
| `linear_ramp` y `next_sample()` | Avanzar transiciones y generar la siguiente muestra senoidal. |
| `process()` y `copy_audio()` | Procesar el bloque o copiarlo exactamente cuando corresponde bypass. |
| `set_enabled()`, `is_enabled()`, `set_mix()` y `get_mix()` | Intercambiar parámetros entre GUI y audio mediante variables atómicas. |
| `reset()` | Restablecer el estado interno sin modificar las preferencias de control. |

```mermaid
flowchart TD
    A["process: bloque de entrada"] --> B{"¿Bloque vacío?"}
    B -- Sí --> Z["Finalizar"]
    B -- No --> C["Leer tono y actualizar objetivos"]
    C --> D{"¿Mezcla actual y objetivo en cero?"}
    D -- Sí --> E["Copiar entrada restante"]
    E --> Z
    D -- No --> F["Avanzar mezcla"]
    F --> G{"¿Se alcanzó el bypass?"}
    G -- Sí --> E
    G -- No --> H["Con tono: avanzar rampas y seno; sin tono: componente cero"]
    H --> I["Mezclar y escribir muestra"]
    I --> J{"¿Quedan muestras?"}
    J -- Sí --> F
    J -- No --> Z
```

`process()` presupone preparación previa y spans de entrada y salida del mismo tamaño; comprueba esas condiciones con aserciones. Un bloque vacío no consulta el detector. Se admite procesamiento sobre el mismo buffer de entrada y salida, pero no se establece un contrato para solapamientos parciales durante la mezcla.

La declaración y la implementación se separan en `tone_synth.h` y `tone_synth.cpp`. `main.cpp` conecta el lector de frecuencia y coloca el sintetizador después del detector y antes de la sonda. Así, el detector analiza la señal anterior a la síntesis. La ventana principal conserva el módulo mediante `shared_ptr` y sus controles actualizan habilitación y mezcla; la propiedad de los objetos se gestiona mediante RAII.

El procesamiento recorre las muestras con costo lineal en el tamaño del bloque y estado interno de tamaño constante. No crea buffers, toma mutex ni realiza operaciones de entrada/salida. El callback también debe cumplir esas condiciones: `std::function` por sí mismo no garantiza que cualquier función proporcionada sea apta para audio en tiempo real. Los controles atómicos no protegen llamadas concurrentes a `prepare()` o `reset()`.

## 5. Validación y resultados

Los reportes recibidos registran **17 pruebas aprobadas**, sin fallos ni errores, tanto en la ejecución normal como en la identificada como ejecución con sanitizadores. Cubren ciclo de vida, controles, senoide, mezcla, rampas, cambios de frecuencia con continuidad de fase, ausencia de tono, reinicio, procesamiento sobre el mismo buffer, independencia frente a particiones de bloques y copia Q15. También comprueban que los controles atómicos son libres de bloqueos en la plataforma evaluada.

El XML de pruebas no demuestra por sí solo que la instrumentación de sanitizadores estuviera activa ni sustituye sus diagnósticos. La prueba Q15 valida únicamente la copia, no la síntesis en punto fijo.

El benchmark usa 48 000 muestras/s y cinco repeticiones por caso. Los siguientes valores son medias de tiempo real por bloque, tomadas de `benchmark(3).json`; “cambios” alterna objetivos de frecuencia y mezcla.

| Muestras por bloque | Parámetros estables (µs) | Con cambios (µs) | Tiempo disponible (µs) |
|---:|---:|---:|---:|
| 64 | 1.123 | 1.258 | 1333.333 |
| 256 | 4.509 | 5.058 | 5333.333 |
| 1024 | 17.975 | 18.744 | 21333.333 |
| 4096 | 71.708 | 70.658 | 85333.333 |

Los tamaños de bloque son casos elegidos para medir distintas cargas. El tiempo disponible se obtiene de:

$$
t_{bloque}=\frac{N}{f_s},
\qquad
\text{uso porcentual}=100\frac{t_{medido}}{t_{bloque}}.
$$

$N$ es el número de muestras del bloque. Dividirlo entre muestras por segundo da segundos; para la tabla se multiplica por $10^6$, cantidad de microsegundos en un segundo. El factor 100 convierte la proporción en porcentaje, usando ambos tiempos en la misma unidad.

Todas las medias ocupan menos del 0.1 % del presupuesto de su bloque en el equipo evaluado. Son mediciones del sintetizador aislado, no garantías de peor caso ni del tiempo total de la cadena. El reporte indica escalado de frecuencia de CPU activo y Google Benchmark construido en modo debug; esos factores limitan comparaciones precisas entre equipos o compilaciones.

La validación final pendiente comprende integrar la rama de YIN, comprobar el seguimiento con audio real y verificar auditivamente las transiciones desde la GUI. Las pruebas automatizadas aportan evidencia numérica, pero no sustituyen esa comprobación de extremo a extremo.
