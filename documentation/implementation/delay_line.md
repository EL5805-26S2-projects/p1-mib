# Línea de retardo: diseño y validación

Implementación `dsp::delay_line<float>`

## 1. Objetivo y alcance

La línea de retardo conserva muestras de audio para combinarlas con muestras actuales. Implementa dos efectos seleccionables desde la interfaz gráfica: **rebote FIR**, que agrega una copia atrasada de la entrada, y **eco IIR**, que reutiliza la salida para producir repeticiones sucesivas.

El procesamiento se realiza en C++20, exclusivamente en el dominio temporal. Se parte de la clase del profesor y se implementan FR-19, FR-20 y la preasignación de memoria exigida por CON-12. El efecto puede habilitarse o deshabilitarse; cuando está deshabilitado, entrega las muestras de entrada intactas.

El alcance funcional es `float`. La especialización `q15_t` permanece como paso directo y no implementa los efectos. La selección de modo se agregó a la interfaz de `delay_line`, que originalmente solo exponía retardo, alpha y habilitación.

## 2. Funcionamiento y decisiones de diseño

### 2.1. Del tiempo a las muestras

El audio digital es una secuencia de números. Cada muestra representa la amplitud de la señal en un instante; $x[n]$ es la entrada actual y $y[n]$ la salida correspondiente. El índice $n$ cuenta muestras, no segundos.

Si llegan $f_s$ muestras por segundo y solicitamos un retardo de $T_{ms}$ milisegundos, el desplazamiento entero utilizado es:

$$
\tau=\operatorname{round}\left(\frac{T_{ms}f_s}{1000}\right).
$$

El divisor 1000 convierte milisegundos a segundos. `round` selecciona el entero más cercano; para valores positivos exactamente a mitad de camino, redondea hacia arriba. La implementación limita el resultado a un mínimo de una muestra y al máximo admitido por el historial.

Por ejemplo, los 250 ms iniciales a 48 000 muestras/s corresponden a $250\cdot48000/1000=12000$ muestras. La expresión $x[n-\tau]$ significa recuperar la entrada de 12 000 muestras atrás; no restar 12 000 a su amplitud.

El retardo es de muestras enteras, sin interpolación. A 44 100 Hz, 1 ms corresponde a 44,1 muestras y se utiliza un desplazamiento de 44: aproximadamente 0,9977 ms.

### 2.2. Rebote: una copia de la entrada

El rebote combina un camino directo y otro atrasado:

$$
y[n]=x[n]+\alpha x[n-\tau].
$$

La ecuación surge de sumar el sonido actual y una copia del sonido pasado, multiplicada por $\alpha$. Este factor controla la amplitud de la copia. Con $\alpha=0,5$, la copia tiene la mitad de la amplitud; eso no implica la mitad del volumen percibido.

El historial almacena **entradas**. La copia producida no vuelve a guardarse como nueva entrada, por lo que no genera repeticiones adicionales. Se llama FIR, respuesta finita al impulso, porque una excitación de una sola muestra produce una respuesta que termina.

La suma no se normaliza: si la entrada actual y la atrasada valen 1, con $\alpha=0,5$ la salida vale 1,5. Conservar este resultado respeta la ecuación del enunciado; el módulo no incorpora saturación de muestras `float`.

### 2.3. Eco: retroalimentación de la salida

El eco utiliza la ecuación:

$$
y[n]=\beta x[n]+\alpha y[n-\tau].
$$

$\beta$ multiplica la entrada nueva y $\alpha$ multiplica una salida pasada. Reintroducir parte de la salida se llama **retroalimentación**. Cada repetición vuelve al historial, espera otro retardo y se multiplica nuevamente por $\alpha$.

Sustituyendo sucesivamente la salida atrasada por su propia ecuación, para parámetros constantes e historial inicialmente en reposo:

$$
y[n]=\beta x[n]+\beta\alpha x[n-\tau]
     +\beta\alpha^2x[n-2\tau]+\cdots.
$$

Cada vuelta agrega un retardo y un factor $\alpha$. Para $0<\alpha<1$, las repeticiones disminuyen, aunque matemáticamente continúan indefinidamente. Por eso se llama IIR, respuesta infinita al impulso. El máximo 0,99 mantiene el factor por debajo de 1; con $\alpha=0$ no hay repeticiones.

### 2.4. Ganancia unitaria en DC

DC representa aquí una señal constante. El requisito exige que, tras estabilizarse, la salida conserve el valor de esa entrada.

Para una entrada constante $C$ y una salida estable $Y$, la salida atrasada también vale $Y$:

$$
Y=\beta C+\alpha Y,
\qquad
\frac{Y}{C}=\frac{\beta}{1-\alpha}.
$$

Para obtener una relación igual a 1 elegimos:

$$
\beta=1-\alpha.
$$

Así, la ecuación implementada es:

$$
y[n]=(1-\alpha)x[n]+\alpha y[n-\tau].
$$

Una ganancia de amplitud 1 equivale a $20\log_{10}(1)=0$ dB. Esta condición corresponde al régimen estable: al comenzar con historial vacío, la salida constante tarda en alcanzar su valor final. Tampoco significa que todas las señales conserven su volumen percibido.

Al aumentar $\alpha$, las repeticiones decaen más lentamente y la contribución inmediata de la entrada disminuye porque $\beta$ se reduce. La GUI no expone $\beta$ como parámetro independiente.

### 2.5. Ejemplo común para ambos modos

Elegimos una frecuencia de muestreo de 1000 Hz para que cada muestra represente 1 ms, un retardo de 3 ms y $\alpha=0,5$. Por tanto, $\tau=3$ y, en eco, $\beta=0,5$.

La entrada es un **impulso unitario**: vale 1 en $n=0$ y cero después. El historial previo contiene ceros.

| Muestra | Rebote FIR | Eco IIR |
|---:|---:|---:|
| 0 | 1 | 0,5 |
| 3 | 0,5 | 0,25 |
| 6 | 0 | 0,125 |
| 9 | 0 | 0,0625 |

Las muestras intermedias valen cero. En eco, cada valor es el anterior multiplicado por 0,5. Los números se utilizan también como referencia analítica en las pruebas.

### 2.6. Memoria circular preasignada

Se utiliza un `std::vector<SampleType>` llamado `history_` y un índice `write_index_`. El vector se recorre como un círculo: después de la última posición se vuelve a la primera, sin desplazar todo el contenido.

La capacidad $N$ se calcula en `on_prepare()`:

$$
D_{max}=\max\left(1,\left\lceil\frac{f_sT_{max,ms}}{1000}\right\rceil\right),
\qquad N=D_{max}+1.
$$

$T_{max,ms}=2000$ proviene de `DELAY_MAX_MS`; el techo redondea hacia arriba para reservar suficiente espacio. La posición adicional mantiene separadas la escritura actual y las lecturas válidas.

A 48 kHz se necesitan 96 001 elementos. Con un `float` de cuatro bytes, el almacenamiento de muestras ocupa 384 004 bytes, aproximadamente 375 KiB, sin contar el objeto vector ni posibles detalles del asignador.

Si $w$ es la posición de escritura, la posición de lectura $r$ es:

$$
r=\begin{cases}
w-\tau, & w\ge\tau,\\
N-(\tau-w), & w<\tau.
\end{cases}
$$

La segunda rama vuelve al final del arreglo y evita una resta negativa entre enteros sin signo. Primero se lee el dato atrasado, luego se calcula la salida y finalmente se escribe la nueva muestra del historial.

Se eligió un vector con un índice explícito porque el algoritmo necesita acceder al pasado por desplazamiento y reiniciar todo el contenido. El FIFO `prealloc_ringbuffer` disponible en la base no es necesario para esta implementación. No se modificó la infraestructura del profesor.

### 2.7. Parámetros, modos y estado

| Parámetro | Rango o valor inicial | Decisión |
|---|---|---|
| Retardo | 1–2000 ms; inicial 250 ms | Límites definidos en `delay_line.h`; conversión a muestras con la frecuencia real. |
| Alpha | 0–0,99; inicial 0,50 | Controla copia FIR o retroalimentación IIR. |
| Modo | Rebote inicial | `delay_mode::rebound` o `delay_mode::echo`. |
| Habilitación | Deshabilitado inicialmente | Paso directo hasta activar el efecto. |

Los setters limitan los valores finitos al rango permitido. Los valores `NaN` e infinitos se rechazan, conservando el parámetro anterior. Esto no constituye un filtro de muestras de audio no finitas: la comprobación se aplica a los parámetros.

`delay_ms_`, `alpha_`, `enabled_` y `requested_mode_` son atómicos. El hilo de control publica peticiones; el hilo de audio lee los parámetros una vez por bloque. Son parámetros independientes, sin una transacción conjunta. `active_mode_` registra el modo aplicado por el hilo de audio.

Al cambiar de modo se llama a `reset()` desde el hilo de audio para no interpretar entradas FIR como salidas IIR, o viceversa. Seleccionar otra vez el mismo modo conserva el historial. `reset()` escribe ceros y vuelve el índice a cero, sin liberar memoria ni cambiar los parámetros solicitados.

Durante bypass el historial y el índice quedan detenidos. Si se reactiva el mismo modo, se conserva ese historial; si hay un cambio de modo pendiente, se limpia al aplicarlo. Los límites entre bloques no reinician el estado.

## 3. Organización del código y tiempo real

```mermaid
flowchart TD
    A["process(): recibir bloque"] --> B{"¿Efecto habilitado?"}
    B -->|No| C["Entregar entrada intacta"]
    B -->|Sí| D{"¿Cambió el modo?"}
    D -->|Sí| E["Limpiar historial y aplicar modo"]
    D -->|No| F["Leer retardo y alpha"]
    E --> F
    F --> G["Leer entrada y muestra atrasada"]
    G --> H["Calcular salida FIR o IIR"]
    H --> I["Guardar entrada FIR o salida IIR"]
    I --> J{"¿Quedan muestras?"}
    J -->|Sí| G
    J -->|No| K["Terminar bloque"]
    C --> K
```

| Archivo o componente | Responsabilidad |
|---|---|
| `include/dsp/delay_line.h` | Constantes, modos, interfaz, historial y parámetros atómicos. |
| `src/dsp/delay_line.cpp` | Preparación, reinicio, conversión a muestras y procesamiento. |
| `delay_samples()` | Convertir el retardo solicitado a un desplazamiento válido. |
| `apply_requested_mode()` | Aplicar cambios de modo y limpiar historial incompatible. |
| `include/ui/mainwindow.h`, `src/ui/mainwindow.cpp` y `src/ui/mainwindow.ui` | Controles, etiquetas e inicialización de la GUI. |
| `tests/test_delay_line.cpp` | Pruebas funcionales y casos límite del módulo. |
| `meson.build` | Registrar las pruebas en `test_pds`. |

La memoria se dimensiona en `on_prepare()`, llamado por el `prepare()` de la clase base. Los vectores administran su memoria mediante RAII. El procesamiento comparte el recorrido circular entre modos: solo cambian la ganancia de entrada y la muestra almacenada. Esto evita duplicar la lógica de índices.

Las funciones del módulo y las auxiliares agregadas se mantienen por debajo de 50 líneas. El constructor preexistente de `MainWindow` es más largo; este trabajo no constituye una revisión de calidad de toda la aplicación.

`process()` no incorpora asignaciones o liberaciones dinámicas, mutex ni entrada/salida. El costo habitual es constante por muestra. Cambiar de modo añade una limpieza proporcional a la capacidad del historial; está acotada por la preparación, pero no se midió su peor tiempo de ejecución.

Las llamadas externas a `prepare()` y `reset()` deben coordinarse para no ejecutarse simultáneamente con `process()`: el historial no es atómico. Los setters sí permiten comunicación concurrente. Para garantizar operaciones atómicas sin bloqueos en otra plataforma debe verificarse que los tipos atómicos utilizados sean lock-free en ese destino.

El contrato de la base requiere preparación previa y spans de igual longitud. El código comprueba condiciones con `assert`, que puede desactivarse según la compilación. Se admite entrada y salida exactamente en el mismo buffer capturando primero la entrada actual; no se promete soporte para solapamientos parciales.

## 4. Integración con la interfaz gráfica

El selector ofrece Rebote (FIR) y Eco (IIR). El control de retardo muestra milisegundos y el de alpha muestra dos decimales. Su posición entera se divide entre 100: 50 representa 0,50 y el máximo es 99, equivalente a 0,99.

`initialize_delay_controls()` configura los rangos desde las constantes del módulo y envía explícitamente los valores iniciales al procesador. `QSignalBlocker` evita notificaciones intermedias durante esa configuración y restaura las señales al salir de su ámbito mediante RAII.

La etiqueta de alpha indica ganancia de la copia en FIR y retroalimentación en IIR. Qt conecta los slots mediante el patrón `on_nombreDelWidget_nombreDeLaSeñal`. La GUI solicita parámetros; no calcula muestras ni modifica el historial.

La etapa ya estaba integrada en `main.cpp`. La cadena compartida es: filtro de red, ecualizador, volumen, retardo, detector de tono, sintetizador y osciloscopio. El detector recibe el audio con efecto y el osciloscopio observa también cualquier modificación posterior del sintetizador.

## 5. Costo y requisitos de ejecución

La implementación es escalar, sin intrinsics SIMD ni dependencia de AVX2. Por muestra realiza una lectura atrasada, multiplicaciones y suma, una escritura de historial y actualización de índices. Los parámetros y la ganancia de entrada se calculan una vez por bloque.

No requiere los vectores alineados de la infraestructura para funcionar. La aplicación completa conserva sus dependencias de C++20, Qt6 y backend de audio; las pruebas del módulo no necesitan abrir un dispositivo de audio.

No se generó un benchmark específico de `delay_line`. Los tiempos de los XML corresponden a la ejecución de pruebas, incluyendo referencias y comprobaciones; no son tiempos del callback ni evidencia de cumplimiento de su presupuesto temporal.

## 6. Validación y resultados

Los reportes compartidos `tests(4).xml` y `tests-asan(1).xml`, del 6 de octubre de 2026, registran los mismos 23 casos ejecutados y completados, sin fallos, errores, pruebas deshabilitadas ni omitidas.

| Grupo | Casos | Cobertura principal |
|---|---:|---|
| `DelayLineTest` | 6 | Pruebas de infraestructura: paso directo y comprobaciones básicas de parámetros y reinicio. |
| `DelayLineFirTest` | 4 | Una sola copia, alpha cero con historial, cruce de bloque y eliminación de copia pendiente. |
| `DelayLineEchoTest` | 3 | Respuesta analítica, convergencia DC y alpha cero con historial. |
| `DelayLineModeTest` | 2 | Cambio de modo en ambas direcciones y conservación al seleccionar el mismo modo. |
| `DelayLineValidationTest` | 8 | Particiones, vueltas circulares, límites, frecuencias, reinicio, nueva preparación, in-place, bypass y parámetros no finitos. |
| **Total** | **23** | **Todos aprobados en ambos reportes.** |

Las comprobaciones principales son:

- **Referencia analítica:** impulso con retardo de tres muestras y alpha 0,5. Se verifica la única copia FIR y la secuencia IIR 0,5; 0,25; 0,125; 0,0625.
- **Ganancia DC:** entrada constante 0,25 durante 6000 muestras a 1000 Hz, retardo de tres muestras y alpha 0; 0,5; 0,99. Se comparan las últimas tres salidas con tolerancia absoluta de $10^{-5}$. Hay 2000 recorridos del retardo, suficientes para reducir el transitorio ideal incluso con alpha 0,99.
- **Continuidad:** 257 muestras procesadas completas y en bloques de 1, 2, 7 y 64. Se incluyen bloques menores que el retardo y últimos bloques incompletos.
- **Vueltas del buffer:** 6500 muestras a 1000 Hz, retardo de siete muestras y bloques de 37; se compara con una referencia directa sin índices circulares. Se recorren más de tres veces las 2001 posiciones.
- **Límites:** retardos mínimo y máximo a 1000, 44 100 y 48 000 Hz. También se solicitan −10 y 5000 ms para comprobar el recorte al rango permitido con el efecto habilitado.
- **Estado y memoria:** reinicio frente a un objeto nuevo, preparación sucesiva a distintas frecuencias y procesamiento con entrada y salida en el mismo buffer.
- **Control:** cambio de modo durante bypass y rechazo de NaN e infinitos. Las comparaciones habituales usan tolerancia absoluta $10^{-6}$; ciertas comprobaciones de paso directo o silencio exigen igualdad exacta.

| Reporte | Aprobadas | Fallos / errores | Tiempo total registrado |
|---|---:|---:|---:|
| Ejecución habitual | 23/23 | 0 / 0 | 0,019 s |
| Ejecución identificada como ASan | 23/23 | 0 / 0 | 0,125 s |

El XML de ASan confirma la finalización de Google Test, pero no acredita por sí solo los flags de compilación ni conserva todos los diagnósticos de los sanitizadores, que se emiten en la terminal. Los reportes cubren el retardo; no demuestran el estado de la suite completa, la prueba audible ni ausencia de condiciones de carrera.

## 7. Limitaciones y reproducción

- Los cambios de retardo, alpha, habilitación y modo son inmediatos, sin interpolación o fundido. Pueden producir clics. Cambiar de modo corta las repeticiones pendientes.
- El bypass congela el historial. Reactivar el mismo modo puede recuperar audio anterior a la deshabilitación.
- El FIR puede superar amplitud 1 por la suma; debe considerarse el nivel de entrada al escuchar el efecto. No se añadió normalización que altere la ecuación requerida.
- La ganancia DC se comprueba en régimen estable para los casos indicados. Las pruebas no cubren todas las combinaciones posibles de parámetros ni todas las señales.
- La implementación supone audio de entrada finito. No incorpora recuperación de un historial contaminado por muestras NaN o infinitas.
- No se midieron tiempo máximo de callback, costo de cambio de modo ni asignaciones mediante instrumentación. La ausencia de asignaciones en `process()` se sustenta en el diseño y la revisión del código.
- La validación funcional se limita a `float`; `q15_t` sigue siendo paso directo.

Desde la raíz del repositorio, con `builddir` configurado:

```bash
mkdir -p results/delay
meson compile -C builddir
./builddir/test_pds --gtest_filter='DelayLine*' --gtest_output=xml:results/delay/tests.xml
meson test -C builddir --print-errorlogs
```

Para crear una compilación con AddressSanitizer y UndefinedBehaviorSanitizer:

```bash
meson setup builddir-delay-asan --buildtype=debug -Db_sanitize=address,undefined -Db_lundef=false
meson compile -C builddir-delay-asan test_pds
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
./builddir-delay-asan/test_pds \
  --gtest_filter='DelayLine*' \
  --gtest_output=xml:results/delay/tests-asan.xml
```

Si la carpeta ya está configurada, agregar `--reconfigure` al comando `meson setup`. Ejecutar los binarios únicamente después de una compilación correcta y revisar también la salida de terminal.

Para la comprobación audible con PipeWire:

```bash
./builddir/pds_lab --pipewire
```

Utilizar audífonos, seleccionar micrófono y mantener deshabilitado el sintetizador. Activar el retardo, elegir 500 ms y alpha 0,50. Decir una palabra breve y guardar silencio: en rebote se espera una copia; en eco, varias repeticiones decrecientes. En eco la contribución inicial también se reduce a la mitad por beta. Con alpha cero o con el efecto deshabilitado se espera audio directo. Este procedimiento describe la validación manual a realizar; los XML no registran su resultado.
