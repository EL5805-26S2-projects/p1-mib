# Detector de tono YIN: diseño y validación

Implementación `dsp::pitch_detector<float>`

## 1. Objetivo y alcance

El detector estima la frecuencia fundamental de una señal monofónica: cuántas veces por segundo se repite su patrón principal. Analiza una copia del audio y publica el resultado en Hz; la salida de audio conserva exactamente las muestras de entrada.

Se utiliza una variante de YIN en el dominio temporal, sin FFT. La elección permite separar el cálculo en etapas comprensibles, refinar períodos entre muestras y evaluar directamente la precisión y el costo.

Las metas son detectar presencia de señal, publicar la frecuencia mediante una variable atómica, mostrar nota y cents, obtener un error menor de 5 cents para senos de 60–1000 Hz con SNR superior a 20 dB y producir la primera estimación válida antes de 100 ms a 48 kHz. Además, el procesamiento debe caber en el tiempo disponible de cada bloque.

## 2. Funcionamiento y decisiones de diseño

### 2.1. Del período a la frecuencia

Si una señal se repite cada $T$ muestras y recibimos $f_s$ muestras por segundo, su frecuencia es:

$$
f_0=\frac{f_s}{T}.
$$

Aquí $f_0$ es la frecuencia fundamental en Hz, $f_s$ es la frecuencia de muestreo y $T$ es el período en muestras. Por ejemplo, a 48 000 muestras/s, un tono de 60 Hz tiene un período de $48000/60=800$ muestras. YIN busca ese período comparando la señal con copias desplazadas de ella misma.

### 2.2. Acumulación y ventanas de análisis

`process()` recibe bloques de audio. Un buffer circular conserva las muestras recientes; cuando hay suficientes, se copian en orden temporal a `analysis_window_`. La primera ventana completa dispara un análisis y después se analiza cada cierto número de muestras nuevas, llamado **salto** o *hop*.

Estas son las decisiones de tamaño; $f_{\min}=60$ Hz y $f_{\max}=1000$ Hz provienen del rango exigido:

| Parámetro | Regla implementada | Motivo y valor a 48 kHz |
|---|---|---|
| Ventana de referencia | $N_{ref}=\lceil f_s\,2048/48000\rceil$ | Mantener aproximadamente 42,67 ms de audio al cambiar la frecuencia de muestreo. 2048 es una elección práctica, no una exigencia de YIN ni de una FFT. |
| Primer período candidato | $\tau_{min}=\max(1,\lfloor f_s/f_{\max}\rfloor-1)$ | Da 47 muestras: una de margen por debajo del período nominal de 48. |
| Último período candidato | $\tau_{max}=\lceil f_s/f_{\min}\rceil+1$ | Da 801 muestras: una de margen por encima del período nominal de 800. |
| Último desplazamiento calculado | $L=\tau_{max}+1$ | Da 802: permite consultar el vecino derecho del último candidato. |
| Ventana efectiva | $N=\max(N_{ref},2L+M-1)$ | Garantiza suficientes muestras para comparar fragmentos incluso tras el promedio de longitud $M$, explicado abajo. Da 2048. |
| Salto | $H=\max(1,\lfloor N/4\rfloor)$ | Da 512 muestras, equivalentes a 10,67 ms. Reutiliza el 75 % de la ventana anterior y evita recalcular por cada muestra. |

$\lfloor\cdot\rfloor$ redondea hacia abajo y $\lceil\cdot\rceil$ hacia arriba. El divisor **4 del salto** es un compromiso entre frecuencia de actualización y costo; es independiente del **4 del suavizado**.

El mínimo $2L+M-1$ deja, después del promedio, al menos $2L$ muestras. Así se pueden comparar dos fragmentos de al menos $L$ muestras con el mayor desplazamiento. Los buffers se dimensionan en `prepare()`, antes del procesamiento.

### 2.3. Presencia de señal

Antes de ejecutar YIN se calcula la media de los cuadrados de la ventana original:

$$
P=\frac{1}{N}\sum_{j=0}^{N-1}x[j]^2.
$$

$x[j]$ es la muestra en la posición $j$, $N$ es el tamaño de ventana y $P$ representa su nivel cuadrático medio. Elevar al cuadrado impide que valores positivos y negativos se cancelen. La raíz $\sqrt{P}$ es el **RMS** (*root mean square*): una medida del nivel eficaz de la señal.

Se requiere un valor finito y $P\ge10^{-6}$. Ese umbral equivale a RMS $0,001$, o −60 dB respecto a una referencia RMS de 1. Se compara directamente $P$ para evitar una raíz cuadrada innecesaria. Es un piso fijo de amplitud elegido para rechazar silencio y señales muy débiles; no mide SNR ni se adapta al ruido ambiental. Si no se supera, se publica `PITCH_NOT_DETECTED`, cuyo valor es 0 Hz.

### 2.4. Suavizado previo mediante promedio móvil

Sobre la copia de análisis se calcula:

$$
y[j]=\frac{1}{M}\sum_{k=0}^{M-1}x[j+k],
\qquad
M=\max\left(1,\left\lfloor\frac{f_s}{4f_{\max}}\right\rfloor\right).
$$

$y[j]$ es una muestra suavizada, $M$ es la cantidad de muestras promediadas y $k$ recorre ese grupo. La ecuación es el promedio habitual: sumar y dividir entre el número de valores.

A 48 kHz, $M=48000/(4\cdot1000)=12$. El período del tono más alto es de 48 muestras, por lo que promediamos aproximadamente **un cuarto de ese período**. El factor 4 busca reducir variaciones rápidas del ruido sin promediar un ciclo completo del tono de 1000 Hz, lo que podría cancelarlo. Es una decisión práctica validada con pruebas, no una constante universal ni un valor demostrado óptimo.

Las fluctuaciones del ruido se compensan parcialmente al promediar. Una sinusoidal conserva su frecuencia, aunque cambia su amplitud y fase. **Suavizamos las muestras antes de calcular YIN; no aplicamos un promedio directamente a la curva de diferencias.**

Se usan únicamente grupos completos: quedan $N_s=N-M+1=2037$ muestras. Para ahorrar operaciones, se suma el primer grupo una vez y luego se actualiza la suma retirando la muestra que sale y agregando la que entra. El audio de salida no se filtra.

### 2.5. Diferencias al cuadrado

Para cada desplazamiento entero $\tau$ entre 1 y $L$, calculamos:

$$
d(\tau)=\sum_{j=0}^{W-1}\bigl(y[j]-y[j+\tau]\bigr)^2,
\qquad W=N_s-L.
$$

$d(\tau)$ mide cuánto difieren los dos fragmentos; $j$ recorre las $W$ parejas comparadas. Restamos las muestras, elevamos al cuadrado y sumamos. Si el desplazamiento coincide con un período, las formas se parecen y la diferencia es pequeña.

La longitud de comparación es **constante para todos los desplazamientos**, evitando favorecer alguno por sumar menos términos. A 48 kHz, $W=2037-802=1235$. Las restas y acumulaciones se realizan en `double`; el resultado se guarda en el vector `difference_` de tipo `float`. Se define $d(0)=0$.

### 2.6. Normalización y selección del período

La diferencia se divide entre el promedio de las diferencias anteriores, incluyendo la actual:

$$
d'(0)=1,\qquad
d'(\tau)=\frac{d(\tau)}{\frac{1}{\tau}\sum_{k=1}^{\tau}d(k)}.
$$

$d'(\tau)$ es la diferencia normalizada y $k$ recorre los desplazamientos de 1 a $\tau$. El denominador permite valorar si la coincidencia actual es especialmente buena respecto a las anteriores. Si la suma acumulada es cero o no finita, se asigna 1 para evitar divisiones inválidas y rechazar señales constantes.

Se busca la primera región continua donde $d'(\tau)<0,1$, dentro de los límites candidatos. Se elige su punto más bajo y se exige que sea menor o igual que el vecino izquierdo y estrictamente menor que el derecho.

El umbral **0,1** exige que la diferencia sea menor que una décima parte de su promedio acumulado. No representa un error del 10 % en Hz ni una probabilidad de acierto. Se mantuvo como criterio de aceptación conservador y funcionó en las pruebas; bajarlo puede rechazar más tonos y subirlo puede aceptar coincidencias débiles.

Elegir el fondo de la primera región aceptable reduce el riesgo de detenerse en un pequeño mínimo producido por ruido. Buscar el mínimo global de toda la curva podría elegir dos o más períodos y reportar una frecuencia demasiado baja. Si no aparece un candidato válido, devolvemos 0 Hz.

### 2.7. Refinamiento entre muestras

El período real puede ser decimal. Para refinar el candidato entero $\tau$, usamos sus tres diferencias **sin normalizar**:

$$
\delta=\frac{1}{2}\frac{a-c}{a-2b+c},\qquad T=\tau+\delta,
$$

con $a=d(\tau-1)$, $b=d(\tau)$ y $c=d(\tau+1)$. $\delta$ es la corrección fraccionaria y $T$ el período refinado.

La fórmula sale de ajustar una parábola $q(u)=Au^2+Bu+C$ a los puntos de posiciones relativas −1, 0 y 1. Al resolver, $A=(a-2b+c)/2$ y $B=(c-a)/2$; su mínimo está en $u=-B/(2A)$, que da la expresión de $\delta$.

Si la curvatura $a-2b+c$ no es positiva y finita, o la corrección no es finita o excede una muestra en magnitud, se conserva el período entero. El límite de una muestra mantiene el ajuste dentro del vecindario utilizado. Finalmente se calcula $f_0=f_s/T$ y se publica un valor positivo y finito, o 0 Hz si no es válido.

Esta es una **variante adaptada de YIN**, no una reproducción de todos los pasos del artículo: utiliza nuestra selección de región, rechaza si no hay candidato y no implementa la búsqueda adicional de mejores estimaciones en ventanas temporales vecinas del método completo.

### 2.8. Nota musical y cents

La GUI convierte la frecuencia publicada a la nota más cercana en temperamento igual. En este sistema, 12 semitonos duplican la frecuencia:

$$
m=69+12\log_2(f_0/440),\quad n=\operatorname{round}(m),\quad
f_{nota}=440\,2^{(n-69)/12}.
$$

$m$ es una posición musical continua, $n$ su entero más cercano y $f_{nota}$ la frecuencia de esa nota. 69 es el número MIDI de La4 y 440 Hz su referencia; MIDI se usa aquí solo como numeración de notas.

La desviación mostrada sigue la fórmula del enunciado:

$$
cents=1200\log_2(f_0/f_{nota}).
$$

Hay 1200 cents por octava: 12 semitonos de 100 cents. El signo positivo indica una frecuencia mayor que la nota y el negativo una menor. Para medir **error del detector**, sustituimos $f_{nota}$ por la frecuencia real conocida de la prueba. Por eso un seno correctamente detectado de 400 Hz puede mostrar Sol4 con aproximadamente +35 cents sin incumplir la precisión del detector.

## 3. Organización del código y tiempo real

```mermaid
flowchart TD
    A["process(): recibir audio"] --> B{"¿Detector habilitado?"}
    B -->|No| C["Reiniciar posiciones y publicar 0 Hz"]
    B -->|Sí| D["Acumular muestras en buffer circular"]
    D --> E{"¿Corresponde un análisis?"}
    E -->|Sí| F["Copiar ventana y comprobar presencia"]
    F --> G{"¿Nivel suficiente?"}
    G -->|No| H["Publicar 0 Hz"]
    G -->|Sí| I["Promedio móvil → diferencias → normalización"]
    I --> J["Seleccionar período, refinar y publicar Hz o 0"]
    J --> D
    H --> D
    E -->|"No; continuar bloque"| D
    D -->|"Fin del bloque"| K["Entregar audio idéntico a la entrada"]
    C --> K
```

| Archivo o componente | Responsabilidad |
|---|---|
| `include/dsp/pitch_detector.h` | Interfaz del profesor, constantes, buffers, estado circular y resultado atómico. |
| `src/dsp/pitch_detector.cpp` | Ciclo de vida, acumulación y funciones auxiliares de cada etapa descrita. |
| `squared_difference_avx2()` | Cálculo SIMD de la suma de diferencias entre dos fragmentos. |
| `tests/test_pitch_detector.cpp` | Pruebas funcionales, precisión, latencia y exportación opcional de diagnósticos. |
| `benchmarks/bm_pitch_detector.cpp` | Medición independiente del tiempo de `process()`. |
| `src/ui/mainwindow.cpp` y `mainwindow.ui` | Presentación de Hz, nota y cents fuera del procesamiento de audio. |

La clase conserva la interfaz `audio_processor`. `prepare()` dimensiona los buffers; `reset()` limpia su contenido y estado sin liberar memoria. Los `std::vector` administran la memoria mediante RAII. Las funciones separan responsabilidades y las constantes evitan repetir decisiones de diseño; las funciones del detector se mantienen por debajo de 50 líneas.

`process()` no agrega asignaciones dinámicas, bloqueos ni entrada/salida. La frecuencia se publica mediante `std::atomic<float>` y la GUI la consulta con `get_pitch_hz()`. El análisis se ejecuta en el mismo hilo de audio, sin hilo auxiliar. Las llamadas a `prepare()` y `reset()` deben coordinarse fuera del procesamiento concurrente: los buffers no son atómicos.

## 4. Correcciones para trabajar con ruido

Los diagnósticos mostraron tres problemas y motivaron cambios concretos:

| Problema observado | Corrección |
|---|---|
| Pequeñas irregularidades de la curva parecían mínimos válidos demasiado pronto. | Elegir el mínimo más profundo de la primera región continua bajo el umbral. |
| El ruido desplazaba o deformaba incluso el mínimo cercano al período real. | Promediar las muestras antes de calcular diferencias. |
| Cerca de 60 Hz la curva podía seguir descendiendo al terminar el rango original en 800 muestras. | Ampliar la búsqueda una muestra por extremo y calcular los vecinos necesarios. |

Para un tono de 73,4 Hz, el período esperado es aproximadamente 653,951 muestras. Una estimación anterior de 641,505 produjo 74,824 Hz: un período demasiado corto genera una frecuencia demasiado alta. Su error fue aproximadamente +33,27 cents. La combinación de las correcciones redujo el máximo de la prueba con ruido a 2,071906 cents. Ese resultado valida la combinación probada, no demuestra que cada parámetro sea óptimo para cualquier señal.

## 5. Optimización SIMD y hardware

Se vectorizó únicamente la suma de diferencias al cuadrado, la etapa con más operaciones. Para cada desplazamiento se cargan dos grupos de cuatro `float`, se convierten a `double` y se calculan ocho diferencias por vuelta con dos acumuladores vectoriales. Se combinan al final mediante una reducción horizontal y se procesa la cola de forma escalar.

Cuatro valores `double` ocupan un registro de 256 bits ($4\times64$). Dos acumuladores permiten procesar ocho parejas con cadenas de sumas independientes. Con 1235 parejas hay 154 grupos de ocho y una cola de tres. Las cargas no exigen alineación especial, porque el inicio del fragmento desplazado cambia con cada período.

Se usa `<immintrin.h>` y `[[gnu::target("avx2")]]` en la auxiliar, sin cambios en Meson. Los equipos objetivo deben admitir AVX2; las operaciones concretas de coma flotante utilizadas son AVX. La solución fue integrada con GCC en x86 y no incluye selección automática de una alternativa escalar para otros procesadores. No se agregó FMA explícitamente.

La fórmula y la precisión de los acumuladores se conservan, pero cambia el orden de sumación; pueden aparecer diferencias de redondeo. Por eso se repitieron las pruebas completas del detector después de vectorizar.

## 6. Validación y resultados

Las pruebas usan 48 kHz. Pasaron **17 pruebas activas** en las configuraciones habitual y release; la exportación de diagnósticos es una prueba adicional deshabilitada por defecto. Esto describe las pruebas del detector, no el estado de toda la suite del proyecto.

- **Funcionalidad:** silencio, señal constante, senos conocidos, cambios de tono, retorno al silencio, activación, reinicio y distintos tamaños de bloque. Se verificó igualdad de muestras mediante comparación de bytes, incluso procesando entrada y salida en el mismo buffer.
- **Precisión:** 60 escenarios: 10 frecuencias entre 60 y 1000 Hz, SNR de 20,1 y 30 dB, y tres semillas de ruido gaussiano. La SNR es la relación entre potencia de señal y ruido: $10\log_{10}(P_s/P_r)$, con $P_s$ y $P_r$ sus potencias. El ruido se escala sobre la señal completa; la SNR de cada ventana puede variar. Se evalúan estimaciones en la segunda mitad del audio para separar precisión estable de arranque.
- **Latencia:** 60, 440 y 1000 Hz, bloques de 64, 256 y 1024 muestras, con inicio inmediato o después de silencio. Se mide audio transcurrido hasta la primera estimación dentro de 5 cents.
- **Diagnóstico:** exportación de diferencias, normalización y períodos a CSV para investigar los fallos con ruido; exportar correctamente no equivale a aprobar precisión.
- **Rendimiento:** tono de 375 Hz, calentamiento previo, tres repeticiones y bloques de 64–1024 muestras. El tono tiene un período de 128 muestras; el buffer de 8192 contiene 64 períodos completos y puede repetirse sin discontinuidad ideal. Se mide tiempo de pared de `process()`, incluyendo posibles interrupciones del sistema.

| Indicador | Resultado final |
|---|---:|
| Error máximo en escenarios con ruido | 2,071906 cents |
| Estimaciones ausentes en esa prueba | 0 |
| Máxima latencia hasta estimación precisa | 61,145833 ms de audio |
| Pruebas activas aprobadas | 17 de 17 en ambas configuraciones |
| Excesos de tiempo en el benchmark SIMD | 0 en todos los tamaños probados |

La siguiente tabla compara la versión corregida escalar con SIMD. Los promedios son la media de tres repeticiones; el máximo es el mayor observado entre ellas. Todos los tiempos están en microsegundos (µs): 1000 µs = 1 ms.

| Muestras/bloque | Promedio escalar | Promedio SIMD | Máximo SIMD | Presupuesto del bloque |
|---:|---:|---:|---:|---:|
| 64 | 134,49 | 46,65 | 501,18 | 1333,33 |
| 128 | 267,82 | 93,50 | 559,34 | 2666,67 |
| 256 | 536,63 | 186,48 | 591,50 | 5333,33 |
| 512 | 1075,75 | 377,69 | 658,02 | 10666,67 |
| 1024 | 2161,35 | 751,35 | 975,42 | 21333,33 |

El presupuesto procede de $B/f_s$, donde $B$ es la cantidad de muestras del bloque. El promedio bajó cerca de un 65 %, equivalente a unas 2,9 veces de aceleración. Con 64 muestras hubo 0 excesos en 45 108 bloques medidos, frente a 6 antes. El promedio incluye bloques que solo acumulan muestras y otros que ejecutan análisis; por eso también se reporta el máximo.

Las mediciones se hicieron en el mismo Inspiron 3505, con escalado de frecuencia de CPU habilitado y distinta carga del sistema entre corridas. La biblioteca Google Benchmark informa compilación debug, aunque el ejecutable se ejecutó desde la configuración release. Son resultados experimentales, no un límite garantizado de peor caso.

## 7. Limitaciones y reproducción

- El rango validado es 60–1000 Hz para señales sinusoidales en las condiciones anteriores. Las pruebas no cubren todas las frecuencias, todos los ruidos ni instrumentos y voces reales de forma exhaustiva; tampoco señales polifónicas.
- Fuera del rango no se garantiza rechazo: 20 Hz produjo 0 Hz y 1500 Hz aproximadamente 750 Hz. Una repetición de dos períodos puede parecer un período válido. Los márgenes también permiten resultados ligeramente fuera del rango nominal; no se recortan artificialmente.
- El umbral de presencia es fijo: una señal débil puede rechazarse y un ruido fuerte puede superar esa primera etapa. La selección de periodicidad aporta otro filtro de aceptación, sin garantizar rechazo de todo ruido.
- Los 61,15 ms son latencia medida en muestras de audio. No incluyen dispositivos, colas de audio, tiempo de ejecución ni refresco de GUI. El silencio también necesita desplazar las muestras anteriores de la ventana para que desaparezca una estimación previa.
- El benchmark mide el detector aislado. El presupuesto debe compartirse con toda la cadena; cero excesos observados no demuestra ausencia de excesos bajo cualquier carga.
- La detección está implementada para `float`. La especialización `q15_t` continúa como paso de audio sin estimación de tono.

Desde la raíz del repositorio, con `builddir-release` ya configurado:

```bash
mkdir -p results/pitch/avx2
meson compile -C builddir-release
./builddir-release/test_pds --gtest_filter='*PitchDetector*' --gtest_output=xml:results/pitch/avx2/tests-release.xml
./builddir-release/bm_pitch_detector --benchmark_repetitions=3 --benchmark_out=results/pitch/avx2/benchmark.json --benchmark_out_format=json
```

Ejecutar los binarios únicamente después de una compilación correcta. Los resultados de referencia son los reportes compartidos `tests(2).xml`, `tests-release(2).xml` y `benchmark(2).json`; la comparación escalar usa `benchmark(1).json`.

## Referencias

- De Cheveigné, A. y Kawahara, H. (2002). [YIN, a fundamental frequency estimator for speech and music](https://www.ee.columbia.edu/~dpwe/e6820/papers/deChevK02-yin.pdf). Referencia del método; las elecciones de ventana, selección, prefiltrado y SIMD aquí descritas corresponden a nuestra implementación.
- GCC 15.2. [x86 Function Attributes](https://gcc.gnu.org/onlinedocs/gcc-15.2.0/gcc/x86-Function-Attributes.html). Atributo `target` aplicado por función.
- V for Science. (2021). [Detecting pitch automatically - The intuition behind the YIN pitch detection algorithm] (https://www.youtube.com/watch?v=W585xR3bjLM). Referencia para entender de mejor forma el método a implementar.
