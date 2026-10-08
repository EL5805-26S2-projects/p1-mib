# Punto fijo Q1.15: diseño y validación de biquad y cascade

Implementaciones `dsp::biquad<dsp::q15_t>` y `dsp::cascade<dsp::q15_t>`

## 1. Objetivo y alcance

Se implementó el procesamiento de filtros de segundo orden y su conexión en cascada utilizando muestras y coeficientes Q1.15. El objetivo es realizar el filtrado en el dominio del tiempo con aritmética entera, control explícito del redondeo y saturación, y preservación del estado entre bloques de audio.

La especialización Q15 del biquad utiliza **forma directa I**. La implementación `float` seleccionada por el equipo conserva su motor SIMD y look-ahead de dos muestras. La cascada reutiliza su procesamiento genérico por bloques y delega cada sección en el biquad del tipo correspondiente.

El alcance comprende los componentes, sus pruebas y sus benchmarks; no convierte automáticamente la aplicación, la GUI ni toda la cadena de audio a punto fijo.La cascada amplía la integración y permite estudiar el escalado entre secciones.

Se mantienen las interfaces públicas y los auxiliares de `include/core/audio_types.h`. No se asigna memoria, se adquieren cerrojos ni se realiza entrada/salida dentro del procesamiento añadido. La configuración de coeficientes y la preparación de buffers se realizan fuera del hilo de audio concurrente.

## 2. Funcionamiento y decisiones de diseño

### 2.1. Representación Q1.15

El punto fijo almacena un entero y le asigna una escala conocida. Si $X$ es el entero almacenado y $x$ el valor interpretado:

$$
x=\frac{X}{2^{15}}=\frac{X}{32768}.
$$

El número 15 corresponde a los bits fraccionarios y $32768=2^{15}$. `q15_t` es un alias de `std::int16_t`: tiene 16 bits con signo, con valores enteros entre $-32768$ y $32767$. Al dividir esos extremos entre la escala, el rango real es:

$$
-1\leq x\leq1-2^{-15}=0{,}999969482421875.
$$

Por tanto, −1 se representa exactamente, pero +1 no. La separación entre valores consecutivos, denominada resolución o **un LSB** (el peso del bit menos significativo), es:

$$
\Delta=2^{-15}=0{,}000030517578125.
$$

| Valor real | Entero Q15 | Obtención |
|---|---:|---|
| −1 | −32768 | $-1\cdot32768$ |
| −0,5 | −16384 | $-32768/2$ |
| 0 | 0 | $0\cdot32768$ |
| 0,25 | 8192 | $32768/4$ |
| 0,5 | 16384 | $32768/2$ |
| 0,75 | 24576 | $3\cdot32768/4$ |
| $1-2^{-15}$ | 32767 | Máximo entero positivo |

Aproximar un valor a esta cuadrícula se llama **cuantización**. Al redondear al vecino más cercano, sin saturación, el error de una conversión es como máximo medio LSB. Esa cota individual no limita por sí sola el error acumulado de un filtro con realimentación.

El tipo entero no guarda información de escala. Aunque `gain_q12_t` y `q15_t` comparten el tipo subyacente de 16 bits, representan escalas distintas. La ganancia Q4.12 usada en `volume` no se intercambia directamente con los coeficientes Q1.15 de este biquad.

### 2.2. De la función de transferencia a la recurrencia

La sección normalizada utiliza:

$$
H(z)=\frac{b_0+b_1z^{-1}+b_2z^{-2}}
{1+a_1z^{-1}+a_2z^{-2}}.
$$

$H(z)=Y(z)/X(z)$ relaciona salida y entrada; $z^{-1}$ representa un retraso de una muestra y $z^{-2}$ uno de dos. Al multiplicar por el denominador y despejar la salida actual:

$$
y[n]=b_0x[n]+b_1x[n-1]+b_2x[n-2]
-a_1y[n-1]-a_2y[n-2].
$$

$n$ identifica la muestra actual. Los coeficientes $b_0,b_1,b_2$ ponderan la entrada actual y las dos anteriores; $a_1,a_2$ ponderan las salidas anteriores. Sus signos negativos proceden de trasladar los términos del denominador al otro lado de la igualdad.

La **forma directa I** conserva cuatro muestras: $x[n-1]$, $x[n-2]$, $y[n-1]$ y $y[n-2]$. Se eligió por la correspondencia directa entre esa ecuación y el código y porque permite decidir explícitamente dónde cuantizar. No se adoptó el look-ahead Q15: una transformación algebraica equivalente con precisión infinita puede cambiar de comportamiento si omite el redondeo o la saturación de una salida intermedia.

### 2.3. Productos y acumulación de 64 bits

Sean $B_i$ y $A_i$ los enteros de los coeficientes, y $X[n]$ y $Y[n]$ los enteros de las muestras. Como ambos operandos tienen escala $2^{15}$:

$$
\frac{B_i}{2^{15}}\frac{X[n]}{2^{15}}
=\frac{B_iX[n]}{2^{30}}.
$$

Los productos tienen 30 bits fraccionarios. Antes de reducir la escala, se calcula:

$$
S[n]=B_0X[n]+B_1X[n-1]+B_2X[n-2]
-A_1Y[n-1]-A_2Y[n-2].
$$

$S[n]$ es el acumulador entero. Los coeficientes se promueven a `std::int64_t` antes de multiplicar, por lo que las multiplicaciones, sumas y restas se evalúan con ese ancho.

La magnitud de cada operando es como máximo $2^{15}$. Un producto queda acotado por $2^{30}$ y una cota conservadora para los cinco términos es:

$$
|S[n]|\leq5\cdot2^{30}=5368709120.
$$

Esa cota puede superar el máximo de un entero con signo de 32 bits, $2^{31}-1=2147483647$. Un acumulador de 64 bits deja margen suficiente, incluyendo el sesgo de redondeo. Esta justificación depende de conservar muestras, coeficientes y estados de realimentación en 16 bits; debe revisarse si cambia su formato.

No se llama a `mul_q15()` para cada término: esa función devuelve un producto ya redondeado y saturado. Aquí se conservan los cinco productos y se cuantiza una sola vez por salida, para permitir cancelaciones antes de saturar.

### 2.4. Redondeo y saturación de la salida

Para convertir el acumulador con 30 bits fraccionarios a una salida con 15:

$$
R[n]=\left\lfloor\frac{S[n]+2^{14}}{2^{15}}\right\rfloor,
\qquad Y[n]=\operatorname{sat}_{16}(R[n]).
$$

$R[n]$ es el entero redondeado antes de limitarlo. Se divide entre $2^{15}$ porque deben retirarse 15 bits fraccionarios. El sesgo $2^{14}=16384$ es la mitad del divisor y permite redondear al entero más cercano. $\lfloor\cdot\rfloor$ significa redondear hacia menos infinito.

La saturación se define como:

$$
\operatorname{sat}_{16}(r)=
\begin{cases}
-32768,&r<-32768,\\
r,&-32768\leq r\leq32767,\\
32767,&r>32767.
\end{cases}
$$

La función `quantize_q30()` implementa estas operaciones con las constantes, un desplazamiento a la derecha y `std::clamp<std::int64_t>`. El desplazamiento de enteros negativos tiene el comportamiento requerido en C++20. Se convierte a `q15_t` después de limitar el resultado.

En un empate exacto, el redondeo va hacia positivo: $0{,}5\to1$ y $-0{,}5\to0$. Coincide con la regla aritmética de `mul_q15()`, pero no con `to_q15()`, que resuelve empates alejándose de cero. No se afirma que esta regla carezca de sesgo: los empates favorecen el sentido positivo.

El caso $(-1)(-1)=+1$ requiere saturación porque +1 no cabe. Devuelve `32767`. Saturación y desbordamiento no son equivalentes: la primera limita explícitamente un resultado amplio; el segundo puede provocar comportamiento indefinido si ocurre en operaciones de enteros con signo.

### 2.5. Estado, realimentación e identidad

`q15_delay_` contiene `x1`, `x2`, `y1` y `y2`. `process()` copia ese historial a variables locales y, por cada muestra:

1. Lee la entrada antes de escribir en la salida.
2. Calcula los cinco términos en 64 bits.
3. Redondea y satura la suma completa.
4. Desplaza el historial y guarda la entrada y salida actuales.
5. Escribe la muestra de salida.

La salida que vuelve a entrar en la realimentación es **la muestra Q15 ya redondeada y saturada**, no el acumulador anterior a la cuantización. Al finalizar, se guarda el historial para el siguiente bloque. Esto permite entrada y salida en el mismo buffer y garantiza la misma secuencia de operaciones para distintas particiones del audio.

`reset()` limpia los historiales Q15 y `float` sin modificar coeficientes. Un bloque vacío no altera el estado. Los tamaños de entrada y salida deben coincidir; la implementación utiliza `assert` para comprobar esa precondición, por lo que el llamador debe respetarla también en Release.

Se corrigió `b0_` por defecto: para `float` continúa siendo 1; para Q15 se inicializa a `Q15_MAX`. El entero literal 1 habría representado $1/32768$. La identidad Q15 es aproximada: multiplicar por $32767/32768$ puede cambiar la muestra en un LSB. La prueba recorre los $2^{16}=65536$ valores posibles y admite esa diferencia; no se introduce una excepción que reinterprete arbitrariamente `32767` como unidad exacta durante la multiplicación.

### 2.6. Coeficientes SOS y límites de normalización

Cada fila SOS contiene seis valores:

$$
[b_0,b_1,b_2,a_0,a_1,a_2].
$$

SOS significa sección de segundo orden. Una matriz de $N$ filas se entrega como un arreglo de $6N$ elementos. El biquad conserva cinco coeficientes; $a_0$ se elimina normalizando el numerador y los otros términos del denominador.

La interfaz Q15 recibe coeficientes `q15_t`. El setter existente acepta como denominador normalizado `Q15_MAX` y el valor inmediatamente inferior, mediante una tolerancia de un entero. Para otros valores no nulos de $a_0$, convierte a `float`, calcula los cocientes y vuelve a Q15. Este trabajo sucede en la configuración, no en `process()`.

Si los cocientes caben, puede configurarse la sección. Por ejemplo, $b_0=0{,}25$ y $a_0=0{,}5$ producen $b'_0=0{,}5$. Si un cociente no cabe, `to_q15()` lo satura. Con $b_0=0{,}5$ y $a_0=0{,}25$, el cociente solicitado es 2, pero se almacena aproximadamente 1: **se cambia el filtro solicitado**.

La prueba `ExistingNormalizationClipsOutOfRangeRatio` documenta esta limitación del setter; aprobarla no demuestra que la normalización sea correcta para coeficientes fuera de rango. Tampoco pueden copiarse directamente coeficientes de la versión `float`, como $a_1\approx-1{,}8153$, mediante una conversión Q15 saturante y esperar el mismo filtro.

El dominio de uso requiere coeficientes normalizados representables y estabilidad evaluada después de cuantizarlos. Los datos de configuración deben ser válidos; las comprobaciones de `assert` y las excepciones existentes no sustituyen una validación general de estabilidad. No se modificó la interfaz para introducir otro formato de coeficientes.

### 2.7. Cascada y procesamiento por secciones

`cascade<q15_t>` mantiene un vector de biquads. Procesa el bloque completo con la primera sección y entrega ese resultado a la siguiente. Cada sección conserva su estado entre llamadas.

`prepare()` reserva los buffers `ping_` y `pong_`. Las secciones intermedias alternan sus salidas entre ellos y la última escribe en `out`. Hay tres casos adicionales:

- Sin secciones, se copia la entrada; si es el mismo buffer no se realiza ninguna copia.
- Con una sección, se delega directamente al biquad.
- Si el bloque supera la capacidad preparada, las secciones se aplican sobre `out`, sin redimensionar buffers en `process()`.

`set_coefficients()` configura las filas, actualiza la cantidad de secciones y reinicia sus estados. Una matriz vacía elimina las secciones. `reset()` limpia los estados y los buffers sin liberar memoria. No se soporta ni se valida solapamiento parcial entre entrada y salida: se utilizan buffers separados o exactamente el mismo buffer.

Cada frontera entre secciones almacena Q15, por lo que puede saturar. El acumulador de 64 bits protege las operaciones internas de cada biquad; no amplía el rango de la señal transferida a la siguiente sección.

## 3. Organización del código y tiempo real

```mermaid
flowchart TD
    A["process(): recibir bloque"] --> B{"¿Bloque vacío?"}
    B -->|Sí| Z["Retornar sin cambiar estado"]
    B -->|No| C["Cargar coeficientes e historial"]
    C --> D["Leer entrada y acumular cinco productos"]
    D --> E["Redondear y saturar a Q15"]
    E --> F["Actualizar historial y escribir salida"]
    F --> G{"¿Quedan muestras?"}
    G -->|Sí| D
    G -->|No| H["Guardar historial para el siguiente bloque"]
```

| Archivo o componente | Responsabilidad |
|---|---|
| `include/core/audio_types.h` | Tipos, constantes y auxiliares del profesor; no se modifica. |
| `include/dsp/biquad.h` | Interfaz, coeficientes, identidad dependiente del tipo e historial Q15 privado. |
| `src/dsp/biquad.cpp` | Forma directa I Q15, `quantize_q30()` y reinicio de estados; conserva la ruta `float`. |
| `include/dsp/cascade.h` | Interfaz y propiedad de las secciones y buffers. |
| `src/dsp/cascade.cpp` | Configuración y encadenamiento; evita copiar sobre sí mismo en la cascada vacía. |
| `tests/test_biquad_q15.cpp` | 16 pruebas específicas del biquad Q15 y referencia aritmética independiente. |
| `tests/test_cascade_q15.cpp` | 12 pruebas de integración, buffers, estados y escalado entre etapas. |
| `benchmarks/bm_dsp.cpp` | Benchmark original y cargas Q15 adicionales de filtrado. |
| `meson.build` | Registro de archivos de pruebas y construcción de los ejecutables. |

El biquad y la cascada son componentes por valor; no heredan de `audio_processor`. Comparten sus convenciones de preparación, procesamiento y reinicio, pero evitan despacho virtual en estos filtros internos. Las plantillas se instancian explícitamente para `float` y `q15_t`.

La separación entre cálculo del filtro, cuantización y encadenamiento mantiene responsabilidades claras. La cascada reutiliza el biquad en lugar de duplicar su ecuación. Las constantes de escala y saturación se toman de la base, y la memoria pertenece a objetos y `std::vector` mediante RAII. Las funciones nuevas o modificadas de este trabajo tienen 50 líneas o menos.

La ruta Q15 no realiza asignaciones dinámicas, bloqueos ni entrada/salida. Los buffers de cascada se preparan previamente; sus rutas alternativas tampoco asignan memoria. Esto se determina por inspección del diseño y código, no mediante un contador de asignaciones incluido en los XML. Configurar, preparar o reiniciar concurrentemente con `process()` no es seguro: sus miembros no son atómicos y el llamador debe coordinar esas operaciones.

## 4. Correctitud numérica y escalado entre secciones

### 4.1. Conservar precisión antes de saturar

En un filtro, términos positivos y negativos pueden cancelarse. Saturar después de cada suma parcial cambia esa cancelación. La implementación acumula primero los cinco productos y limita solo la salida final.

Una prueba FIR con coeficientes enteros `[32767,32767,-32767]` y entrada constante `32767` verifica esa propiedad. Desde la tercera muestra, la suma ideal de los tres productos equivale a un solo producto; la salida es `32766`. Saturar los dos términos positivos antes de restar el tercero produciría otro resultado.

También se prueban tres productos de magnitud $2^{30}$ en una misma suma. Esto obliga a usar más rango que un entero con signo de 32 bits y comprueba saturación positiva y negativa sin envolvimiento aritmético.

### 4.2. La atenuación posterior no recupera una muestra recortada

Considérese un FIR con coeficientes $b_0=b_1=0{,}75$ y una segunda sección con ganancia $0{,}5$. La entrada constante vale $0{,}75$. Después de la primera muestra, el FIR intenta producir:

$$
0{,}75\cdot0{,}75+0{,}75\cdot0{,}75=1{,}125.
$$

La señal intermedia no cabe y se recorta a `32767`. La segunda sección produce `16384`, aproximadamente 0,5, después del redondeo. Sin recorte, la salida conjunta sería:

$$
1{,}125\cdot0{,}5=0{,}5625,
\qquad0{,}5625\cdot32768=18432.
$$

Mover la ganancia constante al principio cambia la señal de entrada al FIR a $0{,}375$:

$$
0{,}75\cdot0{,}375+0{,}75\cdot0{,}375=0{,}5625.
$$

En ese orden no hay recorte y la prueba obtiene `18432`. La primera salida de ambos órdenes es `9216`: todavía no hay una muestra anterior distinta de cero, y $0{,}75\cdot0{,}75\cdot0{,}5\cdot32768=9216$.

| Configuración probada | Salida desde la segunda muestra | Interpretación |
|---|---:|---|
| FIR y después ganancia 0,5 | 16384 | La señal se recortó antes de atenuarla. |
| Ganancia 0,5 y después FIR | 18432 | Conserva el resultado esperado en este caso. |

Se conserva la misma función de transferencia ideal al mover esta ganancia constante, pero el comportamiento cuantizado cambia. El ejemplo no constituye un algoritmo automático de escalado ni garantiza que cualquier orden sea mejor. La cascada mantiene el orden recibido; el diseño de cada filtro debe estudiar amplitudes intermedias y transitorios. Atenuar demasiado reduce el aprovechamiento de la resolución disponible.

### 4.3. Realimentación, estabilidad y alcance del error

El error de una muestra puede propagarse por la realimentación. La cuantización de coeficientes puede cambiar la respuesta e incluso la estabilidad; pueden aparecer pequeñas oscilaciones persistentes sin entrada, llamadas ciclos límite. Saturar la salida limita su magnitud, pero no demuestra que el filtro lineal deseado sea estable o fiel.

Las pruebas comparan exactamente la implementación con la recurrencia cuantizada especificada. No establecen una cota universal del error frente al filtro ideal sin cuantización, ni una medida global de ruido o distorsión para cualquier coeficiente.

El requisito acumulado de $10^{-5}$ de `BiquadReference` corresponde a `float`. Un paso Q15 vale aproximadamente $3{,}05\cdot10^{-5}$, de modo que ese umbral no se traslada automáticamente a punto fijo. Para Q15 se usan resultados enteros exactos cuando corresponde, o tolerancia de un LSB para la identidad aproximada.

## 5. Rendimiento y hardware

El procesamiento Q15 es escalar, con productos y acumulación en 64 bits. No utiliza intrinsics SIMD ni look-ahead; ambas son posibles líneas futuras, no optimizaciones implementadas. El estado ocupa cuatro muestras de 16 bits; esto no equivale al tamaño total del objeto, que también conserva coeficientes, alineación y miembros de la ruta `float`.

El motor `float` del archivo compartido contiene código AVX2/FMA en x86. La aritmética Q15 no lo invoca, pero al ejecutar las pruebas `float` en la misma aplicación deben respetarse los requisitos de ese código existente. No se atribuye al procesamiento Q15 una necesidad de AVX2.

Los benchmarks preparan buffers y coeficientes antes del bucle medido y conservan el estado entre iteraciones. El bloque de entrada se repite; su patrón variable no tiene que ser continuo al unir dos bloques. Se mide esa carga concreta, no una señal musical general. Se utilizan barreras de Google Benchmark para evitar que el compilador elimine el trabajo.

Se conserva `BM_Biquad_Q15`, con entrada constante 0,5 y coeficientes predeterminados. Se agregan `BM_Biquad_Q15_Filtered`, con los cinco términos activos, y `BM_Cascade_Q15_4Sections`, con cuatro secciones distintas. En los nuevos benchmarks la señal recorre enteros de −15000 a 15000 en pasos de 1000: su pico real es $15000/32768\approx0{,}458$.

Los nuevos contadores calculan $I\cdot B$, donde $I$ es la cantidad de iteraciones y $B$ las muestras por bloque. `items_per_second` representa muestras de entrada por segundo, pasando por todas las secciones en el caso de la cascada. No cuenta cada sección como una muestra adicional.

## 6. Validación y resultados

### 6.1. Reportes revisados

Se revisaron los cuatro XML completos y todos los registros del JSON del benchmark. Los casos de los XML están marcados como ejecutados y completados; no contienen fallos, errores, pruebas deshabilitadas ni omitidas. Los timestamps siguientes se transcriben sin asignar una zona horaria, porque los XML no la incluyen.

| Reporte compartido | Timestamp del XML | Pruebas | Fallos / errores / omitidas | Tiempo total informado |
|---|---|---:|---|---:|
| `biquad-tests.xml` | 2026-10-07 18:57:45 | 45 | 0 / 0 / 0 | 0,003 s |
| `biquad-cascade-tests.xml` | 2026-10-07 19:14:13 | 57 | 0 / 0 / 0 | 0,003 s |
| `tests-release(3).xml` | 2026-10-07 19:20:47 | 57 | 0 / 0 / 0 | 0,003 s |
| `tests-sanitize.xml` | 2026-10-07 19:22:23 | 57 | 0 / 0 / 0 | 0,025 s |

Release y el reporte identificado como sanitizado contienen exactamente los mismos 57 casos:

| Suite | Pruebas | Cobertura principal |
|---|---:|---|
| `FixedPointTest` | 21 | Conversiones, sumas, restas, productos, saturación y auxiliares de ganancia Q4.12. |
| `BiquadTest` | 6 | Identidad, carga de coeficientes, FIR, ganancia DC y reinicio en `float`. |
| `BiquadQ15Test` | 1 | Identidad Q15 con tolerancia de un entero. |
| `BiquadReference` | 1 | Correctitud acumulada del biquad `float` frente a su referencia. |
| `BiquadQ15Validation` | 16 | Aritmética, estados, buffers y límites de normalización Q15. |
| `CascadeQ15Validation` | 12 | Encadenamiento, estados, buffers y escalado entre secciones. |
| **Total** | **57** | **57 aprobadas en ambos reportes finales.** |

El total real supera las 36 pruebas previstas inicialmente porque el repositorio ejecutado incluye 21 casos de `FixedPointTest` y 6 de `BiquadTest`, frente a los 3 y 3 de los archivos inicialmente revisados. Los nombres confirman la cobertura adicional, pero no sustituyen la lectura de sus fuentes actualizadas para conocer cada aserción.

Estos son reportes del subconjunto seleccionado, no evidencia de que pasó toda la suite del proyecto. `BiquadReference` aprobó su criterio; el XML no incluye el valor numérico de $N^*$ ni el error acumulado impreso en consola. Tampoco los XML registran las opciones de compilación o el stderr de los sanitizadores: el nombre `tests-sanitize.xml` identifica la corrida compartida, pero por sí solo no demuestra que ASan/UBSan estuvieran activados ni certifica ausencia de fugas al finalizar el proceso. Para trazabilidad completa deben conservarse también configuración, salida de consola y código de salida.

### 6.2. Pruebas específicas y referencia independiente

Las 16 pruebas nuevas del biquad cubren identidad predeterminada para todos los enteros de 16 bits; impulso FIR; IIR con ambos signos de $a_1$; empates de redondeo; producto −1 por −1; saturación de ambos signos; cancelación previa a saturación; los cinco términos activos; realimentación de la salida recortada; particiones de bloques; procesamiento sobre el mismo buffer; reinicio; bloque vacío; normalización representable y caracterización del recorte de un cociente no representable.

La referencia `reference_df1()` recorre los vectores de entrada y salida, en lugar de reutilizar la estructura privada de estados. Calcula productos enteros mediante `double`, divide entre 32768 y aplica `floor(A/32768+0.5)` y los límites literales. No llama a `quantize_q30()` ni a los auxiliares de multiplicación de producción.

En doble precisión IEEE 754, los enteros hasta $2^{53}$ son exactos. La cota $5\cdot2^{30}$ de estas operaciones queda por debajo, por lo que la referencia puede representar exactamente los productos y sumas utilizados. Cuantiza cada salida antes de realimentarla. Así se exige igualdad muestra a muestra con la recurrencia Q15, no aproximación a una recurrencia `double` sin cuantización.

Para continuidad se utiliza una señal de 257 muestras y bloques de 1, 2, 7, 17 y 64. La longitud permite colas incompletas y los tamaños cubren muestras individuales, pares e impares. El caso de identidad incluye 65536 valores distintos, aunque Google Test lo contabiliza como una sola prueba.

Las 12 pruebas de cascada cubren cero secciones con buffers separados o compartidos; una a cuatro secciones; procesamiento in-place; bloques mayores que la capacidad preparada; particiones de 1, 7, 17 y 64; reinicio; bloque vacío; eliminación de secciones con matriz vacía; fila SOS incompleta; saturación intermedia y reubicación de una atenuación para evitarla.

La referencia de cascada aplica biquads individuales con buffers separados. Comprueba el encadenamiento y la carga de filas; no es una segunda referencia aritmética independiente del biquad. La independencia aritmética se aporta en las pruebas anteriores.

### 6.3. Resultados de rendimiento

`benchmark(4).json` registra una ejecución del 7 de octubre de 2026 a las 19:22:30, con desplazamiento horario −06:00, en `jose-Inspiron-3505`. Identifica 8 CPU lógicas, 2100 MHz informados, escalado de frecuencia habilitado y promedios de carga de aproximadamente 4,49 / 3,40 / 1,97. No identifica el modelo exacto de CPU ni acredita una frecuencia fija durante la medición.

El ejecutable se encuentra en `builddir-q15-release`, pero Google Benchmark 1.9.1 informa `library_build_type: debug`. Ese campo describe la biblioteca de benchmark, no prueba que el código DSP se haya compilado en Debug. Las cifras deben interpretarse con esa condición y verificando las opciones del build por separado.

El archivo contiene **68 registros agregados**: 17 combinaciones de benchmark y tamaño, cada una con media, mediana, desviación estándar y coeficiente de variación, para cinco repeticiones. No contiene las mediciones individuales. No hay registros con error señalado.

La tabla utiliza la mediana de `cpu_time` y la mediana reportada de `items_per_second`. Un microsegundo (µs) equivale a 1000 nanosegundos; un millón de muestras/s equivale a $10^6$ muestras/s.

| Muestras/bloque | Biquad CPU (µs) | Biquad (millones de muestras/s) | Cascada de 4 CPU (µs) | Cascada (millones de muestras/s) |
|---:|---:|---:|---:|---:|
| 64 | 0,314 | 203,776 | 1,239 | 51,657 |
| 128 | 0,621 | 206,133 | 2,458 | 52,072 |
| 256 | 1,236 | 207,193 | 4,923 | 52,004 |
| 512 | 2,456 | 208,483 | 9,889 | 51,776 |
| 1024 | 4,926 | 207,893 | 19,573 | 52,317 |
| 2048 | 9,810 | 208,757 | 39,094 | 52,386 |
| 4096 | 19,585 | 209,143 | 78,704 | 52,043 |

El costo por muestra, calculado como tiempo del bloque dividido entre su tamaño, está aproximadamente entre 4,78 y 4,91 ns para el biquad filtrado, y entre 19,09 y 19,36 ns para atravesar cuatro secciones. El crecimiento del tiempo es aproximadamente proporcional al tamaño del bloque. La cascada cuesta alrededor de cuatro veces un biquad para estas cargas; no es una ley universal para cualquier filtro o hardware.

El benchmark original `BM_Biquad_Q15` solo contiene tamaños 64, 512 y 4096 en este archivo. Sus medianas CPU son 0,310, 2,480 y 20,481 µs por bloque, respectivamente. No se inventan resultados para tamaños ausentes ni se atribuye al benchmark original el contador de rendimiento añadido a los nuevos.

El coeficiente de variación es la desviación estándar dividida entre la media; multiplicado por 100 expresa el porcentaje de dispersión entre repeticiones. Los valores CPU agregados van de 0,26 % a 2,81 % para el biquad filtrado y de 0,25 % a 2,37 % para la cascada. El JSON expresa el CV como fracción aunque lo etiqueta como `percentage`; por ejemplo, 0,0281 representa aproximadamente 2,81 %.

A 48 kHz, el tiempo de audio correspondiente a un bloque de $B$ muestras es:

$$
T_B=\frac{B}{48000}.
$$

Para $B=256$, resulta $T_B=0{,}005333\ldots$ s, o 5333,33 µs. Las medianas CPU fueron 1,236 µs para el biquad y 4,923 µs para cuatro secciones: aproximadamente 0,0232 % y 0,0923 % de ese período, respectivamente. Es una comparación orientativa del costo aislado; tiempo CPU, latencia de audio y plazo máximo del callback son magnitudes distintas.

El archivo conserva también tiempos de pared agregados, próximos a los CPU en esta corrida. No contiene máximos por callback ni permite contar incumplimientos de plazo. No se afirma latencia de peor caso, ausencia de underruns ni superioridad frente a `float`: el benchmark original `float` utiliza otros coeficientes y, para cascada, cinco secciones.

## 7. Limitaciones y reproducción

- **Coeficientes:** el contrato actual los representa en Q1.15. La normalización puede saturar cocientes fuera de rango y cambiar el filtro; esa limitación está caracterizada, no corregida mediante un formato nuevo.
- **Rango intermedio:** cada salida de sección se reduce a Q15. Una ganancia posterior no recupera información recortada y el diseño debe reservar margen para transitorios.
- **Precisión:** la identidad admite un LSB y el redondeo tiene empates hacia positivo. Las pruebas no proporcionan una cota universal de error acumulado ni garantizan ausencia de ciclos límite.
- **Estabilidad:** no se implementó validación automática de polos o estabilidad para cualquier conjunto de coeficientes. Debe comprobarse sobre los coeficientes cuantizados del filtro utilizado.
- **Memoria y concurrencia:** se exige igual tamaño de spans, buffers separados o exactamente compartidos y configuración sin concurrencia con procesamiento. No se valida solapamiento parcial.
- **Cobertura:** los reportes prueban los casos ejecutados. La revisión no incluye una nueva copia completa del código final ni logs de configuración y sanitizadores; las descripciones del diseño corresponden a los cambios desarrollados y los resultados a los reportes entregados.
- **Hardware y rendimiento:** Q15 no usa SIMD explícito, pero el ejecutable comparte código con módulos que sí pueden requerirlo. Los resultados son específicos del equipo, carga y builds registrados.
- **Integración:** habilitar estos componentes no equivale a ejecutar toda la aplicación en Q15. No se documenta aquí una prueba de audio completa de la cadena en punto fijo.

### 7.1. Pruebas Release

Desde la raíz, si la carpeta todavía no existe:

```bash
meson setup builddir-q15-release --buildtype=release -Db_ndebug=true
```

Si ya está configurada, usar en su lugar:

```bash
meson configure builddir-q15-release -Dbuildtype=release -Db_ndebug=true
```

Compilar antes de ejecutar y conservar el reporte del subconjunto:

```bash
meson compile -C builddir-q15-release
mkdir -p results/q15
./builddir-q15-release/test_pds \
  --gtest_filter='FixedPointTest.*:BiquadTest.*:BiquadQ15Test.*:BiquadReference.*:BiquadQ15Validation.*:CascadeQ15Validation.*' \
  --gtest_output=xml:results/q15/tests-release.xml
```

Para verificar además toda la suite:

```bash
meson test -C builddir-q15-release --print-errorlogs
```

### 7.2. AddressSanitizer y UndefinedBehaviorSanitizer

Para una carpeta nueva:

```bash
meson setup builddir-q15-sanitize --buildtype=debug \
  -Db_ndebug=false -Db_sanitize=address,undefined
```

Si ya existe:

```bash
meson configure builddir-q15-sanitize -Dbuildtype=debug \
  -Db_ndebug=false -Db_sanitize=address,undefined
```

Ejecutar después de compilar correctamente:

```bash
meson compile -C builddir-q15-sanitize
mkdir -p results/q15
ASAN_OPTIONS=halt_on_error=1 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
./builddir-q15-sanitize/test_pds \
  --gtest_filter='FixedPointTest.*:BiquadTest.*:BiquadQ15Test.*:BiquadReference.*:BiquadQ15Validation.*:CascadeQ15Validation.*' \
  --gtest_output=xml:results/q15/tests-sanitize.xml
```

ASan instrumenta accesos a memoria y UBSan determinadas operaciones con comportamiento indefinido. Conservar la salida de consola y comprobar el código de salida del proceso; un XML aprobado no reemplaza esos diagnósticos. No es necesario desactivar preventivamente la detección de fugas.

### 7.3. Benchmarks

Ejecutar la versión optimizada, sin sanitizadores, procurando una carga de sistema comparable:

```bash
mkdir -p results/q15
./builddir-q15-release/bm_dsp \
  --benchmark_filter='^BM_(Biquad_Q15|Biquad_Q15_Filtered|Cascade_Q15_4Sections)/' \
  --benchmark_repetitions=5 \
  --benchmark_report_aggregates_only=true \
  --benchmark_out=results/q15/benchmark.json \
  --benchmark_out_format=json
```

Para conservar también las repeticiones individuales, retirar restricciones de salida solo agregada y comprobar que el nuevo JSON contiene registros `run_type: iteration`; no asumir su presencia. Registrar las opciones con `meson configure builddir-q15-release` y `meson configure builddir-q15-sanitize`, junto con la versión del compilador. Las opciones de los benchmarks o su biblioteca pueden influir en qué registros se exportan.
