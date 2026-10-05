# Banco de filtros: diseño y validación

Implementación `dsp::filter_bank<float>` y `dsp::filter_bank<q15_t>`

## 1. Objetivo y alcance

El banco descompone un bloque de entrada en $B$ ramas de filtrado independientes que ven **la misma** entrada, y recombina sus salidas en una única señal:

$$
y[n]=\sum_{b=0}^{B-1} g_b\,y_b[n].
$$

$y[n]$ es la salida del banco; $y_b[n]$, la salida de la rama $b$; y $g_b$, su ganancia. La suma es la operación que define al módulo: las ramas solo aportan el filtrado.

Las metas del componente son tres. La primera es funcional: aplicar un filtro distinto en cada rama y devolver su suma ponderada. La segunda es de estado: la rama $b$ debe continuar su recursión IIR entre bloques consecutivos, de modo que procesar por bloques equivalga a una sola ejecución continua. La tercera es de ejecución: `process()` se llama desde el hilo de audio y no puede asignar memoria, tomar bloqueos ni lanzar excepciones.

La clase **no contiene matemática de filtrado propia**. Cada rama es un `dsp::cascade<SampleType>`, que ya posee las secciones SOS y su memoria IIR por sección. El banco aporta la geometría (número de ramas, disposición de la arena), la iteración sobre las ramas y la recombinación vectorizada.

La especialización Q1.15 comparte toda la estructura y **sí** implementa la suma y las ganancias; lo que todavía no existe en el repositorio es el filtrado en punto fijo, porque `biquad<q15_t>::process()` es un `memcpy`. Las pruebas Q1.15 aíslan, por tanto, el núcleo de suma y no el filtrado.

## 2. Descomposición y suma

### 2.1. Una rama es un `cascade`

La decisión de reutilizar `cascade` fija la responsabilidad de cada pieza:

| Componente | Responsabilidad |
|---|---|
| `dsp::cascade<SampleType>` | Secciones SOS, memoria IIR por sección y recorrido de la señal. |
| `dsp::filter_bank<SampleType>` | Número de ramas, arena de salida, ganancias por rama y suma vectorizada. |

Consecuencias de esa separación:

- Añadir un tipo de rama nuevo —un FIR, un peine, una cascada anidada— significa añadir un tipo de miembro, no tocar el bucle de acumulación.
- La preservación de estado entre bloques (FR-8) se hereda de `cascade` y `biquad`, que conservan sus líneas de retardo y solo las borran en `reset()`.
- El banco no puede introducir errores de redondeo propios del filtrado, porque no calcula ninguna ecuación de diferencias.

`branch_filter()` expone una referencia constante a la rama elegida. Se añadió para las pruebas: con una única rama, el banco debe coincidir con ese mismo `cascade` manejado a mano, y esa es la única forma de comprobar la inyección de coeficientes sin reimplementar los filtros en la prueba.

### 2.2. Ganancias por rama

La ganancia se pliega en el acumulador, de modo que ponderar no cuesta tráfico de memoria adicional. Sus límites son:

| Constante | Valor | Equivalente | Motivo |
|---|---:|---:|---|
| `FILTER_BANK_GAIN_MIN` | −8,0 | −18,06 dB | Invertir la polaridad de una rama es útil al cancelar fase entre dos. |
| `FILTER_BANK_GAIN_MAX` | 8,0 | +18,06 dB | Un banco suma $B$ salidas; con ganancias grandes el lazo puede dispararse. |
| `FILTER_BANK_GAIN_UNITY` | 1,0 | 0 dB | Valor que instala `configure()`. |

El equivalente en decibelios usa la relación habitual de amplitud:

$$
g=10^{dB/20},
\qquad
dB=20\log_{10}(g),
$$

donde $dB$ son los decibelios y $g$ el factor lineal. El divisor es 20 y no 10 porque la ganancia afecta a una amplitud, no a una potencia. El cálculo con `std::pow` ocurre en `set_branch_gain_db()`, es decir, en el hilo de control; el hilo de audio solo multiplica.

Un banco de $B$ ramas con ganancia unitaria eleva el nivel $B$ veces, unos $20\log_{10}(B)$ decibelios: 6 dB para $B=2$ y 18 dB para $B=8$. Esa es la razón de que el módulo se entregue **deshabilitado**, igual que `equalizer` y `delay_line`: hasta llamar a `set_enabled(true)`, `process()` se comporta como un cable. Una ganancia no finita se sustituye por la unitaria en lugar de recortarse, porque un `NaN` envenenaría el flujo de forma irrecuperable.

El almacenamiento de la ganancia depende del formato de muestra:

$$
g_{q12}=\operatorname{sat}\left(g\cdot4096\right),
\qquad
g\approx\frac{g_{q12}}{4096}.
$$

Una ganancia mayor que la unidad **no es representable en Q1.15**, que solo cubre $[-1,1]$; por eso `gain_type` es `float` en la construcción de coma flotante y `gain_q12_t` —Q4.12, 12 bits fraccionarios— en la de punto fijo. El formato ofrece un rango de $[-8{,}0;\;7{,}9998]$ y una resolución de $1/4096\approx0{,}000244$ lineal, unos 0,0021 dB. El extremo superior de Q4.12 es $32767/4096=7{,}99976$, de modo que el límite nominal de 8,0 se almacena como 32767 en la construcción Q1.15; la prueba de ida y vuelta acepta esa diferencia de un bit menos significativo.

### 2.3. Estado entre bloques

`process()` **no** reinicia ninguna rama. Esa omisión es el mecanismo de FR-8: al no borrar las líneas de retardo, el bloque $k+1$ continúa la misma recursión que el bloque $k$, y el resultado coincide con filtrar el flujo entero de una sola vez.

`reset()` es la única vía para descartar ese estado. Borra las líneas de retardo de cada rama y pone a cero la arena, y **conserva** la configuración: coeficientes, ganancias y habilitación. Esta es la misma semántica de `biquad::reset()`, y permite pausar y reanudar un flujo sin reconfigurarlo.

`configure()` y `on_prepare()` terminan llamando a `reset()`, porque crear o redimensionar el banco deja sus estado sin sentido.

## 3. Geometría de la arena

### 3.1. El paso y la alineación

Cada rama escribe su salida en una porción propia de un búfer único, la arena. La arena contiene $B$ secciones de `stride_` muestras:

$$
\text{arena}=B\cdot\text{stride\_},
\qquad
\text{stride\_}=\left\lceil\frac{N_{\max}}{L}\right\rceil L,
$$

donde $N_{\max}$ es el tamaño máximo de bloque, $L$ el número de carriles de un vector —8 para `float`, 16 para Q1.15— y $\lceil\cdot\rceil$ redondea hacia arriba. Por ejemplo, con $N_{\max}=256$ y `float`, `stride_` vale 256; con $N_{\max}=33$, vale 40.

Redondear hacia arriba el paso tiene un motivo concreto: cada sección debe comenzar en un múltiplo entero de vectores para que las **cargas alineadas** sean legales. La arena se reserva con `core::aligned_allocator`, que garantiza 32 bytes, y cada sección empieza $k\cdot L\cdot\text{sizeof(SampleType)}$ bytes después de la base, también múltiplo de 32. Así el núcleo puede usar `_mm256_load_ps` y `_mm256_load_si256` en lugar de cargas sin alinear.

La salida del llamador, en cambio, tiene alineación desconocida: se escribe con almacenamiento sin alinear (`_mm256_storeu_ps`). La asimetría es deliberada: el orden inverso —alinear la salida y desalinear la arena— habría impedido optimizar la parte que se repite $B$ veces.

`size_workspace()` es el **único** lugar donde se calcula esa geometría, y tanto `configure()` como `on_prepare()` pasan por él. Así el invariante no puede romperse por el orden en que se llamen.

El coste de esta decisión es tráfico de memoria: el audio se lee una vez por rama, la arena se escribe una vez por rama y se vuelve a leer una vez por rama, además de la salida. La alternativa —acumular sobre el búfer de salida sin arena— cuesta lo mismo en tráfico, pero impide procesar in situ y obligaría a predimensionar y limpiar la salida. No se midió cuál de las dos opciones rinde más; la arena se eligió porque separa de forma limpia el filtrado recursivo de la recombinación vectorial.

### 3.2. Bloques mayores que el paso

`process()` divide un bloque más largo que `stride_` en trozos de `stride_` muestras:

```text
offset = 0
mientras offset < N:
    chunk = min(stride_, N - offset)
    ramas(entrada[offset : offset+chunk]) -> arena
    suma(arena, ganancias) -> salida[offset : offset+chunk]
    offset = offset + chunk
```

El resultado es independiente de la partición, y la arena nunca necesita crecer desde el hilo de audio. La ventaja añadida es que el tamaño máximo de bloque preparado deja de ser un límite: un host que entregue 1024 muestras con `stride_` de 256 obtiene el mismo resultado que cuatro llamadas de 256.

### 3.3. Procesamiento in situ

`out` puede aliasear `in`. Cada rama consume el trozo de entrada antes de que se escriba el acumulador, y ninguna rama lee la salida. No se define un contrato para solapamientos parciales de spans: el solapamiento es total o nulo.

### 3.4. Bypass y banco vacío

Hay dos rutas de copia en `process()`: si el banco está deshabilitado, o si la arena está vacía, la entrada se copia tal cual. La segunda cubre `configure(0)`: sin ramas no hay nada que sumar, y un banco de cero ramas se comporta como un cable en lugar de producir silencio.

## 4. Recombinación SIMD

### 4.1. Núcleo de coma flotante

El núcleo procesa ocho muestras por iteración con un único acumulador:

```text
total  = g0 * x0
total  = FMA(gb, xb, total)   para b = 1 .. B-1
salida = total
```

Un solo acumulador significa que cada rama aporta **una carga alineada y un FMA por cada ocho muestras**, y que la suma nunca hace un viaje de ida y vuelta por la memoria. La rama 0 siembra el acumulador con una multiplicación corriente en lugar de con FMA; la operación es igualmente exacta y reproduce lo que hace su gemelo escalar.

El FMA calcula $g\cdot x + t$ con un solo redondeo. En la suma de ramas el orden de plegado es de izquierda a derecha, tanto en el bucle escalar como en el vectorial, y cada carril es independiente: para un número de muestras y una geometría dados, el resultado de una muestra no depende de cuántas muestras más se procesan junto a ella.

### 4.2. Núcleo Q1.15 y ganancia Q4.12

En punto fijo AVX2 no dispone de una multiplicación de 16 por 16 bits que produzca un resultado de 32 bits, así que así que el peso de cada rama se aplica por etapas. Para una muestra $s$ en Q1.15 y una ganancia $g$ en Q4.12:

$$
w=\operatorname{sat}_{Q1.15}\left(\frac{s\cdot g+2^{11}}{2^{12}}\right)_{\!\downarrow},
$$

donde $(\cdot)_{\downarrow}$ es el desplazamiento aritmético a la derecha —equivalente a dividir entre 4096 truncando hacia menos infinito— y el sesgo $2^{11}=2048$ redondea al valor representable más cercano. El producto crudo es Q5.27, de modo que volver a Q1.15 exige exactamente $27-15=12$ bits de desplazamiento: `GAIN_FRACTIONAL_BITS`.

El núcleo vectorial reproduce esta operación ensanchando a 32 bits, multiplicando, sumando el sesgo, desplazando y empaquetando con saturación. El empaquetado agrupa las dos mitades en bloques de cuatro, así que un `permute4x64` con la máscara `0xD8` restituye el orden original de los carriles. La acumulación usa **suma saturada**, que equivale a `fixed_point::add_q15()` e impide que varias ramas fuertes den la vuelta al rango en lugar de saturarse.

Esta reproducción es exacta bit a bit, y las pruebas Q1.15 lo comprueban con igualdad estricta (`EXPECT_EQ`), no con tolerancia.

### 4.3. Cola escalar y equivalencia

Ambos núcleos procesan mientras quedan vectores completos y delegan el resto en su gemelo escalar, que cubre el mismo rango con el mismo orden de plegado. Esa es la razón de que las pruebas recorran longitudes que cruzan los límites del cuerpo vectorial y de la partición: 1, 7, 8, 9, 15, 16, 33, 100, 255 y 257 muestras con el banco preparado para 33.

El gemelo escalar no es solo una red de seguridad para la cola: es la **definición** del resultado, y el camino que se usa cuando el procesador no admite AVX2.

### 4.4. Selección en tiempo de ejecución

`sum_f32()` y `sum_q15()` eligen una implementación u otra con una constante resuelta durante la inicialización estática:

```cpp
inline const bool kVectorKernelAvailable =
    __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
```

`__builtin_cpu_supports()` devuelve una máscara distinta de cero, nunca 1, así que debe comprobarse su veracidad y nunca usarse como cantidad. El atributo `target("avx2,fma")` se aplica **por función** a los núcleos vectoriales, de modo que el resto del programa sigue en x86-64 básico y el compilador puede vectorizar el resto con el nivel de referencia. El hilo de audio paga una sola rama bien predicha y nunca una consulta de CPUID.

Esta es una diferencia deliberada respecto de `pitch_detector`, que exige AVX2 sin alternativa escalar: aquí el banco dispone de una alternativa escalar implícita, que es la opción más segura para un componente que se insertará en una cadena ya existente.

## 5. Organización y flujo

```mermaid
flowchart TD
    A["process(): bloque de entrada"] --> B{"¿Bloque vacío?"}
    B -- Sí --> Z["Finalizar"]
    B -- No --> C{"¿Deshabilitado o arena vacía?"}
    C -- Sí --> D["Copiar entrada a salida"]
    D --> Z
    C -- No --> E{"¿Quedan muestras?"}
    E -- Sí --> F["Calcular trozo = min de stride y resto"]
    F --> G["Cada rama escribe en su sección de arena"]
    G --> H["Copiar las ganancias atómicas a memoria plana"]
    H --> I["Sumar secciones con AVX2 y FMA, o escalar"]
    I --> J["Escribir trozo en la salida"]
    J --> E
    E -- No --> Z
```

| Archivo o componente | Responsabilidad |
|---|---|
| `include/dsp/filter_bank.h` | Interfaz, constantes de ganancia, geometría de la arena y documentación de las invariantes. |
| `src/dsp/filter_bank.cpp` | Ciclo de vida, división en trozos, selección de implementación y los cuatro núcleos de suma. |
| `simd_geometry<SampleType>` | Número de carriles por formato, única fuente de verdad para el redondeo del paso. |
| `encode_gain()` / `decode_gain()` | Conversión entre ganancia real y almacenamiento, con `if constexpr`. |
| `tests/test_filter_bank.cpp` | 19 pruebas: suma, estado, geometrías, inyección y especialización Q1.15. |

`process()` recorre el bloque con costo $O(B\cdot N)$: con $B$ constante, una sola pasada lineal sobre las muestras. La cantidad de trabajo no depende del contenido de la señal.

El almacenamiento de las ganancias merece una nota. `std::atomic` no es copiable ni movible, así que `std::vector<std::atomic<T>>` no admite `resize()`, que es precisamente lo que necesita `configure()`. La solución es un `core::vector32<gain_type>` plano accedido con `std::atomic_ref<gain_type>`, que aporta la semántica atómica sin imponer el tipo de almacenamiento. Al inicio de cada bloque se copia ese conjunto a un array plano: el hilo de audio lee memoria corriente en el bucle interno y, sobre todo, **un bloque ve un conjunto coherente de ganancias**, sin que una actualización a mitad de bloque produzca una cremallera audible entre muestras contiguas.

`set_branch_sos()`, `set_branch_gain()`, `set_branch_gain_db()`, `branch_gain()` y `branch_filter()` lanzan `std::out_of_range` ante un índice inválido, y `set_branch_sos()` lanza además `std::invalid_argument` ante una matriz mal formada. Todas pertenecen al hilo de control. `configure()` y `prepare()` no validan argumentos: pueden reservar memoria o propagar una excepción de asignación. `process()` no contiene ninguna.

## 6. Validación y resultados

### 6.1. Pruebas funcionales

Las 19 pruebas se dividen en dos conjuntos: 16 de `FilterBankTest` sobre `float` y 3 de `FilterBankQ15Test` sobre `q15_t`. Todas pasan en la configuración habitual y en la instrumentada con sanitizadores.

| Ámbito | Qué comprueba |
|---|---|
| Suma (FR-8) | La salida coincide con un modelo que instancia un `cascade` por rama y suma de izquierda a derecha. Una comprobación analítica con identidad más retardo de una muestra exige `x[n]+x[n-1]` con `EXPECT_FLOAT_EQ`. |
| Ganancias | Ponderación `0,5·x[n]+2·x[n-1]`; ida y vuelta lineal y en dB; recorte a ±8; `NaN` sustituido por la unidad. |
| Estado (FR-8) | Un impulso en el bloque 0 aparece en la muestra 1, dentro del mismo bloque pero originado en la entrada; procesar 192 muestras en bloques de 64 equivale a una sola llamada continua. |
| Reinicio | `reset()` borra el estado y conserva ramas, ganancia y coeficientes. |
| geometrías (CON-7) | Diez longitudes que cruzan cuerpo vectorial, cola y partición, con el banco preparado para 33 muestras. |
| Casos límite | 200 muestras entregadas en una sola llamada frente a bloques de 32, resultado idéntico, lo que también prueba que el estado sobrevive a la partición; procesamiento in situ idéntico al externo. |
| Inyección (FR-9) | Un banco de una rama coincide con su propio `cascade`; ramas con coeficientes distintos aportan contribuciones distintas y predecibles. |
| Errores | Índice fuera de rango → `out_of_range`; matriz SOS que no es múltiplo de 6 → `invalid_argument`. |
| Q1.15 | Saturación en vez de vuelta; suma vectorial **idéntica bit a bit** a la referencia escalar con ganancias 0,5, −1,5 y 1,0; almacenamiento Q4.12 verificado. |

### 6.2. Ausencia de asignación y de bloqueos

Es la restricción más difícil de verificar con una prueba funcional, así que se comprobó por dos vías independientes.

**Auditoría estática.** Las reubicaciones del objeto compilado muestran que `operator new`, `posix_memalign` y `operator delete` solo aparecen en `configure()`, en `size_workspace()` —alcanzable únicamente desde `on_prepare()`— y en el destructor. `process()`, `run_branches()`, `accumulate()` y los cuatro núcleos no referencian ningún símbolo capaz de reservar memoria. Tampoco hay referencias a `mutex` ni a `pthread` en los módulos `filter_bank`, `cascade`, `biquad` y `delay_line`.

**Medición en ejecución.** Un contador de reservas cargado con `LD_PRELOAD` —que intercepta `malloc`, `calloc`, `realloc`, `memalign` y `posix_memalign`, este último por el asignador alineado de 32 bytes— dio **cero** reservas durante 300 000 llamadas a `process()` por formato, con bloques de 1024 muestras, de 64 muestras y de 64 muestras in situ: 600 000 llamadas en total. El mismo instrumento contabilizó 29 reservas en el hilo de control de cada formato, lo que confirma que estaba activo. Un autoinforme del contador, que reserva memoria deliberadamente, confirmó lo mismo.

### 6.3. Evidencia numérica

La equivalencia entre el camino vectorial y el escalar se midió con ramas identidad, cuya salida es exacta en cualquier tamaño de bloque, de modo que cualquier diferencia proviene únicamente de la suma:

| Ganancias | Muestras discrepantes de 200 000 | Diferencia relativa máxima |
|---|---:|---:|
| Unidad | 0 | 0 |
| Potencias de dos (0,5; 2; 0,25; 4) | 0 | 0 |
| No dyádicas (0,3; −1,7; 1,0; 0,7777) | 122 451 | 5,52·10⁻⁷ |
| Aleatorias (1,2345; −0,61803; 2,71828; 0,31415) | 47 168 | 2,17·10⁻⁷ |

Con ganancia unitaria —el valor que instala `configure()`— la salida es **idéntica bit a bit** al gemelo escalar, porque multiplicar por 1,0 es exacto y el FMA coincide con multiplicar y sumar. Lo mismo ocurre con potencias de dos, cuyos productos son exactos. Con ganancias arbitrarias el FMA redondea una vez mientras que el gemelo escalar redondea dos, y aparecen diferencias del orden de una unidad de precisión flotante; por eso las pruebas en coma flotante comparan con `FLOAT_TOL = 10⁻⁶` en lugar de igualdad estricta.

Esa tolerancia no es una concesión de `filter_bank`. El `biquad` del repositorio evalúa su ecuación de diferencias con una asociación de operaciones distinta en su cuerpo vectorial que en su camino escalar, de modo que su propia salida presenta diferencias del último bit dependientes del tamaño de bloque. Con secciones resonantes y ganancia unitaria, 59 de 200 000 muestras difirieron hasta 3,57·10⁻⁶ en valor relativo al comparar contra un modelo que particionaba el bloque de otra manera. El banco no introduce esa variabilidad; hereda la de sus ramas.

### 6.4. Calidad estática

| Comprobación | Resultado |
|---|---|
| `clang-format --dry-run --Werror` sobre los tres archivos | Limpio |
| `clang-tidy` sobre `src/dsp/filter_bank.cpp` | Solo avisos de estilo ya presentes en el repositorio |
| `readability-function-size` con umbral de 25 líneas | Ninguna función lo supera |
| ASan y UBSan | Las 19 pruebas pasan sin hallazgos |
| Suite completa del proyecto | 127 pruebas pasan; 1 falla y 1 está deshabilitada |

El fallo es `BiquadReference.NumericalDivergenceIndex`, que se confirmó en un *worktree* limpio de `HEAD`, sin estos cambios: no pertenece a este trabajo. Los avisos restantes de `clang-tidy` —`modernize-use-trailing-return-type`, `readability-identifier-length`, dos números mágicos en la conversión a dB y un `modernize-use-auto`— corresponden a convenciones que el propio repositorio usa de forma consistente, como en `volume.cpp` y `biquad.cpp`.

## 7. Limitaciones y reproducción

- **No hay medición de rendimiento.** No existe `benchmarks/bm_filter_bank.cpp`, así que este documento no afirma ninguna cifra de tiempo, ni cuánto mejora el camino vectorial frente al escalar. La comparación de la tabla 6.3 es de exactitud, no de velocidad.
- **La construcción Q1.15 no filtra todavía.** `biquad<q15_t>::process()` es un `memcpy`, de modo que las ramas Q1.15 entregan la entrada sin modificar. Las tres pruebas Q1.15 validan la suma saturada, las ganancias Q4.12 y el almacenamiento; no validan un banco Q1.15 que filtre.
- **El componente no está integrado en la cadena.** `meson.build` registra el fuente y las pruebas, pero el componente no aparece en `audio_pipeline` ni en `main.cpp`: no hay control de usuario, ni integración en la GUI, ni verificación auditiva del resultado en audio real.
- **El bypass no interpola.** `set_enabled()` actúa de inmediato, sin rampa. Es la misma semántica de `volume`, pero un banco suma $B$ ramas: activar el bypass introduce un salto de nivel de hasta $20\log_{10}(B)$ dB.
- **Las ganancias solo se leen al comienzo del bloque.** Una actualización durante `process()` se refleja en el bloque siguiente. Es una decisión —coherencia por bloque frente a latencia mínima— y no una limitación corregida.
- **No hay análisis de ganancias** más allá del recorte: el banco no normaliza por la suma de ganancias, de modo que el nivel de salida depende de `B` y de la configuración de cada rama.
- **Valgrind no está instalado** en el entorno de desarrollo. La ausencia de reservas se comprobó con un contador `LD_PRELOAD` y con la auditoría de reubicaciones, no con Valgrind.
- **El XML de pruebas no demuestra por sí solo** que la instrumentación de sanitizadores estuviera activa; la salida en consola de la ejecución con `-Db_sanitize=address,undefined` sí lo es.

Desde la raíz del repositorio, con `builddir` ya configurado:

```bash
meson setup builddir                                   # si aún no existe
meson compile -C builddir
./builddir/test_pds --gtest_filter='FilterBank*'
meson test -C builddir --print-errorlogs

# instrumentación de sanitizadores
meson setup builddir-asan -Db_sanitize=address,undefined -Db_lundef=false
meson compile -C builddir-asan
./builddir-asan/test_pds --gtest_filter='FilterBank*'

# estilo y tamaño de función
clang-format --dry-run --Werror include/dsp/filter_bank.h \
  src/dsp/filter_bank.cpp tests/test_filter_bank.cpp
clang-tidy src/dsp/filter_bank.cpp -p builddir
```

Ejecutar los binarios únicamente después de una compilación correcta.

## Referencias

- GCC 15.2. [x86 Function Attributes](https://gcc.gnu.org/onlinedocs/gcc-15.2.0/gcc/x86-Function-Attributes.html). Atributo `target` aplicado por función a los núcleos AVX2.
- Intel. [Intrinsics Guide](https://www.intel.com/intrinsics-guide). Semántica de `_mm256_fmadd_ps`, `_mm256_adds_epi16`, `_mm256_packs_epi32` y `_mm256_permute4x64_epi64`.
- `include/core/audio_types.h`. Definición de Q4.12, `GAIN_FRACTIONAL_BITS`, `to_gain_q12()` y `apply_gain_q15()`, cuyas reglas reproduce el núcleo Q1.15.
- `documentation/implementation/pitch_detector_yin.md`. Otro componente con camino AVX2; su decisión de exigir AVX2 sin alternativa escalar se contrasta en la sección 4.4.
- `documentation/implementation/tone_synth.md`. Patrón de rampas, bypass y omisión en la cadena de audio.