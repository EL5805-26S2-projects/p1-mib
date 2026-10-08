# NFR-2 — Certificación con Sanitizers y Valgrind

## 1. Objetivo

Requisito **[NFR-2, Tabla 3 Penalizaciones]**: ejecutar las pruebas bajo
*Sanitizers* y Valgrind para certificar **cero fugas de memoria** y proteger el
factor de calidad Q del proyecto.

Este documento registra el entorno, la metodología, los resultados y las
correcciones realizadas durante la certificación.

---

## 2. Entorno

| Elemento | Valor |
|---|---|
| Fecha de la corrida | 2026-10-07 |
| Sistema | Ubuntu 24.04, Linux 6.8.0-138-generic |
| Compilador | g++ 13.3.0 (GNU) |
| Meson / Ninja | 1.3.2 / 1.11.1 |
| Valgrind | 3.22.0 (memcheck) |
| Suite certificada | 194 pruebas ejecutadas + 1 deshabilitada, 38 suites |

La suite es la completa del repositorio (`tests/`), es decir todos los módulos:
`biquad`, `cascade`, `volume`, `delay_line`, `equalizer`, `filter_bank`,
`hum_filter`, `pitch_detector`, `tone_synth`, punto fijo, pipeline y utilidades
de infraestructura.

---

## 3. Metodología

### 3.1 Sanitizers (ASan + UBSan + LSan)

Build instrumentado separado de `builddir` (siguiendo la convención de
`documentation/implementation/delay_line.md`):

```bash
meson setup builddir-asan --buildtype=debug -Db_sanitize=address,undefined -Db_lundef=false
meson compile -C builddir-asan test_pds

ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
./builddir-asan/test_pds --gtest_output=xml:results/tests-asan.xml
```

- **ASan** detecta *buffer overflows*, *use after free*, *double free* y
  errores de pila/globales.
- **LSan** (`detect_leaks=1`) certifica las fugas de memoria al finalizar el
  proceso.
- **UBSan** detecta comportamiento indefinido (índices fuera de rango,
  desbordamientos, *cast* inválidos).
- `halt_on_error=1` aborta en el primer hallazgo: una corrida con código de
  salida 0 y sin mensajes en consola es una corrida limpia.

### 3.2 Valgrind (memcheck)

Valgrind y ASan no pueden coexistir en el mismo proceso, así que la corrida se
hizo sobre el build normal:

```bash
meson compile -C builddir

valgrind --leak-check=full --show-leak-kinds=all --track-origins=yes \
         --error-exitcode=1 --log-file=results/valgrind-test_pds.log \
         ./builddir/test_pds
```

---

## 4. Resultados

### 4.1 ASan + UBSan + LSan

| Métrica | Resultado |
|---|---|
| Pruebas ejecutadas | 194 / 194 **PASAN** (1 deshabilitada por diseño) |
| Errores AddressSanitizer | **0** |
| Errores UndefinedBehaviorSanitizer | **0** (0 `runtime error`) |
| fugas LeakSanitizer | **0** (0 `detected memory leaks`) |
| Código de salida | **0** |
| Duración | 10.4 s |
| Evidencia | `results/tests-asan.xml` (195 casos, 0 fallos) + salida de consola |

### 4.2 Valgrind memcheck

| Métrica | Resultado |
|---|---|
| Pruebas ejecutadas | 194 / 194 **PASAN** |
| **definitely lost** | **0 bytes en 0 bloques** |
| **indirectly lost** | **0 bytes en 0 bloques** |
| **possibly lost** | **0 bytes en 0 bloques** |
| still reachable | 96 bytes en 2 bloques (ver §4.4) |
| suppressed | 0 |
| **ERROR SUMMARY** | **0 errores de 0 contextos** (suprimidos: 0) |
| Uso de heap | 10 241 allocs, 10 239 frees, 303 708 852 bytes |
| Código de salida | **0** |
| Duración | 106.6 s |
| Evidencia | `results/valgrind-test_pds.log` |

### 4.3 Cobertura por módulo

Ambas corridas cubren la suite completa; el desglose por módulo proviene de
`results/tests-asan.xml` (todas con 0 fallos y 0 errores en ambas
instrumentaciones):

| Módulo | Suites | Pruebas | ASan/UBSan/LSan | Valgrind |
|---|---|---:|---|---|
| Infraestructura (ringbuffer, punto fijo, pipeline, probe) | `PreallocRingbufferTest`, `FixedPointTest`, `AudioPipelineTest`, `AudioProbeTest` | 44 | 0 hallazgos | 0 errores |
| `biquad` | `BiquadTest`, `BiquadQ15Test`, `BiquadReference` | 8 | 0 hallazgos | 0 errores |
| `cascade` | `CascadeTest` | 6 | 0 hallazgos | 0 errores |
| `volume` | `VolumeFloatTest`, `VolumeQ15Test` | 11 | 0 hallazgos | 0 errores |
| `delay_line` | `DelayLineTest`, `DelayLineFirTest`, `DelayLineEchoTest`, `DelayLineModeTest`, `DelayLineValidationTest` | 25 | 0 hallazgos | 0 errores |
| `equalizer` | `EqualizerTest` | 22 | 0 hallazgos | 0 errores |
| `filter_bank` | `FilterBankTest`, `FilterBankQ15Test` | 19 | 0 hallazgos | 0 errores |
| `hum_filter` | `HumFilterLifecycle/Controls/Bypass/Rejection/Transparency/Switching/Streaming/FixedPoint` | 20 | 0 hallazgos | 0 errores |
| `pitch_detector` | `PitchDetectorLifecycle/Test/Streaming/Quality/Diagnostics`, `KnownFrequencies/PitchDetectorToneTest` | 23 (1 deshabilitada) | 0 hallazgos | 0 errores |
| `tone_synth` | `ToneSynthLifecycle/Controls/Signal/Test/Streaming/Platform/Q15` | 17 | 0 hallazgos | 0 errores |
| **Total** | **38 suites** | **195 (194 ejecutadas)** | **0** | **0** |

### 4.4 Los 96 bytes "still reachable"

Los dos bloques de 48 bytes se asignan en los **constructores de
`libjack.so.0.1.0`** durante la carga del binario (`_dl_init`), antes de
`main()`, y siguen siendo referenciados al salir. Son memoria de una librería
del sistema, no del proyecto, y no constituyen una fuga (`definitely`,
`indirectly` y `possibly lost` son 0).

---

## 5. Hallazgos corregidos durante la certificación

La instrumentación demostró estar activa: la primera ejecución **abortó** con
`AddressSanitizer: stack-buffer-overflow` + `runtime error: index 256 out of
bounds` en `tests/test_biquad_reference.cpp:282`. Esto confirma que el XML por
sí solo no prueba la instrumentación; la salida de consola sí.

**Corrección aplicada** (`tests/test_biquad_reference.cpp`): cuando ninguna
muestra cruza la tolerancia, `N*` queda en `kReferenceLen` (256) y el bloque de
diagnóstico indexaba `output[256]` / `kReference[256]`, un arreglo de 256
elementos. El bloque ahora solo se imprime si existe un punto de cruce real;
si no, informa el error acumulado total. La aserción de la prueba no cambió.

Contexto previo de la suite (corregido antes de esta certificación, sin lo cual
la suite no estaría verde):

- `tests/test_biquad_reference.cpp`: signos de `kA1`/`kA2` alineados con la
  convención del repositorio (`y[n] = w[n] − a1·y[n−1] − a2·y[n−2]`).
- `src/dsp/equalizer.cpp`: `set_band_gain_db()` ignoraba mal los no finitos
  (`std::clamp` propaga NaN); ahora los descarta como `delay_line` y
  `hum_filter`.

---

## 6. Evidencia

| Archivo | Contenido |
|---|---|
| `results/tests-asan.xml` | 195 casos, 0 fallos, 1 deshabilitado (salida de la corrida ASan/UBSan/LSan) |
| `results/valgrind-test_pds.log` | Resumen completo de memcheck (LEAK SUMMARY y ERROR SUMMARY) |

Ambos archivos quedan fuera de control de versiones: `.gitignore` ya incluye
`results/`. El build instrumentado `builddir-asan/` tampoco está versionado
(aparecerá como *untracked* en `git status`).

---

## 7. Reproducción

Desde la raíz del repositorio, con `builddir` ya configurado:

```bash
# 1) Sanitizers
meson setup builddir-asan --buildtype=debug -Db_sanitize=address,undefined -Db_lundef=false
meson compile -C builddir-asan test_pds
ASAN_OPTIONS=detect_leaks=1:halt_on_error=1 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
./builddir-asan/test_pds --gtest_output=xml:results/tests-asan.xml

# 2) Valgrind (build normal; ASan y Valgrind son incompatibles)
meson compile -C builddir
valgrind --leak-check=full --show-leak-kinds=all --track-origins=yes \
         --error-exitcode=1 --log-file=results/valgrind-test_pds.log \
         ./builddir/test_pds
```

Criterio de aceptación: código de salida 0 en ambas corridas, ningún mensaje
`ERROR:` / `runtime error` / `detected memory leaks` en consola y
`definitely lost: 0 bytes` en el resumen de Valgrind.

---

## 8. Limitaciones

- **`pds_lab` (GUI) no se ejecutó bajo sanitizadores**: la validación es
  headless y la GUI requiere sesión gráfica con PipeWire. El binario sí
  compila en ambos builds.
- **Los benchmarks** (`bm_dsp`, `bm_pitch_detector`, `bm_tone_synth`) no
  forman parte de la suite de pruebas y no se corrieron bajo Valgrind.
- **ThreadSanitizer no se ejecutó**: las suites son monohilo (los hilos los
  crea la GUI, fuera de la suite); sin cobertura útil, y TSan no aporta
  verificación de fugas.
- **1 prueba deshabilitada** (`PitchDetectorDiagnostics.DISABLED_ExportNoisyWindows`)
  escribe CSVs de diagnóstico y queda fuera por diseño.
- Valgrind acelera la corrida ~10× respecto a la nativa en este caso; una
  corrida con `--gen-suppressions` no fue necesaria porque no hubo hallazgos.
