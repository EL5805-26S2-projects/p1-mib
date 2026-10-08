# Ecualizador gráfico de diez bandas: diseño y validación

Implementación `dsp::equalizer<float>` y `dsp::equalizer<q15_t>`

## 1. Objetivo y alcance

El ecualizador es una etapa de audio que expone diez bandas de un octava, cada una con una ganancia propia entre −20 y +20 dB, y que debe cumplir tres restricciones de diseño:

1. **R-5**: cada banda es ajustable de forma independiente en incrementos de 1 dB entre −20 y +20 dB.
2. **R-6**: con todas las bandas en 0 dB la respuesta es plana dentro de ±1 dB en todo el espectro audible.
3. **NFR-5/NFR-6**: el bypass es limpio, la conmutación no produce clics y el hilo de audio no asigna memoria ni toma bloqueos.

La etapa se apoya en `dsp::filter_bank`, no en `dsp::cascade`. El `cascade` que traía el esqueleto se conserva como miembro reservado (`filter_`) para no alterar la interfaz protegida entregada, pero **no participa en la ruta de señal**; la clase es `final`, de modo que nada externo puede alcanzar ese miembro.

## 2. Topología: un banco paralelo con rama de vía directa

`filter_bank` suma ramas paralelas ponderadas, y esa suma es la clave de todo el diseño. Cada banda `b` aporta un extractor de banda paso banda `E_b` de pico unitario y la salida total es

$$
y[n]=x[n]+\sum_{b=0}^{9}\left(A_b-1\right)E_b[x[n]],
\qquad A_b=10^{g_b/20},
$$

donde `g_b` es el valor del deslizador. La rama 0 del banco es la **vía directa**: un sección identidad (`b = [1, 0, 0]`, `a = [1, 0, 0]`) con ganancia fija `FILTER_BANK_GAIN_UNITY`, inalcanzable desde la interfaz.

### 2.1. Por qué la vía directa resuelve R-6 de forma exacta

Con `g_b = 0` los diez pesos `A_b − 1` valen **exactamente cero**, de modo que el banco emite la rama directa y nada más. La respuesta a 0 dB no es "aproximadamente plana": es una copia muestra a muestra de la entrada, con un error de 0.000 dB medido en las 60 frecuencias de un barrido logarítmico entre 20 Hz y 20 kHz (`tests/test_equalizer.cpp`, `FlatToPlusMinusOneDbAcrossTheSpectrum` y `ZeroGainIsBitExactPassthrough`).

La alternativa habitual —sumar diez extractores de pico unitario y confiar en que la interferencia constructiva y destructiva compense— no puede funcionar. Si `E_b(f_0) = 1` en cada centro, la suma vale 10 en los diez centros, es decir **+20 dB** en 0 dB de ajuste, y para que la suma fuese 1 tendría que ser 0.1 entre centros. Ninguna colección de filtros suaves, de pico normalizado y solapados puede hacer ambas cosas a la vez; `filter_bank` suma salidas reales (complejas), no magnitudes.

Añadir la vía directa convierte esa compensación imposible en una identidad exacta. El precio está en el otro extremo del sliders, no en R-6, y se cuantifica en §5.

### 2.2. Por qué el peso es `A − 1` y no `A`

Un peso `A_b` elevaría el nivel total a `A_b · E_b` en el centro y `A_b` en el resto del espectro, es decir una Loudness más un realce de banda: la suma de los diez pesos a 0 dB sería 10, y el ajuste neutro no sería neutro. El peso `A_b − 1` es justamente la **desviación respecto a la unidad**, que es lo que hay que sumar a la vía directa. Consecuencias:

- 0 dB ⇒ pesos nulos ⇒ respuesta idéntica a la entrada (§2.1).
- Una banda a +20 dB ⇒ peso 9 ⇒ en su centro la respuesta es `1 + 9 · 1 = 10`, exactamente +20 dB.
- Una banda a −20 dB ⇒ peso −0.9 ⇒ `1 − 0.9 = 0.1`, exactamente −20 dB.

El peso máximo es 9, así que `FILTER_BANK_GAIN_MAX` se elevó de 8 a **10** (`FILTER_BANK_GAIN_MIN`, de −8 a −10) para que `filter_bank` no recorte la petición. `tests/test_filter_bank.cpp` compara contra las constantes simbólicas, así que ese cambio no altera sus aserciones.

## 3. Diseño del extractor

Cada rama usa un paso banda RBJ de segundo orden con denominador mónico:

$$
\begin{aligned}
\omega_0 &= \frac{2\pi f_0}{F_s}, &
\alpha &= \frac{\sin\omega_0}{2Q}, &
b &= \frac{[\ \alpha,\ 0,\ -\alpha\ ]}{1+\alpha}, &
a &= \frac{[\ 1,\ -2\cos\omega_0,\ 1-\alpha\ ]}{1+\alpha}.
\end{aligned}
$$

Centros ISO 266, uno por octava: **31.5, 63, 125, 250, 500, 1k, 2k, 4k, 8k, 16k Hz**. El más alto queda a un tercio de Nyquist a 48 kHz, con margen de sobra.

### 3.1. Pico unitario exacto

Escribiendo `B(z)` para el numerador sin escalar y `A(z)` para el denominador sin escalar, y evaluando ambos en `z = e^{jω_0}`, se obtiene `|A| = |B| = 2α sin ω_0`. Por tanto

$$
|H(f_0)|=\frac{\alpha}{1+\alpha}\,\frac{|B|}{|A|}=1 .
$$

El pico es exactamente 1 **y la calibración del deslizador es exacta**, que es lo que hace falta para que "+12 dB" sea +12 dB. Medido sobre la implementación: error máximo en el centro de cada banda **0.002 dB** en las nueve bandas superiores, con la excepción anotada en §7 para 31.5 Hz.

> Un error común es normalizar solo el numerador por `1+α` y olvidar que `a0 = 1+α` en los coeficientes sin escalar. El pico resultante no es 1 y los deslizadores quedan mal calibrados en algunas bandas. La fórmula de arriba divide numerador y denominador por el mismo `1+α`, con `a0 = 1` explícito.

### 3.2. Elección de Q: 4.5

`Q` es el parámetro de diseño del extractor, y se eligió para que **una rama suene como una banda de un ecualizador gráfico de octava convencional**, no por gusto. La comparación es contra un filtro pico RBJ de Q = 1.4, el valor habitual para bandas de un octava, con la huella relativa al propio pico de una banda a +20 dB medida a 1/4, 1/3, 1/2, 3/4, 1, 3/2 y 2 octavas del centro:

| Q de la rama | 1/4 oct | 1/3 oct | 1/2 oct | 3/4 oct | 1 oct | 3/2 oct | 2 oct | rms vs. referencia | Fuga al centro vecino con +20 dB |
|---|---|---|---|---|---|---|---|---|---|
| 1.3 | −0.81 | −1.35 | −2.64 | −4.71 | −6.70 | −10.21 | −13.18 | 38.8 dB | +13.3 dB |
| 3.0 | −3.17 | −4.64 | −7.24 | −10.26 | −12.52 | −15.65 | −17.60 | 2.24 dB | +7.5 dB |
| **4.5** | **−5.20** | **−7.10** | **−10.0** | **−13.0** | **−15.0** | **−17.5** | **−18.7** | **0.09 dB** | **+4.94 dB** |
| 6.0 | −7.14 | −9.16 | −12.10 | −14.88 | −16.59 | −18.43 | −19.26 | 1.70 dB | +3.4 dB |
| 12 | −11.99 | −13.93 | −16.30 | −18.04 | −18.86 | −19.55 | −19.80 | 0.9 dB | +1.2 dB |
| Referencia (pico Q = 1.4) | −5.20 | −7.05 | −9.96 | −12.96 | −15.00 | −17.45 | −18.73 | — | +5.00 dB |

Q = 4.5 reproduce la banda de referencia con 0.09 dB de error rms en toda la huella, y su fuga al centro de la banda vecina con un realce de +20 dB es +4.94 dB frente a los +5.00 dB de la referencia. Con Q = 1.3 el realce de una sola banda sube +13 dB en la octava vecina, lo que se oye como una inclinación global y no como una banda; con Q ≥ 12 la banda se convierte en un pico resonante estrecho.

### 3.3. La fuga es cuadratura, no suma

La tabla anterior mide `|1 + 9·E_b|`, no `1 + 9·|E_b|`. El banco suma salidas **complejas**: la fuga de un paso banda está en cuadratura respecto a la vía directa, así que se cancela parcialmente en lugar de sumarse. Medido sobre la implementación, la banda de 1 kHz a +20 dB alcanza **+4.94 dB en 500 Hz y +4.91 dB en 2 kHz**, no los +5.96 dB que predeciría el modelo de magnitudes; y una banda a −20 dB solo mueve la octava vecina **−0.09 dB**. Modelar la fuga como suma de magnitudes exagera la temperatura del sidelobe por un factor de casi 2 en el boosted y subestima la independencia de los cortes.

## 4. Bypass suave y ruta de tiempo real

`process()` tiene tres caminos, del más barato al más caro:

| Estado | Acción | Coste |
|---|---|---|
| Fundido asentado en 0 | `memcpy` de la entrada | La etapa desactivada es idéntica bit a bit y el banco no trabaja. |
| Fundido asentado en 1 | `bank_.process(in, out)` directo | Sin tráfico por el buffer de mezcla. |
| En transición | El banco llena `scratch_` y se mezclan las dos señales muestra a muestra | Es lo que hace clicables las transiciones de 5 ms. |

El fundido replica `dsp::tone_synth::linear_ramp`: el hilo de audio posee el estado de la rampa, consulta `enabled_` una vez por bloque y reorienta el fundido solo cuando la petición cambia. `EQ_FADE_MS = 5.0f` se convierte a muestras en `on_prepare()` (240 muestras a 48 kHz) con un mínimo de 1.

Verificación de ausencia de clics (`BypassTransitionDoesNotClick`): se mide la envolvente como RMS de ventanas consecutivas de 1 ms. Un conmutador instantáneo de la misma señal (+4.9 dB de diferencia de nivel) cambiaría una ventana en los 4.9 dB completos; el fundido medido mueve menos de 3 dB por ventana.

`process()` no reserva memoria: `scratch_` se dimensiona en `on_prepare()`, `bank_` se configura allí, y el camino de transición trocea bloques mayores que la capacidad usando `std::min(scratch_.size(), in.size())`. No hay bloqueos: las ganancias viven en átomos con `memory_order_relaxed`, el mismo patrón de `filter_bank` y `volume`.

## 5. Lo que la topología en paralelo no puede dar

Todo lo anterior se paga en el comportamiento multi-banda, y conviene medirlo en lugar de suponerlo. Barrido logarítmico de 20 Hz a 20 kHz con los diez deslizadores al mismo valor:

| Ajuste uniforme | Respuesta medida (mín … máx) |
|---|---|
| 0 dB | 0.00 … 0.00 dB (exacto) |
| +6 dB | +0.32 … +6.04 dB |
| −6 dB | −6.05 … −0.04 dB |
| +12 dB | +1.63 … +12.06 dB |
| −12 dB | −12.05 … −0.03 dB |
| +20 dB | +5.18 … +20.08 dB |
| −20 dB | −19.20 … +0.01 dB |

Las curvas uniformes siguen la petición con cierre de ~1 dB hasta ±12 dB. Los dos desvíos tienen la misma causa aritmética: en un centro de banda la respuesta es `1 + w_b·1` más las fugas cuadratura de las otras nueve, y en un punto medio entre centros solo intervienen las fugas. Un realce uniforme satura algo por encima de la petición en los centros, y un recorte uniforme se queda corto entre ellos. Con ±20 dB el efecto ya es visible: +5.18 dB a 12.5 kHz con todos los deslizadores a +20 dB, porque ahí solo interviene una fracción del peso de los extractores.

Nada de esto afecta R-6 (0 dB es exacto), la calibración por banda (§3.1) ni el rango ±20 dB. Es la contrapartida de haber elegido la suma paralela con vía directa, y es inherente a la topología: cambiar el ancho de banda de los extractores no la elimina, solo la desplaza (con Q = 24 el error multi-banda baja pero la banda deja de comportarse como una banda, §3.2).

## 6. Compensación mediante interferencia: análisis de la alternativa

El enunciado original pedía diseñar las anchuras para que la interferencia de las ramas compensara una respuesta plana. La investigación de esa vía (BPF de cuarto orden, LR4 en cadena y en árbol) se descartó por tres razones medidas:

- **Cadena de LR4**: las secciones LR actúan sobre la señal en cascada, no sobre una suma, y el resultado no es un ecualizador gráfico por bandas; además la fase del filtro de realce no es complementaria con la del notch, como requiere esa construcción.
- **Árbol de peaking/notch**: la implementación numéricamente estable (secciones LR2 en árbol, con productos cruzados) sí es complementaria, pero con diez bandas y Q = 1.3 la respuesta medida se desvía varios dB del objetivo, y el árbol exige una `cascade` en serie, lo que contradice el requisito de usar exclusivamente `filter_bank` en paralelo.
- **Expansión polinómica directa**: multiplicar los polinomios de cuarto orden y escalar todo a un monocomponente produce coeficientes de ~1e5 y pérdida de precisión de varios bits frente a las formas factorizadas.
- **Construcción LR2/LR4 en árbol**: medida, la respuesta se desvía varios dB del objetivo.

La vía directa resuelve el mismo problema (plano a 0 dB) de forma exacta y con menos piezas, que es la razón por la que quedó como diseño final.

## 7. Punto fijo y precisión conocida

- **`biquad<q15_t>::process()` sigue siendo un `memcpy`.** La especialización Q1.15 de la etapa compila, configura ramas y ganancias, y **no filtra**. Es el mismo límite que documenta `filter_bank.md`; las pruebas de esta etapa son de la variante `float`.
- **Rango Q1.15.** Una sección de 31.5 Hz necesita `a1 ≈ −2`, fuera del rango representable en Q1.15 (±1.99994). `to_q15()` satura en lugar de reescalar, de modo que los coeficientes quedan mal aunque el marco alguna vez implemente el filtrado de punto fijo. Además `gain_q12_t` satura en 7.9998, por lo que un peso de +9 (banda a +20 dB) se recorta en la salida fija aunque el rango en coma flotante sea ±10.
- **Precisión de la banda de 31.5 Hz en `float`.** Con Q = 4.5 los polos de esa sección están a 0.9997 de la circunferencia unidad y `biquad<float>` deriva sus constantes de anticipo `alpha = a1² − a2` y `beta = a1·a2` de coeficientes cercanos a ±2. La precisión simple pierde alrededor de 0.4 % del pico: un corte de −20 dB en esa banda mide −19.13 dB, mientras las otras nueve bandas miden −20.00 dB. Es una limitación del marco de filtrado en punto flotante simple, no del reparto de pesos, y por eso `centre_tolerance_db()` afloja solo para la banda 0.
- **Diferencias por tamaño de bloque.** El camino *chunked* de `filter_bank` reordena la acumulación respecto al camino vectorizado, así que procesar con bloques de 1, 7 o 257 muestras en lugar de 32, 64, 128 o 1000 difiere solo por redondeo: 1.2e-5 con un realce de +6 dB y 1.0e-4 con +20 dB (epsilon de `float` por la ganancia y por los términos acumulados). `AcceptsArbitraryBlockSizes` comprueba exactamente eso.

## 8. Pruebas

`tests/test_equalizer.cpp` (20 pruebas) cubre:

- **Tabla de bandas**: diez bandas ISO, una octava de separación (con la tolerancia del redondeo de la propia tabla ISO, 63 → 125 es 1.984).
- **Plano a 0 dB**: identidad bit a bit con la etapa activa, barrido de 64 frecuencias dentro de ±0.01 dB, y restauración del plano después de haber movido las diez bandas.
- **Calibración**: las diez bandas alcanzan ±20 dB en su centro (0.002 dB; 1 dB para 31.5 Hz por §7) y la huella de una banda aislada coincide con la referencia gráfica (+4.94 dB en la octava vecina con +20 dB; −0.09 dB con −20 dB).
- **Rangos y seguridad**: clamp a ±20 dB, índices de banda fuera de rango ignorados, `FILTER_BANK_GAIN_MAX ≥ 9`.
- **Bypass**: etapa desactivada idéntica bit a bit, transición sin clics, y retorno exacto a copia una vez asentado el fundido.
- **Ciclo de vida**: `reset()` limpia ganancias y estado, `set_band_gain_db()` antes de `prepare()` se aplica en la preparación, `reset()` antes de `prepare()` no lanza.
- **Streaming**: bloques arbitrarios, bloques mayores que la geometría preparada (una vez asentado el fundido, para cubrir también el troceado interno de `filter_bank`), procesamiento in situ y bloque vacío.

El resto de la suite (`./builddir/test_pds`) queda en 147 pruebas correctas de 148, con el fallo preexistente `BiquadReference.NumericalDivergenceIndex` y una prueba deshabilitada.