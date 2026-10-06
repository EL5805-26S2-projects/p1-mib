# Filtro de zumbido de red (50/60 Hz): diseño y validación

Implementación `dsp::hum_filter<float>`

## 1. Objetivo y alcance

El módulo atenda el zumbido de la red eléctrica (fundamental de 50 o 60 Hz y sus primeros cinco armónicos) con un rechazo de al menos 40 dB, dejando intacto el resto del espectro. Se ejecuta en el dominio del tiempo con estado de tamaño constante, admite una conexión/desconexión sin chasquidos y puede reconfigurarse en tiempo real desde la GUI sin bloquear el hilo de audio.

La implementación funcional opera con muestras `float` (coeficientes y estado en precisión sencilla). La especialización `q15_t` conserva la interfaz de `audio_processor` pero copia la entrada a la salida: implementar las trampas en Q1.15 exigiría coeficientes con magnitud cercana a 2 (solo `[-1,1)`), fuera del formato, y queda fuera del alcance de esta entrega.

## 2. Por qué esta topología

### 2.1. El peine rechaza música, no solo zumbido

El pelele más sencillo, la caja de biquads en cascada, no es la opción elegida. Tampoco lo es el filtro peine: sus nulos aparecen periódicamente cada `fs/D` muestras. Para alcanzar 40 dB en todos ellos la realimentación debe acercarse a uno, y entonces el peine rechaza además los múltiplos de 50/60 Hz que no pertenecen al zumbido (350, 400, 450 Hz…) — es decir, notas reales. Su frecuencia de nulos queda cuantizada a `fs/D`, de modo que en frecuencias de muestreo no divisoras de 50/60 Hz los nulos se desplazan y pierden rechazo exactamente donde se necesita.

La alternativa elegida es una **cascada de trampas de segundo orden**, una por armónico `k = 1..5` en `k·f0`. Cada trampa colocada exactamente sobre un armónico no interfiere con ningún otro punto del espectro: cumple el requisito de transparencia (FR-16) por construcción.

### 2.2. El suelo de la forma directa: −34 dB

La transferencia de una trampa de segundo orden (diseño RBJ) es:

$$
H(z)=\frac{1-2\cos(\omega_0)z^{-1}+z^{-2}}
{1+\alpha-2\cos(\omega_0)z^{-1}+(1-\alpha)z^{-2}},
\qquad
\alpha=\frac{\sin(\omega_0)}{2Q},
$$

con $\omega_0 = 2\pi f_0/f_s$. En el nulo, el numerador se anula restando tres términos de magnitud próxima a uno. Evaluado en `float`, cada término arrastra un error relativo del orden de $2^{-24}$, y la cancelación amplifica ese error por el cociente $2^{-24}/(2-2\cos\omega_0)$. Medido con un DFT coherente sobre 2 s, la forma directa de `dsp::biquad` deja el nulo en solo **−34 dB**: insuficiente para el requisito de 40 dB. Cascadear trampas idénticas (`N=1..6`) no mejora la profundidad: el nulo ya está limitado por el redondeo, no por la selectividad.

### 2.3. Reordenar el numerador, no cambiar de precisión

La realización utilizada conserva la misma $H(z)$ pero evalúa el numerador como diferencia de entradas:

$$
w[n]=\big((x[n]-x[n-1])-(x[n-1]-x[n-2])+g\,x[n-1]\big)\,(1+\alpha)^{-1},
$$

con $g = 2-2\cos\omega_0 = 4\sin^2(\omega_0/2)$. La igualdad

$$
(x[n]-x[n-1])-(x[n-1]-x[n-2])+gx[n-1]
=x[n]+\big(g-2\big)x[n-1]+x[n-2]
$$

y el hecho de que $g-2 = -2\cos\omega_0$ muestran que es exactamente la misma operación algebraica que el numerador de la sección 2.2, solo que agrupada de otra forma. Cada resta es entre números muy próximos; el lema de Sterbenz garantiza que la resta de dos `float` dentro de un factor 2 es **exacta** en punto flotante binario. El término dominante del numerador pasa a ser $gx[n-1]$ (no se cancela) y el error de redondeo del numerador ya no se amplifica.

Con esta reordenación el nulo medido cae de −34 dB a unos **−120 dB** en segundo orden de `float`: el suelo lo fija el ruido de la realimentación, no el numerador. A 44.1/48/96/192 kHz y para los cinco armónicos el resultado se mantiene en ese rango (sección 7).

## 3. El ancho de banda como único parámetro de ajuste

### 3.1. Constante en Hz, Q por sección

Todas las trampas comparten el mismo ancho de banda de −3 dB `BW` (en Hz). Entonces cada sección tiene

$$
Q_k=\frac{k f_0}{BW}.
$$

Con la aproximación de ángulo pequeño, $\alpha_k \approx \pi BW/f_s$: el factor de amortiguamiento de las cinco trampas es idéntico y no depende del armónico. Esto significa que **la profundidad del nulo y su velocidad de agrupamiento no cambian al mover el deslizador de ancho de banda**; lo que cambia es cuánto rechazo hay en las bandas alrededor de cada armónico (sección 7.2). Es el parámetro natural: el ancho de banda absoluto acompaña a la derivación de la red, que es proporcional (un 1 % de deriva en 50 Hz desplaza el quinto armónico 0,5 Hz y el nulo, 0,5 Hz).

El rango público es `[1,20]` Hz con valor por defecto 2 Hz.

### 3.2. El transitorio: por qué medir no es inmediato

El escalón de la respuesta al impulso de cada trampa decrece con constante de tiempo

$$
\tau \approx \frac{1}{\pi\,BW},
$$

que vale 159 ms con el ancho de banda por defecto y 318 ms en el extremo estrecho de 1 Hz. Un DFT realizado antes de que el transitorio decaiga mide el **rechazo del transitorio**, no el del nulo: esto es una propiedad de la medición, no una limitación del filtro. Las pruebas de la sección 7 eligen ventanas coherentes suficientemente largas y así evitan confundir ambos.

## 4. Bypass sin chasquidos

La salida es una mezcla continua entre la señal seca y la salida de la cascada:

$$
y[n]=x[n]+g[n]\big(w[n]-x[n]\big),\qquad 0\le g\le1,
$$

donde $g[n]$ sigue una rampa lineal entre bloques de `HUM_FILTER_TRANSITION_SECONDS = 20 ms`. Los extremos son exactos en el sentido bit a bit: con $g=0$ la salida es la entrada sin tocar, y con $g=1$ es la salida de la cascada sin tocar. La rampa de 20 ms evita el escalón que produciría conmutar el filtro a mitad de un bloque.

Mientras $g$ vale exactamente 0 la cascada no se ejecuta; la etapa no gasta CPU durante el bypass. Al rearmarla, los resonadores empiezan desde su estado inicial y la propia rampa cubre tanto ese transitorio de agrupamiento como la conmutación (los primeros milisegundos contribuyen a la mezcla con peso $1/L$ del orden de $10^{-3}$).

Al cambiar la frecuencia objetivo o el ancho de banda a mitad del flujo, los coeficientes se recalculan en el siguiente bloque y se descarta el estado de las secciones. Es un cambio abrupto en el dominio de la frecuencia (sin rampa de parámetros), pero el audio no se interrumpe: esto es una mejora posible en el futuro y no un requisito violado.

## 5. Hilo-seguridad y streaming

La GUI y el hilo de audio intercambian parámetros mediante valores atómicos:

| Control | Atómico | Efecto |
|---|---|---|
| Habilitación | `enabled_` (`bool`) | Objetivo de la rampa de mezcla. |
| Frecuencia de red | `target_hz_` (`float`) | Recalcula las cinco trampas en el siguiente bloque. |
| Ancho de banda | `bandwidth_hz_` (`float`) | Recalcula las cinco trampas en el siguiente bloque. |

Además hay un contador de revisión `revision_`. En la cabecera de `process()`, el hilo de audio compara la revisión consumida con la solicitada y, si difiere (o si cambió `sample_rate()`), recalcula los coeficientes **allí mismo**, sin mutex, sin asignaciones y sin operaciones bloqueantes (CON-11). Los coeficientes nunca se comparten entre hilos: pertenecen al estado del hilo de audio.

Las secciones que quedan fuera de rango se manejan con una propiedad de prefijo: como los armónicos crecen con `k`, en cuanto `k·f0` alcanza `HUM_FILTER_MAX_NOTCH_RATIO = 0.45` veces la frecuencia de Nyquist, tanto ese armónico como los siguientes se omiten y `active_notches()` devuelve el número de trampas realmente colocadas. En todas las frecuencias de muestreo normales se colocan las cinco.

## 6. Organización y flujo

| Elemento | Responsabilidad |
|---|---|
| `hum_filter<float>` | Etapa `audio_processor`: parámetros, revisión, rampa y coordinación. |
| `notch_section` | Una trampa de segundo orden con el numerador reordenado (sección 2.3). |
| `gain_ramp` | Rampa lineal seca/filtrada con estado persistente entre bloques. |
| `refresh_configuration()` | Recalcula coeficientes y `active_notches_` al detectar un cambio de control o de `sample_rate()`. |
| `filter_block()` | Recorre el bloque aplicando la cascada y la mezcla rampeada. |
| `q15_t` | Instanciación passthrough explícita, siguiendo el precedente de `dsp::tone_synth`. |

```mermaid
flowchart TD
    A["process: bloque de entrada"] --> B{"revision o sample_rate cambiaron?"}
    B -- "Sí" --> C["refresh_configuration: recalcular trampas"]
    C --> D
    B -- "No" --> D["fijar objetivo de la rampa (enabled?" 1 : 0)"]
    D --> E{"rampa actual y objetivo en cero?"}
    E -- "Sí" --> F["copiar entrada exacta"]
    F --> Z["Finalizar"]
    E -- "No" --> G["por muestra: cascada + mezcla con rampa"]
    G --> Z
```

`main.cpp` coloca al filtro **inmediatamente después de la fuente y antes del ecualizador** por tres motivos:

1. El ecualizador puede ganar más de +10 dB en los graves; si el zumbido llega hasta él, la ganancia amplifica el residuo en lugar de eliminarlo.
2. La línea de retardo almacena el zumbido en sus taps y lo reemite; filtrar después dejaría la interferencia en el eco.
3. El detector de tono mide la fundamental de su entrada; un componente fuerte de 50/60 Hz arrastra la estimación lejos de la nota.

## 7. Validación y resultados

### 7.1. Profundidad del nulo

Las pruebas construyen un **filtro nuevo por medición**, alimentan un seno coherente de amplitud 0,5 durante $T$ segundos exactos y calculan la DFT sobre la segunda mitad: reutilizar un filtro entre frecuencias distintas arrastra el estado de los resonadores y falsea la medición. El resultado se reporta como:

$$
20\log_{10}\frac{2\,|\sum y[n]e^{-j2\pi f_p n/f_s}|}{N},
$$

frente a un tono de prueba en `f_p`.

Profundidad del nulo medida a cada armónico con `BW = 2 Hz` y ventana de 4 s (los cinco armónicos de 50 y 60 Hz dan valores prácticamente idénticos):

| `f_s` (Hz) | 44 100 | 48 000 | 96 000 | 192 000 |
|---:|---:|---:|---:|---:|
| Nulo (dB) | −121.5 | −121.8 | −121.9 | −120.4 |

Con ventana de 2 s (la del conjunto de pruebas) el valor observado es ≈ −71 dB en todas las tasas; la diferencia es el transitorio de agrupamiento, no una pérdida de rechazo. En todos los casos el margen sobre los 40 dB exigidos supera los 30 dB y suele acercarse a 80 dB.

### 7.2. Selectividad y tolerancia a la deriva

El nulo es estrecho: el rechazo de un armónico desintonizado decrece al alejarse del centro. Medido en el quinto armónico (250 Hz, `f_s = 48 kHz`):

| Desvío (Hz) | BW = 1 | BW = 2 | BW = 5 | BW = 10 | BW = 20 |
|---:|---:|---:|---:|---:|---:|
| 0,0 | −110 | −117 | −122 | −128 | −135 |
| 0,1 | −14 | −20 | −28 | −34 | −40 |
| 0,2 | −9 | −14 | −22 | −28 | −34 |
| 0,5 | −3 | −7 | −14 | −20 | −26 |
| 1,0 | −1 | −3 | −9 | −14 | −20 |

La tabla cuantifica el compromiso que expone el deslizador de la GUI: un ancho de banda amplio tolera una red que deriva (±0,1 a ±0,2 Hz típicos), pero ensucia los graves; uno estrecho es transparente si la red está en la frecuencia nominal. Las pruebas verifican que ensanchar `BW` **no desplaza el nulo**, solo profundiza el rechazo de las bandas vecinas.

### 7.3. Transparencia

Con `BW = 2 Hz`, tonos de 440, 1000 y 5000 Hz no experimentan atenuación apreciable (≤ 0,01 dB en la medición; la prueba admite 0,3 dB). Con el extremo ancho de 20 Hz la coloración aparece en los graves: −7,4 dB a 55 Hz, −3,6 dB a 60 Hz, −3,7 dB a 110 Hz y −0,3 dB a 300 Hz, lo que justifica que el valor por defecto sea 2 Hz.

### 7.4. Pruebas automatizadas

El conjunto `test_hum_filter.cpp` registra **20 pruebas aprobadas**:

- ciclo de vida, rechazo de geometría nula y valores por defecto;
- acotación y rechazo de valores no finitos en frecuencia y ancho de banda;
- bypass exacto bit a bit (incluido el regreso al bypass tras la rampa);
- procesamiento sobre el mismo buffer, sin corromper la entrada;
- rechazo ≥ 40 dB en los cinco armónicos de 50 y 60 Hz en 44 100, 48 000, 96 000 y 192 000 Hz;
- rechazo ≥ 40 dB en todo el rango de ancho de banda `[1,20]` Hz;
- selectividad: ensanchar las trampas no mueve el nulo;
- guarda de Nyquist (`active_notches()` con `f_s = 1 kHz`);
- transparencia para tonos musicales y paso de DC/ silencio;
- conmutación habilitar/deshabilitar sin escalones, forma y duración de la rampa (peso `1 − n/L`);
- sobrevivencia a cambios de parámetros a mitad del flujo;
- independencia del resultado respecto del tamaño de bloque;
- copia exacta Q15 y bloques vacíos ignorados.

### 7.5. Limitaciones y trabajo futuro

- El rechazo es máximo en la frecuencia nominal; la tabla 7.2 cuantifica la caída ante deriva de la red. Un seguimiento adaptativo de la frecuencia fundamental (por ejemplo, con el detector de tono) es una mejora natural.
- El cambio de parámetros a mitad del flujo es abrupto en frecuencia (no está rampeado); la rampa de 20 ms actual solo cubre la conmutación del bypass.
- La especialización Q15 es passthrough: implementar las trampas exigiría una reformulación de rango mayor que Q1.15 y saturación por etapa.
- La validación final requiere una comprobación auditiva de extremo a extremo desde la GUI, que las pruebas numéricas no sustituyen.