/**
 * @file test_hum_filter.cpp
 * @brief Pruebas del rechazo de zumbido de red mediante tonos coherentes.
 *
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <numbers>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "dsp/hum_filter.h"

namespace {

constexpr std::size_t BLOCK_SIZE = 256;
constexpr double AMPLITUDE = 0.5;
constexpr double TWO_PI = 2.0 * std::numbers::pi_v<double>;

/// Frecuencias de muestreo sobre las que se verifica el rechazo.
constexpr std::size_t SAMPLE_RATES[] = {44100, 48000, 96000, 192000};

std::size_t transition_samples(std::size_t sample_rate) {
  return std::max(
      std::size_t{1},
      static_cast<std::size_t>(std::ceil(dsp::HUM_FILTER_TRANSITION_SECONDS *
                                         static_cast<double>(sample_rate))));
}

/// Genera un tono coherente: `seconds` exactos, con `probe_hz` multiplo de
/// 1/seconds para que la segunda mitad de la senal contenga un numero entero de
/// ciclos y el DFT no tenga fuga por ventana.
std::vector<float> make_tone(std::size_t sample_rate, double probe_hz,
                             std::size_t samples) {
  std::vector<float> tone(samples);

  for (std::size_t n = 0; n < samples; ++n) {
    tone[n] = static_cast<float>(
        AMPLITUDE * std::sin(TWO_PI * probe_hz * static_cast<double>(n) /
                             static_cast<double>(sample_rate)));
  }

  return tone;
}

/**
 * @brief Mide la respuesta de la etapa en dB ante un tono coherente.
 *
 * Devuelve la ganancia de la senal medida en @p probe_hz respecto de la
 * amplitud de entrada.  Como @p probe_hz coincide con un armonico, el valor
 * es negativo y su magnitud es la profundidad del nulo; como @p probe_hz esta
 * lejos de los armonicos, es la atenuacion de la banda pasante.
 *
 * Cada llamada construye un filtro nuevo a proposito: reutilizar uno entre
 * frecuencias distintas arrastra el estado de los resonadores y falsea la
 * medicion.
 */
double measure_db(std::size_t sample_rate, float fundamental_hz,
                  float bandwidth_hz, double probe_hz, double seconds) {
  dsp::hum_filter<float> filter;
  filter.prepare(sample_rate, BLOCK_SIZE);
  filter.set_target_frequency(fundamental_hz);
  filter.set_bandwidth_hz(bandwidth_hz);
  filter.set_enabled(true);

  const auto total =
      static_cast<std::size_t>(static_cast<double>(sample_rate) * seconds);
  const std::size_t analysed = total / 2;

  const std::vector<float> input = make_tone(sample_rate, probe_hz, total);
  std::vector<float> output(total, 0.0f);

  for (std::size_t offset = 0; offset < total;) {
    const std::size_t count = std::min(BLOCK_SIZE, total - offset);

    filter.process(std::span<const float>(input).subspan(offset, count),
                   std::span<float>(output).subspan(offset, count));
    offset += count;
  }

  double re = 0.0;
  double im = 0.0;

  for (std::size_t n = total - analysed; n < total; ++n) {
    const double phase = TWO_PI * probe_hz * static_cast<double>(n) /
                         static_cast<double>(sample_rate);

    re += static_cast<double>(output[n]) * std::cos(phase);
    im -= static_cast<double>(output[n]) * std::sin(phase);
  }

  const double residual =
      2.0 * std::hypot(re, im) / static_cast<double>(analysed);

  return 20.0 * std::log10(residual / AMPLITUDE);
}

/// Mayor salto entre muestras consecutivas: la medida de un chasquido.
double max_step(std::span<const float> signal) {
  double worst = 0.0;

  for (std::size_t n = 1; n < signal.size(); ++n) {
    worst = std::max(worst,
                     std::abs(static_cast<double>(signal[n] - signal[n - 1])));
  }

  return worst;
}

std::vector<float> run_blocks(dsp::hum_filter<float>& filter,
                              std::span<const float> input,
                              std::size_t block_size = BLOCK_SIZE) {
  std::vector<float> output(input.size(), 123.0f);

  for (std::size_t offset = 0; offset < input.size();) {
    const std::size_t count = std::min(block_size, input.size() - offset);

    filter.process(input.subspan(offset, count),
                   std::span<float>(output).subspan(offset, count));
    offset += count;
  }

  return output;
}

}  // namespace

// ---------------------------------------------------------------------------
// Ciclo de vida y controles
// ---------------------------------------------------------------------------

TEST(HumFilterLifecycle, StartsDisabledWithDocumentedDefaults) {
  dsp::hum_filter<float> filter;

  EXPECT_FALSE(filter.is_enabled());
  EXPECT_FLOAT_EQ(filter.get_target_frequency(), dsp::HUM_FILTER_DEFAULT_HZ);
  EXPECT_FLOAT_EQ(filter.get_bandwidth_hz(),
                  dsp::HUM_FILTER_DEFAULT_BANDWIDTH_HZ);

  filter.prepare(48000, BLOCK_SIZE);

  // Sin habilitar sigue siendo un passthrough exacto, bloque vacio o no.
  const std::vector<float> input(4096, 0.5f);
  const auto output = run_blocks(filter, input);

  EXPECT_EQ(
      std::memcmp(input.data(), output.data(), input.size() * sizeof(float)),
      0);
}

TEST(HumFilterLifecycle, RejectsZeroGeometry) {
  dsp::hum_filter<float> filter;

  EXPECT_THROW(filter.prepare(0, BLOCK_SIZE), std::invalid_argument);
  EXPECT_THROW(filter.prepare(48000, 0), std::invalid_argument);
}

TEST(HumFilterControls, ClampsFrequencyAndBandwidth) {
  dsp::hum_filter<float> filter;

  filter.set_target_frequency(10.0f);
  EXPECT_FLOAT_EQ(filter.get_target_frequency(), dsp::HUM_FILTER_MIN_HZ);

  filter.set_target_frequency(400.0f);
  EXPECT_FLOAT_EQ(filter.get_target_frequency(), dsp::HUM_FILTER_MAX_HZ);

  filter.set_bandwidth_hz(0.1f);
  EXPECT_FLOAT_EQ(filter.get_bandwidth_hz(), dsp::HUM_FILTER_MIN_BANDWIDTH_HZ);

  filter.set_bandwidth_hz(1000.0f);
  EXPECT_FLOAT_EQ(filter.get_bandwidth_hz(), dsp::HUM_FILTER_MAX_BANDWIDTH_HZ);
}

TEST(HumFilterControls, IgnoresNonfiniteRequests) {
  dsp::hum_filter<float> filter;

  filter.set_target_frequency(55.0f);
  filter.set_bandwidth_hz(3.0f);
  filter.set_target_frequency(std::numeric_limits<float>::quiet_NaN());
  filter.set_target_frequency(std::numeric_limits<float>::infinity());
  filter.set_bandwidth_hz(std::numeric_limits<float>::quiet_NaN());
  filter.set_bandwidth_hz(-std::numeric_limits<float>::infinity());

  EXPECT_FLOAT_EQ(filter.get_target_frequency(), 55.0f);
  EXPECT_FLOAT_EQ(filter.get_bandwidth_hz(), 3.0f);
}

// ---------------------------------------------------------------------------
// Bypass exacto
// ---------------------------------------------------------------------------

TEST(HumFilterBypass, DisabledStageCopiesSamplesExactly) {
  dsp::hum_filter<float> filter;
  filter.prepare(48000, BLOCK_SIZE);
  filter.set_target_frequency(50.0f);

  const std::vector<float> input{0.0f, -0.0f, 0.25f,  -0.75f,
                                 1.0f, -1.0f, 0.125f, 12345.0f};

  const auto output = run_blocks(filter, input);

  EXPECT_EQ(
      std::memcmp(input.data(), output.data(), input.size() * sizeof(float)),
      0);

  // Y vuelve a serlo despues de haber pasado por el filtro: al terminar la
  // rampa de vuelta la mezcla es exactamente 0.
  filter.set_enabled(true);
  run_blocks(filter, make_tone(48000, 440.0, 4800));
  filter.set_enabled(false);
  run_blocks(filter, make_tone(48000, 440.0, 4800));

  EXPECT_EQ(std::memcmp(input.data(), run_blocks(filter, input).data(),
                        input.size() * sizeof(float)),
            0);
}

TEST(HumFilterBypass, ProcessesInPlaceWithoutCorruptingInput) {
  dsp::hum_filter<float> filter;
  filter.prepare(48000, BLOCK_SIZE);
  filter.set_enabled(true);

  std::vector<float> buffer = make_tone(48000, 440.0, 8192);
  const std::vector<float> reference = buffer;

  filter.process(buffer, buffer);

  // La seccion quedo filtrada, luego el contenido cambio, pero sin dejar
  // muestras no finitas por delante.
  bool changed = false;
  for (std::size_t n = 0; n < buffer.size(); ++n) {
    EXPECT_FALSE(std::isnan(buffer[n]));
    changed = changed || (buffer[n] != reference[n]);
  }

  EXPECT_TRUE(changed);
}

TEST(HumFilterBypass, ProcessesInPlaceBitExactlyWhileBypassed) {
  dsp::hum_filter<float> filter;
  filter.prepare(48000, BLOCK_SIZE);

  std::vector<float> buffer = make_tone(48000, 440.0, 4096);
  const std::vector<float> reference = buffer;

  filter.process(buffer, buffer);

  EXPECT_EQ(std::memcmp(reference.data(), buffer.data(),
                        buffer.size() * sizeof(float)),
            0);
}

// ---------------------------------------------------------------------------
// Rechazo: el requisito central
// ---------------------------------------------------------------------------

TEST(HumFilterRejection, NullsExceedFortyDecibelsAtEveryHarmonic) {
  // 4 s de senal y se analiza la segunda mitad: con el ancho de banda por
  // defecto la constante de tiempo es 159 ms, asi que el transitorio de
  // agrupamiento ya ha decaido mas de 110 dB antes de empezar a medir.
  for (const std::size_t rate : SAMPLE_RATES) {
    for (const float fundamental :
         {dsp::HUM_FILTER_HZ_50, dsp::HUM_FILTER_HZ_60}) {
      for (std::size_t k = 1; k <= dsp::HUM_FILTER_HARMONICS; ++k) {
        const double harmonic =
            static_cast<double>(fundamental) * static_cast<double>(k);

        SCOPED_TRACE(::testing::Message()
                     << "rate=" << rate << ", fundamental=" << fundamental
                     << ", harmonic=" << harmonic);

        EXPECT_LE(
            measure_db(rate, fundamental, dsp::HUM_FILTER_DEFAULT_BANDWIDTH_HZ,
                       harmonic, 4.0),
            -40.0);
      }
    }
  }
}

TEST(HumFilterRejection, NullsHoldAcrossTheWholeBandwidthRange) {
  // Ventana de 6 s porque el extremo estrecho (1 Hz) tarda 318 ms en
  // agruparse y necesita mas margen para que la medicion no sea una medida
  // del transitorio en lugar del nulo.
  for (const float bandwidth :
       {dsp::HUM_FILTER_MIN_BANDWIDTH_HZ, dsp::HUM_FILTER_DEFAULT_BANDWIDTH_HZ,
        5.0f, dsp::HUM_FILTER_MAX_BANDWIDTH_HZ}) {
    for (const float fundamental :
         {dsp::HUM_FILTER_HZ_50, dsp::HUM_FILTER_HZ_60}) {
      for (std::size_t k = 1; k <= dsp::HUM_FILTER_HARMONICS; ++k) {
        const double harmonic =
            static_cast<double>(fundamental) * static_cast<double>(k);

        SCOPED_TRACE(::testing::Message() << "bandwidth=" << bandwidth
                                          << ", fundamental=" << fundamental
                                          << ", harmonic=" << harmonic);

        EXPECT_LE(measure_db(48000, fundamental, bandwidth, harmonic, 6.0),
                  -40.0);
      }
    }
  }
}

TEST(HumFilterRejection, WiderBandwidthRejectsADetunedHarmonicHarder) {
  // El ancho de banda no mueve el nulo: ensancharlo deepen el rechazo de un
  // armonico desafinado sin desplazarlo.  Esto fija el comportamiento que
  // espera la GUI al mover el deslizador de selectividad.
  const double wide =
      measure_db(48000, dsp::HUM_FILTER_HZ_50, 20.0f, 250.5, 6.0);
  const double narrow =
      measure_db(48000, dsp::HUM_FILTER_HZ_50, 1.0f, 250.5, 6.0);

  EXPECT_LT(wide, narrow);
  EXPECT_LT(wide, -20.0);
  EXPECT_GT(narrow, -12.0);
}

TEST(HumFilterRejection, NyquistGuardDropsHarmonicsTooCloseToFs) {
  // Con fs = 1 kHz el limite es 0.45 * 500 = 225 Hz, luego el quinto
  // armonico (250 Hz) queda fuera y solo se colocan cuatro trampas.
  dsp::hum_filter<float> filter;
  filter.prepare(1000, 64);
  filter.set_target_frequency(dsp::HUM_FILTER_HZ_50);

  EXPECT_EQ(filter.active_notches(), 4);

  dsp::hum_filter<float> normal;
  normal.prepare(48000, BLOCK_SIZE);

  EXPECT_EQ(normal.active_notches(), dsp::HUM_FILTER_HARMONICS);
}

// ---------------------------------------------------------------------------
// Transparencia de la banda pasante
// ---------------------------------------------------------------------------

TEST(HumFilterTransparency, LeavesMusicalTonesEssentiallyUntouched) {
  for (const float fundamental :
       {dsp::HUM_FILTER_HZ_50, dsp::HUM_FILTER_HZ_60}) {
    for (const double probe : {440.0, 1000.0, 5000.0}) {
      SCOPED_TRACE(::testing::Message()
                   << "fundamental=" << fundamental << ", probe=" << probe);

      const double gain_db = measure_db(
          48000, fundamental, dsp::HUM_FILTER_DEFAULT_BANDWIDTH_HZ, probe, 3.0);

      EXPECT_NEAR(gain_db, 0.0, 0.3);
    }
  }
}

TEST(HumFilterTransparency, DCAndSilencePassThrough) {
  dsp::hum_filter<float> filter;
  filter.prepare(48000, BLOCK_SIZE);
  filter.set_enabled(true);

  const std::vector<float> silence(4096, 0.0f);
  EXPECT_EQ(std::memcmp(silence.data(), run_blocks(filter, silence).data(),
                        silence.size() * sizeof(float)),
            0);

  filter.reset();

  // Un escalon de continua despierta el resonador de cada trampa, que suena a
  // 50..250 Hz y decae con constante de tiempo 1/(pi*BW) = 159 ms.  Por eso
  // la cola se mide tras varios de esos: el escalon no es un transitorio
  // instantaneo que pueda medirse a los 20 ms.
  const std::vector<float> dc(96000, 0.25f);  // 2 s
  const auto output = run_blocks(filter, dc);

  for (std::size_t n = output.size() - 12000; n < output.size(); ++n) {
    EXPECT_NEAR(output[n], 0.25f, 1.0e-3);
  }
}

// ---------------------------------------------------------------------------
// Conmutacion sin chasquidos
// ---------------------------------------------------------------------------

TEST(HumFilterSwitching, EnableAndDisableAreClickFree) {
  constexpr std::size_t rate = 48000;
  constexpr std::size_t block = 128;
  const std::vector<float> tone = make_tone(rate, 440.0, rate / 5);

  // Una senal identica sin conmutaciones marca el salto maximo legitimo: el
  // filtro solo puede empeorarlo, nunca mejorarlo.
  dsp::hum_filter<float> reference;
  reference.prepare(rate, BLOCK_SIZE);
  const double baseline = max_step(run_blocks(reference, tone));

  dsp::hum_filter<float> filter;
  filter.prepare(rate, BLOCK_SIZE);
  filter.set_target_frequency(dsp::HUM_FILTER_HZ_50);

  std::vector<float> output(tone.size(), 0.0f);

  for (std::size_t offset = 0; offset < tone.size(); offset += block) {
    // La GUI conmuta en medio del flujo, cada 40 ms y alternando.
    const std::size_t count = std::min(block, tone.size() - offset);
    const std::size_t elapsed = offset + count;

    if (elapsed % (rate / 25) == 0) {
      filter.set_enabled((elapsed / (rate / 25)) % 2 == 0);
    }

    filter.process(std::span<const float>(tone).subspan(offset, count),
                   std::span<float>(output).subspan(offset, count));
  }

  EXPECT_LE(max_step(output), baseline * 1.5 + 1.0e-6)
      << "baseline=" << baseline;
}

TEST(HumFilterSwitching, CrossfadesInsteadOfStepping) {
  constexpr std::size_t rate = 48000;
  const std::size_t length = transition_samples(rate);

  dsp::hum_filter<float> filter;
  filter.prepare(rate, BLOCK_SIZE);
  filter.set_target_frequency(dsp::HUM_FILTER_HZ_50);
  filter.set_enabled(true);

  // La conmutacion se mide al deshabilitar, con la etapa ya conectada: solo
  // entonces wet y dry estan muy separados y el peso de la mezcla es visible.
  // Se espera dos segundos para que la trampa de 50 Hz, cuya constante de
  // tiempo es del orden de 0.1 s, haya grouped del todo.
  const std::size_t settle = 2 * rate;
  const std::vector<float> hum = make_tone(rate, 50.0, settle + 2 * length);
  std::vector<float> output(hum.size(), 0.0f);

  for (std::size_t offset = 0; offset < hum.size(); offset += BLOCK_SIZE) {
    const std::size_t count = std::min(BLOCK_SIZE, hum.size() - offset);

    if (offset == settle) {
      filter.set_enabled(false);
    }

    filter.process(std::span<const float>(hum).subspan(offset, count),
                   std::span<float>(output).subspan(offset, count));
  }

  // Al deshabilitar, la mezcla baja de 1 a 0 a lo largo de la rampa.  La
  // medicion es la fraccion de la senal que todavia se rechaza, sample a
  // sample; se normaliza por |entrada| para no depender de la fase del seno y
  // se descartan las muestras que caen en un paso por cero.
  const auto wet_ratio = [&](std::size_t n) {
    const double dry = std::abs(static_cast<double>(hum[n]));

    if (dry < 0.01) {
      return -1.0;
    }

    return std::abs(static_cast<double>(output[n]) -
                    static_cast<double>(hum[n])) /
           dry;
  };

  const auto ratio_extremes = [&](std::size_t begin, std::size_t count) {
    std::pair<double, double> extremes{1.0, 0.0};

    for (std::size_t n = begin; n < begin + count; ++n) {
      const double value = wet_ratio(n);

      if (value < 0.0) {
        continue;
      }

      extremes.first = std::min(extremes.first, value);
      extremes.second = std::max(extremes.second, value);
    }

    return extremes;
  };

  // Antes de conmutar la etapa rechaza el zumbido por completo.
  EXPECT_NEAR(ratio_extremes(settle - length, length).second, 1.0, 1.0e-3);

  const auto ramping = ratio_extremes(settle, length);

  // La rampa arranca conectada y termina desconectada.  Las muestras extremas
  // quedan recortadas por el descarte de los pasos por cero, de ahi el 0.01.
  EXPECT_GT(ramping.second, 0.99);
  EXPECT_LT(ramping.first, 0.01);

  // Y su forma es lineal: en el primer medio ciclo util el peso vale
  // 1 - n/length, no 1 (escalon) ni 0.5 de un salto a la mitad.
  std::size_t probe = length / 2;

  while (wet_ratio(settle + probe) < 0.0) {
    ++probe;
  }

  EXPECT_LT(probe, length);
  EXPECT_NEAR(wet_ratio(settle + probe),
              1.0 - static_cast<double>(probe) / static_cast<double>(length),
              0.005);

  // Una rampa entera despues el bypass ya es exacto.
  EXPECT_NEAR(ratio_extremes(settle + length, length).second, 0.0, 1.0e-9);
}

TEST(HumFilterSwitching, SurvivesMidStreamParameterChanges) {
  constexpr std::size_t rate = 48000;

  dsp::hum_filter<float> filter;
  filter.prepare(rate, BLOCK_SIZE);
  filter.set_enabled(true);

  std::vector<float> tone = make_tone(rate, 440.0, rate / 20);
  std::vector<float> output;
  output.reserve(tone.size());

  const std::size_t block = 64;

  for (std::size_t offset = 0; offset < tone.size(); offset += block) {
    // La GUI publica controles mientras el audio corre.
    filter.set_target_frequency(offset % (2 * block) == 0 ? 50.0f : 60.0f);
    filter.set_bandwidth_hz(1.0f + static_cast<float>(offset % 2000) / 100.0f);

    const std::size_t count = std::min(block, tone.size() - offset);
    std::vector<float> chunk(
        tone.begin() + static_cast<std::ptrdiff_t>(offset),
        tone.begin() + static_cast<std::ptrdiff_t>(offset + count));
    const auto processed = run_blocks(filter, chunk, count);
    output.insert(output.end(), processed.begin(), processed.end());
  }

  EXPECT_EQ(output.size(), tone.size());

  for (const float sample : output) {
    EXPECT_TRUE(std::isfinite(sample));
    EXPECT_LE(std::abs(sample), 1.5f);
  }
}

// ---------------------------------------------------------------------------
// Robustez de la interfaz de streaming
// ---------------------------------------------------------------------------

TEST(HumFilterStreaming, ResultIsIndependentOfBlockSize) {
  dsp::hum_filter<float> filter;
  filter.prepare(48000, BLOCK_SIZE);
  filter.set_enabled(true);

  const std::vector<float> input = make_tone(48000, 50.0, 8192);
  const std::size_t tail = 4096;  // 85 ms: ya pasada la rampa de 20 ms

  const auto reference = run_blocks(filter, input, 1);

  for (const std::size_t block :
       {std::size_t{7}, std::size_t{1024}, std::size_t{8192}}) {
    SCOPED_TRACE(block);

    // El unico efecto del tamano de bloque sobre la rampa es cuando termina,
    // y ese instante cae dentro de los primeros 20 ms.
    filter.reset();
    const auto output = run_blocks(filter, input, block);

    EXPECT_EQ(output.size(), input.size());
    EXPECT_EQ(std::memcmp(output.data() + tail, reference.data() + tail,
                          tail * sizeof(float)),
              0);
  }
}

TEST(HumFilterStreaming, ResetClearsStateWithoutTouchingControls) {
  dsp::hum_filter<float> filter;
  filter.prepare(48000, BLOCK_SIZE);
  filter.set_target_frequency(dsp::HUM_FILTER_HZ_60);
  filter.set_bandwidth_hz(7.0f);
  filter.set_enabled(true);

  run_blocks(filter, make_tone(48000, 60.0, 48000));

  filter.reset();

  EXPECT_EQ(filter.get_target_frequency(), dsp::HUM_FILTER_HZ_60);
  EXPECT_FLOAT_EQ(filter.get_bandwidth_hz(), 7.0f);
  EXPECT_TRUE(filter.is_enabled());
  EXPECT_EQ(filter.active_notches(), dsp::HUM_FILTER_HARMONICS);

  // Tras el reinicio la etapa vuelve a funcionar: rechaza el zumbido de 60 Hz
  // que estaba rejecting antes de reiniciar.
  const std::vector<float> hum = make_tone(48000, 60.0, 48000);
  const auto output = run_blocks(filter, hum);

  for (std::size_t n = output.size() - 4800; n < output.size(); ++n) {
    EXPECT_NEAR(output[n], 0.0f, 1.0e-3) << "sample=" << n;
  }
}

TEST(HumFilterStreaming, EmptyBlocksAreIgnored) {
  dsp::hum_filter<float> filter;
  filter.prepare(48000, BLOCK_SIZE);

  EXPECT_NO_THROW(filter.process({}, {}));
}

// ---------------------------------------------------------------------------
// Especializacion de punto fijo
// ---------------------------------------------------------------------------

TEST(HumFilterFixedPoint, IsAnExplicitPassthrough) {
  dsp::hum_filter<dsp::q15_t> filter;

  EXPECT_THROW(filter.prepare(0, BLOCK_SIZE), std::invalid_argument);
  EXPECT_THROW(filter.prepare(48000, 0), std::invalid_argument);

  filter.prepare(48000, BLOCK_SIZE);

  const std::vector<dsp::q15_t> input{dsp::fixed_point::Q15_MIN, -1, 0, 1, 1234,
                                      dsp::fixed_point::Q15_MAX};

  std::vector<dsp::q15_t> output(input.size(), 0);
  filter.process(input, output);

  EXPECT_EQ(std::memcmp(input.data(), output.data(),
                        input.size() * sizeof(dsp::q15_t)),
            0);

  filter.reset();
  EXPECT_NO_THROW(filter.process({}, {}));
}