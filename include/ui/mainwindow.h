/**
 * @file mainwindow.h
 * @brief Qt6 main window controller — UI bindings for all DSP stage controls.
 * @version v0.4.2
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *
 * 3. Neither the name of the authors nor the names of its contributors
 *    may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <QString>
#include <QTimer>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <string_view>

#include "core/audio_source.h"
#include "dsp/audio_probe.h"
#include "dsp/delay_line.h"
#include "dsp/equalizer.h"
#include "dsp/hum_filter.h"
#include "dsp/pitch_detector.h"
#include "dsp/tone_synth.h"
#include "dsp/volume.h"
#include "ui/oscilloscope_widget.h"

namespace Ui {
class MainWindow;
}

/**
 * @class MainWindow
 * @brief Top-level Qt6 window binding GUI controls to DSP stage parameters.
 *
 * @details
 * Single Responsibility: present UI controls, translate widget events into
 * DSP parameter updates, and coordinate timer-driven display refreshes for
 * analysis metrics (pitch estimation).
 *
 * All DSP objects are injected by dependency injection (passed by the
 * caller in main.cpp) rather than constructed here.  This keeps the GUI
 * layer decoupled from the audio engine — the window does not know how
 * audio is routed, which backend is active, or how filters are computed.
 *
 * @par Bypass controls
 * Each DSP stage (equalizer, volume, delay, pitch) has a checkbox in the
 * UI that calls @c set_enabled() on the corresponding stage.  When a stage
 * is disabled it outputs an unmodified copy of its input (passthrough),
 * allowing A/B comparisons without interrupting audio streaming.
 */
class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  /**
   * @brief Constructs the main window with all DSP dependencies injected.
   *
   * @param backend_name String identifying the active audio server.
   * @param sample_rate  Negotiated hardware sampling rate in Hz.
   * @param block_size   Negotiated hardware period size in frames.
   * @param source  Audio routing multiplexer (microphone / file).
   * @param hum     Mains hum (50/60 Hz) rejection stage.
   * @param eq      Graphic equalizer parallel-bank stage.
   * @param volume  Gain stage.
   * @param fx      Delay line (echo / reverb) stage.
   * @param pitch   Fundamental frequency estimator.
   * @param synth   Sinusoidal tone generator and mixer.
   * @param probe     Lock-free oscilloscope tap.
   * @param is_alive  Polled at ~10 Hz (see gui_timer_). Returns false once
   *                  the backend has hit a condition it cannot recover
   *                  from (see audio_backend::is_alive()) — MainWindow
   *                  reports it and quits the application. Deliberately
   *                  a predicate, not an audio_engine reference: this
   *                  class does not otherwise know the engine exists
   *                  (see the class-level design note above), and a
   *                  bare bool would need someone to poll the backend
   *                  from the real-time thread, which is not allowed.
   *                  May be empty (default) — e.g. for tests that
   *                  construct a MainWindow without a running engine.
   * @param parent    Optional Qt parent widget.
   */
  explicit MainWindow(std::string_view backend_name, std::size_t sample_rate,
                      std::size_t block_size,
                      std::shared_ptr<dsp::routed_audio_source<float>> source,
                      std::shared_ptr<dsp::hum_filter<float>> hum,
                      std::shared_ptr<dsp::equalizer<float>> eq,
                      std::shared_ptr<dsp::volume<float>> volume,
                      std::shared_ptr<dsp::delay_line<float>> fx,
                      std::shared_ptr<dsp::pitch_detector<float>> pitch,
                      std::shared_ptr<dsp::tone_synth<float>> synth,
                      std::shared_ptr<dsp::audio_probe<float>> probe,
                      std::function<bool()> is_alive = {},
                      QWidget* parent = nullptr);

  ~MainWindow() override;

  /**
   * @brief Displays the path of the currently loaded audio file.
   * @param path  Filesystem path to show in the file-path line edit.
   */
  void set_file_path(const std::string& path);

 private slots:
  // Audio source controls
  void on_openFileButton_clicked();
  void on_fileRadio_toggled(bool checked);
  void on_micRadio_toggled(bool checked);

  // Mains hum filter controls
  void on_humEnabledCheckBox_toggled(bool checked);
  void on_humFreqComboBox_currentIndexChanged(int index);
  void on_humBandwidthSlider_valueChanged(int value);

  // Equalizer controls
  void on_eqBypassCheckBox_toggled(bool checked);
  void on_band1Slider_valueChanged(int value);
  void on_band2Slider_valueChanged(int value);
  void on_band3Slider_valueChanged(int value);
  void on_band4Slider_valueChanged(int value);
  void on_band5Slider_valueChanged(int value);
  void on_band6Slider_valueChanged(int value);
  void on_band7Slider_valueChanged(int value);
  void on_band8Slider_valueChanged(int value);
  void on_band9Slider_valueChanged(int value);
  void on_band10Slider_valueChanged(int value);

  // Volume control
  void on_volumeCheckBox_toggled(bool checked);
  void on_volumeSlider_valueChanged(int value);

  // Delay controls
  void on_fxBypassCheckBox_toggled(bool checked);
  void on_fxModeComboBox_currentIndexChanged(int index);
  void on_delaySlider_valueChanged(int value);
  void on_alphaSlider_valueChanged(int value);

  // Pitch detector control
  void on_pitchBypassCheckBox_toggled(bool checked);

  // Tone synthesizer controls
  void on_synthEnabledCheckBox_toggled(bool checked);
  void on_synthMixSlider_valueChanged(int value);

  // Periodic GUI update for pitch display
  void update_pitch_display();

  /**
   * @brief Mirrors the file currently being decoded into filePathEdit.
   *
   * Driven by @c gui_timer_.  Writes only when the playing file actually
   * changes, so it does not fight the cursor on every tick.  When the
   * playlist drains, the reader keeps reporting the last file, so its name
   * stays in the box and Enter replays it.
   */
  void update_current_file_display();

  /**
   * @brief Notices a dead backend and quits the application.
   *
   * Driven by @c gui_timer_, same as the other periodic slots. Polling
   * is deliberate: the backend's real-time thread is the only place
   * that detects the underlying condition (see
   * audio_backend::is_alive()), and it must not call into Qt directly.
   * No-op once is_alive_ is empty or has already reported false once.
   */
  void check_backend_alive();

 protected:
  /**
   * @brief Intercepts Return/Enter in filePathEdit to read key modifiers.
   *
   * @c QLineEdit::returnPressed carries no modifier information, so the
   * three enqueue modes cannot be distinguished through that signal.  This
   * filter inspects @c QKeyEvent::modifiers() instead:
   *
   *   - Enter        → append to the end of the queue
   *   - Shift+Enter  → play right after the current file
   *   - Ctrl+Enter   → abort the current file and play this one now
   *
   * @return true when the key was consumed, false to pass it on.
   */
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  /// Shared handler for the three enqueue modes; @p mode selects which.
  enum class enqueue_mode { append, next, now };
  void enqueue_current_path(enqueue_mode mode);

  /**
   * @brief Forwards one slider position to the equalizer, in decibels.
   *
   * Qt's auto-connected valueChanged() signal names the band, so each of the
   * ten slots reduces to a call with its own index; the null check and the
   * int-to-float conversion live here instead of being repeated ten times.
   * No-op when no equalizer was injected (the GUI-only build).
   *
   * @param band   Band index in [0, dsp::EQ_NUM_BANDS).
   * @param value  Slider position, in decibels.
   */
  void apply_band_gain(std::size_t band, int value);

  void initialize_synth_controls();
  void initialize_hum_controls();

  void initialize_delay_controls();

  std::unique_ptr<Ui::MainWindow> ui;

  std::shared_ptr<dsp::routed_audio_source<float>> source_;
  std::shared_ptr<dsp::hum_filter<float>> hum_;
  std::shared_ptr<dsp::equalizer<float>> eq_;
  std::shared_ptr<dsp::volume<float>> volume_;
  std::shared_ptr<dsp::delay_line<float>> fx_;
  std::shared_ptr<dsp::pitch_detector<float>> pitch_;
  std::shared_ptr<dsp::tone_synth<float>> synth_;
  std::shared_ptr<dsp::audio_probe<float>> probe_;

  oscilloscope_widget* oscilloscope_{nullptr};

  /// Timer driving pitch, current-file, and backend-liveness updates at
  /// ~10 Hz.
  QTimer gui_timer_;

  /// Last path written into filePathEdit by update_current_file_display(),
  /// used to detect when the playing file actually changes.
  QString displayed_file_;

  /// See the is_alive constructor parameter. May be empty.
  std::function<bool()> is_alive_;

  /// Set once check_backend_alive() has reported a dead backend, so it
  /// only reports (and quits) once even though gui_timer_ keeps ticking
  /// during the shutdown QApplication::quit() starts.
  bool backend_death_reported_{false};
};

#endif  // MAINWINDOW_H
