/**
 * @file mainwindow.cpp
 * @brief Qt6 MainWindow slot implementations.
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

#include "ui/mainwindow.h"

#include <QApplication>
#include <QFileDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QStatusBar>
#include <QString>
#include <QSignalBlocker>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <utility>

#include "ui_mainwindow.h"

// Volume slider range: [-30, +12] dB mapped from integer [-30, 12].
// The slider step is 1 dB.
static constexpr float VOLUME_SLIDER_SCALE = 1.0f;

namespace {

constexpr double REFERENCE_NOTE_HZ = 440.0;
constexpr int REFERENCE_NOTE_NUMBER = 69;
constexpr int NOTES_PER_OCTAVE = 12;
constexpr double CENTS_PER_OCTAVE = 1200.0;

constexpr int ALPHA_SLIDER_SCALE = 100;
constexpr int INITIAL_DELAY_MS = 250;
constexpr int INITIAL_ALPHA_PERCENT = 50;
constexpr int REBOUND_MODE_INDEX = 0;
constexpr int ECHO_MODE_INDEX = 1;

constexpr std::array<const char*, NOTES_PER_OCTAVE> NOTE_NAMES{
    "C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};

QString format_pitch_note(float frequency) {
  const double note_position =
      REFERENCE_NOTE_NUMBER +
      NOTES_PER_OCTAVE *
          std::log2(static_cast<double>(frequency) / REFERENCE_NOTE_HZ);

  const int nearest_note = static_cast<int>(std::round(note_position));
  const int note_index =
      ((nearest_note % NOTES_PER_OCTAVE) + NOTES_PER_OCTAVE) % NOTES_PER_OCTAVE;
  const int octave = (nearest_note - note_index) / NOTES_PER_OCTAVE - 1;

  const double note_frequency =
      REFERENCE_NOTE_HZ *
      std::exp2(static_cast<double>(nearest_note - REFERENCE_NOTE_NUMBER) /
                NOTES_PER_OCTAVE);

  const double cents =
      CENTS_PER_OCTAVE *
      std::log2(static_cast<double>(frequency) / note_frequency);

  const double rounded_cents = std::round(cents * 10.0) / 10.0;
  const QString sign =
      rounded_cents < 0.0 ? QStringLiteral("-") : QStringLiteral("+");

  return QStringLiteral("%1%2 | %3%4 cents")
      .arg(QString::fromLatin1(NOTE_NAMES[note_index]))
      .arg(octave)
      .arg(sign)
      .arg(std::abs(rounded_cents), 0, 'f', 1);
}

}  // namespace

MainWindow::MainWindow(std::string_view backend_name, std::size_t sample_rate,
                       std::size_t block_size,
                       std::shared_ptr<dsp::routed_audio_source<float>> source,
                       std::shared_ptr<dsp::hum_filter<float>> hum,
                       std::shared_ptr<dsp::equalizer<float>> eq,
                       std::shared_ptr<dsp::volume<float>> volume,
                       std::shared_ptr<dsp::delay_line<float>> fx,
                       std::shared_ptr<dsp::pitch_detector<float>> pitch,
                       std::shared_ptr<dsp::tone_synth<float>> synth,
                       std::shared_ptr<dsp::audio_probe<float>> probe,
                       std::function<bool()> is_alive, QWidget* parent)
    : QMainWindow(parent),
      ui(std::make_unique<Ui::MainWindow>()),
      source_(std::move(source)),
      hum_(std::move(hum)),
      eq_(std::move(eq)),
      volume_(std::move(volume)),
      fx_(std::move(fx)),
      pitch_(std::move(pitch)),
      synth_(std::move(synth)),
      probe_(std::move(probe)),
      is_alive_(std::move(is_alive)) {
  ui->setupUi(this);

  // Push the initial widget states into the DSP objects.
  //
  // Qt does NOT emit toggled()/valueChanged() during setupUi(), so without
  // this block a checkbox and its corresponding enabled_ flag can disagree
  // silently until the user happens to click.  Doing the sync here makes
  // the .ui file the single source of truth for startup state; the member
  // initialisers in the DSP headers are only a fallback for code that
  // constructs a stage without a GUI (the unit tests, for example).
  //
  // Initialize processor controls from the widget startup values.
  if (eq_)
    eq_->set_enabled(ui->eqBypassCheckBox->isChecked());
  if (volume_)
    volume_->set_enabled(ui->volumeCheckBox->isChecked());
  if (pitch_)
    pitch_->set_enabled(ui->pitchBypassCheckBox->isChecked());

  on_volumeSlider_valueChanged(ui->volumeSlider->value());

  // The equalizer sliders are auto-connected, but Qt does not emit
  // valueChanged() during setupUi(), so their startup positions never reach
  // the stage on their own.  Push them explicitly: this keeps the .ui file
  // the single source of truth, exactly as for the volume slider above.
  apply_band_gain(0, ui->band1Slider->value());
  apply_band_gain(1, ui->band2Slider->value());
  apply_band_gain(2, ui->band3Slider->value());
  apply_band_gain(3, ui->band4Slider->value());
  apply_band_gain(4, ui->band5Slider->value());
  apply_band_gain(5, ui->band6Slider->value());
  apply_band_gain(6, ui->band7Slider->value());
  apply_band_gain(7, ui->band8Slider->value());
  apply_band_gain(8, ui->band9Slider->value());
  apply_band_gain(9, ui->band10Slider->value());

  initialize_synth_controls();
  initialize_hum_controls();
  initialize_delay_controls();

  // Watch filePathEdit for Return/Enter so the key modifiers can be read;
  // see eventFilter().
  ui->filePathEdit->installEventFilter(this);

  // Embed the oscilloscope widget at the bottom of the main layout.
  oscilloscope_ = new oscilloscope_widget(probe_, this);
  ui->mainLayout->addWidget(oscilloscope_);

  // Display static stream geometry and backend info in the status bar.
  // addPermanentWidget places the label on the far right, safe from
  // being overwritten by transient showMessage() calls.
  auto* status_label = new QLabel(this);
  status_label->setText(
      QString("%1 | %2 Hz | %3 frames")
          .arg(QString::fromUtf8(backend_name.data(), backend_name.size()))
          .arg(sample_rate)
          .arg(block_size));
  statusBar()->addPermanentWidget(status_label);

  // Single timer at ~10 Hz drives every periodic display refresh — fast
  // enough for visual feedback, slow enough not to load the GUI thread.
  connect(&gui_timer_, &QTimer::timeout, this,
          &MainWindow::update_pitch_display);
  connect(&gui_timer_, &QTimer::timeout, this,
          &MainWindow::update_current_file_display);
  connect(&gui_timer_, &QTimer::timeout, this,
          &MainWindow::check_backend_alive);
  gui_timer_.start(100);
}

MainWindow::~MainWindow() = default;

// ---------------------------------------------------------------------------
// Public interface
// ---------------------------------------------------------------------------

void MainWindow::set_file_path(const std::string& path) {
  if (!path.empty()) {
    const QString qpath = QString::fromStdString(path);
    ui->filePathEdit->setText(qpath);
    // Keep displayed_file_ in step with what is actually on screen.
    // Without this the periodic refresh would see a mismatch and rewrite
    // the field on its next tick, which is harmless but pointless.
    displayed_file_ = qpath;
    ui->fileRadio->setChecked(true);
  }
}

// ---------------------------------------------------------------------------
// Audio source slots
// ---------------------------------------------------------------------------

void MainWindow::on_openFileButton_clicked() {
  const QString filter = tr("Audio Files (*.wav *.flac *.aiff *.ogg)");
  const QString fileName =
      QFileDialog::getOpenFileName(this, tr("Open Audio File"), QString(),
                                   filter, nullptr, QFileDialog::ReadOnly);

  if (!fileName.isEmpty()) {
    set_file_path(fileName.toStdString());
    if (source_) {
      source_->load_file(fileName.toStdString());
    }
  }
}

void MainWindow::on_fileRadio_toggled(bool checked) {
  if (checked && source_) {
    source_->set_use_file(true);
  }
}

void MainWindow::on_micRadio_toggled(bool checked) {
  if (checked && source_) {
    source_->set_use_file(false);
  }
}

// ---------------------------------------------------------------------------
// Equalizer slots
// ---------------------------------------------------------------------------

void MainWindow::on_eqBypassCheckBox_toggled(bool checked) {
  if (eq_) {
    // Checkbox labelled "Enable Equalizer": checked = enabled.
    eq_->set_enabled(checked);
  }
}

void MainWindow::apply_band_gain(std::size_t band, int value) {
  if (eq_) {
    // The slider range (-20..+20 dB) already matches the stage's accepted
    // range; set_band_gain_db() clamps regardless, so this conversion cannot
    // push a band outside its limit.
    eq_->set_band_gain_db(band, static_cast<float>(value));
  }
}

void MainWindow::on_band1Slider_valueChanged(int value) {
  apply_band_gain(0, value);
}

void MainWindow::on_band2Slider_valueChanged(int value) {
  apply_band_gain(1, value);
}

void MainWindow::on_band3Slider_valueChanged(int value) {
  apply_band_gain(2, value);
}

void MainWindow::on_band4Slider_valueChanged(int value) {
  apply_band_gain(3, value);
}

void MainWindow::on_band5Slider_valueChanged(int value) {
  apply_band_gain(4, value);
}

void MainWindow::on_band6Slider_valueChanged(int value) {
  apply_band_gain(5, value);
}

void MainWindow::on_band7Slider_valueChanged(int value) {
  apply_band_gain(6, value);
}

void MainWindow::on_band8Slider_valueChanged(int value) {
  apply_band_gain(7, value);
}

void MainWindow::on_band9Slider_valueChanged(int value) {
  apply_band_gain(8, value);
}

void MainWindow::on_band10Slider_valueChanged(int value) {
  apply_band_gain(9, value);
}

// ---------------------------------------------------------------------------
// Volume slots
// ---------------------------------------------------------------------------

void MainWindow::on_volumeCheckBox_toggled(bool checked) {
  if (volume_) {
    volume_->set_enabled(checked);
  }
}

void MainWindow::on_volumeSlider_valueChanged(int value) {
  // Slider integer value maps 1:1 to dB.
  const float db = static_cast<float>(value) * VOLUME_SLIDER_SCALE;

  if (volume_) {
    volume_->set_gain_db(db);
  }

  // Echo the value back to the GUI.  Note this reports the SLIDER value,
  // not the gain the DSP object actually applied: set_gain_db() clamps
  // internally, so at the extremes the two can differ.  Which of the two
  // a UI should display is a real design question — showing the request
  // keeps the label consistent with the control the user is holding.
  ui->volumeValueLabel->setText(QString::number(db, 'f', 1) + " dB");
}

// ---------------------------------------------------------------------------
// Delay controls
// ---------------------------------------------------------------------------

void MainWindow::initialize_delay_controls() {
  {
    const QSignalBlocker delay_blocker(ui->delaySlider);
    const QSignalBlocker alpha_blocker(ui->alphaSlider);
    const QSignalBlocker mode_blocker(ui->fxModeComboBox);

    ui->delaySlider->setRange(
        static_cast<int>(dsp::DELAY_MIN_MS),
        static_cast<int>(dsp::DELAY_MAX_MS));
    ui->delaySlider->setValue(INITIAL_DELAY_MS);

    ui->alphaSlider->setRange(
        static_cast<int>(std::lround(dsp::DELAY_ALPHA_MIN * ALPHA_SLIDER_SCALE)),
        static_cast<int>(std::lround(dsp::DELAY_ALPHA_MAX * ALPHA_SLIDER_SCALE)));
    ui->alphaSlider->setValue(INITIAL_ALPHA_PERCENT);

    ui->fxModeComboBox->setCurrentIndex(REBOUND_MODE_INDEX);
  }

  on_fxModeComboBox_currentIndexChanged(ui->fxModeComboBox->currentIndex());
  on_delaySlider_valueChanged(ui->delaySlider->value());
  on_alphaSlider_valueChanged(ui->alphaSlider->value());
  on_fxBypassCheckBox_toggled(ui->fxBypassCheckBox->isChecked());
}

void MainWindow::on_fxBypassCheckBox_toggled(bool checked) {
  if (fx_) {
    fx_->set_enabled(checked);
  }
}

void MainWindow::on_fxModeComboBox_currentIndexChanged(int index) {
  if (index != REBOUND_MODE_INDEX && index != ECHO_MODE_INDEX) {
    return;
  }

  const bool echo = index == ECHO_MODE_INDEX;

  if (fx_) {
    fx_->set_mode(echo ? dsp::delay_mode::echo : dsp::delay_mode::rebound);
  }

  ui->alphaLabel->setText( echo ? tr("Feedback (Alpha):") : tr("Delayed copy gain (Alpha):"));
}

void MainWindow::on_delaySlider_valueChanged(int value) {
  if (fx_) {
    fx_->set_delay_ms(static_cast<float>(value));
  }

  ui->delayValueLabel->setText(tr("%1 ms").arg(value));
}

void MainWindow::on_alphaSlider_valueChanged(int value) {
  const float alpha = static_cast<float>(value) / ALPHA_SLIDER_SCALE;

  if (fx_) {
    fx_->set_alpha(alpha);
  }

  ui->alphaValueLabel->setText(QString::number(alpha, 'f', 2));
}

// ---------------------------------------------------------------------------
// Pitch detector slots
// ---------------------------------------------------------------------------

void MainWindow::on_pitchBypassCheckBox_toggled(bool checked) {
  if (pitch_) {
    pitch_->set_enabled(checked);
  }
}

// ---------------------------------------------------------------------------
// Tone synthesizer slots
// ---------------------------------------------------------------------------

void MainWindow::initialize_synth_controls() {
  on_synthMixSlider_valueChanged(ui->synthMixSlider->value());
  on_synthEnabledCheckBox_toggled(ui->synthEnabledCheckBox->isChecked());
}

void MainWindow::on_synthEnabledCheckBox_toggled(bool checked) {
  if (synth_) {
    synth_->set_enabled(checked);
  }
}

void MainWindow::on_synthMixSlider_valueChanged(int value) {
  const float mix = static_cast<float>(value) /
                    static_cast<float>(ui->synthMixSlider->maximum());

  if (synth_) {
    synth_->set_mix(mix);
  }

  ui->synthMixValueLabel->setText(tr("%1% tone").arg(value));
}

// ---------------------------------------------------------------------------
// Mains hum removal: 50/60 Hz fundamental and its first five harmonics
// ---------------------------------------------------------------------------

void MainWindow::initialize_hum_controls() {
  on_humEnabledCheckBox_toggled(ui->humEnabledCheckBox->isChecked());
  on_humFreqComboBox_currentIndexChanged(ui->humFreqComboBox->currentIndex());
  on_humBandwidthSlider_valueChanged(ui->humBandwidthSlider->value());
}

void MainWindow::on_humEnabledCheckBox_toggled(bool checked) {
  if (hum_) {
    hum_->set_enabled(checked);
  }
}

void MainWindow::on_humFreqComboBox_currentIndexChanged(int index) {
  if (!hum_) {
    return;
  }

  // Index 0 = 50 Hz, index 1 = 60 Hz; el orden queda fijado por el .ui.
  const float frequency = index == 0 ? dsp::HUM_FILTER_HZ_50
                                     : dsp::HUM_FILTER_HZ_60;
  hum_->set_target_frequency(frequency);
}

void MainWindow::on_humBandwidthSlider_valueChanged(int value) {
  const float width =
      std::clamp(static_cast<float>(value), dsp::HUM_FILTER_MIN_BANDWIDTH_HZ,
                 dsp::HUM_FILTER_MAX_BANDWIDTH_HZ);

  if (hum_) {
    hum_->set_bandwidth_hz(width);
  }

  ui->humBandwidthValueLabel->setText(tr("%1 Hz").arg(value));
}

// ---------------------------------------------------------------------------
// File path field: Enter / Shift+Enter / Ctrl+Enter
// ---------------------------------------------------------------------------

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
  if (watched == ui->filePathEdit && event->type() == QEvent::KeyPress) {
    auto* key = static_cast<QKeyEvent*>(event);
    if (key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter) {
      const auto mods = key->modifiers();
      if (mods & Qt::ControlModifier) {
        enqueue_current_path(enqueue_mode::now);
      } else if (mods & Qt::ShiftModifier) {
        enqueue_current_path(enqueue_mode::next);
      } else {
        enqueue_current_path(enqueue_mode::append);
      }
      return true;  // consume the key
    }
  }
  return QMainWindow::eventFilter(watched, event);
}

void MainWindow::enqueue_current_path(enqueue_mode mode) {
  const QString path = ui->filePathEdit->text();
  if (path.isEmpty() || !source_) {
    return;
  }
  const std::string p = path.toStdString();

  // No existence check here on purpose.  The reader skips files it cannot
  // open, and a wrong path must stay visible so the user can correct it —
  // she may be about to create the file, or is still editing the name.
  switch (mode) {
    case enqueue_mode::append:
      source_->load_file(p);
      break;
    case enqueue_mode::next:
      source_->play_file_next(p);
      break;
    case enqueue_mode::now:
      source_->play_file_now(p);
      break;
  }

  // Route to file input, so the enqueued file is actually audible even if
  // the user was previously listening to the microphone.
  ui->fileRadio->setChecked(true);
}

// ---------------------------------------------------------------------------
// Periodic display update
// ---------------------------------------------------------------------------

void MainWindow::update_current_file_display() {
  if (!source_) {
    return;
  }
  const QString playing = QString::fromStdString(source_->current_file());

  // Nothing has ever played, or the same file is still playing: leave the
  // field alone.  The change check is what keeps this from stamping on the
  // user's cursor ten times a second.
  if (playing.isEmpty() || playing == displayed_file_) {
    return;
  }

  displayed_file_ = playing;
  ui->filePathEdit->setText(playing);
}

void MainWindow::update_pitch_display() {
  const float frequency =
      pitch_ ? pitch_->get_pitch_hz() : dsp::PITCH_NOT_DETECTED;

  if (!std::isfinite(frequency) || frequency <= 0.0f) {
    ui->pitchValueLabel->setText(QStringLiteral("-- Hz"));
    ui->pitchNoteLabel->setText(QStringLiteral("Note: -- | Cents: --"));
    return;
  }

  ui->pitchValueLabel->setText(QString::number(frequency, 'f', 1) +
                               QStringLiteral(" Hz"));
  ui->pitchNoteLabel->setText(format_pitch_note(frequency));
}

void MainWindow::check_backend_alive() {
  if (backend_death_reported_ || !is_alive_ || is_alive_()) {
    return;
  }
  backend_death_reported_ = true;

  // The backend already logged the specific reason (see
  // audio_backend::mark_fatal_error()) to stderr; this is the
  // GUI-visible half of the same report.
  statusBar()->showMessage(
      "Audio backend stopped unexpectedly — see the console for why. "
      "Closing.");
  std::cerr << "E> MainWindow: backend reported is_alive() == false; "
               "quitting.\n";
  QApplication::quit();
}
