/**
 * @file oscilloscope_widget.h
 * @brief Qt6 Oscilloscope waveform visualization widget.
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the authors nor the names of its contributors may be
 *    used to endorse or promote products derived from this software without
 *    specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef OSCILLOSCOPE_WIDGET_H
#define OSCILLOSCOPE_WIDGET_H

#include <QTimer>
#include <QWidget>
#include <memory>
#include <vector>

#include "dsp/audio_probe.h"

/**
 * @class oscilloscope_widget
 * @brief Real-time waveform visualizer displaying tapped audio signals.
 *
 * Single Responsibility: Pull historical audio frames from dsp::audio_probe
 * at a regular frame rate (30 FPS) and render the time-domain waveform
 * using vector paths, decoupled from real-time audio threads.
 */
class oscilloscope_widget : public QWidget {
  Q_OBJECT

 public:
  explicit oscilloscope_widget(std::shared_ptr<dsp::audio_probe<float>> probe,
                               QWidget *parent = nullptr);

  ~oscilloscope_widget() override = default;

 protected:
  void paintEvent(QPaintEvent *event) override;

 private:
  std::shared_ptr<dsp::audio_probe<float>> probe_;
  std::vector<float> display_buffer_;
  QTimer refresh_timer_;
};

#endif  // OSCILLOSCOPE_WIDGET_H
