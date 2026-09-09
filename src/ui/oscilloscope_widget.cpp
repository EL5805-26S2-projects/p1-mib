/**
 * @file oscilloscope_widget.cpp
 * @brief Implementation of the oscilloscope waveform renderer.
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

#include "ui/oscilloscope_widget.h"

#include <QPainter>
#include <QPainterPath>

oscilloscope_widget::oscilloscope_widget(
    std::shared_ptr<dsp::audio_probe<float>> probe, QWidget *parent)
    : QWidget(parent), probe_(std::move(probe)), display_buffer_(1024, 0.0f) {
  setMinimumHeight(120);
  setStyleSheet(
      "background-color: #121212; "
      "border: 1px solid #333333; "
      "border-radius: 4px;");

  // Decouple rendering from audio thread: Refresh at ~30 FPS
  connect(&refresh_timer_, &QTimer::timeout, this, [this]() {
    if (probe_) {
      probe_->pull_latest(display_buffer_);
      update();
    }
  });
  refresh_timer_.start(33);
}

void oscilloscope_widget::paintEvent([[maybe_unused]] QPaintEvent *event) {
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);

  const int w = width();
  const int h = height();
  const float mid_y = static_cast<float>(h) / 2.0f;

  // Draw center baseline
  painter.setPen(QPen(QColor(50, 50, 50), 1, Qt::DashLine));
  painter.drawLine(0, static_cast<int>(mid_y), w, static_cast<int>(mid_y));

  if (display_buffer_.empty()) {
    return;
  }

  QPainterPath path;
  const float x_step =
      static_cast<float>(w) / static_cast<float>(display_buffer_.size() - 1);

  for (std::size_t i = 0; i < display_buffer_.size(); ++i) {
    float x = static_cast<float>(i) * x_step;
    // Invert Y axis: screen coordinates increment downwards
    float y = mid_y - (display_buffer_[i] * mid_y * 0.95f);

    if (i == 0) {
      path.moveTo(x, y);
    } else {
      path.lineTo(x, y);
    }
  }

  // Render green waveform trace
  painter.setPen(QPen(QColor(0, 255, 128), 1.5));
  painter.drawPath(path);
}
