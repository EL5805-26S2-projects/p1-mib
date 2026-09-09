/**
 * @file backend_probe.h
 * @brief Runtime detection of available audio servers.
 * @version v1.0.0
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
 *
 * ---------------------------------------------------------------------------
 * PURPOSE
 * ---------------------------------------------------------------------------
 * Probes the running system to determine which audio servers are present,
 * and emits a human-readable recommendation to stdout when the user has
 * not specified a backend explicitly.
 *
 * Detection strategy
 * ------------------
 * 1. JACK (jackd, not pipewire-jack):
 *    - $XDG_RUNTIME_DIR/jack/default socket exists, AND
 *    - a process named exactly "jackd" appears in /proc.
 *    Both conditions are required: the socket alone can be created by
 *    pipewire-jack, which does not give us real jackd control.
 *
 * 2. PipeWire:
 *    - $XDG_RUNTIME_DIR/pipewire-0 socket exists.
 *    This is reliable: PipeWire always creates this socket when running.
 *
 * 3. ALSA:
 *    - Fallback when neither of the above is found.
 *
 * Priority: jackd > PipeWire > ALSA.
 * When jackd is found, --jack is recommended even if PipeWire is also
 * running, because the user has explicitly started qjackctl.
 */

#ifndef BACKEND_PROBE_H
#define BACKEND_PROBE_H

#include <string>

namespace core {

/// The three supported audio backends.
enum class BackendKind { Jack, PipeWire, ALSA };

/// Result of probing the system.
struct BackendProbe {
  bool jack_available      {false};
  bool pipewire_available  {false};
  bool alsa_available      {true};   ///< ALSA is assumed always available.
  BackendKind recommendation {BackendKind::ALSA};
};

/**
 * @brief Probe the system for available audio servers.
 *
 * Checks process table and XDG socket paths.  Does not attempt to
 * connect to any server — purely passive inspection.
 */
BackendProbe probe_backends();

/**
 * @brief Print the "no backend specified" message to stdout.
 *
 * Describes all three backends, marks which are detected, and states
 * the recommendation.  Intended to be called from main() when the
 * user did not pass --jack, --pipewire, or --alsa.
 */
void print_backend_recommendation(const BackendProbe& probe);

/**
 * @brief Return the CLI flag string for a backend kind.
 * e.g. BackendKind::Jack → "--jack"
 */
std::string backend_flag(BackendKind kind);

} // namespace core

#endif // BACKEND_PROBE_H
