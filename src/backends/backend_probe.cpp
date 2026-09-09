/**
 * @file backend_probe.cpp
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
 * See backend_probe.h for the full license text and design rationale.
 */

#include "backends/backend_probe.h"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

namespace fs = std::filesystem;

namespace core {

namespace {

/// Return $XDG_RUNTIME_DIR as a path, or empty if not set.
fs::path xdg_runtime_dir() {
    const char* xdg = std::getenv("XDG_RUNTIME_DIR");
    return xdg ? fs::path{xdg} : fs::path{};
}

/// Return true if a process named exactly @p name exists in /proc.
/// Reads /proc/<pid>/comm for each numeric entry — portable on Linux.
bool process_running(const std::string& name) {
    const fs::path proc{"/proc"};
    std::error_code ec;
    for (const auto& entry : fs::directory_iterator(proc, ec)) {
        const std::string dirname = entry.path().filename().string();
        // Only numeric entries are PIDs.
        if (dirname.find_first_not_of("0123456789") != std::string::npos)
            continue;
        const fs::path comm = entry.path() / "comm";
        std::ifstream f{comm};
        if (!f) continue;
        std::string comm_name;
        std::getline(f, comm_name);
        if (comm_name == name)
            return true;
    }
    return false;
}

/// Return true if the JACK default socket exists.
bool jack_socket_exists() {
    const fs::path xdg = xdg_runtime_dir();
    if (xdg.empty()) return false;
    // pipewire-jack also creates this socket, so we combine this
    // check with process_running("jackd") in probe_backends().
    return fs::exists(xdg / "jack" / "default");
}

/// Return true if the PipeWire socket exists.
bool pipewire_socket_exists() {
    const fs::path xdg = xdg_runtime_dir();
    if (xdg.empty()) return false;
    return fs::exists(xdg / "pipewire-0");
}

} // anonymous namespace

// ---------------------------------------------------------------------------

BackendProbe probe_backends() {
    BackendProbe result;

    // jackd is running only if BOTH the socket exists AND the process
    // is named exactly "jackd" (not "pipewire" or "pipewire-media-session").
    result.jack_available =
        jack_socket_exists() && process_running("jackd");

    result.pipewire_available = pipewire_socket_exists();

    // Priority: jackd > PipeWire > ALSA.
    if (result.jack_available)
        result.recommendation = BackendKind::Jack;
    else if (result.pipewire_available)
        result.recommendation = BackendKind::PipeWire;
    else
        result.recommendation = BackendKind::ALSA;

    return result;
}

// ---------------------------------------------------------------------------

std::string backend_flag(BackendKind kind) {
    switch (kind) {
        case BackendKind::Jack:     return "--jack";
        case BackendKind::PipeWire: return "--pipewire";
        case BackendKind::ALSA:     return "--alsa";
    }
    return "--alsa";
}

// ---------------------------------------------------------------------------

void print_backend_recommendation(const BackendProbe& probe) {
    std::cout <<
        "\nNo audio backend specified.  Choose one of:\n\n"
        "  --jack       JACK Audio Connection Kit\n"
        "               Requires jackd running (start with qjackctl).\n"
        "               Buffer size, sample rate and latency are\n"
        "               controlled via qjackctl — most flexible option.\n"
        "               On systems where PipeWire and JACK coexist,\n"
        "               run as:  pw-jack ./pds_lab --jack\n\n"
        "  --pipewire   Native PipeWire\n"
        "               No separate server needed on Ubuntu 24.04+.\n"
        "               Parameters negotiated with the PipeWire daemon.\n"
        "               Recommended on Kubuntu 26.04 without qjackctl.\n\n"
        "  --alsa       Direct ALSA access\n"
        "               No audio server needed.\n"
        "               May conflict with PipeWire/PulseAudio on\n"
        "               desktop systems — use as last resort.\n\n"
        "Detected on this system:\n";

    std::cout << "  JACK (jackd)  : "
              << (probe.jack_available      ? "running" : "not found") << "\n"
              << "  PipeWire      : "
              << (probe.pipewire_available  ? "running" : "not found") << "\n"
              << "  ALSA          : always available\n\n";

    std::cout << "Recommendation: "
              << backend_flag(probe.recommendation)
              << "\n\n"
              << "Run again with your chosen backend, e.g.:\n"
              << "  ./pds_lab " << backend_flag(probe.recommendation)
              << "\n\n";
}

} // namespace core
