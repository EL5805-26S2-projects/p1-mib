/**
 * @file pipewire_backend.h
 * @brief Native PipeWire audio driver.
 * @version v1.1.2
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
 * DESIGN NOTES
 * ---------------------------------------------------------------------------
 * PipeWire's native API is stream-centric: we create one capture stream
 * and one playback stream, each backed by a pw_stream object.  Both
 * streams register a `process` callback that PipeWire calls from its
 * internal real-time thread (managed by pw_thread_loop).
 *
 * Buffer geometry (sample rate, block size) is negotiated with the
 * server, not forced on it: we ask for nothing beyond a sample format,
 * and accept whatever quantum the server picks. Every other backend
 * (JACK, ALSA) learns sample_rate()/buffer_size() synchronously,
 * before initialize() returns — and audio_engine::initialize() (which
 * this backend does not own) reads both immediately after, to size
 * every fixed-capacity buffer downstream (audio_file_reader's ring
 * buffer, in particular). PipeWire has no synchronous "give me the
 * quantum" call: the value is only known once the first process()
 * callback runs. So create_streams() connects both streams and BLOCKS
 * (bounded by kNegotiationTimeoutSec, see pipewire_backend.cpp) until
 * that first callback has recorded sample_rate_ / buffer_size_, then
 * pauses both streams again before returning — preserving the same
 * "negotiate in initialize(), start producing sound only in start()"
 * contract every other backend already has. start() simply resumes
 * them.
 *
 * Block size is then assumed constant for the life of the stream, the
 * same assumption audio_file_reader's ring buffer already makes and
 * the same one JACK effectively makes (jack_get_buffer_size() is read
 * once, in initialize()). Unlike JACK and ALSA, PipeWire can renegotiate
 * the quantum at any later time for reasons entirely outside this
 * process (another client joins the graph, etc.) — with no supported
 * way to force it to keep ours. Rather than add a live-reconfiguration
 * path (which would need to re-run every downstream prepare() from a
 * non-real-time thread — a bigger change than this driver warrants),
 * on_capture_process()/on_playback_process() treat a later mismatch as
 * fatal: they stop touching the fixed-size buffers and report through
 * audio_backend::mark_fatal_error(), exactly like jack_backend does
 * when JACK's own buffer size changes live (e.g. via qjackctl) — see
 * jack_backend.cpp. is_alive() is how the rest of the program is
 * expected to notice and unwind.
 *
* 
 * Threading model
 * ---------------
 * pw_thread_loop runs a dedicated audio thread.  All pw_stream_* calls
 * that modify stream state must be made with the loop lock held
 * (pw_thread_loop_lock / pw_thread_loop_unlock).  The process callbacks
 * are called from inside the loop — no locking needed there.
 *
 * The capture and playback callbacks are synchronised by PipeWire's
 * driver graph: they are called in the same quantum, so we can safely
 * copy from the capture buffer to the playback buffer within the same
 * callback invocation cycle.
 */

#ifndef PIPEWIRE_BACKEND_H
#define PIPEWIRE_BACKEND_H

#include "core/aligned_vector.h"
#include "backends/audio_backend.h"

#include <pipewire/pipewire.h>
#include <spa/param/audio/format-utils.h>

#include <atomic>
#include <cstddef>
#include <string>

namespace dsp {

class pipewire_backend final : public audio_backend {
public:
    pipewire_backend();
    ~pipewire_backend() override;

    pipewire_backend(const pipewire_backend&)            = delete;
    pipewire_backend& operator=(const pipewire_backend&) = delete;

    bool initialize(std::string_view client_name,
                    float_callback cb) override;
    bool initialize(std::string_view client_name,
                    q15_callback cb) override;

    bool start() override;
    void stop()  override;

    [[nodiscard]] std::size_t sample_rate() const noexcept override {
        return sample_rate_;
    }
    [[nodiscard]] std::size_t buffer_size() const noexcept override {
        return buffer_size_;
    }

private:
    // ------------------------------------------------------------------
    // PipeWire static callbacks (called from the PW real-time thread)
    // ------------------------------------------------------------------
    static void on_capture_process(void* userdata);
    static void on_playback_process(void* userdata);
    static void on_stream_state_changed(void* userdata,
                                        pw_stream_state old_state,
                                        pw_stream_state new_state,
                                        const char* error);

    // ------------------------------------------------------------------
    // Internal helpers
    // ------------------------------------------------------------------
    bool create_streams(std::string_view client_name);
    void destroy_streams();

    // ------------------------------------------------------------------
    // PipeWire objects
    // ------------------------------------------------------------------
    pw_thread_loop* loop_     {nullptr};
    pw_context*     context_  {nullptr};
    pw_core*        core_     {nullptr};
    pw_stream*      capture_  {nullptr};
    pw_stream*      playback_ {nullptr};

    // Listener structs must outlive the streams they are registered on.
    pw_stream_events capture_events_  {};
    pw_stream_events playback_events_ {};
    spa_hook         capture_listener_  {};
    spa_hook         playback_listener_ {};

    // ------------------------------------------------------------------
    // Stream geometry (set on first buffer event)
    // ------------------------------------------------------------------
    std::size_t sample_rate_ {48000};
    std::size_t buffer_size_ {0};
    std::atomic<bool> geometry_known_ {false};

    // Guards float_cb_/q15_cb_ specifically (not geometry detection,
    // which must still run while this is false). False from
    // construction until start() sets it. This exists because the very
    // first process() callback runs *inside* create_streams() — before
    // audio_engine::initialize() has called pipeline_->prepare() — so
    // calling the DSP callback that early writes into pipeline buffers
    // that do not exist yet. geometry_known_ alone is not enough to
    // gate this: a second callback can arrive before create_streams()
    // finishes pausing the stream, same problem, narrower window. See
    // on_capture_process() and start().
    std::atomic<bool> streaming_ready_ {false};
  

    // ------------------------------------------------------------------
    // Application callbacks and mode
    // ------------------------------------------------------------------
    float_callback float_cb_;
    q15_callback   q15_cb_;
    bool           is_q15_mode_ {false};

    // Pre-allocated conversion buffers for Q1.15 mode (never resized in RT).
    core::vector64<float>  interleave_buf_;
    core::vector64<q15_t>  q15_in_buf_;
    core::vector64<q15_t>  q15_out_buf_;

    // Scratch buffer: capture writes here; playback reads from it.
    // Access is safe because PipeWire serialises capture and playback
    // within the same driver quantum on the same thread.
    core::vector64<float>  capture_scratch_;
};

} // namespace dsp

#endif // PIPEWIRE_BACKEND_H
