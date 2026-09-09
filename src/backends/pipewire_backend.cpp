/**
 * @file pipewire_backend.cpp
 * @brief Native PipeWire audio driver implementation.
 * @version v1.1.2
 *
 * Copyright (C) 2023-2026  Pablo Alvarado
 * EL5805 Procesamiento Digital de Señales
 * Escuela de Ingeniería Electrónica
 * Tecnológico de Costa Rica
 *
 * All rights reserved.
 *
 * See pipewire_backend.h for the full license text and design notes.
 */

#include "backends/pipewire_backend.h"

#include "core/audio_types.h"

#include <spa/param/audio/format-utils.h>
#include <spa/utils/result.h>

#include <iostream>
#include <stdexcept>
#include <cstring>

namespace dsp {

  namespace {
    // How long create_streams() blocks waiting for the server to negotiate
    // a buffer format (i.e. for the first process() callback) before
    // giving up. See the design note in pipewire_backend.h for why this
    // wait exists at all.
    constexpr int kNegotiationTimeoutSec = 5;
  }  // namespace 

  // ---------------------------------------------------------------------------
  // Construction / destruction
  // ---------------------------------------------------------------------------

  pipewire_backend::pipewire_backend() {
    // pw_init may be called multiple times safely; argc/argv are not needed.
    pw_init(nullptr, nullptr);
  }

  pipewire_backend::~pipewire_backend() {
    stop();
    pw_deinit();
  }

  // ---------------------------------------------------------------------------
  // initialize() — float mode
  // ---------------------------------------------------------------------------

  bool pipewire_backend::initialize(std::string_view client_name,
				    float_callback cb) {
    float_cb_     = std::move(cb);
    is_q15_mode_  = false;
    return create_streams(client_name);
  }

  // ---------------------------------------------------------------------------
  // initialize() — Q1.15 mode
  // ---------------------------------------------------------------------------

  bool pipewire_backend::initialize(std::string_view client_name,
				    q15_callback cb) {
    q15_cb_       = std::move(cb);
    is_q15_mode_  = true;
    return create_streams(client_name);
  }

  // ---------------------------------------------------------------------------
  // start() / stop()
  // ---------------------------------------------------------------------------

  bool pipewire_backend::start() {

    // create_streams() (called from initialize()) already connected
    // both streams and waited for geometry to be negotiated, then
    // paused them again — see the design note in pipewire_backend.h.
    // Starting audio flow is then just resuming them, the same two-
    // phase split every other backend has between initialize() and
    // start().
    if (!loop_ || !capture_ || !playback_) return false;

    // Set before resuming the streams, under the lock, so no process()
    // callback can observe capture_/playback_ as active while this is
    // still false. See the member comment on streaming_ready_.   
    pw_thread_loop_lock(loop_);
    streaming_ready_.store(true, std::memory_order_release);
    pw_stream_set_active(capture_, true);
    pw_stream_set_active(playback_, true);
    pw_thread_loop_unlock(loop_);

    std::cout << "I> PipeWire: streams connected "
              << "(capture → DSP → playback).\n";
    return true;
  }
  
  void pipewire_backend::stop() {
    if (loop_) {
      pw_thread_loop_stop(loop_);
    }
    destroy_streams();
  }

  // ---------------------------------------------------------------------------
  // create_streams() — builds the PW object graph
  // ---------------------------------------------------------------------------

  bool pipewire_backend::create_streams(std::string_view client_name) {
    loop_ = pw_thread_loop_new(client_name.data(), nullptr);
    if (!loop_) {
      std::cerr << "E> PipeWire: pw_thread_loop_new failed.\n";
      return false;
    }

    context_ = pw_context_new(pw_thread_loop_get_loop(loop_),
			      nullptr, 0);
    if (!context_) {
      std::cerr << "E> PipeWire: pw_context_new failed.\n";
      return false;
    }

    // The loop thread must be running before we connect anything:
    // core/stream connection and format negotiation both happen via
    // events the loop dispatches, and we are about to block below
    // waiting for one of those events (the first process() callback).
    if (pw_thread_loop_start(loop_) < 0) {
      std::cerr << "E> PipeWire: failed to start thread loop.\n";
      return false;
    }
    
    pw_thread_loop_lock(loop_);

    core_ = pw_context_connect(context_, nullptr, 0);
    if (!core_) {
      pw_thread_loop_unlock(loop_);
      std::cerr << "E> PipeWire: pw_context_connect failed — "
	"is PipeWire running?\n";
      return false;
    }

    // ----- Capture stream -----
    std::memset(&capture_events_, 0, sizeof(capture_events_));
    capture_events_.version       = PW_VERSION_STREAM_EVENTS;
    capture_events_.process       = on_capture_process;
    capture_events_.state_changed = on_stream_state_changed;

    const std::string capture_name = std::string(client_name) + ".capture";
    capture_ = pw_stream_new(core_,
			     capture_name.c_str(),
			     pw_properties_new(
					       PW_KEY_MEDIA_TYPE,     "Audio",
					       PW_KEY_MEDIA_CATEGORY, "Capture",
					       PW_KEY_MEDIA_ROLE,     "DSP",
					       // Force synchronous execution with playback
					       PW_KEY_NODE_GROUP,     client_name.data(),					       
					       nullptr));
    if (!capture_) {
      pw_thread_loop_unlock(loop_);
      std::cerr << "E> PipeWire: failed to create capture stream.\n";
      return false;
    }
    pw_stream_add_listener(capture_, &capture_listener_,
			   &capture_events_, this);

    // ----- Playback stream -----
    std::memset(&playback_events_, 0, sizeof(playback_events_));
    playback_events_.version = PW_VERSION_STREAM_EVENTS;
    playback_events_.process = on_playback_process;

    const std::string playback_name = std::string(client_name) + ".playback";
    playback_ = pw_stream_new(core_,
			      playback_name.c_str(),
			      pw_properties_new(
						PW_KEY_MEDIA_TYPE,     "Audio",
						PW_KEY_MEDIA_CATEGORY, "Playback",
						PW_KEY_MEDIA_ROLE,     "DSP",
						// Force synchronous execution with capture
						PW_KEY_NODE_GROUP,     client_name.data(),
						nullptr));
    if (!playback_) {
      pw_thread_loop_unlock(loop_);
      std::cerr << "E> PipeWire: failed to create playback stream.\n";
      return false;
    }
    pw_stream_add_listener(playback_, &playback_listener_,
			   &playback_events_, this);

    // ----- Connect both streams and negotiate a format -----
    //
    // We ask for a sample format only; the block size (quantum) is
    // whatever the server picks, not something we request or force
    // (see the design note at the top of pipewire_backend.h for why).
    const spa_pod* capture_params[1] {};
    uint8_t capture_buf[1024];
    spa_pod_builder capture_b = SPA_POD_BUILDER_INIT(capture_buf,
						     sizeof(capture_buf));
    spa_audio_info_raw capture_info = SPA_AUDIO_INFO_RAW_INIT(
							      .format   = SPA_AUDIO_FORMAT_F32,
							      .rate     = static_cast<uint32_t>(sample_rate_),
							      .channels = 1
							      );
    capture_params[0] = spa_format_audio_raw_build(&capture_b,
						   SPA_PARAM_EnumFormat, &capture_info);

    pw_stream_connect(capture_,
                      PW_DIRECTION_INPUT,
                      PW_ID_ANY,
                      static_cast<pw_stream_flags>(
						   PW_STREAM_FLAG_AUTOCONNECT |
						   PW_STREAM_FLAG_MAP_BUFFERS |
						   PW_STREAM_FLAG_RT_PROCESS),
                      capture_params, 1);

    const spa_pod* playback_params[1] {};
    uint8_t playback_buf[1024];
    spa_pod_builder playback_b = SPA_POD_BUILDER_INIT(playback_buf,
						      sizeof(playback_buf));
    spa_audio_info_raw playback_info = SPA_AUDIO_INFO_RAW_INIT(
							       .format   = SPA_AUDIO_FORMAT_F32,
							       .rate     = static_cast<uint32_t>(sample_rate_),
							       .channels = 1
							       );
    playback_params[0] = spa_format_audio_raw_build(&playback_b,
						    SPA_PARAM_EnumFormat, &playback_info);

    pw_stream_connect(playback_,
                      PW_DIRECTION_OUTPUT,
                      PW_ID_ANY,
                      static_cast<pw_stream_flags>(
						   PW_STREAM_FLAG_AUTOCONNECT |
						   PW_STREAM_FLAG_MAP_BUFFERS |
						   PW_STREAM_FLAG_RT_PROCESS),
                      playback_params, 1);

    // ----- Block until on_capture_process() has recorded real geometry -----
    //
    // audio_engine::initialize() reads buffer_size() synchronously right
    // after our initialize() returns, so it must be correct by then —
    // there is no PipeWire call that hands us the negotiated quantum
    // synchronously, only the first process() callback does. That
    // callback runs on this same loop and signals us once it has
    // recorded sample_rate_ / buffer_size_ (see on_capture_process()).
    while (!geometry_known_.load(std::memory_order_acquire)) {
      if (pw_thread_loop_timed_wait(loop_, kNegotiationTimeoutSec) < 0) {
	pw_thread_loop_unlock(loop_);
	std::cerr << "E> PipeWire: timed out after "
		  << kNegotiationTimeoutSec
		  << "s waiting for the server to negotiate a buffer "
	  "format — is a default source/sink connected?\n";
	return false;
      }
    }

    // Geometry is known. Pause both streams again so real audio only
    // starts flowing once start() is called — the same "negotiate in
    // initialize(), produce sound only in start()" contract every
    // other backend already follows.
    pw_stream_set_active(capture_, false);
    pw_stream_set_active(playback_, false);

    
    pw_thread_loop_unlock(loop_);
    return true;
  }

  // ---------------------------------------------------------------------------
  // destroy_streams()
  // ---------------------------------------------------------------------------

  void pipewire_backend::destroy_streams() {
    if (capture_) {
      pw_stream_destroy(capture_);
      capture_ = nullptr;
    }
    if (playback_) {
      pw_stream_destroy(playback_);
      playback_ = nullptr;
    }
    if (core_) {
      pw_core_disconnect(core_);
      core_ = nullptr;
    }
    if (context_) {
      pw_context_destroy(context_);
      context_ = nullptr;
    }
    if (loop_) {
      pw_thread_loop_destroy(loop_);
      loop_ = nullptr;
    }
  }

  // ---------------------------------------------------------------------------
  // on_capture_process — called from PW real-time thread
  //
  // Dequeues one buffer from the capture stream, runs the DSP callback,
  // and stores the result in capture_scratch_ for the playback callback
  // to pick up in the same quantum.
  // ---------------------------------------------------------------------------

  void pipewire_backend::on_capture_process(void* userdata) {
    auto* self = static_cast<pipewire_backend*>(userdata);

    pw_buffer* pw_buf = pw_stream_dequeue_buffer(self->capture_);
    if (!pw_buf) return;

    // Once marked dead (mark_fatal_error(), below, or from
    // on_playback_process()) we never touch the fixed-size buffers
    // again — just recycle PipeWire's buffer and leave. is_alive() is
    // how the rest of the program is expected to notice and unwind.
    if (!self->is_alive()) {
      pw_stream_queue_buffer(self->capture_, pw_buf);
      return;
    }
 
    spa_buffer* buf    = pw_buf->buffer;
    const auto  n_frames = buf->datas[0].chunk->size / sizeof(float);
    auto* samples = static_cast<float*>(buf->datas[0].data);

    if (!samples || n_frames == 0) {
      pw_stream_queue_buffer(self->capture_, pw_buf);
      return;
    }

    if (!self->geometry_known_.load(std::memory_order_relaxed)) {
      // First callback: this is the negotiated geometry
      // create_streams() is blocked waiting for. Record it and
      // wake that waiter (see create_streams() in this file).
      self->buffer_size_ = n_frames;
      self->capture_scratch_.resize(n_frames);
      if (self->is_q15_mode_) {
	self->q15_in_buf_.resize(n_frames);
	self->q15_out_buf_.resize(n_frames);
      }
      self->geometry_known_.store(true, std::memory_order_release);
      pw_thread_loop_signal(self->loop_, false);
    } else if (n_frames != self->buffer_size_) {
      // The server renegotiated the quantum after every downstream
      // buffer was already sized for buffer_size_ (see the design
      // note in pipewire_backend.h). We do not support live
      // reconfiguration: stop before writing past those buffers.
      self->mark_fatal_error(
	    "PipeWire: block size changed at runtime (the server "
	    "renegotiated its quantum) — this build does not support "
            "live reconfiguration; stopping.");
      pw_stream_queue_buffer(self->capture_, pw_buf);
      return;      
    }

    if (!self->streaming_ready_.load(std::memory_order_acquire)) {
      // Geometry is known (we may be the very callback that just
      // learned it, or a later one squeezed in before create_streams()
      // finished pausing the stream), but start() has not run yet, so
      // audio_engine::initialize() has not called pipeline_->prepare()
      // — the pipeline's internal buffers do not exist. Recycle the
      // buffer without touching float_cb_/q15_cb_/capture_scratch_'s
      // contents. Harmless: on_playback_process reads capture_scratch_
      // regardless, and it is zero-initialized silence until this
      // starts running for real.
      pw_stream_queue_buffer(self->capture_, pw_buf);
      return;
    }
    
    const std::span<const float> in{samples, n_frames};
    std::span<float> out{self->capture_scratch_.data(), n_frames};

    if (!self->is_q15_mode_ && self->float_cb_) {
      self->float_cb_(in, out);
    } else if (self->is_q15_mode_ && self->q15_cb_) {
      for (std::size_t i = 0; i < n_frames; ++i)
	self->q15_in_buf_[i] = fixed_point::to_q15(samples[i]);

      self->q15_cb_(
		    std::span<const q15_t>{self->q15_in_buf_.data(),  n_frames},
		    std::span<q15_t>      {self->q15_out_buf_.data(), n_frames});

      for (std::size_t i = 0; i < n_frames; ++i)
	out[i] = fixed_point::to_float(self->q15_out_buf_[i]);
    } else {
      // No callback registered yet — pass through silently.
      std::copy(in.begin(), in.end(), out.begin());
    }

    pw_stream_queue_buffer(self->capture_, pw_buf);
  }

  // ---------------------------------------------------------------------------
  // on_playback_process — called from PW real-time thread
  //
  // Dequeues one playback buffer and copies from capture_scratch_.
  // PipeWire guarantees capture runs before playback in the same quantum
  // when both streams share the same driver.
  // ---------------------------------------------------------------------------

  void pipewire_backend::on_playback_process(void* userdata) {
    auto* self = static_cast<pipewire_backend*>(userdata);

    pw_buffer* pw_buf = pw_stream_dequeue_buffer(self->playback_);
    if (!pw_buf) return;

    if (!self->is_alive()) {
      pw_stream_queue_buffer(self->playback_, pw_buf);
      return;
    }
    
    spa_buffer* buf     = pw_buf->buffer;

    // Playback buffers arrive empty (chunk->size == 0). Use the requested frame
    // count from the server, falling back to maximum capacity if unspecified.
    const auto  n_frames = pw_buf->requested ? 
        pw_buf->requested : (buf->datas[0].maxsize / sizeof(float));
    auto* dst = static_cast<float*>(buf->datas[0].data);

    if (!dst || n_frames == 0) {
      pw_stream_queue_buffer(self->playback_, pw_buf);
      return;
    }

    // geometry_known_ can still be false here if this is the very
    // first quantum and on_playback_process() happened to run before
    // on_capture_process() recorded geometry — that race is benign
    // (available below is just 0 a moment longer), so only compare
    // once there is a buffer_size_ to compare against.
    if (self->geometry_known_.load(std::memory_order_relaxed) &&
        n_frames != self->buffer_size_) {
      self->mark_fatal_error(
          "PipeWire: block size changed at runtime (the server "
	  "renegotiated its quantum) — this build does not support "
	  "live reconfiguration; stopping.");
      pw_stream_queue_buffer(self->playback_, pw_buf);
      return;
    }
    
    const std::size_t available = self->capture_scratch_.size();
    const std::size_t to_copy   = std::min(n_frames, available);

    std::copy(self->capture_scratch_.data(),
              self->capture_scratch_.data() + to_copy,
              dst);

    // Zero-fill if playback requested more frames than capture produced.
    if (to_copy < n_frames)
      std::fill(dst + to_copy, dst + n_frames, 0.0F);

    buf->datas[0].chunk->offset = 0;
    buf->datas[0].chunk->stride = sizeof(float);
    buf->datas[0].chunk->size   = static_cast<uint32_t>(n_frames * sizeof(float));

    pw_stream_queue_buffer(self->playback_, pw_buf);
  }

  // ---------------------------------------------------------------------------
  // on_stream_state_changed — informational only
  // ---------------------------------------------------------------------------

  void pipewire_backend::on_stream_state_changed(void*           userdata,
						 pw_stream_state old_state,
						 pw_stream_state new_state,
						 const char*     error) {
    (void)userdata;
    (void)old_state;
    if (new_state == PW_STREAM_STATE_ERROR) {
      std::cerr << "E> PipeWire stream error: "
		<< (error ? error : "(unknown)") << "\n";
    } else {
      std::cout << "I> PipeWire stream: "
		<< pw_stream_state_as_string(new_state) << "\n";
    }
  }

} // namespace dsp
