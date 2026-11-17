// Pico 2 W hexapod firmware — live gait + posture pipeline (plan parts 01-10).
//
// Brings up the toolchain-critical surfaces every later part depends on:
//   - USB-CDC stdio for debug logging,
//   - cyw43_arch (onboard LED; Bluetooth via Bluepad32 in part 02),
//   - a time_us_64()-based 200 Hz cooperative control loop.
//
// Part 02 adds Bluetooth teleop (bt_teleop). Part 03 adds the Servo 2040 slave
// link (servo_out) over the Chica UART. Parts 05-09 build up the control brain
// (gait, IK, velocity shaping, posture, failsafes).
//
// Part 10 (Tier 2) factors that brain out of this file into the target-agnostic
// hexa::pipeline::Pipeline, so the exact same tick source drives the Pico here
// AND the Gazebo bridge (hexa_pico_bridge) with no #ifdefs — a link-time swap of
// the hardware seam. main.cpp is now the Pico composition of that seam: it owns
// the input source (bt_teleop over Bluepad32/BTstack), the servo sink (servo_out
// over the Chica UART), the clock (time_us_64), the onboard LED, and all the
// USB-CDC logging. Each 200 Hz tick it samples the seam into a TickInput, runs
// Pipeline::tick(), and applies the TickResult — command the 18 joints, drive
// the relay + status LED, and log the teleop / gait / safety events.
//
// The engine cold-starts FOLDED and stays there (holding the folded pose) until
// the user presses the init button, so an unpaired or idle controller never
// moves the legs. Safety: the legs move to the standing stance during INITIALIZE
// and then walk — bench the robot on a stand with the feet clear before flashing.

#include <malloc.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <iterator>

#include "pico/multicore.h"
#include "pico/stdlib.h"

#include "bt_teleop.hpp"
#include "button.hpp"
#include "config_generated.hpp"
#include "dbg.hpp"
#include "energize_sweep.hpp"
#include "face.hpp"
#include "face_policy.hpp"  // undervoltFlags: supervisor rung -> face battery flags
#include "gait/engine.hpp"
#include "leg_index.hpp"
#include "pipeline.hpp"
#include "servo_out.hpp"
#include "supervisor.hpp"

namespace {

// The 200 Hz tick geometry is the pipeline's shared contract (5 ms period, 1 ms
// overrun slack, 0.005 s dt). Reuse those so the scheduler here and the engine /
// supervisor inside the pipeline never drift apart.
using hexa::pipeline::kDt;
using hexa::pipeline::kTickPeriodUs;

constexpr uint64_t kHeartbeatUs = 1'000'000;  // 1 s
constexpr uint64_t kJoyDumpUs = 250'000;      // 4 Hz teleop dump (part 02 verify)

// Status-LED blink half-periods (one LED toggle per interval).
constexpr uint64_t kLedSlowUs = 500'000;  // 1 Hz — idle / stand / scanning
constexpr uint64_t kLedFastUs = 100'000;  // 5 Hz — fault / low battery / link lost

// ── Free-heap probe (RP2350 newlib) ────────────────────────────────────────
// The forked engine keys legs by std::string and allocates per tick (see the
// overview's std::map note). Track free heap over a soak to catch fragmentation
// drift before it exhausts. __StackLimit / end are the linker's heap window.
extern "C" char __StackLimit;  // top of the heap arena
extern "C" char end;           // bottom of the heap (first byte after .bss)

uint32_t heap_total_bytes() {
  return static_cast<uint32_t>(&__StackLimit - &end);
}
uint32_t heap_free_bytes() {
  return heap_total_bytes() - static_cast<uint32_t>(mallinfo().uordblks);
}

const char* mode_name(hexa::teleop::Mode m) {
  switch (m) {
    case hexa::teleop::Mode::Posture: return "posture";
    case hexa::teleop::Mode::Gait: return "gait";
    case hexa::teleop::Mode::Animation: return "animation";
  }
  return "?";
}

// Turn a status-LED pattern into an on/off level for the current wall time.
bool led_level(hexa::supervisor::LedPattern p, uint64_t now_us) {
  using P = hexa::supervisor::LedPattern;
  switch (p) {
    case P::kSolid: return true;
    case P::kFastBlink: return (now_us / kLedFastUs) % 2 == 0;
    case P::kSlowBlink: return (now_us / kLedSlowUs) % 2 == 0;
  }
  return false;
}

// ── core1 ───────────────────────────────────────────────────────────────────
// main.cpp owns BOTH core schedulers. core1 is shared between cyw43/BTstack and
// the face render loop, and neither subsystem should be scheduling the other, so
// the composition point schedules both. Neither module includes the other.
//
// Its own stack: multicore_launch_core1's default is __StackOneBottom..Top in
// SCRATCH_X — only 2048 bytes, and it already carries BTstack's IRQ frames. The
// render call chain (EyeAnim -> drawEye -> u8g2_DrawPixel -> present -> the u8x8
// cad/byte chain) adds several hundred bytes of thread-mode frame underneath
// them. 8 KB in main SRAM, painted so the heartbeat can report the high-water
// mark, beats finding the overflow as a boot-time HardFault.
constexpr uint32_t kStackPaint = 0xC0FFEE00u;
uint32_t g_core1_stack[2048];  // 8 KB

void paint_core1_stack() {
    for (uint32_t& w : g_core1_stack) w = kStackPaint;
}

// Bytes of g_core1_stack ever touched (the stack grows down from the top).
uint32_t core1_stack_used_bytes() {
    std::size_t clean = 0;
    while (clean < std::size(g_core1_stack) && g_core1_stack[clean] == kStackPaint) {
        ++clean;
    }
    return static_cast<uint32_t>((std::size(g_core1_stack) - clean) * sizeof(uint32_t));
}

// Two independent deadlines, one sleep. The LED wants a 5 ms cadence; the face
// wants 1/kFaceRenderHz (33.3 ms at 30 Hz). Running both off one 5 ms grid would
// quantize the render to 35 ms, and the SCANNING spinner steps every 33 ms
// (EyeAnim.cpp), so the phase would double-step roughly every 16 frames — a
// visible hitch about twice a second, in the state the robot idles in.
//
// Do NOT move this work into an async_context worker: those run inside the cyw43
// context's IRQ handler holding the context lock, so a ~2.4 ms panel flush would
// block BTstack's own work items, and mutex_enter_blocking is illegal from IRQ
// context. A blocking flush HERE is free: spi_write_blocking polls with
// interrupts enabled, so the BT IRQ preempts it and servicing is unaffected.
void core1_loop() {
    const uint64_t render_period_us =
        static_cast<uint64_t>(1.0e6f / hexa::config::kFaceRenderHz);
    absolute_time_t next_led = get_absolute_time();
    absolute_time_t next_render = get_absolute_time();

    while (true) {
        if (time_reached(next_led)) {
            bt_teleop::core1_poll_led();
            next_led = delayed_by_us(next_led, 5000);
        }
        if (time_reached(next_render)) {
            face::render_tick();
            next_render = delayed_by_us(next_render, render_period_us);
        }

        // Catch-up guard: delayed_by_us advances from the previous TARGET, so a
        // body that overran its period would leave the deadline permanently in
        // the past and sleep_until would return immediately forever.
        const absolute_time_t now = get_absolute_time();
        if (absolute_time_diff_us(now, next_led) < 0) next_led = now;
        if (absolute_time_diff_us(now, next_render) < 0) next_render = now;

        sleep_until(absolute_time_min(next_led, next_render));
    }
}

void core1_entry() {
    if (!bt_teleop::core1_init()) {
        bt_teleop::core1_signal(false);
        while (true) sleep_ms(1000);  // core0's wait_ready() returns false and halts
    }
    face::core1_init();  // panel SPI/GPIO belong to the core that renders
    bt_teleop::core1_signal(true);
    core1_loop();
}

void dump_joy(bool connected, const int16_t axes[bt_teleop::kNumAxes], uint32_t buttons) {
    HEXA_DBG("[joy] %s LX=%6d LY=%6d L2=%6d RX=%6d RY=%6d R2=%6d DX=%6d DY=%6d btns=0x%02lx\n",
           connected ? "conn" : "idle",
           axes[bt_teleop::kLeftStickX], axes[bt_teleop::kLeftStickY], axes[bt_teleop::kL2],
           axes[bt_teleop::kRightStickX], axes[bt_teleop::kRightStickY], axes[bt_teleop::kR2],
           axes[bt_teleop::kDpadX], axes[bt_teleop::kDpadY],
           static_cast<unsigned long>(buttons));
}

}  // namespace

int main() {
    HEXA_DBG_INIT();

    // bt_teleop owns cyw43_arch init (same chip the onboard LED hangs off of),
    // but it comes up on core1 — see core1_entry above. init() only readies the
    // cross-core snapshot, so a read() before core1 has progressed is safe.
    bt_teleop::init();
    // Face config + mutex must exist before core1 starts rendering against them.
    face::init();
    button::init();
    paint_core1_stack();
    multicore_launch_core1_with_stack(&core1_entry, g_core1_stack,
                                      sizeof(g_core1_stack));
    if (!bt_teleop::wait_ready()) {
        while (true) {
            HEXA_DBG("[boot] bt_teleop init failed\n");
            sleep_ms(1000);
        }
    }

    // Servo 2040 Chica link (part 03): bring up the UART. The rail stays DROPPED
    // at boot — the pipeline's supervisor energizes it once the link is up in any
    // non-FAULT engine state (so normally as soon as a pad pairs, while the engine
    // is still FOLDED) and drops it on a clean fold or a critical battery.
    servo_out::init();
    servo_out::set_relay(false);
    bool relay_state = false;

    // Inrush stagger: the board drives a servo only once we SET it, so at the
    // relay OFF->ON edge the legs come up one at a time rather than all 18 servos
    // leaving limp in the same tick. Same policy the ROS hexa_hardware plugin runs.
    hexa::EnergizeSweep sweep(
        static_cast<float>(hexa::config::kSweepLegIntervalMs) * 1e-3f);

    // The whole control brain (parts 05-09): teleop mapping, velocity shaping,
    // gait engine, posture stack, and the failsafe supervisor, built from the
    // baked config. It starts FOLDED and holds the folded pose until the init
    // button is pressed.
    hexa::pipeline::Pipeline pipeline;

    hexa::supervisor::LedPattern led_pattern = hexa::supervisor::LedPattern::kSlowBlink;
    // Last announced undervoltage rung, for the edge-triggered [safety] log.
    hexa::supervisor::UndervoltStage undervolt_stage =
        hexa::supervisor::UndervoltStage::kNone;

    HEXA_DBG("\n=== hexa Pico 2 W firmware ===\n");
    HEXA_DBG("board: pico2_w (RP2350)  build: %s %s\n", __DATE__, __TIME__);
    HEXA_DBG("stdio: USB-CDC   scheduler: %llu us tick (%.0f Hz)\n",
           (unsigned long long)kTickPeriodUs, 1e6 / (double)kTickPeriodUs);
    HEXA_DBG("bt: not scanning; bonded classic pads reconnect, hold the "
           "bluetooth button to pair (or to bring back a BLE pad)\n");
    HEXA_DBG("servo: Chica UART up (uart0 GP0/GP1 @ 921600); rail DROPPED "
           "(arms on link-up, energizes %d legs %d ms apart)\n",
           hexa::kNumLegs, hexa::config::kSweepLegIntervalMs);
    HEXA_DBG("teleop: press init (start) to stand; sticks drive once standing\n");
    HEXA_DBG("safety: input timeout %.2f s, battery GET every %d ticks, heap %lu B "
           "free\n",
           (double)hexa::config::kInputTimeoutS, hexa::config::kGetPeriodTicks,
           (unsigned long)heap_free_bytes());

    HEXA_DBG("boot ok — entering loop\n");

    uint64_t next_tick_us = time_us_64();
    uint64_t next_beat_us = time_us_64();
    uint64_t next_joy_us = time_us_64();
    uint32_t heartbeat = 0;
    uint32_t tick_count = 0;  // control ticks since boot (paces the battery GET)

    // Latest part-03 servo-link measurements (logged with the 1 Hz heartbeat).
    uint64_t last_set_burst_us = 0;  // wall time of one command_all() SET burst
    uint64_t last_compute_us = 0;    // aux collect + Pipeline::tick() per tick
    uint64_t last_get_rt_us = 0;     // decode time of the last aux collect
    bool aux_pending = false;        // a request_aux() awaits collect_aux()
    bool last_batt_ok = false;
    float last_batt_v = 0.0f;
    float last_batt_i = 0.0f;
    bool last_fault = false;  // level-latched over-current STATUS (see GET block)
    int last_unreachable = 0;
    uint32_t min_free_heap = heap_free_bytes();  // soak low-water mark

    // Latest commanded joint angles (for the heartbeat dump). Seeded with the
    // standing pose so the pre-first-tick heartbeat has valid values.
    float theta[servo_out::kNumJoints];
    for (std::size_t i = 0; i < hexa::kNumLegs; ++i) {
        theta[i * 3 + 0] = pipeline.standing_pose()[i][0];
        theta[i * 3 + 1] = pipeline.standing_pose()[i][1];
        theta[i * 3 + 2] = pipeline.standing_pose()[i][2];
    }

    while (true) {
        const uint64_t now_us = time_us_64();

        // Service hook (no-op in the background-serviced build).
        bt_teleop::pump();

        // 200 Hz control tick: sample the seam (gamepad, battery, clock), run the
        // shared pipeline, and apply its result over the same servo_out path
        // part 05 established.
        if (now_us >= next_tick_us) {
            next_tick_us += kTickPeriodUs;
            // Catch-up guard: after a stall (e.g. a blocking CDC write), drop the
            // missed ticks rather than run them back to back with a fixed kDt.
            if (next_tick_us <= now_us) next_tick_us = now_us + kTickPeriodUs;

            const uint64_t c0 = time_us_64();

            int16_t axes[bt_teleop::kNumAxes];
            uint32_t buttons;
            const bool bt_connected = bt_teleop::read(axes, buttons);

            // Battery + STATUS telemetry: a Chica GET pair requested every
            // kGetPeriodTicks ticks (hardware.yaml get_period_ticks) and
            // collected on the next tick, so the tick never waits on the board.
            bool batt_fresh = false;
            if (aux_pending) {
                aux_pending = false;
                const uint64_t g0 = time_us_64();
                const servo_out::AuxReading aux = servo_out::collect_aux();
                last_batt_ok = aux.battery_ok;
                if (aux.battery_ok) {
                    last_batt_v = aux.voltage_v;
                    last_batt_i = aux.current_a;
                }
                // Over-current STATUS: level-latched (mirror the ROS locomotion
                // node) — hold the last known level while a poll fails, and only
                // clear on a fresh clean read. The pipeline turns hardware_fault
                // into the FAULT latch + relay-disarm; recovery is the operator
                // pressing init once STATUS reads clean (manual re-init).
                if (aux.status_ok) {
                    if (aux.tripped && !last_fault) {
                        HEXA_DBG("[safety] OVER-CURRENT trip: %.1f A — rail "
                               "dropped; clear the fault then press init to "
                               "recover\n", (double)aux.trip_amps);
                    } else if (!aux.tripped && last_fault) {
                        HEXA_DBG("[safety] over-current STATUS cleared — press "
                               "init to re-arm\n");
                    }
                    last_fault = aux.tripped;
                }
                last_get_rt_us = time_us_64() - g0;
                batt_fresh = last_batt_ok;
            }
            if (tick_count % hexa::config::kGetPeriodTicks == 0) {
                servo_out::request_aux();
                aux_pending = true;
            }
            ++tick_count;

            hexa::pipeline::TickInput in;
            in.now_us = now_us;
            in.axes = axes;
            in.buttons = buttons;
            in.bt_connected = bt_connected;
            in.last_input_us = bt_teleop::last_data_us();
            in.battery_valid = batt_fresh;
            in.battery_v = last_batt_v;
            in.hardware_fault = last_fault;
            in.dt = kDt;
            const hexa::pipeline::TickResult res = pipeline.tick(in);

            // ── Teleop event logs (the pipeline resolved them; we narrate) ──
            if (res.mode_changed) {
                HEXA_DBG("[teleop] mode=%s\n", mode_name(res.mode));
            }
            if (res.init_request) {
                using IA = hexa::pipeline::InitAction;
                if (res.init_action == IA::kInitialized) {
                    HEXA_DBG("[teleop] init: FOLDED -> INITIALIZE\n");
                } else if (res.init_action == IA::kFoldRequested) {
                    HEXA_DBG("[teleop] init: fold requested (state=%s)\n",
                           hexa::gait::state_value(pipeline.engine().state()).c_str());
                }
            }
            if (res.has_animation_name) {
                if (res.animation_accepted) {
                    HEXA_DBG("[teleop] animation=%s\n", res.animation_name.c_str());
                } else {
                    HEXA_DBG("[teleop] animation=%s dropped (unknown)\n",
                           res.animation_name.c_str());
                }
            }
            if (res.has_gait_select) {
                if (res.gait_accepted) {
                    HEXA_DBG("[teleop] gait -> %s (linear_max=%.3f m/s, "
                           "angular_max=%.3f rad/s)\n",
                           res.gait_select.c_str(), (double)res.gait_linear_max,
                           (double)res.gait_angular_z_max);
                } else {
                    HEXA_DBG("[teleop] gait -> %s dropped (state=%s)\n",
                           res.gait_select.c_str(),
                           hexa::gait::state_value(pipeline.engine().state()).c_str());
                }
            }

            // Relay discipline: drive the rail to the armed state, logging edges.
            // The edge also (re)starts the per-leg energize sweep, so a cold start
            // and an over-current recovery stagger the inrush identically.
            if (res.relay_energized != relay_state) {
                servo_out::set_relay(res.relay_energized);
                relay_state = res.relay_energized;
                if (relay_state) {
                    sweep.arm();
                } else {
                    sweep.disarm();
                }
                HEXA_DBG("[safety] relay %s (state=%s%s)\n",
                       relay_state ? "ENERGIZED" : "dropped",
                       hexa::gait::state_value(pipeline.engine().state()).c_str(),
                       res.decision.undervolt_cutoff ? ", undervoltage cutoff" : "");
            }
            led_pattern = res.decision.led;

            // Face policy step (core0): map the pipeline state to the eye
            // expression/gaze and hand a render target to core1. Cheap —
            // rate-limited to kFaceUpdateRateHz inside face::tick.
            {
                const face::BatteryFlags batt =
                    face::undervoltFlags(res.decision.undervolt_stage);
                face::FaceState fs;
                fs.engine_state = res.engine_state;
                fs.vx = res.cmd_vx;
                fs.vy = res.cmd_vy;
                fs.wz = res.cmd_wz;
                fs.x = res.pose_x;
                fs.y = res.pose_y;
                fs.roll = res.pose_roll;
                fs.pitch = res.pose_pitch;
                fs.yaw = res.pose_yaw;
                fs.battery_low = batt.low;
                fs.battery_critical = batt.critical;
                // Genuinely scanning, not merely unpaired: pairing is gated
                // behind the button now, so an idle unpaired robot is not
                // discoverable and must not wear the spinner.
                fs.busy = bt_teleop::scanning();
                fs.gesture = res.gesture;
                if (res.has_animation_name && res.animation_accepted) {
                    fs.animation_event = true;
                    fs.animation_name = res.animation_name;
                }
                face::tick(fs, static_cast<double>(now_us) * 1e-6);
            }

            // Front-panel buttons: info -> battery screen; bluetooth ->
            // controller screen, hold -> pairing.
            button::tick(static_cast<double>(now_us) * 1e-6, bt_connected,
                         last_batt_ok, last_batt_v);

            // Undervoltage ladder edges. The Pico has no buzzer — the tune spool
            // is a Pi-host mechanism — so rung 1 shows up as the fast-blink LED
            // (the supervisor already faults on any rung) plus this line. Rungs 2
            // and 3 announce themselves through the relay log above.
            if (res.decision.undervolt_stage != undervolt_stage) {
                undervolt_stage = res.decision.undervolt_stage;
                HEXA_DBG("[safety] undervoltage rung %u/3 (%.2f V)%s\n",
                       static_cast<unsigned>(undervolt_stage),
                       static_cast<double>(last_batt_v),
                       res.undervolt_fold_requested ? " — folding" : "");
            }

            last_unreachable = res.unreachable;
            std::copy(std::begin(res.theta), std::end(res.theta), std::begin(theta));
            last_compute_us = time_us_64() - c0;

            const uint64_t t0 = time_us_64();
            servo_out::command_legs(res.theta, sweep.step(kDt));
            last_set_burst_us = time_us_64() - t0;

            const uint32_t fh = heap_free_bytes();  // soak low-water mark
            if (fh < min_free_heap) min_free_heap = fh;
        }

        // Status LED: computed every loop iteration off the latest supervisor
        // pattern (slow = idle/stand, solid = walking, fast = fault). Continuous,
        // not tied to the heartbeat, so the blink rate itself carries state. The
        // actual cyw43 GPIO write happens on core1 (which owns cyw43/BTstack) —
        // we only hand it the level, keeping the CYW43-SPI ioctl off core0's tick.
        bt_teleop::set_led(led_level(led_pattern, now_us));

        // Teleop dump: the part-02 verification surface.
        if (now_us >= next_joy_us) {
            next_joy_us += kJoyDumpUs;
            int16_t axes[bt_teleop::kNumAxes];
            uint32_t buttons;
            const bool connected = bt_teleop::read(axes, buttons);
            dump_joy(connected, axes, buttons);
        }

        // 1 Hz heartbeat: log gait + timing + safety/health state. (The LED is
        // driven continuously above; the heartbeat is log-only now.)
        if (now_us >= next_beat_us) {
            next_beat_us += kHeartbeatUs;
            HEXA_DBG("[heartbeat] %lu  up=%llu ms\n",
                   (unsigned long)heartbeat++,
                   (unsigned long long)(now_us / 1000));
            if (last_batt_ok) {
                HEXA_DBG("[servo] compute=%llu us  SET burst=%llu us  GET decode=%llu us  "
                       "batt=%.2f V %.2f A\n",
                       (unsigned long long)last_compute_us,
                       (unsigned long long)last_set_burst_us,
                       (unsigned long long)last_get_rt_us,
                       (double)last_batt_v, (double)last_batt_i);
            } else {
                HEXA_DBG("[servo] compute=%llu us  SET burst=%llu us  GET decode=%llu us  "
                       "batt=-- (no reply)\n",
                       (unsigned long long)last_compute_us,
                       (unsigned long long)last_set_burst_us,
                       (unsigned long long)last_get_rt_us);
            }
            // Gait state: current FSM state, active strategy, master phase, and the
            // l_front leg's stance flag + commanded coxa/femur/tibia.
            const int l_front = hexa::leg_index(hexa::Leg::L_FRONT) * 3;
            HEXA_DBG("[gait] state=%s strat=%s phase=%.3f  l_front(c=%.3f f=%.3f "
                   "t=%.3f) unreachable=%d/6\n",
                   hexa::gait::state_value(pipeline.engine().state()).c_str(),
                   pipeline.engine().strategy_name().c_str(),
                   (double)pipeline.engine().master_phase(),
                   (double)theta[l_front], (double)theta[l_front + 1],
                   (double)theta[l_front + 2], last_unreachable);
            // Safety / health: relay + BT + battery flags, tick jitter (measured
            // interval spread vs the 5 ms budget + deadline overruns), and the
            // soak free-heap low-water mark (fragmentation drift).
            const auto& ts = pipeline.supervisor().tick_stats();
            HEXA_DBG("[core1] stack %lu/%lu B used  face(spi=%lu Hz flushes=%llu "
                   "last=%llu us)\n",
                   (unsigned long)core1_stack_used_bytes(),
                   (unsigned long)sizeof(g_core1_stack),
                   (unsigned long)face::actual_spi_hz(),
                   (unsigned long long)face::flush_count(),
                   (unsigned long long)face::last_flush_us());
            HEXA_DBG("[safety] relay=%s bt=%s batt=%s jitter(last=%llu min=%llu "
                   "max=%llu us over=%lu/%lu) heap=%lu B (min %lu B)\n",
                   relay_state ? "on" : "off",
                   bt_teleop::connected() ? "conn" : "idle",
                   last_batt_ok ? (hexa::config::kBattery.warning_v > 0.0f
                                       ? "ok" : "ok(thr off)")
                                : "n/a",
                   (unsigned long long)ts.last_dt_us,
                   (unsigned long long)ts.min_dt_us,
                   (unsigned long long)ts.max_dt_us,
                   (unsigned long)ts.overruns, (unsigned long)ts.count,
                   (unsigned long)heap_free_bytes(),
                   (unsigned long)min_free_heap);
        }

        // Yield briefly so we don't spin the core at 100%.
        tight_loop_contents();
    }
}
