# Usage

This page closes a tracking loop end to end in one process: the
[`SimulatedDevice`](@ref) stands in for the FPGA, a heap-backed segment stands
in for the shared memory, and the test code plays the receiver, sending an arm
command and reading the events.

## Building the core

A [`LoopCore`](@ref) needs a driver, the signals it can track, and the segment
it publishes into. The segment needs one event ring per hardware channel, and
its band table should match the driver's.

```@example usage
using HardwareLoopCore, HardwareLoopProtocol, GNSSSignals
using Random: Xoshiro
const HLP = HardwareLoopProtocol

signal = GPSL1CA()
sampling_freq = 4e6
dev = SimulatedDevice(signal; sampling_frequency_hz = sampling_freq, num_channels = 2)
# The segment publishes the driver's band table (rates and intermediate
# frequencies) and the tracking loop's carrier Doppler pull-in range per signal,
# which a receiver sizes its acquisition's Doppler bins from.
signals = signal_table_entries((signal,))
seg = create_segment(nothing, SegmentConfig(; channel_count = 2, bands = driver_capabilities(dev).bands, signals))
core = LoopCore(dev, (signal,), seg)
core.config.nco_update_interval_samples
```

The NCO update interval defaults to one primary code period of the
first signal, here 1 ms or 4000 samples. A [`LoopConfig`](@ref) passed as `config` overrides it and the
other loop-wide settings; the receiver can change them later with a
`ConfigureCommand`.

## Arming a channel

The receiver hands over a satellite with an `ArmCommand` on the command ring:
the signal, the PRN, the Dopplers and the code phase it measured at
`application_sample_index`, and the correlators' sample offsets. The core programs the
device, and answers once the device has confirmed. Here channel 1 tracks the
satellite and channel 2 becomes the band's noise reference (`signal_index = 0`),
which the C/N₀ estimate is measured against. A noise reference is programmed
with TrackingLoops' noise correlator bank, three correlators 1.5 chips apart,
whatever correlator offsets its arm carries.

```@example usage
prn, doppler, code_phase = 7, 1200.0, 100.0
commands = command_ring(seg)
satellite = ArmCommand(;
    signal = :GPSL1CA,
    prn,
    carrier_doppler_hz = doppler - 10,   # a handover is never exact
    code_doppler_hz = doppler / 1540,
    code_phase_chips = code_phase,
    application_sample_index = 0,
    correlator_sample_offsets = (-2, 0, 2),      # early, prompt, late
    num_correlators = 3,
)
noise = ArmCommand(;
    signal = :GPSL1CA,
    prn = 30,
    signal_index = 0,
    carrier_doppler_hz = 3000.0,
    code_doppler_hz = 0.0,
    code_phase_chips = 0.0,
    application_sample_index = 0,
    correlator_sample_offsets = (-2, 0, 2),
    num_correlators = 3,
)
try_publish!(commands, CommandTag(HLP.COMMAND_ARM, 1, 1), satellite)
try_publish!(commands, CommandTag(HLP.COMMAND_ARM, 2, 2), noise)
```

## Running the loop

In a loop process, [`run!`](@ref) calls [`service_pass!`](@ref) until a
shutdown command arrives, and the driver's [`wait_records`](@ref) paces it.
Here the samples are synthesised one NCO update span at a time — the satellite's code
with a navigation bit that flips every 20 ms, in noise — the device correlates
them with [`correlate_chunk!`](@ref), and one pass closes the span it produced:

```@example usage
rng = Xoshiro(1)
function synthesize!(buf, n0)
    for k in eachindex(buf)
        t = (n0 + k - 1) / sampling_freq
        code = get_code(signal, code_phase + (1.023e6 + doppler / 1540) * t, prn)
        bit = isodd(div(n0 + k - 1, 80_000)) ? -1 : 1
        buf[k] = 0.15 * bit * code * cis(2π * doppler * t) + randn(rng, ComplexF64)
    end
    buf
end

buf = Vector{ComplexF64}(undef, 4000)
for c in 0:1499
    correlate_chunk!(dev, synthesize!(buf, 4000c))
    service_pass!(core; wait_ms = 0)
end
(dev.channels[1].carrier_doppler, core.nco_commands_committed)
```

The loop has pulled the device's carrier NCO from the handover's 1190 Hz to
the true 1200 Hz. Once bit synchronisation is found, the loop steps once per
primary code period as before, and the bit synchronizer integrates the whole
bit.

## Reading the events

Each channel has an event ring: status events answer commands, an integration
event follows every integration, a bit event every navigation bit, and a loop state
closes every NCO update span. The receiver drains it:

```@example usage
function drain!(events)
    counts = Dict{UInt8,Int}()
    armed_at = nothing
    while true
        status, view, lost = peek!(events, EventTag)
        status === :empty && break
        if view.tag.kind == HLP.EVENT_STATUS
            ev = payload(StatusEvent, events, view)
            ev.code == HLP.STATUS_ARMED && (armed_at = ev.sample_index)
        end
        counts[view.tag.kind] = get(counts, view.tag.kind, 0) + 1
        commit!(events, view)
    end
    (armed_at, integrations = counts[HLP.EVENT_INTEGRATION], bits = get(counts, HLP.EVENT_BIT, 0),
     loop_states = counts[HLP.EVENT_LOOP_STATE])
end

drain!(event_ring(seg, 1))
```

The newest loop state is also kept in the channel's snapshot slot, for a
receiver that only wants the current state:

```@example usage
tag, state = read_snapshot(snapshot_slot(seg, 1))
(doppler = state.carrier_doppler_hz,
 cn0_dbhz = state.cn0_dbhz,
 synchronised = state.flags & HLP.STATE_BIT_OR_SECONDARY_CODE_SYNCED != 0)
```

The loop state's `accumulated_carrier_phase_cycles` is the carrier phase the
replica has accumulated from the carrier Doppler over the channel's NCO
commands since the device started it, unfolded, as Tracking.jl's
`get_accumulated_carrier_phase` counts it. Its
`carrier_phase_correction_cycles` is TrackingLoops'
`calc_carrier_phase_correction`: in the vector loop the residual PLL's
prediction of how far the carrier leads the replica, as the navigation filter
sets the carrier NCO without steering it onto the carrier, and zero otherwise.
Their sum is the carrier-phase measurement (RINEX `L`, with the opposite
sign). The count starts at zero on every arm, so a re-arm is a loss of lock.
The measurement is ambiguous by half a cycle under the Costas discriminator,
and it steps where the loop does not follow the carrier continuously: by half
a cycle when a pilot's sync makes the discriminator four-quadrant, and when a
satellite is released from the vector loop. The core detects no cycle slips
and publishes no loss-of-lock indicator.

## Vector tracking

Built with TrackingLoops' `VectorTrackingLoop`, the core closes every satellite's
loops through one shared navigation processor and publishes each navigation update
on the segment's loop-wide nav ring: a `NavSatelliteEvent` per armed driver
channel, then the `NavSolutionEvent`, which is also written into the nav
snapshot. The segment's `navigation_mode` is `NAV_VECTOR`, so the receiver
takes the position from the loop instead of decoding the bits itself; with the
scalar loops it is `NAV_NONE` and the nav ring stays empty.

```julia
tracking_loop = VectorTrackingLoop(GPSL1CA(); scalar_loop = DelayCompensatedTrackingLoop())
signals = signal_table_entries((GPSL1CA(),); tracking_loop)
seg = create_segment(nothing, SegmentConfig(; channel_count = 2, bands = driver_capabilities(dev).bands, signals))
core = LoopCore(dev, (GPSL1CA(),), seg; tracking_loop)
# … service passes …
tag, solution = read_nav_snapshot(seg)
solution.position_ecef_m, solution.flags & HLP.NAV_VECTOR_TRACKING_ACTIVE != 0
```

The tracking loop must list every data signal of the core, plain or as the
data component of a `pilot => data` pair. A pilot drives a satellite only when
the tracking loop pairs it, e.g. `VectorTrackingLoop(GPSL1C_P() => GPSL1CA();
…)`, and the data component's channel is armed as its passenger. Its
satellites are stepped from the integrations alone; the core gives each
integration the satellite's PRN and the replica's code phase, and keeps
stepping them through a stale backlog so the navigation processor never
starves.

## Diagnostics

The core counts what went wrong instead of throwing on the service path. Among
the counters on a [`LoopCore`](@ref): `stale_records` (records for a channel that
was free, re-armed or not yet confirmed), `lost_record_gaps` (records that
never arrived), `nco_commands_late` and `nco_commands_rejected`,
`dropped_records` (ingest buffer full), and `latency_hist`, a histogram of the
record-to-command latency over
[`LATENCY_EDGES_US`](@ref). In vector mode, `nav_events_published` counts the
nav ring's events and `max_nav_update_ns` is the longest pass that ran a
navigation update.

```@example usage
(core.stale_records, core.lost_record_gaps, core.nco_commands_late, core.max_record_age_us)
```
