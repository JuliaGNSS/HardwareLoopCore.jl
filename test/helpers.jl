# Fixtures shared by the test files: a core over the simulated device, arming
# over the command ring, draining a channel's events, a synthetic satellite.

using HardwareLoopProtocol
const HLP = HardwareLoopProtocol

const CORE_SYSTEM = GPSL1CA()
const CORE_FS = 4e6
const CORE_INTERVAL = 4000

# A device, a heap-backed segment and a core over them.
function core_fixture(; num_channels = 4, record_delay = 0, handover_error = 0.25, config = nothing,
                      signal = CORE_SYSTEM)
    dev = SimulatedDevice(
        signal;
        sampling_frequency_hz = CORE_FS,
        num_channels,
        handover_code_phase_error_chips = handover_error,
        record_delay_samples = record_delay,
    )
    seg = create_segment(
        nothing,
        SegmentConfig(;
            channel_count = num_channels,
            bands = [BandEntry(get_band_id(get_band(signal)), CORE_FS)],
            signals = signal_table_entries((signal,)),
        ),
    )
    core = LoopCore(dev, (signal,), seg; config)
    (; dev, seg, core, signals = (signal,))
end

# The correlator sample offsets a receiver arms a channel with: those of
# TrackingLoops' correlator bank (by default the signal's), as an arm command
# carries them.
function receiver_correlator_sample_offsets(correlator_bank, signal, sampling_freq)
    offsets = TrackingLoops.calc_correlator_sample_offsets(correlator_bank, sampling_freq, ustrip(Hz, get_chip_rate(signal)))
    ntuple(i -> i <= length(offsets) ? Int32(offsets[i]) : Int32(0), 5)
end
receiver_correlator_sample_offsets(signal, sampling_freq) =
    receiver_correlator_sample_offsets(get_default_correlator_bank(signal), signal, sampling_freq)

function arm!(f, channel, prn; doppler, code_phase, signal_index = 1, sequence, signal = get_signal_id(CORE_SYSTEM),
              application_sample_index = 0, num_correlators = 3,
              band = 1, group_key = signal, want_correlator_outputs = false,
              secondary_code_mode = HLP.SECONDARY_CODE_LOOP_WIPES, correlator_sample_offsets = receiver_correlator_sample_offsets(first(f.signals), CORE_FS))
    cmd = ArmCommand(;
        signal,
        prn,
        signal_index,
        carrier_doppler_hz = doppler,
        code_doppler_hz = doppler / 1540,
        code_phase_chips = code_phase,
        application_sample_index,
        correlator_sample_offsets,
        num_correlators,
        band,
        group_key,
        want_correlator_outputs,
        secondary_code_mode,
    )
    publish!(command_ring(f.seg), CommandTag(HLP.COMMAND_ARM, channel, sequence), cmd)
end

# Every event on a channel's ring, typed.
function drain_events!(f, channel)
    ring = event_ring(f.seg, channel)
    states = Tuple{EventTag,LoopStateEvent}[]
    statuses = Tuple{EventTag,StatusEvent}[]
    bits = Tuple{EventTag,BitEvent}[]
    integrations = Tuple{EventTag,IntegrationEvent}[]
    correlator_outputs = Tuple{EventTag,CorrelatorOutputsEvent}[]
    while true
        status, view, _ = peek!(ring, EventTag)
        status === :empty && break
        tag = view.tag
        if tag.kind == HLP.EVENT_LOOP_STATE
            push!(states, (tag, payload(LoopStateEvent, ring, view)))
        elseif tag.kind == HLP.EVENT_STATUS
            push!(statuses, (tag, payload(StatusEvent, ring, view)))
        elseif tag.kind == HLP.EVENT_BIT
            push!(bits, (tag, payload(BitEvent, ring, view)))
        elseif tag.kind == HLP.EVENT_INTEGRATION
            push!(integrations, (tag, payload(IntegrationEvent, ring, view)))
        elseif tag.kind == HLP.EVENT_CORRELATOR_OUTPUTS
            push!(correlator_outputs, (tag, payload(CorrelatorOutputsEvent, ring, view)))
        end
        commit!(ring, view)
    end
    (; states, statuses, bits, integrations, correlator_outputs)
end

# One PRN at `true_doppler`, a bit stream flipping every `bit_samples` (20 ms by
# default), unit-variance noise.
function synthesize!(buf, n0, prn, true_doppler, code_phase0, amplitude, rng;
                     signal = CORE_SYSTEM, bit_samples = 80_000)
    code_freq = 1.023e6 + true_doppler / 1540
    @inbounds for k in eachindex(buf)
        t = (n0 + k - 1) / CORE_FS
        code = get_code(signal, code_phase0 + code_freq * t, prn)
        bit = isodd(div(n0 + k - 1, bit_samples)) ? -1.0 : 1.0
        buf[k] = amplitude * bit * code * cis(2π * true_doppler * t) + randn(rng, ComplexF64)
    end
    buf
end

# Run the loop closed for `seconds`: the satellite on channel 1, a noise
# reference on the last channel, one service pass per interval-long chunk.
function run_closed_loop(; record_delay = 0, seconds = 1.4, prn = 11, true_doppler = 1200.0,
                         handover_doppler_error = -20.0, code_phase0 = 137.4, amplitude = 0.126,
                         config = nothing, warmup_chunks = 300, signal = CORE_SYSTEM,
                         bit_samples = 80_000)
    f = core_fixture(; record_delay, config, signal)
    id = get_signal_id(signal)
    num_correlators = HardwareLoopCore.get_num_correlators(f.core.banks[1].template)
    arm!(f, 1, prn; doppler = true_doppler + handover_doppler_error, code_phase = code_phase0, sequence = 1,
         signal = id, num_correlators)
    arm!(f, 4, 30; doppler = 3000.0, code_phase = 500.0, signal_index = 0, sequence = 2,
         signal = id, num_correlators)
    num_chunks = round(Int, seconds * CORE_FS / CORE_INTERVAL)
    rng = Xoshiro(0xC0FFEE)
    buf = Vector{ComplexF64}(undef, CORE_INTERVAL)
    allocated = 0
    states = Tuple{EventTag,LoopStateEvent}[]
    statuses = Tuple{EventTag,StatusEvent}[]
    bits = Tuple{EventTag,BitEvent}[]
    integrations = Tuple{EventTag,IntegrationEvent}[]
    for c = 0:(num_chunks-1)
        synthesize!(buf, c * CORE_INTERVAL, prn, true_doppler, code_phase0, amplitude, rng; signal, bit_samples)
        correlate_chunk!(f.dev, buf)
        a = @allocated service_pass!(f.core; wait_ms = 0)
        c >= warmup_chunks && (allocated += a)
        ev = drain_events!(f, 1)
        append!(states, ev.states); append!(statuses, ev.statuses)
        append!(bits, ev.bits); append!(integrations, ev.integrations)
    end
    code_freq = 1.023e6 + true_doppler / 1540
    code_length = get_code_length(signal)
    true_code_phase = mod(code_phase0 + code_freq * f.dev.sample_count / CORE_FS, code_length)
    device_code_error =
        mod(f.dev.channels[1].code_phase - true_code_phase + code_length / 2, code_length) - code_length / 2
    (; f, states, statuses, bits, integrations, allocated, device_code_error,
       device_doppler = f.dev.channels[1].carrier_doppler, true_doppler)
end

# A band's noise density off its noise estimator, in 1/Hz, and whether the
# C/N₀ may read it: a number for one antenna, each antenna's own density (the
# covariance's diagonal) for several.
function band_noise_density(f; band = 1)
    density, status = TrackingLoops.get_noise_density_and_status(f.core.bands[band].noise_estimator)
    ready = status == TrackingLoops.NOISE_DENSITY_READY
    value = density isa Number ? ustrip(Hz^-1, density) :
        [real(ustrip(Hz^-1, density[i, i])) for i in axes(density, 1)]
    (; ready, value)
end
