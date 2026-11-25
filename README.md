[![Docs: stable](https://img.shields.io/badge/docs-stable-blue.svg)](https://JuliaGNSS.github.io/HardwareLoopCore.jl/stable)
[![Docs: dev](https://img.shields.io/badge/docs-dev-blue.svg)](https://JuliaGNSS.github.io/HardwareLoopCore.jl/dev)
[![Tests](https://github.com/JuliaGNSS/HardwareLoopCore.jl/actions/workflows/ci.yml/badge.svg)](https://github.com/JuliaGNSS/HardwareLoopCore.jl/actions/workflows/ci.yml)
[![Documentation](https://github.com/JuliaGNSS/HardwareLoopCore.jl/actions/workflows/Documentation.yml/badge.svg)](https://github.com/JuliaGNSS/HardwareLoopCore.jl/actions/workflows/Documentation.yml)
[![codecov](https://codecov.io/gh/JuliaGNSS/HardwareLoopCore.jl/branch/main/graph/badge.svg)](https://codecov.io/gh/JuliaGNSS/HardwareLoopCore.jl)
[![semantic-release](https://img.shields.io/badge/%20%20%F0%9F%93%A6%F0%9F%9A%80-semantic--release-e10079.svg)](https://github.com/semantic-release/semantic-release)

# HardwareLoopCore.jl

The engine of a hardware correlator's loop process: the dedicated,
allocation-free process that sits next to an FPGA correlator, reads every
correlator record it produces, closes the carrier and code loops, and writes
the new NCO commands back.

- `AbstractLoopDriver` — what the core asks of a device: `read_records!`,
  `write_nco_command!`, `arm!`, `release!`, `assignment_start`, `sample_count`,
  `driver_capabilities`, optionally `wait_records` / `overflowed_channels!`.
- `LoopCore` — the loop process's whole state: per-signal channel banks, the
  channel table, the timebase, the noise references, the
  `HardwareLoopProtocol` segment it publishes into. `service_pass!` is one pass
  (wait → read → close NCO update spans → commit NCO commands → commands → confirm
  arms → heartbeat); `run!` loops it. A warm pass allocates nothing. Built with
  TrackingLoops' `VectorTrackingLoop`, it runs vector tracking and publishes the
  navigation solution on the segment's nav ring.
- `SimulatedDevice` — a software correlator behind the driver API, for tests
  and for trying the core without hardware.

The per-integration arithmetic (post-correlation processing, the bit
synchronizer, C/N₀ estimators, discriminators, loop filters, the
`DelayCompensatedTrackingLoop` and its NCO timelines) is
[TrackingLoops.jl](https://github.com/JuliaGNSS/TrackingLoops.jl)'s. The wire contract between the loop process and the receiver is
[HardwareLoopProtocol.jl](https://github.com/JuliaGNSS/HardwareLoopProtocol.jl).

## Installation

```julia
using Pkg
Pkg.add(["HardwareLoopCore", "HardwareLoopProtocol", "GNSSSignals"])
```

## Example

```julia
using HardwareLoopCore, HardwareLoopProtocol, GNSSSignals
const HLP = HardwareLoopProtocol

signal = GPSL1CA()
dev = SimulatedDevice(signal; sampling_frequency_hz = 4e6, num_channels = 4)
# `nothing` backs the segment with a heap buffer; a loop process passes a file
# path under /dev/shm, which the receiver attaches to. It publishes the driver's
# band table, intermediate frequencies included, and the tracking loop's
# carrier Doppler pull-in range per signal.
signals = signal_table_entries((signal,))
seg = create_segment(nothing, SegmentConfig(; channel_count = 4, bands = driver_capabilities(dev).bands, signals))
core = LoopCore(dev, (signal,), seg)

# The receiver arms channel 1 on PRN 7 …
arm = ArmCommand(; signal = :GPSL1CA, prn = 7, carrier_doppler_hz = 1200.0,
                 code_doppler_hz = 1200.0 / 1540, code_phase_chips = 100.0,
                 application_sample_index = 0, correlator_sample_offsets = (-2, 0, 2), num_correlators = 3)
try_publish!(command_ring(seg), CommandTag(HLP.COMMAND_ARM, 1, 1), arm)

# … and per chunk of samples the device correlates, one pass closes the loop
# and publishes the events on channel 1's event ring.
samples = zeros(ComplexF64, 4000)
correlate_chunk!(dev, samples)
service_pass!(core; wait_ms = 0)
```

## Limitations

- The signal types, the antenna count and the hardware channel count are fixed
  when the core is constructed.
- One tracking loop per core, by default TrackingLoops'
  `DelayCompensatedTrackingLoop`. Its bandwidths are set loop-wide; an
  `ArmCommand` carries none.
- Vector tracking (`VectorTrackingLoop`): a data signal or a paired pilot drives
  each satellite, all share one navigation processor, and its navigation
  update runs inside the service pass.
- A record carries at most five correlators and ten correlator outputs
  (correlators × antennas).
- With several antennas the satellites run TrackingLoops'
  `DefaultPostCorrFilter`, which takes the last antenna; the noise reference
  measures the antennas' noise covariance.
- C/N₀ needs a noise reference: one hardware channel per band.
- The accumulated carrier phase restarts on every arm; no cycle-slip detection
  or loss-of-lock indicator.
- `overflowed_channels!` is part of the driver API but not read by the core yet.
- `SimulatedDevice` is for tests: one band, one antenna, not real-time.

See the [documentation](https://JuliaGNSS.github.io/HardwareLoopCore.jl/stable)
for a closed-loop walk-through, the driver contract, and the API reference.
