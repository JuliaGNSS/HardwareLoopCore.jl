# HardwareLoopCore.jl

```@docs
HardwareLoopCore
```

## Where it sits

A receiver built on a hardware correlator runs two processes. The receiver
process acquires satellites, decides which channel tracks which signal, decodes
the navigation data and computes positions. The *loop process* sits next to the
device: it reads every correlator record the device produces, closes the
carrier and code loops, and writes the new NCO commands back within a fraction
of a millisecond. This package is the engine of that loop process.

- [TrackingLoops.jl](https://github.com/JuliaGNSS/TrackingLoops.jl) provides
  the per-integration arithmetic: post-correlation processing, bit
  synchronization, C/N₀ estimation, discriminators, loop filters and the
  tracking loops, the delay-compensated one among them.
- [HardwareLoopProtocol.jl](https://github.com/JuliaGNSS/HardwareLoopProtocol.jl)
  is the wire contract between the two processes: a shared-memory segment with
  a command ring (receiver → loop) and per channel an event ring and a loop
  state snapshot (loop → receiver).
- A device plugs in through an [`AbstractLoopDriver`](@ref). The package ships
  one, [`SimulatedDevice`](@ref), a software correlator for tests and for
  trying the core without hardware. See [Writing a driver](@ref) for the
  contract a real device implements.

The core is built so that the loop process can be compiled with
`juliac --trim` into a small executable: everything is sized at construction,
the driver and the signals are type parameters, and a warm
[`service_pass!`](@ref) allocates nothing.

## Why it is not part of HardwareLoopProtocol

HardwareLoopProtocol.jl is the contract both processes link against; this
package is one implementation of the loop side of it. Keeping them apart keeps
the contract small and stable:

- The receiver process needs the protocol but not the engine. The protocol
  depends on Base only; this package pulls in TrackingLoops, GNSSSignals,
  StaticArrays and Unitful, none of which a receiver needs just to read a
  segment.
- The segment layout is versioned and checked by a layout hash on attach, so
  both processes must agree on it. Changes to the loop arithmetic, the NCO update
  processing or a driver should not force a new protocol release, and a new protocol
  release should not be mixed up with loop changes.
- The protocol does not prescribe how the loop is closed. Another loop
  process — for another device, or not written in Julia at all — can speak the
  same protocol without this package.

## Signals and limitations

The core tracks any signal type that GNSSSignals defines and TrackingLoops has
a default correlator and bit/secondary-code synchronisation for (GPS L1 C/A, L1C, L2C, L5; Galileo E1, E5a, E5b, E6;
BeiDou B1I, B1C, B2a, B2b, B3I). A loop serves the signal types passed to
[`LoopCore`](@ref) at construction, mixed freely across channels. Secondary
codes are wiped off once their phase is known, code periods longer than
`max_coherent_integration_time_s` are stepped in partial integrations, and a
data component can ride on its pilot's NCO commands as a passenger. A
channel's device records are summed into coherent integrations (Kaplan and
Hegarty's predetection integrations, *integrations* for short); every
integration of a satellite, the driver's and each passenger's, is processed
with its channel's `PostCorrelationState` and stepped through the tracking loop
with the satellite's one loop state, kept in the driver channel's slot: the
tracking loop, not the core, decides what a passenger's integration is for (a
scalar loop returns the command in force).

The test suite closes the loop through [`SimulatedDevice`](@ref) on GPS L1 C/A
and checks GPS L5 (pilot with secondary code, data passenger) and Galileo E1B
(partial integrations) with scripted records. The other signals go through the same code
paths but have not been run against a device.

Current limitations:

- The signal types, the antenna count and the hardware channel count are
  fixed when the core is constructed.
- One tracking loop per core, chosen when it is built (the `tracking_loop`
  keyword of [`LoopCore`](@ref)): by default TrackingLoops'
  `DelayCompensatedTrackingLoop`. Its bandwidths are set for the whole loop;
  an `ArmCommand` carries none.
- Vector tracking (a `VectorTrackingLoop` with a `DelayCompensatedTrackingLoop`
  as its scalar loop): a satellite is driven by a data signal, or by a pilot
  the tracking loop pairs with its data component (`pilot => data`), whose
  passenger channel's integrations it decodes. A pilot it does not pair is
  refused as a driver. All satellites share one navigation processor, and its
  navigation update (the scalar PVT or the navigation filter's update) runs
  inside the service pass, in the `step_loop!` of one integration. The
  receiver clock bias, inter-system and inter-frequency biases are not
  published: the solution's time is the receiver clock corrected.
- A record carries at most five correlators and ten correlator outputs,
  correlators × antennas ([`MAX_RECORD_CORRELATOR_OUTPUTS`](@ref)).
- With several antennas, each satellite runs TrackingLoops'
  `DefaultPostCorrFilter`, which takes the last antenna. The noise reference
  measures the antennas' noise covariance, which each satellite's C/N₀ reads
  through the filter's weights.
- C/N₀ needs a noise reference: one hardware channel per band armed on a
  noise probe, whose records fill TrackingLoops' `CorrelatorNoiseDensityEstimator`
  window (one second). Without one, no C/N₀ is published, and a device whose
  correlator span cannot hold the noise correlators a chip apart takes none.
- The loop state's accumulated carrier phase restarts at zero on every arm. The
  core detects no cycle slips and publishes no loss-of-lock indicator: the
  protocol has no flag for phase lock.
- [`overflowed_channels!`](@ref) is part of the driver API but the core does
  not read it yet. Lost records are detected from gaps in each channel's
  records instead.
- [`SimulatedDevice`](@ref) correlates sample by sample in Julia, on one band
  with one antenna. It is meant for tests, not for real-time use.

## Installation

```julia
using Pkg
Pkg.add("HardwareLoopCore")
```

The core publishes into a `HardwareLoopProtocol` segment and its signals are
`GNSSSignals` objects, so a loop process usually loads both as well:

```julia
Pkg.add(["HardwareLoopProtocol", "GNSSSignals"])
```

The segment is mapped with POSIX `mmap`, so the loop process runs on Linux and
macOS. A heap-backed segment (as on the [Usage](@ref) page) works anywhere.

## Versioning

The public API is every exported symbol, listed in the
[API Reference](@ref). It follows [semantic versioning](https://semver.org):
breaking changes to these symbols bump the major version. The fields of
[`LoopCore`](@ref) and the counters on it are readable for diagnostics but are
not part of that promise, and neither are unexported names.
