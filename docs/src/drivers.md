# Writing a driver

A device plugs into the core as a subtype of [`AbstractLoopDriver`](@ref). The
core calls the driver directly; it is a type parameter of
[`LoopCore`](@ref), so every call resolves at compile time and a trimmed
binary carries no dynamic dispatch. [`SimulatedDevice`](@ref) is a complete
driver and a good template.

## The contract

A driver implements these methods:

| Method | Called | Does |
|---|---|---|
| [`driver_capabilities`](@ref)`(d)` | once, when the core is built | the channel count, the most correlators per record, the antennas and the band table |
| [`read_records!`](@ref)`(d, records)` | every pass | appends every new [`DeviceRecord`](@ref) and returns how many; never blocks |
| [`write_nco_command!`](@ref)`(d, ch, carrier_doppler_hz, code_doppler_hz)` | after an NCO update span that stepped `ch` closes | commits the NCO command, effective on the next sample |
| [`arm!`](@ref)`(d, ch, spec)` | on an arm command, and on a noise-reference re-arm | programs the replica in the [`ArmSpec`](@ref); returns [`ARM_ACCEPTED`](@ref) or [`arm_rejected`](@ref)`(reason)` |
| [`release!`](@ref)`(d, ch)` | on a release command, or a failed arm | stops the channel |
| [`assignment_start`](@ref)`(d, ch)` | every pass while an arm is unconfirmed, and per record | the sample the current assignment took effect at |
| [`sample_count`](@ref)`(d, band)` | several times per pass | the device's sample counter on `band` now |

and optionally:

| Method | Default |
|---|---|
| [`wait_records`](@ref)`(d, timeout_ms)` | returns at once (the service loop polls) |
| [`overflowed_channels!`](@ref)`(d)` | `0` (not read by the core yet) |

## Correlator span

A device that keeps a short replica history can place its correlators only so
far apart. It reports the widest span, in samples from the earliest to the
latest replica, as [`DriverCapabilities`](@ref)'s `max_correlator_span_samples`.
The core places a band's noise reference correlators within it: TrackingLoops'
three noise correlators 1.5 chips apart where they fit, else as far apart as the
span allows at the slowest chip rate of the band's signals (±16 samples, 1.33
chips, for a 32-sample span at 12.276 MHz). Below one chip their outputs are
correlated, so the core refuses a noise reference on that band and publishes no
C/N₀ there. The satellites' correlators are the receiver's: an arm whose
offsets the device cannot place is refused by the driver.

## Intermediate frequency

Each band in [`DriverCapabilities`](@ref) is a `BandEntry`, and its
`intermediate_frequency_hz` is where a signal at zero Doppler sits in the band's
samples. The core and the receiver deal in Dopplers only: the driver runs every
carrier NCO of the band at that IF plus the Doppler the core commands, in
[`arm!`](@ref) and [`write_nco_command!`](@ref) alike.

Report the IF the front end actually produces, including any fixed offset its
tuning leaves. An RTL-SDR's LO synthesizer, for one, lands a fixed number of Hz
off the requested frequency, which follows from its settings; left out, the
carrier carries an offset the code does not share, and vector tracking turns it
into a position error (JuliaGNSS/TrackingLoops.jl#35). The core refuses a
segment whose band table differs from the driver's, so the receiver reads the
same IF from the segment, for example to acquire around it.

## Records

[`read_records!`](@ref) hands the core two kinds of [`DeviceRecord`](@ref):

- A **correlator dump** of one channel: the PRN the channel ran, the sample
  index at the *end* of the integration, the number of samples integrated, and
  correlator outputs, the sums on the software correlator's scale (see
  [Amplitudes](@ref)) from the latest replica to the earliest, antenna-major
  (pack them with [`pack_correlator_outputs`](@ref)). If the device knows the replica's code phase at the end
  of the integration, report it in chips; it pins down the absolute code phase
  the receiver forms pseudoranges from. Otherwise leave it `NaN`.
- A **timebase strobe** ([`strobe_record`](@ref)): a marker on the reference
  band's counter. The core closes an NCO update span once a record past its
  boundary has arrived; the strobes keep the timebase moving when no channel is
  armed.

The records must tile each channel's sample axis: a dump starts where the
previous one ended. The core infers a lost record from a gap, restarts the
navigation bit clock, and counts it. A dump normally ends on a primary code
period boundary; a device may also cut dumps inside a code period, and the
core sums them up to the boundary.

A dump must carry as many correlators as the core's correlator bank expects
for the signal (three for the default early–prompt–late correlator bank);
dumps with another count are counted in `correlator_layout_mismatches` and
dropped.

## Timing

The sample index of a record, the `application_sample_index` of an [`ArmSpec`](@ref),
[`assignment_start`](@ref) and [`sample_count`](@ref) all count the same
free-running device samples on the channel's band. Band 1 is the reference:
its counter is the receiver timebase, and other bands are scaled onto it by
their sampling frequencies.

An arm describes the satellite at `application_sample_index`, which may lie in the
past: the device propagates the code phase to the sample it actually starts
at, and reports that sample through [`assignment_start`](@ref). Until then it
returns `typemax(Int64)`, and the core drops the channel's records as stale. If
the device cannot start the assignment after all, it returns `typemin(Int64)`;
the core rejects the arm towards the receiver and releases the channel.

A command written with [`write_nco_command!`](@ref) applies from the device's
next sample. The core reads [`sample_count`](@ref) right after the write and
confirms the command in the channel's NCO timeline at the sample it really
took effect at, so a record that straddles a command change is credited with
the weighted mean of both commands; a command the driver refuses is cancelled
from the timeline. Records may arrive late — the delay-compensated tracking
loop accounts for the commands written since — but the shorter the
record-to-command latency, the tighter the loop.

## Amplitudes

A driver hands over every record's correlator outputs on the software
correlator's scale: the sums a unit carrier and a code replica of the signal's
code amplitude would give (GNSSSignals' `get_code_amplitude`, 1 for a ±1 code
and ≈19.9 for the integer CBOC table Tracking.jl correlates with; `get_code`
itself is unit RMS). Only the driver knows its device's replica, so it divides
the raw sums by its carrier table's gain (e.g. 127 for a ±127 table) times its
code table's RMS over the signal's code amplitude; the receiver declares no
amplitudes. TrackingLoops then divides the signal's code amplitude out of a
satellite's prompt and out of the noise reference's density alike, so the C/N₀
is independent of the device's scale and of the signal's modulation.
