# Changelog

# [3.0.0](https://github.com/JuliaGNSS/HardwareLoopCore.jl/compare/v2.0.1...v3.0.0) (2026-12-09)


* feat!: build on GNSSSignals 5, TrackingLoops 7 and HardwareLoopProtocol 4 ([16aa656](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/16aa656b90b8f3150e59fa31470b19ce53309d86))
* feat!: publish each signal's pull-in range in the segment's signal table ([bdd522c](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/bdd522c9c449acc1627a690af9f35e4383ef7aa1))
* refactor!: name the core's API as the protocol and TrackingLoops do ([092bd0d](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/092bd0d7c14182054f6d0e40c64561bd30238a92))


### Bug Fixes

* cancel an NCO command the device refuses, and write none the timeline cannot hold ([90bea9b](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/90bea9b691baa8e6eb21dbcbb008838c6f04174f))
* limit a timebase jump to one second whatever the NCO update interval ([3822fe3](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/3822fe3dc22bc1d9e75b90c8ee67183b40453fe9))
* measure the noise reference in TrackingLoops' noise window ([cebf077](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/cebf077954ac05c9f343678a43435c943109d706))
* publish the seeding update's scalar fix as a scalar fix ([ca4029a](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/ca4029a7a0e0f732fd4aff15f7530787e5752306))


### Features

* publish the accumulated carrier phase and the vector loop's correction ([4d36e90](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/4d36e90036dc14d2463e467569f93825ab7498c5))


### BREAKING CHANGES

* a segment must be created with `signals =
signal_table_entries(signals; tracking_loop)` as well as the driver's bands.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* renamed, `old` → `new`:
LoopCore's `estimator` keyword and field → `tracking_loop`.
`write_word!` → `write_nco_command!` (same arguments), `commit_words!` →
`commit_nco_commands!`, `fold_closed_epochs!` → `close_nco_update_spans!`.
LoopConfig's fields and keywords `epoch_length` →
`nco_update_interval_samples`, `commit_lead_samples` →
`nco_command_delay_samples`, `coherent_code_blocks` →
`num_code_periods_to_integrate`, `max_integration_time` →
`max_coherent_integration_time_s`, `max_backlog_epochs` →
`max_backlog_nco_updates`, `noise_rearm_epochs` → `noise_rearm_nco_updates`,
`publish_taps` → `publish_correlator_outputs`, `max_epoch_clock_advance` →
`max_timebase_advance_samples`.
DeviceRecord's fields and arguments `taps` → `correlator_outputs`, `num_taps`
→ `num_correlators`, `integrated_samples` → `num_integrated_samples`,
`code_phase` → `code_phase_chips`; `pack_taps` → `pack_correlator_outputs`,
`MAX_RECORD_TAPS` → `MAX_RECORD_CORRELATOR_OUTPUTS`.
DriverCapabilities' `max_taps` → `max_correlators`.
ArmSpec's `valid_at_sample` → `application_sample_index`,
`tap_sample_shifts` → `correlator_sample_offsets`, `num_taps` →
`num_correlators`, `sampling_freq_hz` → `sampling_frequency_hz`.
SimulatedDevice's keywords and fields `sampling_freq` →
`sampling_frequency_hz` (a number in Hz), `epoch_length` →
`nco_update_interval_samples`, `handover_code_phase_error` →
`handover_code_phase_error_chips`, `intermediate_frequency` →
`intermediate_frequency_hz`, and its `words` log → `nco_commands`.
LoopCore's counters `words_committed` → `nco_commands_committed`,
`words_late` → `nco_commands_late`, `words_rejected` →
`nco_commands_rejected`, `epochs_folded` → `nco_updates_closed`,
`skipped_epochs` → `open_loop_nco_updates`, `tap_layout_mismatches` →
`correlator_layout_mismatches`, `stale_dumps` → `stale_records`,
`implausible_dumps` → `implausible_records`, `last_nav_cycle` →
`last_nav_update_index`, `max_nav_cycle_ns` → `max_nav_update_ns`.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* requires GNSSSignals 5, TrackingLoops 7 and
HardwareLoopProtocol 4 (and PositionVelocityTime 8, GNSSDecoder 6 through
them); a receiver must be rebuilt against HardwareLoopProtocol 4, whose
segments a 3.x build refuses. LoopCore's estimator is a TrackingLoops 7
tracking loop, by default DelayCompensatedTrackingLoop(); a vector core takes
a VectorTrackingLoop built with `scalar_loop = DelayCompensatedTrackingLoop()`.
A driver hands over its correlator outputs on the software correlator's scale
(see the driver guide's Amplitudes section) instead of its raw sums, and
ArmSpec loses `replica_amplitude` and `code_amplitude`. A configure command
changes only the fields its set_fields flags.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>

## [2.0.1](https://github.com/JuliaGNSS/HardwareLoopCore.jl/compare/v2.0.0...v2.0.1) (2026-10-20)


### Bug Fixes

* read a CBOC noise reference's density per unit code amplitude ([45534a9](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/45534a95aec8b2d1bd3db2a10b41a5036deec272))

# [2.0.0](https://github.com/JuliaGNSS/HardwareLoopCore.jl/compare/v1.2.0...v2.0.0) (2026-10-19)


* feat!: run vector tracking and publish its solution on protocol 2 ([e97f877](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/e97f8774f3aa0e8fc5b7568111201a0ef0efd661))
* feat!: take each band's intermediate frequency from the band table ([76f6772](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/76f677202f9f63844714bf3c2c9b2a5b8a206a1b)), closes [JuliaGNSS/TrackingLoops.jl#35](https://github.com/JuliaGNSS/TrackingLoops.jl/issues/35)


### Features

* range on a pilot paired with its data component in vector mode ([b31f48a](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/b31f48a6b15019e8f84a025b1c88205272d846ee)), closes [#17](https://github.com/JuliaGNSS/HardwareLoopCore.jl/issues/17)


### BREAKING CHANGES

* requires HardwareLoopProtocol 3 (BandEntry gained the
IF; 2.x receivers refuse the segment). LoopCore throws an ArgumentError
when the segment's band table is not the driver's; create the segment
with `bands = driver_capabilities(driver).bands`. A driver for a front
end with a non-zero IF must report it in its BandEntry and apply it to
its carrier NCOs.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
* requires HardwareLoopProtocol 2 (the nav ring layout;
1.x receivers refuse the segment). LoopCore has two
more type parameters (the estimator and the channel table), so code that
spells LoopCore{D,Banks} must use LoopCore{D,Banks,E,CT} or drop the
parameters. Rebuild the receiver against HardwareLoopProtocol 2.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>

# [1.1.0](https://github.com/JuliaGNSS/HardwareLoopCore.jl/compare/v1.0.2...v1.1.0) (2026-10-10)


### Features

* step every channel of a satellite through its estimator ([4271117](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/42711174ef60f63d09002b808f5c5af9333cea0a)), closes [JuliaGNSS/TrackingLoops.jl#36](https://github.com/JuliaGNSS/TrackingLoops.jl/issues/36)

## [1.0.2](https://github.com/JuliaGNSS/HardwareLoopCore.jl/compare/v1.0.1...v1.0.2) (2026-10-06)


### Bug Fixes

* **commands:** answer a command for a channel the loop lacks on channel 1 ([327137f](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/327137fc45c6dfc7ff86690ceeff2b4ea4102a86))
* **core:** say how many antennas the driver and the core have ([038284d](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/038284dffd43d749bfcef5e7a0298bda4a6630c9))
* **deps:** allow TrackingLoops 2 and 3 ([#13](https://github.com/JuliaGNSS/HardwareLoopCore.jl/issues/13)) ([96e3469](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/96e3469b18aa006de2c16bd49eeb5c8efcc650f4))
* **deps:** take the loop packages from the registry ([be7b4c6](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/be7b4c6fb466426c31cb1ee427a427cbf4c3f766))
* **fold:** read a passenger's bits in its driver's carrier frame ([47046e6](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/47046e60f502f6a49254bfe7751619389c6f3dee))
* **noise:** give a multi-antenna loop the noise covariance it combines ([279d936](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/279d936ea9c2f692cf261df937cb24a07a5d7bec))

## [1.0.1](https://github.com/JuliaGNSS/HardwareLoopCore.jl/compare/v1.0.0...v1.0.1) (2026-09-30)

No changes to the package. Replaces the accidental 2.0.0 release.

# 1.0.0 (2026-09-23)


### Features

* the loop process's engine — driver API, LoopCore, SimulatedDevice ([cb7a08f](https://github.com/JuliaGNSS/HardwareLoopCore.jl/commit/cb7a08ffb5f2351661c0757b6b6efaadb3c4afe7))
