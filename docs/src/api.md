# API Reference

## Driver API

```@docs
AbstractLoopDriver
DriverCapabilities
driver_capabilities
read_records!
write_nco_command!
arm!
release!
assignment_start
sample_count
wait_records
overflowed_channels!
```

## Arming

```@docs
ArmSpec
ArmOutcome
ARM_ACCEPTED
arm_rejected
```

## Records

```@docs
DeviceRecord
MAX_RECORD_CORRELATOR_OUTPUTS
pack_correlator_outputs
strobe_record
is_strobe
```

## Core and service pass

```@docs
LoopCore
signal_table_entries
service_pass!
run!
take_records!
close_nco_update_spans!
commit_nco_commands!
handle_commands!
confirm_arms!
rearm_noise_references!
LATENCY_EDGES_US
```

## Configuration

```@docs
LoopConfig
```

## Simulated device

```@docs
SimulatedDevice
correlate_chunk!
```
