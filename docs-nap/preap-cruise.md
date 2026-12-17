# Pedal Pre-AP cruise

This is the set-speed contract for a Pre-AP car with a comma pedal.
Stock cruise, no-pedal mode, Panda, VDAS, and MADS are unchanged.
No-pedal mode still does not write `pedal_speed_kph`.
Road behavior has not been verified.

The pedal can add gas. It cannot apply the friction brakes.
Setting a lower maximum, or engaging, does not guarantee that the car slows down.

## One maximum

`PreAPEngagement.pedal_speed_kph` is the only manual maximum.
It is a float. The default is `0.0`.
`target_speed_initialized` says whether that value is a real target.

`0.0` with the flag false is unset. It is not a command to hold 0 kph.
`0.0` with the flag true is a valid target.
Clip the stored value to 0..145 kph, including both ends.
Do not raise an unset or low target to 40 kph.

The maximum lasts for the current drive only.
Keep it through a brake, a cancel, and the first MAIN pull.
Clear it when the car leaves Drive, and on a hard fault.
Do not keep it across a restart.

## Stalk

A rising MAIN edge is a new press. A held MAIN is not a second press.
Do not finish a gesture that was interrupted.
A later return to IDLE does not complete it.

The first rising MAIN enables lateral control only.
It does not start longitudinal control, and it does not change the maximum.

A second rising MAIN counts only when it is a distinct press and falls
strictly inside the configured double-pull window.
That window is capped at 400 ms.
Longitudinal control does not start on that edge.
It starts on a fresh IDLE release after the second press.

If that release is before 500 ms, resume the saved maximum.
If the maximum is unset, capture the current filtered `vEgo` once instead.

If MAIN stays held until 500 ms, capture the current filtered `vEgo` once.
If the release is at or after 500 ms, capture once.
Do not capture again on later frames of the same hold.
A 500 ms hold does not by itself start longitudinal control.

A release just under 500 ms is still a resume.
If the saved maximum is above the current speed, the car can accelerate
toward that higher maximum.
A driver who meant to set the current speed can miss the capture by releasing early.

One-detent and five-detent moves change the maximum whether cruise is engaged or not.
Step in the Tesla display unit, then store kph.
If the maximum is unset, the first step starts from the current speed rounded to that unit.
Two down taps do not set the current speed.

## What the driver sees

A dynamic following target is temporary.
It must not write `pedal_speed_kph`.
When that target is below the saved maximum, show the lower target as the active speed and the saved maximum in grey.
When it is not lower, show the saved maximum.

After stalk handling, `cruiseState.speed` and `cruiseState.speedCluster` are meters per second.
`-1` means unset.
`card` projects those fields through `VCruiseHelper` to `vCruise` and `vCruiseCluster` in kph.
`255` means unset.
`0` is a valid speed.
Do not treat an initialized `0` as unset.
