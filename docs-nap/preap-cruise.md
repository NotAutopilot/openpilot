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
Braking, canceling, taking over the wheel, and the first MAIN pull keep the maximum.
Taking over the wheel disengages both steering and pedal cruise. Releasing the
wheel does not re-engage either one. A fresh quick double pull resumes the
saved maximum, even if the car has slowed down.
Clear the maximum when the car leaves Drive, on a hard fault, or when cooperative
steering loses valid sensor feedback.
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

- **Resume:** release the second pull before 250 ms. Cruise uses the saved
  maximum, which may be higher than the current speed. If no speed is saved,
  cruise sets the current speed.
- **Set current speed:** hold the second pull until the “Pedal Cruise Engaged”
  prompt, then release. The first fresh stalk sample at or after 250 ms
  sets the maximum to the current filtered speed and requests engagement.
  A release at or after the threshold also counts. Continued holding and
  release do not change the speed again.

The steering chime alone does not confirm pedal cruise. The pedal prompt
confirms that openpilot accepted the request, not that the pedal has already
applied power. If the request is interrupted, start with two fresh pulls.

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
