# Aerosonde UAV Pitch Attitude Hold Autopilot

MATLAB and Simulink design of a pitch attitude hold autopilot for the Aerosonde, a small fixed-wing UAV. The aircraft is modelled with nonlinear longitudinal equations of motion using the published Beard and McLain data, trimmed at 25 m/s, linearised, and controlled with a pitch-rate damper plus proportional-integral pitch feedback. The design is then checked on the nonlinear model with elevator limits, gusts, servo lag, parameter error and a range of airspeeds.

The full write-up is in [`report/Aerosonde_Pitch_Autopilot_Report.pdf`](report/Aerosonde_Pitch_Autopilot_Report.pdf).

![Control loop](docs/pitch_autopilot_block_diagram.png)

## Results at a glance

| Check | Result |
|---|---|
| Closed-loop poles | all five in the left half plane (slowest at -0.269) |
| Phase margin, loop broken at the elevator | 86.2 deg at 13.4 rad/s, gain margin infinite |
| 10 deg pitch step (linear) | rise 1.04 s, 2 % settling 4.54 s, overshoot 2.0 % |
| Same step on the nonlinear model | within 0.022 deg of the linear prediction |
| 3 m/s updraft | 1.78 deg peak pitch disturbance, recovered in 4.2 s |
| 50 ms servo lag + 20 ms delay | GM 10.8 dB, PM 49.4 deg |
| ±30 % error in Cm_alpha, Cm_q, Cm_delta_e | stable in all 8 corner cases, PM at least 66 deg |
| Fixed gains from 18 to 35 m/s | stable, PM 79 to 91 deg |

Gains: `Kp = 3.0`, `Ki = 5.0`, `Kq = 0.20` (see `matlab/controller_gains.m`).

![Step response](results/closed_loop_step.png)

## How to run

Needs MATLAB R2019b or later with the Control System Toolbox. Simulink is only needed for the optional model.

```matlab
% from the repository root
run_all                      % rebuilds results/results.txt and every figure (about 30 s)

% optional: build and run the Simulink version
cd simulink
build_simulink_model
sim('pitch_autopilot')
```

The scripts also run in GNU Octave 8 with the `control` package (`pkg load control`), apart from the Simulink part.

## Repository layout

```
run_all.m                        runs everything below and logs the output
matlab/
  aerosonde_params.m             aircraft data (Beard & McLain)
  aerosonde_long_dynamics.m      nonlinear longitudinal equations of motion
  motor_thrust.m                 motor and propeller thrust model
  trim_aerosonde.m               level-flight trim
  linearise_model.m              numerical A and B matrices
  controller_gains.m             Kp, Ki, Kq
  closed_loop_ss.m               linear closed loop
  loop_at_elevator.m             open loop broken at the elevator, for margins
  simulate_nonlinear.m           RK4 closed-loop simulation with limits and anti-windup
  step_metrics.m                 rise, settling, overshoot (same in MATLAB and Octave)
  s1_open_loop_analysis.m        trim, linear model, open-loop modes
  s2_controller_design.m         closed-loop poles, root locus, Bode, Nyquist
  s3_closed_loop_performance.m   10 deg step on the linear model
  s4_nonlinear_simulation.m      step, gust and saturation on the nonlinear model
  s5_robustness.m                servo lag, delay, parameter error, airspeed sweep
  tune_gains.m                   grid search behind the chosen gains
simulink/
  build_simulink_model.m         builds pitch_autopilot.slx from scratch
  aerosonde_sim_init.m           loads model data (called by the model's InitFcn)
  sl_dynamics.m                  wrapper used by the Simulink aircraft block
results/                         figures and results.txt written by run_all
report/                          report as PDF and Word
docs/                            block diagram
```

## Model notes

- States `x = [u w q theta h]`, inputs `[delta_e delta_t]`. Throttle is held at trim.
- Elevator sign follows Beard and McLain: positive deflection is trailing edge down and pitches the nose down. The controller works in nose-up units, so its output is multiplied by -1 before the elevator.
- P and D act on the measured pitch angle and pitch rate, not on the error (I-PD form), so a step command does not kick the elevator.
- At 25 m/s both open-loop modes are stable (short period ζ = 0.44, phugoid ζ = 0.21). The autopilot is there to hold pitch with no steady-state error, damp the phugoid and reject gusts.

## Limitations

Longitudinal only, rigid airframe, perfect sensors, no airspeed loop on throttle. Holding large pitch angles at fixed throttle bleeds airspeed, which is covered in section 7.3 of the report. The Simulink model has the elevator limit but not the anti-windup logic.

## References

1. R. W. Beard and T. W. McLain, *Small Unmanned Aircraft: Theory and Practice*, Princeton University Press, 2012.
2. R. W. Beard, [mavsim_public](https://github.com/randybeard/mavsim_public), companion code for the book (Aerosonde parameter file).

## Author

Shashwat Agrawal, B.Tech Aeronautical Engineering, Manipal Institute of Technology
