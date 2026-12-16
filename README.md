# Cruise Control Car

Texas A&M ESET 462 team project for closed-loop DC motor speed control on a small vehicle. The team modeled the plant, designed a proportional–integral controller, integrated encoder feedback and PWM on an Arduino-based prototype, and compared bench response with simulation.

![Assembled course vehicle on the bench](media/cruise-control-prototype.jpg)

| Material | Review entry point |
| --- | --- |
| Course model and analysis | [Simulink model](models/course/cruisecontrol.slx) and [root-locus script](models/course/cruise_control_root_locus.m) |
| Firmware history | [Updated FreeRTOS sketch](firmware/updated-rtos/updated-rtos.ino), [earlier RTOS version](firmware/prior-rtos/prior-rtos.ino), and [non-RTOS baseline](firmware/non-rtos-baseline/non-rtos-baseline.ino) |
| Mechanical design | [Native Fusion and STEP files](mechanical/) |
| Bench records | [20 and 30 rad/s CSV files](testing/) and [evidence notes](docs/evidence.md) |

Use the course model as the starting point in MATLAB and Simulink. The alternate linear and nonlinear design files under [design-variants](models/design-variants/) remain separate from the course model. Their builder scripts overwrite their own generated models in the working directory, so regenerate only in a scratch copy. The Drive snapshot is kept separately because its bytes differ from the local course model. The course report identifies an Arduino Mega 2560. The sketches reference LiquidCrystal_I2C, and the RTOS variants also reference Arduino_FreeRTOS. Match the installed library versions and confirm the tested sketch and board wiring before a hardware run.

The final report lists a 2.9 s rise time, 1.55% overshoot, and about 5.62% steady-state error for a 30 rad/s test. The rise time and steady-state error missed the report's targets. These are archived team results. See the [release review](docs/evidence.md) for file provenance and outstanding clearance.
