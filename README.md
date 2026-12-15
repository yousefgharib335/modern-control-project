# Furuta pendulum project

The project models a rotary inverted pendulum in MATLAB and Simscape. The final PID, pole-placement, and LQR files use the selectable hybrid's swing-up sequence, Stateflow supervisor, and switching electrical System. Each file fixes a different upright balance controller. The Phase 2 upright models and their push-test results are preserved separately. The dashboard prototype displays synthetic signals and animates a synchronized pendulum schematic.

## Run and verify

Open this folder in MATLAB R2026b. From the project root, run `run('dashboard/run_dashboard.m')` to launch the demo or `run('dashboard/verify_dashboard.m')` to run the smoke test.

| Area | Files |
| --- | --- |
| Phase 1 and Phase 2 progress report | [PDF](documentation/furuta-phases-1-and-2-report.pdf) · [Editable Word report](documentation/furuta-phases-1-and-2-report.docx) · [Controller results](output/multibody/electrical_controller_push_comparison.csv) |
| MATLAB entry points | [Launch the dashboard](dashboard/run_dashboard.m) · [Run verification](dashboard/verify_dashboard.m) |
| Plant model | [Plant setup](documentation/plant-model.md) · [Euler-Lagrange derivation](documentation/nonlinear-derivation.md) · [Parameter table](src/plant/furuta_parameters.m) · [Example plant builder](build_furuta_plant.m) |
| Simscape Multibody plant | [CAD mechanical plant and validation](documentation/multibody-plant.md) · [Shared plant](models/furuta_multibody.slx) · [Open-loop model](open%20loop%20validation/furuta_open_loop_model.slx) · [Open-loop verification](open%20loop%20validation/verify_furuta_multibody.m) · [Upright fall demo](open%20loop%20validation/demo_furuta_milestone1.m) |
| Voltage-driven Simscape baseline (generated on demand) | [Voltage-profile verification](verify_furuta_voltage_plant.m) · [Upright linearization verification](verify_furuta_voltage_upright.m) |
| Switching electrical drive | [Motor and H-bridge inside System](models/furuta_hybrid_model.slx) · [Switching verification](verify_furuta_electrical_drive.m) |
| CAD controller wiring | [Models and wiring verification](documentation/cad-controller-wiring.md) |
| PID controller | [Final swing-up and balance model](models/furuta_pid_model.slx) · [Phase 2 upright model](models/phase2/furuta_pid_upright.slx) |
| Pole-placement controller | [Final swing-up and balance model](models/furuta_pole_placement_model.slx) · [Phase 2 upright model](models/phase2/furuta_pole_placement_upright.slx) |
| LQR controller | [Final swing-up and balance model](models/furuta_lqr_model.slx) · [Phase 2 upright model](models/phase2/furuta_lqr_upright.slx) |
| Swing-up and Stateflow | [Shared swing-up subsystem](models/furuta_swingup_controller.slx) · [Operation and switching guards](documentation/hybrid-control.md) · [Hybrid model](models/furuta_hybrid_model.slx) · [Swing-up verification](verify_furuta_electrical_swingup.m) |
| Application | [Dashboard folder](dashboard/) · [Dashboard class](dashboard/FurutaDashboard.m) |
| Course requirements | [Official Fall 2026 project brief](documentation/description/furuta-pendulum-project-brief-fall-2026.pdf) |
| Dashboard integration | [Signal interface, units, and CSV logging](dashboard/README.md) |
| Motor information | [GA25-370 supplied specifications](documentation/motor-specifications.md) |
| CAD inputs | [Inventor review](documentation/cad-review.md) · [CAD file guide](cad/README.md) · [Inventor source package](cad/originals/modern%20control/) |
| Research reference | [Akhtaruzzaman and Shafie (2010): modeling and controller comparison](documentation/references/2010_ICMA_ModelingandControlofaRotaryInvertedPendulumUsingVariousMethods.pdf) |
| Motor identification reference | [DC motor parameter estimation tutorial](parameter%20estimation/) |
| Incoming files | [Drop new files here](resources/) |
| Verification | [Dashboard smoke test](dashboard/test_dashboard.m) |
| Generated results | [Interactive project checklist](output/pdf/furuta-project-checklist.pdf) · [Output guide](output/README.md) · [Dashboard preview](dashboard/output/dashboard_preview.png) · [Sample CSV](dashboard/output/dashboard_test.csv) · [Saved MATLAB log](dashboard/output/dashboard_test.log) |

## Integration next steps

1. Confirm the pendulum mounting and joint geometry on the physical assembly.
2. Record dimensions, CAD units, pivot locations, and angle conventions.
3. Replace the schematic with the CAD geometry.
4. Connect the hardware angle signals, motor command, and Stateflow mode.
5. Verify that the twin and dashboard stay synchronized with the physical system.


