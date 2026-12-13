# CAD plant and controller wiring

The four controller models each contain **System**, with the switching **H-Bridge**, **DC Motor**, and a **Pendulum Plant** block referencing [furuta_multibody.slx](../models/furuta_multibody.slx). Each model supplies its own initial conditions, joint damping and reflected drive inertia. The shared plant receives motor torque and the pendulum disturbance and returns joint angles and angular rates.

| Controller | Final submission model | Balance controller selection |
| --- | --- | --- |
| PID/PD | [furuta_pid_model.slx](../models/furuta_pid_model.slx) | Fixed to PID/PD |
| Pole placement | [furuta_pole_placement_model.slx](../models/furuta_pole_placement_model.slx) | Fixed to pole placement |
| LQR | [furuta_lqr_model.slx](../models/furuta_lqr_model.slx) | Fixed to LQR |
| Selectable hybrid | [furuta_hybrid_model.slx](../models/furuta_hybrid_model.slx) | Choose PID, pole placement, or LQR in **Controller Selection** |

All four final models start hanging at 180° and simulate for 15 seconds. They use the same swing-up law, Stateflow supervisor, capture guards, and electrical plant. The fixed variants use the same balance laws and gains as the corresponding selection in the hybrid. The inputs are **Test Voltage V** and **Brake Command**. Outputs include joint states, controller voltage, drive torque, winding current, Stateflow mode and motor terminal voltage. Safe-Stop suppresses both the controller and test voltage. Voltage removal coasts when Brake Command is zero.

The top-level **Swing-Up Controller** in each model references [furuta_swingup_controller.slx](../models/furuta_swingup_controller.slx). Its inputs are the sampled joint state and the Stateflow mode. It reads `p` and `drive` from the enclosing model, so an updated plant parameter also reaches the swing-up blocks. Edit the shared file to change the swing-up calculation or gains in all four models.

Each fixed model exposes its own balance subsystem, **PID Controller**, **Pole Placement Controller**, or **LQR Controller**. **Stateflow Voltage Handoff** routes the swing-up command during Swing-Up and the dedicated controller’s voltage during Stabilization. PID uses standard Simulink blocks for the sampled PID/PD gains, rate filters, integral update and anti-windup. Pole placement and LQR use standard blocks for angle wrapping, state feedback and voltage saturation.

Open **Hybrid Controller** in the selectable model to see the three block-based balance subsystems, **Balance Controller Selection**, and **Stateflow Voltage Handoff**. The PID memory resets when PID leaves Stabilization or another controller is selected.

The Phase 2 evidence is preserved in the separate upright [PID](../models/phase2/furuta_pid_upright.slx), [pole placement](../models/phase2/furuta_pole_placement_upright.slx), and [LQR](../models/phase2/furuta_lqr_upright.slx) models. They start at 0° and apply a 0.0004 N·m push from 0.500 to 0.550 s. They retain their compensated gains and the **Bridge Request V** output used in the [upright push comparison](../output/multibody/electrical_controller_push_comparison.csv).

From the project folder in MATLAB, run the following to verify the saved models:

```matlab
verify_furuta_cad_controllers
```

The verifier checks initial conditions, the fixed controller assignments, drive and brake connections, switching voltage, current-to-torque coupling, and Safe-Stop. Run `verify_furuta_hybrid_electrical` for the selectable hybrid or pass a fixed model filename to run its 180° test and save its own results. To open a saved model by name, run `addpath('models')` first.

The models expose the simulation signals through their output ports. Click **Run** in Simulink to open Multibody Explorer automatically, then click **Play** in the viewer to replay the run.
