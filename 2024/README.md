# MATLAB R2024a models

This folder contains the Furuta pendulum models exported from Simulink R2026b to R2024a. The controller copies share the multibody plant and swing-up subsystem in this folder. The CAD meshes in `geometry` are included so the plant can find them on a different computer.

## Open the models

1. In MATLAB, make this `2024` folder your Current Folder. Close any already open Furuta models from the main project, which have the same names.
2. Run the following commands in the MATLAB Command Window.

   ```matlab
   addpath(pwd, fullfile(pwd, 'geometry'), fullfile(pwd, 'phase2'))
   open_system('furuta_hybrid_model')
   ```

3. The top level also contains the individual PID, LQR and pole-placement controllers and the open-loop validation model. The `phase2` folder contains upright-only demonstrations. For the parameter estimation tutorial, run `parameter estimation/initial_consts_tutorial.m` before opening its model.

The controller models use Simulink, Simscape, Simscape Electrical and Simscape Multibody. The hybrid supervisor also uses Stateflow.

## Compatibility

The exporter flagged the switching electrical controller models as partial conversions because it does not support backward conversion of Simscape Electrical blocks. Those blocks are present in the exported files. Test the electrical models on your R2024a or R2024b installation before relying on simulation results there.

[MathWorks export documentation](https://www.mathworks.com/help/simulink/slref/simulink.exporttoversion.html)
