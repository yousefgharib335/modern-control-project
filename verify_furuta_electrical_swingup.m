function result = verify_furuta_electrical_swingup
% Check that the hybrid chart's swing-up law drives the switching bridge.
root = fileparts(mfilename('fullpath'));
models = fullfile(root,'models');
addpath(fullfile(root,'src','plant'),models);
model = 'furuta_hybrid_model';
if ~bdIsLoaded(model)
    load_system(fullfile(root,'models',[model '.slx']));
    cleanup = onCleanup(@()close_system(model,0)); %#ok<NASGU>
end
cfg = getVariable(get_param(model,'ModelWorkspace'),'cfg');
stopTime = 0.5;
command = [0 0 0;stopTime 0 0];
[result,t,y] = furuta_electrical_simulation(models,"swingup",[0;pi;0;0],command,stopTime,false);
assert(size(y,2)==7 && all(isfinite(y),'all') && abs(t(end)-stopTime)<1e-8, ...
    'FurutaElectricalSwingUp:Simulation','Missing or incomplete electrical swing-up output.');
assert(norm(y(1,1:4).'-[0;pi;0;0],inf)<1e-7,'Unexpected initial pendulum state.');
assert(max(abs(y(:,5)))>1e-3 && max(abs(y(:,6)))>1e-4 && ...
    max(abs(y(:,1)))>deg2rad(0.1),'Swing-Up did not actuate the electrical plant.');
uprightError = abs(atan2(sin(y(:,2)),cos(y(:,2))));
capture = uprightError<cfg.captureAngle & abs(y(:,4))<cfg.captureRate & ...
    abs(y(:,3))<cfg.captureArmRate;
fprintf('Electrical Swing-Up wiring passed with both external commands at zero.\n');
fprintf('In %.1f s, the closest approach was %.1f deg from upright.\n', ...
    stopTime,rad2deg(min(uprightError)));
fprintf('Samples inside the provisional angle and speed capture limits: %d.\n',nnz(capture));
end
