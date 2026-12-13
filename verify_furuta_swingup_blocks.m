function verify_furuta_swingup_blocks(modelsFolder)
% Check the shared swing-up blocks and the Stateflow handoff.
arguments
    modelsFolder (1,1) string = fullfile(fileparts(mfilename('fullpath')),'models')
end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'src','plant'),fullfile(root,'src','controllers'),modelsFolder);
model = 'furuta_hybrid_model';
if ~bdIsLoaded(model)
    load_system(fullfile(modelsFolder,[model '.slx']));
    closeModel = onCleanup(@()close_system(model,0)); %#ok<NASGU>
end
workspace = get_param(model,'ModelWorkspace');
cfg = getVariable(workspace,'cfg');
p = getVariable(workspace,'p');
drive = getVariable(workspace,'drive');
time = (0:7).'*cfg.sampleTime;
states = zeros(8,4);
states(1,2) = pi;
states(2,:) = [0.1 pi+0.05 0.2 -1];
states(5,:) = [0.15 deg2rad(45) -0.2 0.5];
states(7,:) = [-30 0 19 1];
states(8,:) = [-1 pi/2 -6 9];
enabled = ones(8,1);
enabled(7) = 0;
expectedMode = [1;1;2;2;1;2;0;0];

harness = 'furuta_hybrid_supervisor_check';
assert(~bdIsLoaded(harness),'Close %s before verifying.',harness);
new_system(harness);
closeHarness = onCleanup(@()close_system(harness,0)); %#ok<NASGU>
add_block([model '/Supervisor'],[harness '/Supervisor']);
add_block([model '/Swing-Up Controller'],[harness '/Command']);
add_block([model '/Swing-Up Controller'],[harness '/Unswitched Command']);
add_block('simulink/Sources/Constant',[harness '/Swing-Up Mode'],'Value','1');
names = {'State','Enable','Selection'};
widths = {'4','1','1'};
for k = 1:3
    port = num2str(k);
    sink = ['Output' port];
    add_block('simulink/Sources/In1',[harness '/' names{k}], ...
        'Port',port,'PortDimensions',widths{k});
    add_block('simulink/Sinks/Out1',[harness '/' sink],'Port',port);
    add_line(harness,[names{k} '/1'],['Supervisor/' port]);
    if k<=2
        add_line(harness,['Supervisor/' port],[sink '/1']);
    end
end
add_block('simulink/Sinks/Out1',[harness '/Raw Swing-Up'],'Port','4');
add_line(harness,'State/1','Command/1');
add_line(harness,'Supervisor/1','Command/2');
add_line(harness,'Command/1','Output3/1');
add_line(harness,'State/1','Unswitched Command/1');
add_line(harness,'Swing-Up Mode/1','Unswitched Command/2');
add_line(harness,'Unswitched Command/1','Raw Swing-Up/1');
input = Simulink.SimulationInput(harness);
input = input.setModelParameter('Solver','FixedStepDiscrete', ...
    'FixedStep',num2str(cfg.sampleTime,17),'StopTime',num2str(time(end),17), ...
    'SaveOutput','on','SaveFormat','Dataset','OutputSaveName','yout');
input = input.setVariable('p',p,'Workspace',harness);
input = input.setVariable('drive',drive,'Workspace',harness);
expected = referenceSwingUp(states,p,drive,cfg);
for selection = 1:3
    result = sim(input.setExternalInput([time states enabled repmat(selection,8,1)]));
    mode = result.yout{1}.Values;
    assert(isequal(mode.Data(:),expectedMode),'Unexpected Supervisor mode sequence.');
    raw = rows(result.yout{4}.Values);
    assert(max(abs(raw-expected),[],'all')<1e-10,'The block-based swing-up differs from the reference law.');
    y = rows(result.yout{3}.Values);
    assert(max(abs(y(expectedMode==1,:)-raw(expectedMode==1,:)),[],'all')<1e-10, ...
        'Swing-up command was lost during Swing-Up.');
    assert(all(y(expectedMode~=1,:)==0,'all'),'Swing-up output active outside Swing-Up.');
    fprintf('Selection %d passed swing-up, capture, fallback and Safe-Stop checks.\n',selection);
end

% A run with modified workspace values catches hard-coded plant coefficients.
p.armInertia = 1.2*p.armInertia;
p.pendulumMass = 1.1*p.pendulumMass;
drive.resistance = 1.3*drive.resistance;
drive.bridgeDrop = 0.8*drive.bridgeDrop;
input = input.setVariable('p',p,'Workspace',harness);
input = input.setVariable('drive',drive,'Workspace',harness);
result = sim(input.setExternalInput([time states enabled ones(size(time))]));
assert(max(abs(rows(result.yout{4}.Values)-referenceSwingUp(states,p,drive,cfg)),[],'all')<1e-9, ...
    'The swing-up blocks did not pick up the modified plant parameters.');
disp('PASS swing-up follows the enclosing model workspace parameters.');
end

function signals = referenceSwingUp(states,p,drive,cfg)
worldUp = p.mountRotation.'*[0;0;1];
hingePotential = p.pendulumMass*p.gravity*(worldUp.'*p.hingeTranslation);
[~, uprightEnergy] = furuta_cad_dynamics(zeros(4,1),0,p);
uprightEnergy = uprightEnergy-hingePotential;
signals = zeros(size(states,1),3);
for k = 1:size(states,1)
    state = states(k,:).';
    [~, energy] = furuta_cad_dynamics([0;state(2);0;state(4)],0,p);
    energy = energy-hingePotential;
    acceleration = cfg.energyGain*(energy-uprightEnergy-cfg.energyOffset)* ...
        tanh(cfg.signSlope*state(4)*cos(state(2))) ...
        -cfg.armCenterGain*state(1)-cfg.armDampingGain*state(3);
    if abs(state(4))<cfg.kickRate && energy<0
        acceleration = acceleration+cfg.kickAcceleration;
    end
    acceleration = min(cfg.accelerationLimit,max(-cfg.accelerationLimit,acceleration));
    free = furuta_cad_dynamics(state,0,p);
    forced = furuta_cad_dynamics(state,1,p);
    torque = (acceleration-free(3))/(forced(3)-free(3));
    current = (torque+drive.viscousDamping*state(3))/drive.torqueConstantOutput;
    headroom = drive.voltageLimit-drive.bridgeDrop-sign(current)*drive.backEmfOutput*state(3);
    request = 0;
    if headroom>0
        request = drive.resistance*drive.voltageLimit*current/headroom;
    end
    voltage = min(drive.voltageLimit,max(-drive.voltageLimit,request));
    signals(k,:) = [voltage energy request];
end
end

function y = rows(series)
y = series.Data;
if ~series.IsTimeFirst
    y = reshape(y,3,[]).';
end
end
