function [simulation, time, signals] = furuta_electrical_simulation(modelFolder, mode, initialState, command, stopTime, showExplorer)
% Run the switching system through a saved controller model.
if mode == "manual"
    model = 'furuta_lqr_upright';
    entryFolder = fullfile(modelFolder,'phase2');
else
    model = 'furuta_hybrid_model';
    entryFolder = modelFolder;
end
addpath(modelFolder);
if ~bdIsLoaded(model)
    load_system(fullfile(entryFolder,[model '.slx']));
    if ~showExplorer
        closeModel = onCleanup(@()close_system(model,0)); %#ok<NASGU>
    end
end
if showExplorer
    open_system(model);
    explorer = 'on';
else
    explorer = 'off';
end

input = Simulink.SimulationInput(model);
if mode == "manual"
    input = input.setBlockParameter([model '/LQR Controller/State Feedback -K'], ...
        'Gain','zeros(1,4)');
    input = input.setVariable('pushTorque',0,'Workspace',model);
end
input = input.setVariable('initialState',initialState,'Workspace',model);
input = input.setExternalInput(command);
input = input.setModelParameter('StopTime',num2str(stopTime,17), ...
    'SimMechanicsOpenEditorOnUpdate',explorer,'SaveTime','on','TimeSaveName','tout', ...
    'SaveOutput','on','OutputSaveName','yout','SaveFormat','Dataset');
simulation = sim(input);

outputs = simulation.yout;
terminalVoltagePort = 5 + (mode == "swingup");
states = outputs{1}.Values;
current = outputs{4}.Values;
torque = outputs{3}.Values;
voltage = outputs{terminalVoltagePort}.Values;
time = unique([states.Time; current.Time; torque.Time; voltage.Time]);
signals = [sample(states,time,'linear'), sample(current,time,'linear'), ...
    sample(torque,time,'linear'), sample(voltage,time,'previous')];
simulation.tout = time;
simulation.yout = signals;
end

function values = sample(series,time,method)
count = numel(series.Time);
if series.IsTimeFirst
    data = reshape(series.Data,count,[]);
else
    data = reshape(series.Data,[],count).';
end
[sampleTime,index] = unique(series.Time,'last');
values = interp1(sampleTime,data(index,:),time,method,'extrap');
end
