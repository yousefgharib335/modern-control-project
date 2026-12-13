function summary = verify_furuta_hybrid_electrical(modelFile, outputFolder)
% Verify the saved electrical hybrid model without modifying its design.
arguments
    modelFile (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        "models","furuta_hybrid_model.slx")
    outputFolder (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        "output","hybrid")
end
[~, model] = fileparts(modelFile);
assert(~bdIsLoaded(model), "Close the loaded hybrid model before verifying its saved file.");
load_system(modelFile);
cleanup = onCleanup(@()close_system(model,0)); %#ok<NASGU>
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end

names = ["PID"; "Pole placement"; "LQR"];
selectionBlock = model+"/Controller Selection";
fixed = getSimulinkBlockHandle(model+"/Fixed Controller")~=-1;
stem = "electrical_hybrid";
ids = 1:numel(names);
if fixed
    ids = str2double(get_param(model+"/Fixed Controller",'Value'));
    assert(ismember(ids,1:numel(names)),"The fixed controller ID must be 1, 2, or 3.");
    selectionBlock = "";
    stem = model;
end
fprintf('Testing disable-triggered Safe-Stop...\n');
[signals, ~] = runCase(model,selectionBlock,ids(end),0.08,0.025);
mode = signals{5}.Values;
voltage = signals{2}.Values;
current = signals{4}.Values;
afterStop = mode.Time>=0.03;
modeBeforeStop = mode.Time<0.025;
zeroVoltage = max(abs(voltage.Data(voltage.Time>=0.03)));
residualCurrent = max(abs(current.Data(current.Time>=0.05)));
safePass = any(modeBeforeStop) && all(mode.Data(modeBeforeStop)==1) && ...
    any(afterStop) && all(mode.Data(afterStop)==0) && ...
    zeroVoltage<1e-9 && residualCurrent<1e-3;
safety = table(zeroVoltage,residualCurrent,safePass, ...
    'VariableNames',{'MaxCommandAfterStop_V','MaxCurrentAfterStop_A','Passed'});
writetable(safety,fullfile(outputFolder,stem+"_safe_stop.csv"));
disp(safety);

summary = table;
for id = ids
    fprintf('Testing %s from hanging...\n', names(id));
    [signals, stopTime] = runCase(model,selectionBlock,id,15,100);
    states = signals{1}.Values;
    mode = signals{5}.Values;
    y = states.Data;
    if ~states.IsTimeFirst
        y = reshape(y,4,[]).';
    end
    time = states.Time;
    assert(isequal(size(y),[numel(time) 4]) && all(isfinite(y),'all') && ...
        abs(time(end)-stopTime)<1e-8,'Incomplete or invalid hybrid state output.');
    first = find(mode.Data==2,1);
    capture = NaN;
    holdsMode = false;
    if ~isempty(first)
        capture = mode.Time(first);
        holdsMode = all(mode.Data(first:end)==2);
    end
    angle = atan2(sin(y(:,2)),cos(y(:,2)));
    tail = time >= time(end)-1;
    maxTail = rad2deg(max(abs(angle(tail))));
    maxRate = max(abs(y(tail,4)));
    pass = norm(y(1,:)-[0 pi 0 0],inf)<1e-7 && mode.Data(1)==1 && ...
        holdsMode && maxTail<=2 && maxRate<=0.1;
    summary = [summary; table(names(id),capture,rad2deg(min(abs(angle))), ...
        maxTail,maxRate,mode.Data(end),pass,'VariableNames', ...
        {'Controller','CaptureTime_s','ClosestUpright_deg','LastSecondMaxError_deg', ...
        'LastSecondMaxRate_rad_s','FinalMode','Passed'})]; %#ok<AGROW>
    disp(summary(end,:));
    writetable(summary,fullfile(outputFolder,stem+"_capture.csv"));
end

assert(safePass,'FurutaHybrid:SafeStopValidation','The electrical Safe-Stop test failed.');
assert(all(summary.Passed),'FurutaHybrid:CaptureValidation','An electrical capture test failed.');
end

function [signals, stopTime] = runCase(model,selectionBlock,id,stopTime,disableTime)
input = Simulink.SimulationInput(model);
if strlength(selectionBlock)>0
    input = input.setBlockParameter(selectionBlock,'Value',num2str(id));
end
input = input.setVariable('initialState',[0;pi;0;0],'Workspace',model);
input = input.setVariable('disableTime',disableTime,'Workspace',model);
input = input.setExternalInput([0 0 0;stopTime 0 0]);
input = input.setModelParameter('StopTime',num2str(stopTime), ...
    'SimMechanicsOpenEditorOnUpdate','off','SaveOutput','on', ...
    'SaveFormat','Dataset','OutputSaveName','yout');
output = sim(input);
signals = output.yout;
end
