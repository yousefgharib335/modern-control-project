function compare_furuta_electrical_controllers(test)
% Combine the saved disturbance metrics with the poles stored in each model.
arguments
    test (1,1) string {mustBeMember(test,["push","release"])} = "release"
end
root = fileparts(mfilename('fullpath'));
folder = fullfile(root,'output','multibody');
variants = ["pid";"pole_placement";"lqr"];
prefix = "electrical_" + variants + "_compensated_";
filename = "electrical_controller_comparison.csv";
if test=="push"
    prefix = prefix + "push_";
    filename = "electrical_controller_push_comparison.csv";
end
metrics = fullfile(folder,prefix + "metrics.csv");
if ~all(isfile(metrics))
    return;
end
values = zeros(3,4);
poles = strings(3,1);
maxRealPole = zeros(3,1);
for k = 1:numel(variants)
    result = readtable(metrics(k));
    values(k,:) = [result.Settling_s,result.PeakBridgeRequest_V,result.FinalPendulum_deg,result.FinalArm_deg];
    modelEigenvalues = modelPoles(root,variants(k));
    poles(k) = string(mat2str(sort(modelEigenvalues).',5));
    maxRealPole(k) = max(real(modelEigenvalues));
end
assert(all(values(:,1)<=4),'Run passing disturbance tests before producing the controller comparison.');
comparison = array2table(values,'VariableNames',{'Settling_s','PeakBridgeRequest_V', ...
    'FinalPendulum_deg','FinalArm_deg'});
comparison = addvars(comparison,["PID";"Pole placement";"LQR"], ...
    'Before',1,'NewVariableNames','Controller');
comparison.AverageClosedLoopPoles_per_s = poles;
writetable(comparison,fullfile(folder,filename));
disp(comparison);
fprintf('\nClosed-loop pole/eigenvalue justification\n');
fprintf(['PID: Eigenvalues of the augmented closed-loop matrix, including the integral state ' ...
    'and both derivative filter states. Largest real part: %.4f 1/s.\n'],maxRealPole(1));
fprintf(['Pole placement: The design checks the eigenvalues of A-B*K against the selected target poles. ' ...
    'Largest real part: %.4f 1/s.\n'],maxRealPole(2));
fprintf(['LQR: Eigenvalues of A-B*K using the Riccati feedback gain calculated from Q and R. ' ...
    'Largest real part: %.4f 1/s.\n'],maxRealPole(3));
if all(maxRealPole<0)
    fprintf(['Every pole has a negative real part. The upright equilibrium is locally ' ...
        'asymptotically stable for each compensated averaged closed-loop model.\n']);
else
    fprintf('A largest real part is nonnegative or unavailable, so this pole check does not establish stability for all three.\n');
end
end

function poles = modelPoles(root,variant)
model = char("furuta_" + variant + "_upright");
if ~bdIsLoaded(model)
    load_system(fullfile(root,'models','phase2',[model '.slx']));
    cleanup = onCleanup(@()close_system(model,0)); %#ok<NASGU>
end
workspace = get_param(model,'ModelWorkspace');
if variant=="pid"
    poles = getVariable(workspace,'pidAveragePoles');
else
    design = getVariable(workspace,'stateFeedbackDesign');
    poles = design.actualPoles;
end
end
