function results = analyze_furuta_electrical_stability
% Separate the zero-command Jacobian from the finite-amplitude design model.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'src','plant'));
folder = fullfile(root,'output','multibody');
fit = load(fullfile(folder,'electrical_upright_average_fit.mat'));
model = 'furuta_lqr_upright';
if ~bdIsLoaded(model)
    load_system(fullfile(root,'models','phase2',[model '.slx']));
    cleanup = onCleanup(@()close_system(model,0)); %#ok<NASGU>
end
workspace = get_param(model,'ModelWorkspace');
p = getVariable(workspace,'p');
drive = getVariable(workspace,'drive');
assert(isfield(fit,'drive') && isequal(fit.drive,drive), ...
    'Run verify_furuta_electrical_upright to calibrate the saved drive parameters.');
assert(all(fit.currentKnots(fit.voltageKnots<=.03)==0), ...
    'Expected the measured averaged map to be flat around zero.');

upright = linearize([0;0;0;0],p,drive);
hanging = linearize([0;pi;0;0],p,drive);
assert(nnz(real(upright.poles)>1e-8)==1 && ...
    nnz(abs(hanging.poles)<1e-8)==1 && nnz(real(hanging.poles)<-1e-8)==3, ...
    'Unexpected zero-command equilibrium poles.');
assert(upright.observability==4 && hanging.observability==4, ...
    'The angle measurements should observe all four mechanical states.');

% This secant model is a tuning heuristic only. It is not the Jacobian.
referenceVoltage = 0.7;
referenceCurrent = interp1(fit.voltageKnots,fit.currentKnots,referenceVoltage,'pchip');
designB = upright.torqueB*(drive.torqueConstantOutput*referenceCurrent/referenceVoltage);
designRank = rank(controllabilityMatrix(upright.A,designB));
assert(designRank==4,'The finite-amplitude design model should be reachable.');
results = struct('upright',upright,'hanging',hanging,'referenceVoltage',referenceVoltage, ...
    'designB',designB,'designRank',designRank,'drive',drive);
save(fullfile(folder,'electrical_equilibrium_state_space.mat'),'-struct','results');
poleTable = table(repelem(["Upright";"Hanging"],4), ...
    real([upright.poles;hanging.poles]),imag([upright.poles;hanging.poles]), ...
    repelem([upright.controllability;hanging.controllability],4), ...
    repelem([upright.observability;hanging.observability],4), ...
    'VariableNames',{'Equilibrium','Real_per_s','Imag_per_s','Controllability','Observability'});
writetable(poleTable,fullfile(folder,'electrical_equilibrium_poles.csv'));
printStability('Upright equilibrium at zero command',upright,upright.B,upright.controllability);
printStability('Hanging equilibrium at zero command',hanging,hanging.B,hanging.controllability);
printStability('Compensated averaged upright design',upright,designB,designRank);
end

function printStability(label,analysis,B,inputRank)
A = analysis.A;
fprintf('\n%s\n',label);
fprintf('State matrix A:\n');
disp(A);
fprintf('Eigenvalues of A (1/s):\n');
disp(analysis.poles);
fprintf('Controllability matrix [B AB A^2B A^3B]:\n');
disp(controllabilityMatrix(A,B));
fprintf('Controllability rank: %d of %d\n',inputRank,size(A,1));
fprintf('Observability matrix [C; CA; CA^2; CA^3]:\n');
disp(observabilityMatrix(A,analysis.C));
fprintf('Observability rank: %d of %d (both joint angles)\n', ...
    analysis.observability,size(A,1));
end

function analysis = linearize(xeq,p,drive)
f = @(x)furuta_cad_dynamics(x,-drive.viscousDamping*x(3),p);
assert(norm(f(xeq),inf)<1e-8,'The proposed operating point is not an equilibrium.');
A = zeros(4);
for k = 1:4
    perturbation = zeros(4,1);
    perturbation(k) = 1i*1e-20;
    A(:,k) = imag(f(xeq+perturbation))/1e-20;
end
torqueB = furuta_cad_dynamics(xeq,1,p)-f(xeq);
B = zeros(4,1); % Zero slope of fitted mean-current map inside the no-response band.
C = [eye(2) zeros(2)];
analysis = struct('xeq',xeq,'A',A,'B',B,'C',C,'D',zeros(2,1),'torqueB',torqueB, ...
    'poles',eig(A),'controllability',rank(controllabilityMatrix(A,B)), ...
    'observability',rank(observabilityMatrix(A,C)));
end

function matrix = controllabilityMatrix(A,B)
matrix = [B A*B A^2*B A^3*B];
end

function matrix = observabilityMatrix(A,C)
matrix = [C; C*A; C*A^2; C*A^3];
end
