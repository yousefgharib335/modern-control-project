function view_furuta_multibody
% Open the detailed CAD plant and its Simscape Multibody animation.
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'models'));
model='furuta_open_loop_model';
open_system(fullfile(root,'open loop validation',[model '.slx']));
set_param(model,'SimMechanicsOpenEditorOnUpdate','on');
sim(model);
disp('Detailed CAD animation is available in Multibody Explorer.');
end
