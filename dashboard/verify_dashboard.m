% Run the dashboard smoke test. Outputs go into the dashboard's output folder.
dashboardFolder = fileparts(mfilename('fullpath'));
addpath(dashboardFolder);
test_dashboard;
