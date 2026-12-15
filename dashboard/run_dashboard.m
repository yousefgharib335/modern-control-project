% Closing the window cleans up the demo timer.
dashboardFolder = fileparts(mfilename('fullpath'));
addpath(dashboardFolder);
dashboard = FurutaDashboard;
dashboard.startDemo();
