function file = BUILD_AXIS()
% Run in MATLAB with Simulink installed. Uses base Simulink blocks only.
% One-axis check, negative feedback with a torque limit and disturbance.
% Generates a fresh, editable SLX and runs it. Existing files are preserved.
folder=fileparts(mfilename('fullpath'));
model='AG01_Slew';
file=fullfile(folder,[model '.slx']);
if bdIsLoaded(model) || exist(file,'file')
    error('Close the existing AG01_Slew model and move its file before rebuilding.');
end
load_system('simulink');
new_system(model);
set_param(model,'StopTime','35','SolverType','Fixed-step','Solver','ode4','FixedStep','0.01');
b=@(type,name,pos,varargin) add_block(['simulink/' type],[model '/' name],...
    'Position',pos,varargin{:});
b('Sources/Step','Target',[25 95 55 125],'Time','1','Before','0','After','pi/6');
b('Math Operations/Sum','Error',[105 96 135 124],'Inputs','+-');
b('Math Operations/Gain','Kp',[175 95 240 125],'Gain','0.010');
b('Math Operations/Sum','PD',[275 96 305 124],'Inputs','+-');
b('Discontinuities/Saturation','Limit',[345 92 390 128],...
    'UpperLimit','0.003','LowerLimit','-0.003');
b('Sources/Step','Disturbance',[338 16 368 46],'Time','12','Before','0','After','2.5e-5');
b('Math Operations/Sum','Torque',[435 96 465 124],'Inputs','++');
b('Math Operations/Gain','InverseInertia',[505 92 575 128],'Gain','1/0.025');
b('Continuous/Integrator','Rate',[625 95 655 125],'InitialCondition','0');
b('Continuous/Integrator','Angle',[725 95 755 125],'InitialCondition','0');
b('Math Operations/Gain','Kd',[440 205 510 235],'Gain','0.042','Orientation','left');
b('Sinks/Scope','Scope',[863 91 906 132]);
b('Sinks/To Workspace','Log',[830 180 934 210],'VariableName','angle_rad','SaveFormat','Array');
links={'Target/1','Error/1';'Error/1','Kp/1';'Kp/1','PD/1'; ...
'PD/1','Limit/1';'Limit/1','Torque/1';'Disturbance/1','Torque/2'; ...
'Torque/1','InverseInertia/1';'InverseInertia/1','Rate/1';'Rate/1','Angle/1'; ...
'Rate/1','Kd/1';'Kd/1','PD/2';'Angle/1','Scope/1';'Angle/1','Log/1';'Angle/1','Error/2'};
for j=1:size(links,1)
    add_line(model,links{j,1},links{j,2},'autorouting','on');
end
set_param(model,'SimulationCommand','update');
save_system(model,file);
open_system(model);
run=sim(model,'ReturnWorkspaceOutputs','on');
angle=run.get('angle_rad');
assert(abs(angle(end)-(pi/6+2.5e-5/0.010))<0.001,'Check final angle');
fprintf('Final angle %.7f rad. Model saved in %s\n',angle(end),file);
end
