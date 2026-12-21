%% parking_init.m — small 4WS car, parking chain with Stateflow supervisor (dSPACE folder)
% Run it with the Run button or by typing parking_init (not "Run Section").
clc; clear; close all;

%% Folder of this script (all paths are built from it)
root = fileparts(mfilename('fullpath'));
if isempty(root)
    error('Run parking_init as a whole script (Run button or by name), not by section.');
end

%% MATLAB path
addpath(fullfile(root,'models'));
addpath(fullfile(root,'Parameters'));
addpath(fullfile(root,'Buses'));
addpath(genpath(fullfile(root,'Functions')));
addpath(fullfile(root,'Acados'));

%% Vehicle and module parameters
vehicleParameters;
velocity_smoother_params;
stanley_params;          % needed by createBuses (stanley.average_num -> OffsetStorageBus)-

%% Simulink buses
createBuses;

%% Vehicle shape margin for the parking scenario (vehicle_shape_margin_m)
margin = 0.5*vehicle.param.wheel_base/2.0;   % ATOM 0.5 m, scaled to the vehicle
p  = vehicle.param;
Lv = p.front_overhang + p.wheel_base + p.rear_overhang + margin;
Wv = p.wheel_tread + p.left_overhang + p.right_overhang + margin;
shape.back  = -(p.rear_overhang + margin/2);
shape.front = Lv + shape.back;
shape.left  =  Wv/2;
shape.right = -Wv/2;

%% acados NMPC solver (generated inside dSPACE_parking/Acados)
clear mex
oldFolder = cd(fullfile(root,'Acados'));
[atomSolver, atomCfg] = generate_atom_solver(vehicle);
cd(oldFolder);

%% Open the model
open_system(fullfile(root,'models','ATOM_parking_stateflow.slx'));
