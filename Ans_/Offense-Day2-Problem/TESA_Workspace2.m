%% TESA_Workspace_20PID_fromData.m
clc;
clear;
close all;

%% ===============================
%  LOAD REFERENCE DATA (จาก data.mat)
% ================================
% ต้องมี: X Y Z dX dY dZ ddX ddY ddZ dddX dddY dddZ ddddX ddddY ddddZ Psi dPsi ddPsi timestep SimulationTime
load data.mat;

%% ===============================
%  DRONE / PLANT PARAMETERS
% ================================
m    = 4.34; 
g    = 9.81;
dIdt = zeros(3,3);
I    = eye(3,3);
I(1,1) = 0.0820;
I(2,2) = 0.0845;
I(3,3) = 0.1377;
L      = 0.315;     % length of arms

% motor coefficient
cf = 8.004e-4;

% K matrix: [F; tau_x; tau_y; tau_z] = K * [f1; f2; f3; f4]
K = [ 1   1   1   1;
      0  -L   0   L;
      L   0  -L   0;
     -cf  cf -cf  cf ];

%% ===============================
%  INPUT STRUCTURE FOR SIMULINK
% ================================
time = 0:timestep:SimulationTime;
inputStructure.time = time';

inputStructure.signals(1).values  = X';      inputStructure.signals(1).dimensions  = 1;
inputStructure.signals(2).values  = Y';      inputStructure.signals(2).dimensions  = 1;
inputStructure.signals(3).values  = Z';      inputStructure.signals(3).dimensions  = 1;

inputStructure.signals(4).values  = dX';     inputStructure.signals(4).dimensions  = 1;
inputStructure.signals(5).values  = dY';     inputStructure.signals(5).dimensions  = 1;
inputStructure.signals(6).values  = dZ';     inputStructure.signals(6).dimensions  = 1;

inputStructure.signals(7).values  = ddX';    inputStructure.signals(7).dimensions  = 1;
inputStructure.signals(8).values  = ddY';    inputStructure.signals(8).dimensions  = 1;
inputStructure.signals(9).values  = ddZ';    inputStructure.signals(9).dimensions  = 1;

inputStructure.signals(10).values = dddX';   inputStructure.signals(10).dimensions = 1;
inputStructure.signals(11).values = dddY';   inputStructure.signals(11).dimensions = 1;
inputStructure.signals(12).values = dddZ';   inputStructure.signals(12).dimensions = 1;

inputStructure.signals(13).values = ddddX';  inputStructure.signals(13).dimensions = 1;
inputStructure.signals(14).values = ddddY';  inputStructure.signals(14).dimensions = 1;
inputStructure.signals(15).values = ddddZ';  inputStructure.signals(15).dimensions = 1;

inputStructure.signals(16).values = Psi';    inputStructure.signals(16).dimensions = 1;
inputStructure.signals(17).values = dPsi';   inputStructure.signals(17).dimensions = 1;
inputStructure.signals(18).values = ddPsi';  inputStructure.signals(18).dimensions = 1;

%% ============================================================
%  AutoTuneQuadrotor.m
%  FULL AUTO-TUNE for Quadrotor Gains (Kp, Kv, Kr, Kw)
% =============================================================

% %% ============================================================
% % 1) INITIAL GAIN RANGE
% % ============================================================
% Kp_min = 0.00001;   Kp_max = 0.2;
% Kv_min = 0.00001;   Kv_max = 0.2;
% Kr_min = 0.00001;   Kr_max = 0.2;
% Kw_min = 0.00001;   Kw_max = 0.2;
% 
% numSets = 1000;
% 
% Kp_scale = linspace(Kp_min, Kp_max, numSets);
% Kv_scale = linspace(Kv_min, Kv_max, numSets);
% Kr_scale = linspace(Kr_min, Kr_max, numSets);
% Kw_scale = linspace(Kw_min, Kw_max, numSets);
% 
% TrackingError = zeros(numSets,1);
% 
% %% ============================================================
% % 2) LOAD REFERENCE TRAJECTORY (X,Y,Z from Workspace)
% % ============================================================
% global X Y Z
% 
% % if isempty(X)
% %     error("Reference X,Y,Z must exist in workspace!");
% % end
% 
% Len_ref = length(X);
% 
% disp("=========== AUTO-TUNE START ===========");
% 
% %% ============================================================
% % 3) LOOP THROUGH ALL GAIN SETS
% % ============================================================
% for i = 1:numSets
% 
%     % ----- APPLY GAIN -----
%     Kp = diag([Kp_scale(i), Kp_scale(i), Kp_scale(i)]);
%     Kv = diag([Kv_scale(i), Kv_scale(i), Kv_scale(i)]);
%     Kr = diag([Kr_scale(i), Kr_scale(i), Kr_scale(i)]);
%     Kw = diag([Kw_scale(i), Kw_scale(i), Kw_scale(i)]);
% 
%     assignin('base','Kp',Kp);
%     assignin('base','Kv',Kv);
%     assignin('base','Kr',Kr);
%     assignin('base','Kw',Kw);
% 
%     fprintf("Sim Set %03d  Kp=%.4f Kv=%.4f Kr=%.4f Kw=%.4f\n", ...
%         i, Kp_scale(i), Kv_scale(i), Kr_scale(i), Kw_scale(i));
% 
%     % ----- SAFE SIMULATION -----
%     try
%         out = sim('quadrotorsmodel2.slx','StopTime','60');
%     catch
%         warning("⚠ Simulation crashed at Set %d → Error = Inf", i);
%         TrackingError(i) = Inf;
%         continue;
%     end
% 
%     % extract logging (x,y,z)
%     Xe = out.yout{1}.Values.Data(:,1);
%     Ye = out.yout{1}.Values.Data(:,2);
%     Ze = out.yout{1}.Values.Data(:,3);
% 
%     Len = min(Len_ref, length(Xe));
% 
%     % crop
%     Xe = Xe(1:Len);  Ye = Ye(1:Len);  Ze = Ze(1:Len);
%     Xr = X(1:Len);   Yr = Y(1:Len);   Zr = Z(1:Len);
% 
%     % compute tracking error
%     Err3D = sqrt((Xr-Xe).^2 + (Yr-Ye).^2 + (Zr-Ze).^2);
%     TrackingError(i) = mean(Err3D);
% end
% 
% disp("=========== AUTO-TUNE COMPLETE ===========");
% 
% %% ============================================================
% % 4) FIND BEST GAIN (MIN ERROR)
% % ============================================================
% [~, bestIdx] = min(TrackingError);
% 
% best_Kp = diag([Kp_scale(bestIdx), Kp_scale(bestIdx), Kp_scale(bestIdx)]);
% best_Kv = diag([Kv_scale(bestIdx), Kv_scale(bestIdx), Kv_scale(bestIdx)]);
% best_Kr = diag([Kr_scale(bestIdx), Kr_scale(bestIdx), Kr_scale(bestIdx)]);
% best_Kw = diag([Kw_scale(bestIdx), Kw_scale(bestIdx), Kw_scale(bestIdx)]);
% 
% fprintf("\n=========== BEST GAINS FOUND ===========\n");
% fprintf("Best Set = %03d\n", bestIdx);
% fprintf("Kp = %.4f\n", Kp_scale(bestIdx));
% fprintf("Kv = %.4f\n", Kv_scale(bestIdx));
% fprintf("Kr = %.4f\n", Kr_scale(bestIdx));
% fprintf("Kw = %.4f\n", Kw_scale(bestIdx));
% fprintf("=========================================\n");
% 
% %% ============================================================
% % 5) PLOT ERROR OVER ALL SETS
% % ============================================================
% figure;
% plot(TrackingError,'LineWidth',1.4); grid on;
% xlabel('Gain Set Index'); ylabel('Mean 3D Tracking Error (m)');
% title('Auto-Tune Gain Performance');
% 
% %% ============================================================
% % 6) PLOT BEST RESULT VS REFERENCE
% % ============================================================
% assignin('base','Kp',best_Kp);
% assignin('base','Kv',best_Kv);
% assignin('base','Kr',best_Kr);
% assignin('base','Kw',best_Kw);
% 
% out = sim('quadrotorsmodel2.slx','StopTime','60');
% 
% Xe = out.yout{1}.Values.Data(:,1);
% Ye = out.yout{1}.Values.Data(:,2);
% Ze = out.yout{1}.Values.Data(:,3);
% 
% Len = min(Len_ref,length(Xe));
% 
% Xe = Xe(1:Len); Ye = Ye(1:Len); Ze = Ze(1:Len);
% Xr = X(1:Len); Yr = Y(1:Len); Zr = Z(1:Len);
% 
% figure;
% plot3(Xr,Yr,Zr,'k--','LineWidth',1.5); hold on;
% plot3(Xe,Ye,Ze,'LineWidth',1.5);
% set(gca,'ZDir','reverse'); grid on; axis equal;
% xlabel('X'); ylabel('Y'); zlabel('Z');
% legend('Reference','Best Auto-Tuned');
% title('Best Auto-Tuned Trajectory');


% Kp = diag([0.0050, 0.0050, 0.0050]);
% Kv = diag([0.1100, 0.1100, 0.1100]);
% Kr = diag([0.0001, 0.0001, 0.0001]);
% Kw = diag([0.0001, 0.0001, 0.0001]);

Kp = diag([10.0, 10.0, 10.0]);  % position gains
Kv = diag([11.0, 11.0, 7.0]);    % velocity damping
Kr = diag([300.0, 150.0, 10.0]);    % attitude gains
Kw = diag([2.0, 2.0, 2.3]);     % angular damping

out = sim('Final.slx'); 
Xe = out.yout{1}.Values.Data(:,1)'; 
Ye = out.yout{1}.Values.Data(:,2)'; 
Ze = out.yout{1}.Values.Data(:,3)'; 

f2 = figure; 
plot3(X,Y,Z,Xe,Ye,Ze); 
f2.CurrentAxes.ZDir = 'Reverse'; 
xlabel('x') 
ylabel('y') 
zlabel('-z')