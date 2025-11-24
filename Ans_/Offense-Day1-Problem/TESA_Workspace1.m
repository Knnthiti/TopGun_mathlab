clc
clear all

waypoints = [ 0 0 0 0;
    0 0 -10 1;
    10 10 -10 1;
    10 30 -20 1;
    30 40 -30 1];
timepoints = [0 5 10 15 20];

SimulationTime = 20;
timestep = 0.01;

trajectory_coef = min_snap_Coef(waypoints,timepoints);


X =[];
Y = [];
Z = [];
Psi = [];
dX = [];
dY = [];
dZ = [];
dPsi = [];
ddX = [];
ddY = [];
ddZ = [];
ddPsi = [];
dddX = [];
dddY = [];
dddZ = [];
ddddX = [];
ddddY = [];
ddddZ = [];



tX = 0;
tY = 0;
tZ = 0;
tPsi = 0;
tdX = 0;
tdY = 0;
tdZ = 0;
tdPsi = 0;
tddX = 0;
tddY = 0;
tddZ = 0;
tddPsi = 0;
for t = 0:timestep:SimulationTime
[tX,tY,tZ,tPsi,tdX,tdY,tdZ,tdPsi,tddX,tddY,tddZ,tddPsi,tdddX,tdddY,tdddZ,tddddX,tddddY,tddddZ] = getTrajectory(t,trajectory_coef,timepoints);
X = [X tX];
Y = [Y tY];
Z = [Z tZ];
Psi = [Psi tPsi];
dX = [dX tdX];
dY = [dY tdY];
dZ = [dZ tdZ];
dPsi = [dPsi tdPsi];
ddX = [ddX tddX];
ddY = [ddY tddY];
ddZ = [ddZ tddZ];
ddPsi = [ddPsi tddPsi];
dddX = [dddX tdddX];
dddY = [dddY tdddY];
dddZ = [dddZ tdddZ];
ddddX = [ddddX tddddX];
ddddY = [ddddY tddddY];
ddddZ = [ddddZ tddddZ];

end
% f1 = figure;
% plot3(X,Y,Z);
% f1.CurrentAxes.ZDir = 'Reverse';
% xlabel('x')
% ylabel('y')
% zlabel('-z')

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%% Create Variable in Simulick Workspace %%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


% properties of drones
m = 4.34; 
g = 9.81;
dIdt = zeros(3,3);
I = eye(3,3);
I(1,1) = 0.0820;
I(2,2) = 0.0845;
I(3,3) = 0.1377;
L = 0.315; %length of arms


cf = 8.004e-4;

% K matrix to convert motor speed to force and torques u = K . omega2
K = [1 1 1 1;
    0 -L 0 L;
    L 0 -L 0;
    -cf cf -cf cf];
% Kp = eye(3,3);
% Kp = 1*Kp;
% Kv = eye(3,3);
% Kv = 1*Kv;
% Kr = eye(3,3);
% Kr = 1*Kr;
% Kw = eye(3,3);
% Kw = 1*Kw;



time = 0:timestep:SimulationTime;
inputStructure.time = time;
inputStructure.signals(1).values = X';
inputStructure.signals(1).dimensions = 1;
inputStructure.signals(2).values = Y';
inputStructure.signals(2).dimensions = 1;
inputStructure.signals(3).values = Z';
inputStructure.signals(3).dimensions = 1;

inputStructure.signals(4).values = dX';
inputStructure.signals(4).dimensions = 1;
inputStructure.signals(5).values = dY';
inputStructure.signals(5).dimensions = 1;
inputStructure.signals(6).values = dZ';
inputStructure.signals(6).dimensions = 1;

inputStructure.signals(7).values = ddX';
inputStructure.signals(7).dimensions = 1;
inputStructure.signals(8).values = ddY';
inputStructure.signals(8).dimensions = 1;
inputStructure.signals(9).values = ddZ';
inputStructure.signals(9).dimensions = 1;

inputStructure.signals(10).values = dddX';
inputStructure.signals(10).dimensions = 1;
inputStructure.signals(11).values = dddY';
inputStructure.signals(11).dimensions = 1;
inputStructure.signals(12).values = dddZ';
inputStructure.signals(12).dimensions = 1;

inputStructure.signals(13).values = ddddX';
inputStructure.signals(13).dimensions = 1;
inputStructure.signals(14).values = ddddY';
inputStructure.signals(14).dimensions = 1;
inputStructure.signals(15).values = ddddZ';
inputStructure.signals(15).dimensions = 1;


inputStructure.signals(16).values = Psi';
inputStructure.signals(16).dimensions = 1;
inputStructure.signals(17).values = dPsi';
inputStructure.signals(17).dimensions = 1;
inputStructure.signals(18).values = ddPsi';
inputStructure.signals(18).dimensions = 1;


% %% ============================================================
% % AUTO-TUNE PID GAINS FOR TESAOffense64.slx
% % ============================================================
% 
% numSets = 200;             % จำนวนชุดที่ต้องการทดสอบ
% results = cell(numSets,1);
% Names   = cell(numSets,1);
% 
% %% ===============================
% %  RANGE OF GAINS (min → max)
% % ================================
% Kp_min = 0.005;   Kp_max = 1.0;
% Kv_min = 0.11;    Kv_max = 1.0;
% Kr_min = 0.0001;  Kr_max = 1.0;
% Kw_min = 0.0001;  Kw_max = 1.0;
% 
% % Linear scale
% Kp_scale = linspace(Kp_min, Kp_max, numSets);
% Kv_scale = linspace(Kv_min, Kv_max, numSets);
% Kr_scale = linspace(Kr_min, Kr_max, numSets);
% Kw_scale = linspace(Kw_min, Kw_max, numSets);
% 
% %% ===============================
% %  LOAD REFERENCE TRAJECTORY
% % ===============================
% % (X,Y,Z ต้องมีอยู่ใน workspace)
% Len_ref = numel(X);
% Range_X = max(X) - min(X);
% Range_Y = max(Y) - min(Y);
% Range_Z = max(Z) - min(Z);
% Range_Total = sqrt(Range_X^2 + Range_Y^2 + Range_Z^2);
% 
% %% ===============================
% %  AUTO-TUNE SIMULATION LOOP
% % ===============================
% disp('Starting Auto-Tune...');
% 
% for i = 1:numSets
% 
%     % ===== SET GAINS =====
%     Kp = diag([Kp_scale(i), Kp_scale(i), Kp_scale(i)]);
%     Kv = diag([Kv_scale(i), Kv_scale(i), Kv_scale(i)]);
%     Kr = diag([Kr_scale(i), Kr_scale(i), Kr_scale(i)]);
%     Kw = diag([Kw_scale(i), Kw_scale(i), Kw_scale(i)]);
% 
%     Names{i} = sprintf('Set %03d  Kp=%.4f  Kv=%.4f  Kr=%.4f  Kw=%.4f', ...
%                         i, Kp_scale(i), Kv_scale(i), Kr_scale(i), Kw_scale(i));
% 
%     disp(['Simulating ', Names{i}]);
% 
%     % ===== RUN SIMULINK =====
%     out = sim('TESAOffense64.slx');
% 
%     Xe = out.yout{1}.Values.Data(:,1)';
%     Ye = out.yout{1}.Values.Data(:,2)';
%     Ze = out.yout{1}.Values.Data(:,3)';
% 
%     results{i}.Xe = Xe;
%     results{i}.Ye = Ye;
%     results{i}.Ze = Ze;
% 
% end
% 
% disp('Auto-Tune Completed.');
% 
% %% ===============================
% %  EVALUATE ERROR
% % ===============================
% 
% Error_Percentage = zeros(numSets,1);
% Mean_Error_All   = zeros(numSets,1);
% 
% Len_sim = length(results{1}.Xe);
% Len = min(Len_ref, Len_sim);
% 
% X_sync = X(1:Len);
% Y_sync = Y(1:Len);
% Z_sync = Z(1:Len);
% 
% disp('Computing tracking errors...');
% 
% for i = 1:numSets
% 
%     Xe = results{i}.Xe(1:Len);
%     Ye = results{i}.Ye(1:Len);
%     Ze = results{i}.Ze(1:Len);
% 
%     Err3D = sqrt((X_sync - Xe).^2 + (Y_sync - Ye).^2 + (Z_sync - Ze).^2);
%     MeanErr = mean(Err3D);
% 
%     Mean_Error_All(i) = MeanErr;
%     Error_Percentage(i) = (MeanErr / Range_Total) * 100;
% 
%     fprintf('%s  | MeanErr = %.3f m  | Error = %.2f %%\n', ...
%              Names{i}, MeanErr, Error_Percentage(i));
% end
% 
% %% ===============================
% %  FIND BEST GAIN SET
% % ===============================
% [~, bestIdx] = min(Error_Percentage);
% fprintf('\nBEST SET:  %s\n', Names{bestIdx});
% 
% Xe_best = results{bestIdx}.Xe(1:Len);
% Ye_best = results{bestIdx}.Ye(1:Len);
% Ze_best = results{bestIdx}.Ze(1:Len);
% 
% %% ===============================
% %  PLOT RESULTS
% % ===============================
% figure;
% bar(Error_Percentage);
% grid on;
% xlabel('Gain Set Index');
% ylabel('% Tracking Error');
% title('Auto-Tune PID Gains - Error vs Gain Set');
% 
% figure;
% plot3(X, Y, Z, 'k--', 'LineWidth', 1.5); hold on;
% plot3(Xe_best, Ye_best, Ze_best, 'LineWidth', 2);
% set(gca,'ZDir','reverse');
% grid on; axis equal;
% xlabel('x'); ylabel('y'); zlabel('-z');
% legend('Reference', Names{bestIdx});
% title('3D Trajectory - Best PID Gain Set');


Kp = diag([0.0050, 0.0050, 0.0050]);
Kv = diag([0.1100, 0.1100, 0.1100]);
Kr = diag([0.0001, 0.0001, 0.0001]);
Kw = diag([0.0001, 0.0001, 0.0001]);

out = sim('TESAOffense64.slx'); 
Xe = out.yout{1}.Values.Data(:,1)'; 
Ye = out.yout{1}.Values.Data(:,2)'; 
Ze = out.yout{1}.Values.Data(:,3)'; 

f2 = figure; 
plot3(X,Y,Z,Xe,Ye,Ze); 
f2.CurrentAxes.ZDir = 'Reverse'; 
xlabel('x') 
ylabel('y') 
zlabel('-z')


% rotor1 = out.yout{2}.Values.Data;
% rotor2 = out.yout{3}.Values.Data;
% rotor3 = out.yout{4}.Values.Data;
% rotor4 = out.yout{5}.Values.Data;
% 
% figure
% plot(time,rotor1);
% figure
% plot(time,rotor2);
% figure
% plot(time,rotor3);
% figure
% plot(time,rotor4);