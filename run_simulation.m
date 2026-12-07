%% EC380 Control Systems - Assignment 2
 % Autonomous Drone Altitude Control under Wind Disturbances
 % Base-MATLAB script: no Control System Toolbox is required.
 % It simulates the supplied vertical model using a fixed time step.
 %
 % Model: m*z_ddot = u - m*g - c*z_dot + d(t)
 % PID:   u_raw = m_nom*g + Kp*(r-z) + Ki*integral(r-z) - Kd*z_dot
 % The applied thrust is clipped to 0 <= u <= 2*m*g.
 % Conditional-integration anti-windup is used when the actuator saturates.

 clear; clc; close all;

 %% 1. Parameters and controller gains
 g = 9.81;              % gravitational acceleration (m/s^2)
 c = 0.2;               % vertical drag coefficient (N*s/m)
 mNom = 1.2;            % nominal mass (kg)
 masses = [0.96 1.20 1.44]; % -20%, nominal, +20% (kg)

 % Gains selected by time-domain simulation and then checked analytically.
 Kp = 80;               % N/m
 Ki = 4.5;              % N/(m*s)
 Kd = 20;               % N*s/m

 % Numerical simulation settings
 dt = 0.001;             % time step (s)
 t = 0:dt:10;             % simulation time (s)
 refNominal = 2.0;        % target altitude (m)

 fprintf('\nAUTONOMOUS DRONE ALTITUDE CONTROL - SIMULATION SUMMARY\n');
 fprintf('Nominal mass = %.2f kg, c = %.2f N*s/m, g = %.2f m/s^2\n', mNom, c, g);
 fprintf('Controller gains: Kp = %.2f, Ki = %.2f, Kd = %.2f\n', Kp, Ki, Kd);
 fprintf('Nominal hover thrust = m*g = %.3f N\n', mNom*g);
 fprintf('Nominal maximum thrust = 2*m*g = %.3f N\n\n', 2*mNom*g);

 %% 2. Closed-loop stability check (unsaturated linear model)
 % Characteristic polynomial: m*s^3 + (c+Kd)*s^2 + Kp*s + Ki = 0
 routhLeft = (c + Kd)*Kp;
 routhRight = mNom*Ki;
 charPolyNominal = [mNom, c + Kd, Kp, Ki];
 polesNominal = roots(charPolyNominal);
 fprintf('Nominal characteristic polynomial coefficients: ');
 fprintf('%.3f %.3f %.3f %.3f\n', charPolyNominal);
 fprintf('Routh check: (c+Kd)*Kp = %.3f; m*Ki = %.3f\n', routhLeft, routhRight);
 if all(charPolyNominal > 0) && routhLeft > routhRight
      fprintf('Result: all Routh-Hurwitz conditions are satisfied (stable linear closed loop).\n');
 else
      fprintf('Result: stability check failed; revise the gains.\n');
 end
 fprintf('Nominal closed-loop poles (unsaturated model):\n');
 disp(polesNominal);

 %% 3. Nominal 2 m step command
 nom = simulateDrone(mNom, t, 'nominal', Kp, Ki, Kd, mNom, c, g);
 nomMetrics = stepMetrics(t, nom.z, refNominal, 0.02*refNominal);
 fprintf('\nNOMINAL 2 m STEP RESPONSE (10 s simulation)\n');
 fprintf('Peak altitude: %.4f m at t = %.3f s\n', nomMetrics.peak, nomMetrics.peakTime);
 fprintf('Overshoot: %.3f %% of the 2 m command\n', nomMetrics.overshootPct);
 fprintf('Settling time (2%% band, +/- %.3f m): %.3f s\n', 0.02*refNominal, nomMetrics.settlingTime);
 fprintf('Absolute tracking error at 10 s: %.4f m\n', nomMetrics.finalError);
 fprintf('Maximum applied thrust: %.3f N (limit %.3f N)\n', max(nom.u), nom.uMax);

 figure('Name','Nominal 2 m step response','Color','w');
 subplot(3,1,1);
 plot(t, nom.r, 'k--', 'LineWidth', 1.4); hold on;
 plot(t, nom.z, 'b', 'LineWidth', 1.5); grid on;
 ylabel('Altitude z (m)'); title('Nominal altitude tracking');
 legend('Reference','Actual altitude','Location','best');
 subplot(3,1,2);
 plot(t, nom.v, 'Color',[0.1 0.55 0.2], 'LineWidth', 1.3); grid on;
 ylabel('Vertical velocity (m/s)'); title('Internal state: vertical velocity');
 subplot(3,1,3);
 plot(t, nom.uRaw, 'Color',[0.65 0.25 0.65], 'LineWidth', 1.0); hold on;



 plot(t, nom.u, 'b', 'LineWidth', 1.3);
 plot(t, nom.uMax*ones(size(t)), 'r--', 'LineWidth', 1.1);
 plot(t, zeros(size(t)), 'k:', 'LineWidth', 1.0); grid on;
 xlabel('Time (s)'); ylabel('Thrust (N)'); title('Requested versus applied thrust');
 legend('Unconstrained request','Applied thrust','Maximum thrust','Minimum thrust','Location','best');
 saveas(gcf, '01_nominal_tracking_and_control.png');

 %% 4. Sudden wind gust: downward force -1.5 N from 3 s to 4 s
 wind = simulateDrone(mNom, t, 'wind', Kp, Ki, Kd, mNom, c, g);
 idxWind = (t >= 3) & (t <= 6);
 windDeviation = max(abs(wind.z(idxWind) - nom.z(idxWind)));
 fprintf('\nWIND GUST TEST: d(t) = -1.5 N from 3 s to 4 s\n');
 fprintf('Maximum altitude deviation from the no-wind trajectory, 3-6 s: %.4f m\n', windDeviation);
 maxWindTrackingError = max(abs(wind.z(idxWind) - refNominal));
 fprintf('Maximum absolute tracking error over 3-6 s: %.4f m\n', maxWindTrackingError);
 fprintf('Absolute tracking error at 10 s: %.4f m\n', abs(wind.z(end)-refNominal));

 figure('Name','Sudden wind gust response','Color','w');
 subplot(3,1,1);
 plot(t, wind.r, 'k--', 'LineWidth', 1.3); hold on;
 plot(t, wind.z, 'b', 'LineWidth', 1.5); grid on;
 ylabel('Altitude (m)'); title('Altitude response to a 1.5 N downward gust');
 legend('Reference','Altitude with wind','Location','best');
 subplot(3,1,2);
 plot(t, wind.d, 'r', 'LineWidth', 1.4); grid on;
 ylabel('Disturbance d (N)'); title('Applied external disturbance');
 subplot(3,1,3);
 plot(t, wind.u, 'b', 'LineWidth', 1.3); hold on;
 plot(t, wind.uMax*ones(size(t)), 'r--', 'LineWidth', 1.0); grid on;
 xlabel('Time (s)'); ylabel('Thrust (N)'); title('Controller thrust during gust');
 legend('Applied thrust','Maximum thrust','Location','best');
 saveas(gcf, '02_wind_disturbance.png');

 %% 5. Altitude command changes from 2 m to 2.5 m at t = 4 s
 cmd = simulateDrone(mNom, t, 'command', Kp, Ki, Kd, mNom, c, g);
 idxAfterCommand = t >= 4;
 commandPeak = max(cmd.z(idxAfterCommand));
 commandOvershootPct = max(0, (commandPeak - 2.5)/(2.5-2.0)*100);
 commandTol = 0.02*2.5; % +/-2% of the 2.5 m target = +/-0.05 m
 commandSettleAbs = settlingTime(t(idxAfterCommand), cmd.z(idxAfterCommand), 2.5, commandTol);
 commandSettleDuration = commandSettleAbs - 4.0;
 fprintf('\nCOMMAND CHANGE TEST: 2 m to 2.5 m at t = 4 s\n');
 fprintf('Peak after command change: %.4f m; overshoot relative to 0.5 m step: %.3f %%\n', commandPeak, commandOvershootPct);
 fprintf('Time after the change to stay within +/- %.3f m of 2.5 m: %.3f s\n', commandTol, commandSettleDuration);
 fprintf('Absolute error at 10 s: %.4f m\n', abs(cmd.z(end)-2.5));

 figure('Name','Altitude command change','Color','w');
 subplot(2,1,1);
 plot(t, cmd.r, 'k--', 'LineWidth', 1.4); hold on;
 plot(t, cmd.z, 'b', 'LineWidth', 1.5); grid on;
 ylabel('Altitude (m)'); title('Command tracking: 2 m to 2.5 m');
 legend('Reference','Actual altitude','Location','best');
 subplot(2,1,2);
 plot(t, cmd.u, 'b', 'LineWidth', 1.3); hold on;
 plot(t, cmd.uMax*ones(size(t)), 'r--', 'LineWidth', 1.0); grid on;
 xlabel('Time (s)'); ylabel('Thrust (N)'); title('Applied thrust during command change');
 legend('Applied thrust','Maximum thrust','Location','best');
 saveas(gcf, '03_command_change.png');

 %% 6. Mass uncertainty: 0.96 kg, 1.20 kg, and 1.44 kg
 massResults = cell(1, numel(masses));
 fprintf('\nMASS UNCERTAINTY TEST (same PID gains, 2 m command)\n');
 fprintf('Mass (kg) | Max thrust (N) | Peak z (m) | Overshoot (%%) | Settling (s) | Error at 10 s (m)\n');
 figure('Name','Robustness to mass uncertainty','Color','w');
 hold on; grid on;
 plot(t, refNominal*ones(size(t)), 'k--', 'LineWidth', 1.4);
 plotColors = lines(numel(masses));
 for k = 1:numel(masses)
     massResults{k} = simulateDrone(masses(k), t, 'nominal', Kp, Ki, Kd, mNom, c, g);
     met = stepMetrics(t, massResults{k}.z, refNominal, 0.02*refNominal);
     fprintf('%8.2f | %13.3f | %10.4f | %13.3f | %12.3f | %16.4f\n', ...
         masses(k), massResults{k}.uMax, met.peak, met.overshootPct, met.settlingTime, met.finalError);
     plot(t, massResults{k}.z, 'LineWidth', 1.4, 'Color', plotColors(k,:));
 end
 xlabel('Time (s)'); ylabel('Altitude (m)');
 title('Altitude tracking with +/-20% mass uncertainty');
 legend('2 m reference','m = 0.96 kg','m = 1.20 kg','m = 1.44 kg','Location','best');
 saveas(gcf, '04_mass_uncertainty.png');

 %% 7. Persistent maximum downward disturbance with mass uncertainty
 % A -1.5 N disturbance begins at t = 3 s and remains active through the test.
 persistentResults = cell(1, numel(masses));
 fprintf('\nPERSISTENT WIND TEST: d = -1.5 N after t = 3 s\n');
 fprintf('Mass (kg) | Max |z-2| after wind (m) | Error at 10 s (m) | Thrust at 10 s (N)\n');
 figure('Name','Persistent wind with mass uncertainty','Color','w');
 hold on; grid on;
 plot(t, refNominal*ones(size(t)), 'k--', 'LineWidth', 1.4);
 for k = 1:numel(masses)
     persistentResults{k} = simulateDrone(masses(k), t, 'persistent', Kp, Ki, Kd, mNom, c, g);
     idxWindActive = t >= 3.0;
     maxPersistentError = max(abs(persistentResults{k}.z(idxWindActive) - refNominal));
     fprintf('%8.2f | %25.4f | %16.4f | %17.3f\n', masses(k), ...
         maxPersistentError, abs(persistentResults{k}.z(end)-refNominal), persistentResults{k}.u(end));
     plot(t, persistentResults{k}.z, 'LineWidth', 1.4, 'Color', plotColors(k,:));
 end
 xlabel('Time (s)'); ylabel('Altitude (m)');
 title('Response to a persistent 1.5 N downward disturbance');
 legend('2 m reference','m = 0.96 kg','m = 1.20 kg','m = 1.44 kg','Location','best');
 saveas(gcf, '05_persistent_wind_robustness.png');

 %% 8. Thrust saturation stress test



 % The command changes 2 -> 5 m at t=3 s and returns to 2 m at t=5 s.
 % This intentionally aggressive command illustrates actuator saturation.
 sat = simulateDrone(mNom, t, 'saturation', Kp, Ki, Kd, mNom, c, g);
 idxHighCommand = (t >= 3) & (t < 5);
 peakHighCommand = max(sat.z(idxHighCommand));
 timeAtUpperLimit = sum(sat.u >= sat.uMax - 1e-8)*dt;
 timeAtUpperDuringHighCommand = sum((sat.u >= sat.uMax - 1e-8) & idxHighCommand)*dt;
 idxAfterReturn = t >= 5;
 settleAfterReturnAbs = settlingTime(t(idxAfterReturn), sat.z(idxAfterReturn), 2, 0.04);
 settleAfterReturn = settleAfterReturnAbs - 5.0;
 fprintf('\nTHRUST SATURATION STRESS TEST: command 2 -> 5 m at 3 s, then 2 m at 5 s\n');
 fprintf('Maximum altitude during high-command interval: %.4f m\n', peakHighCommand);
 fprintf('Upper-thrust saturation time over full simulation: %.3f s\n', timeAtUpperLimit);
 fprintf('Upper-thrust saturation time from 3 s to 5 s: %.3f s\n', timeAtUpperDuringHighCommand);
 fprintf('Time after return to 2 m to stay inside +/-0.04 m: %.3f s\n', settleAfterReturn);

 figure('Name','Thrust saturation stress test','Color','w');
 subplot(2,1,1);
 plot(t, sat.r, 'k--', 'LineWidth', 1.4); hold on;
 plot(t, sat.z, 'b', 'LineWidth', 1.5); grid on;
 ylabel('Altitude (m)'); title('Aggressive command and actuator-limited altitude response');
 legend('Reference','Actual altitude','Location','best');
 subplot(2,1,2);
 plot(t, sat.uRaw, 'Color',[0.65 0.25 0.65], 'LineWidth', 1.0); hold on;
 plot(t, sat.u, 'b', 'LineWidth', 1.3);
 plot(t, sat.uMax*ones(size(t)), 'r--', 'LineWidth', 1.1);
 plot(t, zeros(size(t)), 'k:', 'LineWidth', 1.0); grid on;
 xlabel('Time (s)'); ylabel('Thrust (N)'); title('Saturation clips requested thrust to physical limits');
 legend('Unconstrained request','Applied thrust','Maximum thrust','Minimum thrust','Location','best');
 saveas(gcf, '06_thrust_saturation.png');

 fprintf('\nSIMULATION FINISHED. Six figures have been generated.\n');
 fprintf('Note: stability proof applies to the unsaturated linear model; saturation cases are nonlinear.\n');

 %% Local helper functions
 function out = simulateDrone(mass, t, scenario, Kp, Ki, Kd, mNom, c, g)
     n = numel(t);
     dt = t(2) - t(1);
     out.z = zeros(1,n);        % altitude (m), initial altitude = 0
     out.v = zeros(1,n);        % vertical velocity (m/s), initial velocity = 0
     out.integralError = zeros(1,n);
     out.r = zeros(1,n);        % altitude reference (m)
     out.d = zeros(1,n);        % external disturbance (N)
     out.u = zeros(1,n);        % applied / saturated thrust (N)
     out.uRaw = zeros(1,n);     % requested thrust before saturation (N)
     out.uMax = 2*mass*g;

     for i = 1:n-1
         ti = t(i);
         ri = 2.0;
         di = 0.0;
         switch scenario
             case 'nominal'
                 ri = 2.0;
             case 'wind'
                 ri = 2.0;
                 if ti >= 3.0 && ti < 4.0
                      di = -1.5; % downward wind gust
                 end
             case 'persistent'
                 ri = 2.0;
                 if ti >= 3.0
                      di = -1.5; % sustained worst-case downward force
                 end
             case 'command'
                 if ti < 4.0
                      ri = 2.0;
                 else
                      ri = 2.5;
                 end
             case 'saturation'
                 if ti < 3.0
                      ri = 2.0;
                 elseif ti < 5.0
                      ri = 5.0;
                 else
                      ri = 2.0;
                 end
             otherwise
                 error('Unknown simulation scenario: %s', scenario);
         end

          e = ri - out.z(i);
          % Derivative on measured velocity avoids a setpoint derivative kick.
          raw = mNom*g + Kp*e + Ki*out.integralError(i) - Kd*out.v(i);
          applied = min(max(raw, 0), out.uMax);

          % Conditional-integration anti-windup: pause integration if the error
          % would push a saturated actuator farther beyond its limit.
          isSaturated = (raw > out.uMax) || (raw < 0);
          if ~isSaturated || (raw > out.uMax && e < 0) || (raw < 0 && e > 0)
               integralDerivative = e;
          else
               integralDerivative = 0;
          end

          out.r(i) = ri;
          out.d(i) = di;
          out.uRaw(i) = raw;
          out.u(i) = applied;

          acceleration = (applied - mass*g - c*out.v(i) + di)/mass;



             % Forward-Euler integration (dt = 0.001 s); simple and toolbox-free.
             out.z(i+1) = out.z(i) + dt*out.v(i);
             out.v(i+1) = out.v(i) + dt*acceleration;
             out.integralError(i+1) = out.integralError(i) + dt*integralDerivative;
       end

       % Fill the final array entries for complete-length plotting.
       out.r(end) = out.r(end-1);
       out.d(end) = out.d(end-1);
       out.u(end) = out.u(end-1);
       out.uRaw(end) = out.uRaw(end-1);
 end

 function met = stepMetrics(t, z, target, band)
     met.peak = max(z);
     idxPeak = find(z == met.peak, 1, 'first');
     met.peakTime = t(idxPeak);
     met.overshootPct = max(0, (met.peak - target)/target*100);
     met.finalError = abs(target-z(end));
     met.settlingTime = settlingTime(t, z, target, band);
 end

 function ts = settlingTime(t, z, target, band)
     % Settling time is the first time after which the response stays within
     % target +/- band for the rest of the simulated time.
     lastOutside = find(abs(z-target) > band, 1, 'last');
     if isempty(lastOutside)
          ts = t(1);
     elseif lastOutside < numel(t)
          ts = t(lastOutside+1);
     else
          ts = NaN; % simulation ended before the response settled
     end
 end
