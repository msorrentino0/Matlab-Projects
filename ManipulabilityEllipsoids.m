t2 = linspace(0.01, pi-0.01, 100);

% Data initialization
ratio_1 = zeros(size(t2)); w_1 = zeros(size(t2));
ratio_2 = zeros(size(t2)); w_2 = zeros(size(t2));

% Parameters
a1_large = 1; a2_large = 1;       % Robot 1 (1 meter links)
a1_small = 0.01; a2_small = 0.01; % Robot 2 (1 centimeter links)

for i = 1:length(t2)
    % --- ROBOT 1 (1m) ---
    % Jacobian matrix for Robot 1
    J1 = [ -a1_large*sin(0)-a2_large*sin(t2(i)), -a2_large*sin(t2(i)); 
            a1_large*cos(0)+a2_large*cos(t2(i)),  a2_large*cos(t2(i)) ];
    
    s1 = svd(J1);                 % Singular Value Decomposition
    ratio_1(i) = s1(2) / s1(1);   % Isotropy index (smin/smax)
    w_1(i) = abs(det(J1));        % Manipulability measure (Yoshikawa's index)
    
    % --- ROBOT 2 (0.01m) ---
    % Jacobian matrix for Robot 2
    J2 = [ -a1_small*sin(0)-a2_small*sin(t2(i)), -a2_small*sin(t2(i)); 
            a1_small*cos(0)+a2_small*cos(t2(i)),  a2_small*cos(t2(i)) ];
    
    s2 = svd(J2);                 % Singular Value Decomposition
    ratio_2(i) = s2(2) / s2(1);   % Isotropy index (smin/smax)
    w_2(i) = abs(det(J2));        % Manipulability measure (Yoshikawa's index)
end

% --- PLOT 1: MANIPULABILITY VOLUME (w) ---
figure;
subplot(2,1,1);
plot(t2, w_1, 'r', 'LineWidth', 2); hold on;
plot(t2, w_2, 'b--', 'LineWidth', 2);
grid on; 
title('Manipulability Volume (w)');
legend('Robot 1m', 'Robot 1cm');
ylabel('Absolute Value [m^2]');

% --- PLOT 2: ISOTROPY RATIO (smin/smax) ---
subplot(2,1,2);
plot(t2, ratio_1, 'r', 'LineWidth', 2); hold on;
plot(t2, ratio_2, 'b--', 'LineWidth', 2);
grid on; 
title('Isotropy Ratio (\sigma_{min}/\sigma_{max})');
legend('Robot 1m', 'Robot 1cm');
xlabel('\theta_2 [rad]'); 
ylabel('Ratio (0-1)');