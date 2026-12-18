R = 5.62; % ohm
L = 3.98*10^-3; % H
kt = 0.43; % N*m/A
ke = 0.415; % V*s/rad
J = 45.6*10^-6; % kg/
B = 50*10^-6; % N*m*s/rad

%% Simplificación (lazo cerrado de 2do orden)
Kp = 4; %igual que en Simulink
num = Kp*kt/(L*B+J*R);
den = [1 (R*B+kt*ke)/(L*B+J*R) Kp*kt/(L*B+J*R)];
H = tf(num, den);          

%% Original (lazo cerrado de 3er orden)
num2 = Kp*kt;
den2 = [L*J (L*B+J*R) (R*B+kt*ke) Kp*kt];
H2 = tf(num2, den2);          

%% datos de info
info = stepinfo(H);        % Struct con RiseTime, SettlingTime, Overshoot, Peak, etc.
disp('Función de transferencia simplificada')
disp(info)
info2 = stepinfo(H2);        % Struct con RiseTime, SettlingTime, Overshoot, Peak, etc.
disp('Función de transferencia original')
disp(info2)
