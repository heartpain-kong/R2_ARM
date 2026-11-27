% 检查 pieper_DH.m 的公式能否直接当作“求解器”复用
% 结论判据：用自己的 DH 参数闭环，误差应为 0；换成固件 DH 参数闭环，误差应显著
clear; clc;
D2R = pi/180;

% ---- A. pieper_DH.m 里的 DH（Link 列表 / DH_params 表）----
Pa.alpha = [0, -pi/2, 0, -pi/2, -pi/2, pi/2];
Pa.a     = [0, 0, 325, 0, 0, 0];
Pa.d     = [129, 0, 0, 206.5, 0, 234];      % d4=206.5, 末端 74+160=234
% ---- B. 固件 ik.cpp 里的 DH ----
Pb.alpha = [0, -pi/2, 0, -pi/2, pi/2, -pi/2];
Pb.a     = [0, 0, 325, 0, 0, 0];
Pb.d     = [129, 0, 0, 226.5, 0, 234];      % d4=226.5, d6=234

q = [0.3, -0.5, 0.6, 0.4, 0.7, -0.2];
Ta = fk(q, Pa); Tb = fk(q, Pb);
fprintf('同一组关节角 q 下两套 DH 的末端位置：\n');
fprintf('  pieper_DH.m : [%8.3f %8.3f %8.3f]\n', Ta(1:3,4));
fprintf('  ik.cpp      : [%8.3f %8.3f %8.3f]\n', Tb(1:3,4));
fprintf('  位置差 %.2f mm，姿态差 %.2f deg\n\n', norm(Ta(1:3,4)-Tb(1:3,4)), ...
        acos(max(-1,min(1,(trace(Ta(1:3,1:3).'*Tb(1:3,1:3))-1)/2)))/D2R);

% ---- 用 pieper_DH.m 的公式解自己的模型 ----
qs = pieper_ik(Ta, 234, 129, 325, 206.5, q);
Ta2 = fk(qs, Pa);
fprintf('pieper 公式 + pieper DH 闭环：位置 %.2e mm，姿态 %.2e deg\n', ...
        norm(Ta2(1:3,4)-Ta(1:3,4)), rotdeg(Ta2, Ta));
fprintf('  解得 q = '); fprintf('%7.3f ', qs*180/pi); fprintf(' deg\n\n');

% ---- 用 pieper_DH.m 的公式解固件模型 ----
qs2 = pieper_ik(Tb, 234, 129, 325, 226.5, q);
Tb2 = fk(qs2, Pb);
fprintf('pieper 公式 + 固件 DH 闭环：位置 %.2e mm，姿态 %.2e deg\n', ...
        norm(Tb2(1:3,4)-Tb(1:3,4)), rotdeg(Tb2, Tb));

function T = fk(q, P)
T = eye(4);
for i = 1:6
    th=q(i); a=P.a(i); d=P.d(i); al=P.alpha(i);
    ct=cos(th); st=sin(th); ca=cos(al); sa=sin(al);
    T = T*[ct,-st,0,a; st*ca,ct*ca,-sa,-d*sa; st*sa,ct*sa,ca,d*ca; 0,0,0,1];
end
end

function q = pieper_ik(T, Lm, L1, L2, L3, q_ref)
% 逐行照搬 pieper_DH.m 第 62~136 行的代数，P 由目标位姿给出
P = T;
Lm_l = Lm;
Px = P(1,4) - P(1,3)*Lm_l;
Py = P(2,4) - P(2,3)*Lm_l;
Pz = P(3,4) - P(3,3)*Lm_l;
pos1 = atan2(Py,Px);
A = Px/cos(pos1); B = Pz - L1;
a1 = A^2 + B^2 - L3^2 - L2^2; b1 = L2*L3*2;
pos3 = asin(max(-1,min(1,a1/b1)));
C = -(L3*sin(pos3)+L2); D = L3*cos(pos3);
pos2 = atan2((A*C+B*D),(A*D-C*B));
pos2 = -pi/2 - pos2;
pos3 = -pos3;
ax = P(1,3); ay = P(2,3); az = P(3,3);
nx = P(1,1); ny = P(2,1); nz = P(3,1);
s4 = -ax*sin(pos1)+ay*cos(pos1);
c4 = -ax*cos(pos1)*cos(pos2+pos3)-ay*sin(pos1)*cos(pos2+pos3)+az*sin(pos2+pos3);
pos4 = atan2(s4,c4);
s5 = ax*(cos(pos1)*cos(pos2+pos3)*cos(pos4)+sin(pos1)*sin(pos4)) ...
   + ay*(sin(pos1)*cos(pos2+pos3)*cos(pos4)-cos(pos1)*sin(pos4)) ...
   - az*(sin(pos2+pos3)*cos(pos4));
c5 = ax*(-cos(pos1)*sin(pos2+pos3))+ay*(-sin(pos1)*sin(pos2+pos3))-az*cos(pos2+pos3);
pos5 = atan2(-s5,c5);
s6 = -nx*(cos(pos1)*cos(pos2+pos3)*cos(pos4)-sin(pos1)*sin(pos4)) ...
    - ny*(sin(pos1)*cos(pos2+pos3)*sin(pos4)+cos(pos1)*cos(pos4)) ...
    + nz*sin(pos2+pos3)*sin(pos4);
c6 = nx*((cos(pos1)*cos(pos2+pos3)*cos(pos4)+sin(pos1)*sin(pos4)*cos(pos5)-cos(pos1)*sin(pos2+pos3)*sin(pos5))) ...
   + ny*((sin(pos1)*cos(pos2+pos3)*cos(pos4)-cos(pos1)*sin(pos4))*cos(pos5)-sin(pos1)*sin(pos2+pos3)*sin(pos5)) ...
   - nz*(sin(pos2+pos3)*cos(pos4)*cos(pos5)+cos(pos2+pos3)*sin(pos5));
pos6 = atan2(s6,c6);
pos4 = pos4 - pi;
if pos4>=2*pi, pos4 = pos4-2*pi;
elseif pos4>=pi, pos4 = pi-pos4;
elseif pos4<=-pi, pos4 = 2*pi+pos4;
elseif pos4<=-2*pi, pos4 = pos4+2*pi; end
q = [pos1 pos2 pos3 pos4 pos5 pos6];
end

function e = rotdeg(T1, T2)
R1 = T1(1:3,1:3); R2 = T2(1:3,1:3);
e = acos(max(-1,min(1,(trace(R1.'*R2)-1)/2)))*180/pi;
end
