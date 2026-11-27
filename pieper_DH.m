clear; close all; clc;
syms q1 q2 q3 q4 q5 q6 real  % 关节变量
syms theta alpha a d


% DH        th     d    a    alpha  sigma            
L1 =  Link([ 0,              129,       0,           0,    0], 'modified');
L2 =  Link([ -pi/2,       0,       0,      -pi/2,    0], 'modified');
L3 =  Link([ 0,              0,     325,           0,    0], 'modified');
L4 =  Link([ 0,    173.4+ 33.1,        0,       -pi/2,    0], 'modified');
L5 =  Link([ 0,               0,       0,    -pi/2,    0], 'modified');
L6 =  Link([ 0,             74+160,       0,        pi/2,    0], 'modified');
L7 =  Link([ 0,            0,     0,           0,    0], 'modified');
robot_modified=SerialLink([L1,L2,L3,L4,L5,L6,L7]); 



% D-H 变换矩阵
T = [cos(theta), -sin(theta), 0, a;
     sin(theta)*cos(alpha), cos(theta)*cos(alpha), -sin(alpha), -d*sin(alpha);
     sin(theta)*sin(alpha), cos(theta)*sin(alpha),  cos(alpha),  d*cos(alpha);
     0, 0, 0, 1];

% D-H 参数表（theta, a, d, alpha）
% D-H 参数表（theta, a, d, alpha）
DH_params = [
    0,    0,       129,             0;          % 关节1
    -pi/4,    0,       0,         -pi/2;      % 关节2
    -pi/4,  325,       0,             0;        % 关节3
     0,    0,   206.5,         -pi/2;  % 关节4
      -pi/4,    0,       0,        -pi/2;       % 关节5
     0,    0,        74,          pi/2;    % 关节6
     0,    0     160,             0         % 末端（固定）
];
% 
% robot_modified.display();  
% robot_modified.teach([DH_params(1,1) DH_params(2,1) DH_params(3,1) 0]);

% 计算各个变换矩阵
T01 = subs(T, {theta, a, d, alpha}, DH_params(1,:));
T12 = subs(T, {theta, a, d, alpha}, DH_params(2,:));
T23 = subs(T, {theta, a, d, alpha}, DH_params(3,:));
T34 = subs(T, {theta, a, d, alpha}, DH_params(4,:));
T45 = subs(T, {theta, a, d, alpha}, DH_params(5,:));
T56 = subs(T, {theta, a, d, alpha}, DH_params(6,:));
T67 = subs(T, {theta, a, d, alpha}, DH_params(7,:));

% 累积变换
T02 = T01 * T12;
T03 = T02 * T23;
T04 = T03 * T34;
T05 = T04 * T45;
T06 = T05 * T56;
T07 = T06 * T67;
T07 = double(T07);
L1=129;
L2=325;
L3=206.5;

Lm=160+74;

P=T07

Px = P(1,4) - P(1,3)*Lm 
Py = P(2,4) - P(2,3)*Lm 
Pz = P(3,4) - P(3,3)*Lm
pos1= atan2(Py,Px);
st_Angle1 = pos1*180/pi;


A = Px/cos(pos1);
B = Pz-L1;

a1 = A^2+B^2-L3^2-L2^2;
b1 = L2*L3*2;

pos3 =asin(a1/b1);
st_Angle3 = pos3*180/pi;

C=-(L3*sin(pos3)+L2);
D=L3*cos(pos3);

pos2 =  atan2((A*C+B*D),(A*D-C*B));
st_Angle2 =pos2*180/pi;


pos2 =-pi/2-pos2
st_Angle2 =pos2*180/pi
pos3  =-pos3


DH_params(1,1)=pos1;
DH_params(2,1)=pos2;
DH_params(3,1)=pos3;

T01 = subs(T, {theta, a, d, alpha}, DH_params(1,:));
T12 = subs(T, {theta, a, d, alpha}, DH_params(2,:));
T23 = subs(T, {theta, a, d, alpha}, DH_params(3,:));

T02 = T01 * T12;
T03 = T02 * T23;


ax = P(1,3);
ay = P(2,3);
az = P(3,3);
nx = P(1,1);
ny = P(2,1);
nz = P(3,1);
s4 =-ax*sin(pos1)+ay*cos(pos1)
c4 =-ax*cos(pos1)*cos(pos2+pos3)-ay*sin(pos1)*cos(pos2+pos3)+az*sin(pos2+pos3)

pos4 = atan2(s4,c4)
s5 = ax*(cos(pos1)*cos(pos2+pos3)*cos(pos4)+sin(pos1)*sin(pos4))+ay*(sin(pos1)*cos(pos2+pos3)*cos(pos4)-cos(pos1)*sin(pos4))-az*(sin(pos2+pos3)*cos(pos4))
c5 = ax*(-cos(pos1)*sin(pos2+pos3))+ay*(-sin(pos1)*sin(pos2+pos3))+az*(-cos(pos2+pos3))

pos5 = atan2(-s5,c5)

s6 = -nx*(cos(pos1)*cos(pos2+pos3)*cos(pos4)-sin(pos1)*sin(pos4))-ny*(sin(pos1)*cos(pos2+pos3)*sin(pos4)+cos(pos1)*cos(pos4))+nz*(sin(pos2+pos3)*sin(pos4))
c6 = nx*((cos(pos1)*cos(pos2+pos3)*cos(pos4)+sin(pos1)*sin(pos4)*cos(pos5)-cos(pos1)*sin(pos2+pos3)*sin(pos5)))+ny*((sin(pos1)*cos(pos2+pos3)*cos(pos4)-cos(pos1)*sin(pos4))*cos(pos5)-sin(pos1)*sin(pos2+pos3)*sin(pos5))-nz*(sin(pos2+pos3)*cos(pos4)*cos(pos5)+cos(pos2+pos3)*sin(pos5))

pos6 = atan2(s6,c6)

pos4= pos4-pi
if pos4>=2*pi 
    pos4 =pos4-2*pi
elseif pos4>=pi 
    pos4 =pi-pos4
elseif pos4<=-pi 
    pos4 =2*pi+pos4
elseif pos4<=-2*pi 
    pos4 =pos4+2*pi
end
st_Angle4 =pos4*180/pi
st_Angle5 =pos5*180/pi
st_Angle6 =pos6*180/pi
robot_modified.display();  
robot_modified.teach([pos1 pos2 pos3 pos4 pos5 pos6 0 ]);
