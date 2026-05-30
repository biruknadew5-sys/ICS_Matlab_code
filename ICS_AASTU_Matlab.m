
%% Introduction Control System:AASTU by Biruk T. %%
%% Chapter 1:- Laplace transform 
%Exercise 1: laplace
%defines symbolic variable t.
clc
clear all
syms t
F = -1.25 + 3.5*t*exp(-2*t) + 1.25*exp(-2*t);
laplace(F)

%%% Exercise 2: ilaplace %%
syms s
F = (s+3)/(s^3+18*s^2+105*s+176);
ilaplace(F)

%% Chapter 2: Block Diagram Reduction
%% Example 1: Given the transfer functions of individual blocks generate the system transfer function of the block combinations%%

num1=[1 1];    %Numerator coefficient of Gc
den1=[1 2];    %Denominator coefficient of Gc
num2=1;      %Numerator coefficient of G
den2=[500 0 0];    %Denominator coefficient of G
sys1=tf(num1,den1);  % Transfer function of the controller GC
sys2=tf(num2,den2);   % Transfer function of the Plant G
sys=series(sys1,sys2)

%% Example2: Parallel configuration 
num1=[1 1];%Numerator coefficient of Gc
den1=[1 2];%Denominator coefficient of Gc
num2=[1];%Numerator coefficient of G
den2=[500 0 0];%Denominator coefficient of G
sys1=tf(num1,den1);% Transfer function of the controller GC
sys2=tf(num2,den2);% Transfer function of the Plant G
sys=parallel(sys1,sys2)

%% Example:- Feedback configuration
num1=[1 1];%Numerator coefficient of Gc
den1=[1 2];%Denominator coefficient of Gc
num2=[1];%Numerator coefficient of G
den2=[500 0 0];%Denominator coefficient of G
sys1=tf(num1,den1);% Transfer function of the controller GC
sys2=tf(num2,den2);% Transfer function of the Plant G
sys3=series(sys1,sys2);
sys=feedback(sys3,[1])


%% EXERCISE: Write a MATLAB code to find the transfer function and step
response of the system using the command parallel, series and feedback.
G1 = tf (10,[1 0]);
G2 = tf (5,[1 1]);
H1 = tf ([1 2],[1 7 12]);
H2 = tf (1,1);
a = feedback (G2,H1); % feedback operation of the functions
b = series (G1,a); % series operation of the functions
T_1 = feedback (b,H2) %transfer function 1
step (T_1) %plots the step response
title ('Step response of T_1')
grid on

%% Solution for Lab Ex-1 
%% Exercise 1: Multi-loop feedback system - closed loop T.F. and pole-zero map
% Given transfer functions
clc
clear 
G1 = tf(1, [1 10])               % G1(s) = 1/(s+10)
G2 = tf(1, [1 1])                % G2(s) = 1/(s+1)
G3 = tf([1 0 1], [1 4 4])        % G3(s) = (s^2+1)/(s^2+4s+4)
G4 = tf([1 1], [1 6])            % G4(s) = (s+1)/(s+6)
H1 = tf([1 1], [1 2])            % H1(s) = (s+1)/(s+2)
H2 = 2                           % constant gain
H3 = 1                           % constant gain

% Inner feedback loops
L1=feedback(G3*G4,H1,+1) %shift takeoff point ahead to G4 the the L1= series of G3 & G4 with feedback H1; L1 series with G2 with -ve feedback H2/G4%
L2=feedback(L1*G2, H2/G4, -1)  % Now L2 is series with G1 with -ve feedback H3
T=feedback(L2,H3,-1);           % Overall transfer function will be T

% Display the closed-loop transfer function
disp('Closed-loop transfer function T(s):');
T

% Pole-zero map
figure;
pzmap(T);
title('Pole-Zero Map of the Closed-Loop System');
grid on;
step(T)
%% Chapter 3: Poles and Zeros of System and Time Domain Analysis
% Poles and Zeros of System
num1=[6 0 1];%Numerator coefficient of G
den1=[1 3 3 1];%Denominator coefficient of G
sys1=tf(num1,den1)% Transfer function of the controller G
z=zero(sys1)%To compute the zeros of G(s)
p=pole(sys1)%To compute the poles of G(s)
pzmap(sys1)%To draw the pole and zeros on s-plane.
grid

%% Example on tank
num1=[1 0];
den1=[1 3 2];
G1=tf(num1,den1)
num2=[1 2];
den2=[1 0 4]
G2=tf(num2,den2)
num3=[0 1];
den3=[1 2 0];
G3=tf(num3,den3)
num4=[0 1];
den4=[1 3 5 10];
G4=tf(num4,den4)
G5=feedback(G3,1)
G6=series(G2,G5)
G7=feedback(G6,G4)
G8=series(G7,G1)
G9=feedback(G8,1)% The overall transfer function of the system
%Or Using another methode we can express the transfer function of the given
%system G1,G2.....
%    s=tf('s')
%    G1=s/(s^2+3*s+2)
step(G9)

%% Root Locus
% The value of K where damping ratio is 0.7
k=[1:10:1000]
% declaring the feed-forward neumenator.
numA=[1]
% declaring the feed-forward denuminator.
denmA=[1 8 10 1]
% declaring the feed-back neumenator.
numh=[1]
% declaring the feed-back denuminator.
denmh=[1]
%Solving for unity feed back gain
[numA1,denmA1]=feedback(numA,denmA,numh,denmh,-1)
sys=tf(numA1,denmA1)
%finding the loci
rlocus(sys,k)