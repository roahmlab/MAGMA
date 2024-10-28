clear all;
clc;
close all;

%%
syms m1 m2 m3 l1 l2 g 'real'
syms q1 q2 'real'
syms q1d q2d 'real'
syms q1dd q2dd 'real'

Tm1 = 0.5 * m1 * (l1/2 * q1d)^2;
Tm2 = 0.5 * m2 * (l1 * q1d + (l2/2) * q2d)^2;
Tm3 = 0.5 * m3 * (l1 * q1d + l2 * q2d)^2;
T = Tm1 + Tm2 + Tm3;

V1 = m1 * g * (l1/2) * sin(q1);
V2 = m2 * g * (l1 * sin(q1) + (l2/2) * sin(q1 + q2));
V3 = m2 * g * (l1 * sin(q1) + l2 * sin(q1 + q2));
V = V1 + V2 + V3;

