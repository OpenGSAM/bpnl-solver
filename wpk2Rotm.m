function [R] = wpk2Rotm(eulers)
%WPK2ROTM Summary of this function goes here
%   omega, phi, kappa in degrees
% [omega,phi, kappa] = eulers;
omega = eulers(1);
phi = eulers(2);
kappa = eulers(3);
r11 = cosd(phi) * cosd(kappa);
r12 = - cosd(phi) * sind(kappa);
r13 = sind(phi);
r21 = cosd(omega) * sind(kappa) + sind(omega) * sind(phi) * cosd(kappa);
r22 = cosd(omega) * cosd(kappa) - sind(omega) * sind(phi) * sind(kappa);
r23 = - sind(omega) * cosd(phi);
r31 = sind(omega) * sind(kappa) - cosd(omega) * sind(phi) * cosd(kappa);
r32 = sind(omega) * cosd(kappa) + cosd(omega) * sind(phi) * sind(kappa);
r33 = cosd(omega) * cosd(phi);

R = [
    r11, r12, r13;
    r21, r22, r23;
    r31, r32, r33;
    ];
end

