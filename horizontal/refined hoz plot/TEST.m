clear; clc;

%% ------------------ GEOMETRY & CONSTANTS ------------------
n = 1000;
h = linspace(3,4.5,n);              % CG range (m)
cbar = 3.305;

h0 = 3.72;                  % aerodynamic centre

S = 101.79;
l_t = 10.13;                        % tail arm

zt = 1.1;
zd = 0.55;

etaT = 0.9;                         % tail efficiency (FIXED to physical value)

% Lift slopes
a_w_clean = 6.13;
a_w_flap  = 7.96;
a_t = 4.3;

% Zero-lift angles
a0 = [0.0175,0.192,0.318];

% Downwash
deps_dalpha = 0.35;
eps0 = 0.027;

CM0 = -0.0067;

%% ------------------ AIRCRAFT STATES ------------------
MTOW = 25374 * 9.81;
MLW  = 22695 * 9.81;

rho = 1.225;

% Velocities
V = struct( ...
    'climb',56.12,...
    'cruise',97.85,...
    'approach',36.04,...
    'rotation',49.13,...
    'scoop',48.96);

% Throttle
th = struct( ...
    'climb',0.87,...
    'cruise',0.74,...
    'approach',0.1,...
    'rotation',1,...
    'scoop',1);

Pmax = 4911.99E3;

%% ------------------ HELPER FUNCTION ------------------
compute_St = @(W, V, aw, CD0, k, eta_elev) ...
    ( ...
    @(q,CLw,alpha,eps,CLt,T,D,CmT,CmD,VH) ...
    VH .* S .* cbar ./ l_t ...
    )( ...
    0.5*rho*V.^2,...
    W./(0.5*rho*V.^2*S),...
    (W./(0.5*rho*V.^2*S))/aw + a0(2),...
    eps0 + deps_dalpha*((W./(0.5*rho*V.^2*S))/aw + a0(2)),...
    a_t*(( (W./(0.5*rho*V.^2*S))/aw + a0(2)) - ...
         (eps0 + deps_dalpha*((W./(0.5*rho*V.^2*S))/aw + a0(2))) ...
         + eta_elev),...
    th.climb*Pmax./V,...
    (0.5*rho*V.^2*S).*(CD0 + k*(W./(0.5*rho*V.^2*S)).^2),...
    ((th.climb*Pmax./V).*zt)./(0.5*rho*V.^2*S*cbar),...
    -(((0.5*rho*V.^2*S).*(CD0 + k*(W./(0.5*rho*V.^2*S)).^2)).*zd)./(0.5*rho*V.^2*S*cbar),...
    (CM0 + (W./(0.5*rho*V.^2*S)).*(h - h0) + ...
     ((th.climb*Pmax./V).*zt)./(0.5*rho*V.^2*S*cbar) - ...
     (((0.5*rho*V.^2*S).*(CD0 + k*(W./(0.5*rho*V.^2*S)).^2)).*zd)./(0.5*rho*V.^2*S*cbar)) ...
     ./ (etaT * ...
     a_t*(( (W./(0.5*rho*V.^2*S))/aw + a0(2)) - ...
     (eps0 + deps_dalpha*((W./(0.5*rho*V.^2*S))/aw + a0(2))) ...
     + eta_elev)) ...
    );

%% ------------------ FLIGHT CASES ------------------

k = 0.0466;

% CLIMB
St_climb = compute_St(MTOW, V.climb, a_w_flap, 0.045, k, 0);

% CRUISE
St_cruise = compute_St(MTOW, V.cruise, a_w_clean, 0.017, k, 0);

% APPROACH
St_app = compute_St(MLW, V.approach, a_w_flap, 0.072, k, -0.2);

% ROTATION (max elevator)
St_rot = compute_St(MTOW, V.rotation, a_w_flap, 0.045, k, -0.436);

% SCOOP (extra drag added)
St_scoop = compute_St(MTOW, V.scoop, a_w_flap, 0.072 + 0.02, k, -0.2);

% MANOEUVRE (n = 3.25)
n_load = 3.25;
St_man = compute_St(n_load*MTOW, V.cruise, a_w_clean, 0.017, k, -0.436);

%% ------------------ STATIC MARGIN ------------------

CLw = MTOW ./ (0.5*rho*V.cruise^2*S);
aw = a_w_clean;

VH_guess = 0.7; % initial guess

hn = h0 + etaT * VH_guess * (a_t/aw) * (1 - deps_dalpha);
SM = hn - h;

St_static = zeros(size(h));
St_static(SM < 0.05) = inf;   % enforce constraint

%% ------------------ FINAL ENVELOPE ------------------

St_all = [St_climb;
          St_cruise;
          St_app;
          St_rot;
          St_scoop;
          St_man;
          St_static];

St_required = max(St_all, [], 1);

%% ------------------ CG LIMITS ------------------

cgmin = 3.457 / cbar;
cgmax = 3.654 / cbar;

valid = (h >= cgmin) & (h <= cgmax);

St_final = max(St_required(valid));

fprintf('Final Tail Area Required: %.2f m^2\n', St_final);

%% ------------------ PLOT ------------------

figure; hold on; grid on;

plot(h*cbar, St_climb, 'DisplayName','Climb');
plot(h*cbar, St_cruise,'DisplayName','Cruise');
plot(h*cbar, St_app,'DisplayName','Approach');
plot(h*cbar, St_rot,'DisplayName','Rotation');
plot(h*cbar, St_scoop,'DisplayName','Scoop');
plot(h*cbar, St_man,'DisplayName','Manoeuvre');

plot(h*cbar, St_required,'k','LineWidth',2,'DisplayName','Envelope');

xline(cgmin*cbar,'--','CG min');
xline(cgmax*cbar,'--','CG max');

xlabel('CG Position (m)');
ylabel('Tail Area Required (m^2)');
legend;