%THIS PROGRAMME IS DESIGNED TO CALCULATE THE OPTIMAL TAILPLANE PLANFORM
%AREA FOR AN AMPHIBIOUS WATER BOMBER.


%=======================aircraft length================================
l_ac = 24.85;
n = 1000;
h = linspace(3,4.5,n);

%==========================desired h extrema===========================
cgmin = 3.456;
cgmax = 3.641;

crits = [];
pos = 1;

%==============================geometry================================
l = 14.86;
cbar = 3.305;
zd = 0.55;
zt = 0.825;
lm = 13.03;
ln = 1.8;
h0 = 3.72;
xs = 12.5;
xscoop = 3.025;
xz = 3.025;
xcb = 10.687;
S = 101.8;
etaT_s = -0.2094;     %TRIM SETTING FOR STALL SPEEDS
etaT = -0.0698;     %ALL OTHER PHASdeE FLIGHT CONFIGURATION
%========================STAGE VELOCITIES===============================
VApp = 36.04;
Vcr = 97.85;
VCLIMB = 56.12; %NOTE THIS ONE IN TAS
VR = 49.13;
VScoop = 48.96; %1.2Vstall

%stall speeds
VSCR = 39.59*1.3;
VSTO = 44.83*1.3;
VSAPP = 34.79*1.3;

%Throttle settings and maximum power
thTO = 1;       %takeoff
thCL = 0.87;    %climb
thCR = 0.74;    %cruise
thID = 0.1;     %idle
Pmax = 4911.99E3;  %power setting in W

%==========================aero constants================================

aM = [6.13,7.96];    %wing lift curve with and without flaps
a1 = 4.07;         %Hoz lift curve
a2 = 2.04;          %Vert lift curve 30%chord
CM0 = -0.0057;      %Zero incidence pitching moment
ea = 0.540;             %ESDU PROGRAMME FOUND TO BE NEGLIGIBLE
e0 = 0.0305;
a0 = [0.0175,0.192,0.318];  %zero lift angles

%DRAG POLARS
%CD = 0.017 + 0.0466*CL^2;           %CRUISE
%CD = 0.045 + 0.0466*CL^2            %TAKEOFF
%CD = 0.072 + 0.0466*CL^2;           %LANDING



%============================WEIGHTS==================================

%use MTOW for takeoff and cruise, MLW for approach
MTOW = 25515*9.81;
MLW = 23500*9.81;


y = zeros(1,n);

%=========CRUISE AND MINIMUM VELOCITY IN EACH FLIGHT PHASE==============

%Trim at loiter with MLW

T = (thID*Pmax)/VSTO;
q = 0.5 *1.224*VSTO^2;
CL = MLW/(q*S);
CT = T/(q*S);
CD = 0.072 + 0.0466*CL^2;
a = aM(2);
eta = 0;
CLT = (a1/a)*(1-ea)*CL + a1*(etaT_s-e0) + a2*eta;
for i = 1:n
    y(i)= ((CM0 - (h0-h(i))*CL - (zt/cbar)*CT + (zd/cbar)*CD)/(CLT*(l/cbar)));
end

hold on
plot(h,y,'DisplayName','Trim-Loiter');
crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;
xline(cgmin,LineStyle="--")
xline(cgmax,LineStyle="--")

%Trim at cruise with MTOW, at stall speed with flaps extended

T = (thCR*Pmax)/VSCR;
q = 0.5 *1.225*(VSCR^2);
CL = MTOW/(q*S);
CT = T/(q*S);
CD = 0.072 + 0.0466*CL^2;
a = aM(2);
eta = 0;
CLT = (a1/a)*(1-ea)*CL + a1*(etaT_s-e0) + a2*eta;
for i = 1:n
    y(i)= (CM0 - (h0-h(i))*CL - (zt/cbar)*CT + (zd/cbar)*CD)/(CLT*(l/cbar));
end


plot(h,y,'DisplayName','Trim-Cruise');

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%2) ===================Nose wheel interaction==========================

h_lim = (1/(40*cbar))*(ln + 39*lm);
xline(h_lim,'DisplayName','Nose-Wheel');

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%3)===========================LAND ROTATION===============================


T = (thTO*Pmax)/VR;
q = 0.5 *1.225*VR^2;
CW = MTOW/(q*S);
CT = T/(q*S);
CD = 0.045 + 0.0466*CL^2;
a = aM(2);
CLWBN = a0(2)*a;
CLWBN = CLWBN + 0.2*CLWBN;   %increment due to ground effect
eta = -0.436;

                        %calculate downwash and CLT
e0_g = 0.352 * e0;
CLT = a1 * (etaT+e0_g) + 0.9 * (a2*eta);      %0.9 for effectiveness

for i = 1:n
    y(i) = (CM0 - (h0 - (lm/cbar))*CLWBN - ((lm/cbar)-h(i))*CW - CT*(zt/cbar) + CD*(zd/cbar))/(CLT*((l/cbar)+h0-(lm/cbar)));
end
plot(h,y,'DisplayName','Rotation-land');


crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;
%4)===========================Scooping===================================

%Dont want to rely on hydrodynamic lift so assume wing still takes whole
T = (thTO*Pmax)/VScoop;
q = 0.5 *1.225*VScoop^2;
CL = MTOW/(q*S);
CT = T/(q*S);
CD = 0.072 + 0.0466*CL^2;
a = aM(2);
Ss = 0.1;      %submerged ratio
kw = Ss * (1000/1.25);
Dfr = (0.012*Ss*(S*10.7639)*(VScoop*1.94384)^2)*4.44822;             %Froude drag in Newtons (4.44 factor)
CDW = Dfr/(1000*0.5*(VScoop)^2*Ss*(S));
mdot = 0.333;
D_s = mdot*VScoop;
CD_S = D_s/(0.5*0.07*1000*(VScoop)^2);
kw_s = (1000/1.25)*(0.07/101.79);

eta = -0.218;                                  %elevator deflection half max

CLT = (a1/a)*(1-ea)*CL + a1*(etaT_s-e0) +(a2*eta)*0.9;

for i = 1:n
    y(i) = (CM0 - (h0-h(i))*CL - (zt/cbar)*CT + (zd/cbar)*CD - kw*CDW*(xz/cbar - kw_s*CD_S*(xscoop/cbar)))/((l/cbar)*CLT);
end
plot(h,y,'DisplayName','Scoop')

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;


%7)==Takeoff (water)- hump speed (ensure elevator has enough authority to=
%=========================pass the hull speed=============================

%NOT INCLUDED IN PLOT AS HAVE ASSUMED LOCAL VELOCITY AT TAIL, CALCULATED IN
%REPORT
VH = 4.61;
T = (thTO*Pmax)/VH;
q = 0.5 *1.225*VH^2;
W = 17691*9.81;
CW = W/(q*S);          %increment due to ground effect
CT = T/(q*S);
CDA = 0.045 + 0.0466*CL^2;
a = aM(2);
CLWBN = a * a0(2);
CLWBN = CLWBN + 0.2*CLWBN; 
eta = -0.436;

                        %calculate downwash and CLT
e0_g = 0.352 * e0;
CLT = a1 * (etaT+e0_g) + (0.9* a2 *eta);      %0.9 for effectiveness

Ss = 62.67/101.79;      %submerged ratio
kw = Ss * (1000/1.25);
Dfr = (0.012*Ss*(S*10.7639)*(VH*1.94384)^2)*4.44822;             %Froude drag in Newtons (4.44 factor)
CDW = Dfr/(1000*0.5*(VH)^2*(S));

for i = 1:n
    y(i) = (CM0 - ((xcb/cbar)-h(i))*CW - CLWBN*(h0-(xcb/cbar)) - CT*(zt/cbar) + CDA*(zd/cbar) - CDW*kw*(xz/cbar))/(((l/cbar)+h0-(xcb/cbar))*CLT);
end
%plot(h,y,'DisplayName','hump speed')


%=====================WATER TAKEOFF ROTATION==============================

VR = 44.83 * 1.2;       %number is VStall

T = (thTO*Pmax)/VR;
q = 0.5 *1.225*VR^2;
CW = (MTOW-(8200*9.81))/(q*S);
CT = T/(q*S);
CD = 0.045 + 0.0466*CL^2;
a = aM(2);
CLWBN = a*a0(2);
CLWBN = CLWBN + 0.2*CLWBN;   %increment due to ground effect

eta = -0.436;

Ss = 0.1;      %submerged ratio
kw = Ss * (1000/1.25);
Dfr = (0.012*Ss*(S*10.7639)*(VScoop*1.94384)^2)*4.44822;             %Froude drag in Newtons (4.44 factor)
CDW = Dfr/(1000*0.5*(VScoop)^2*Ss*(S));

                        %calculate downwash and CLT
e0_g = 0.352 * e0;
CLT = (a1 * (etaT+e0_g) + 0.9* a2 *eta)*0.7;      %0.7 for spray

for i = 1:n
    y(i) = (CM0 - (h0 - (xs/cbar))*CLWBN - ((xs/cbar)-h(i))*CW - CT*(zt/cbar) + CD*(zd/cbar) - CDW*kw*(xz/cbar))/(CLT*((l/cbar)+h0-(lm/cbar)));
end


plot(h,y,'DisplayName','Rotation- water')

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;


%8)=========================== Maneouvre ==============================

%Run for each flight phase
gs = 3.25;
eta = -0.436;

%CRUISE
q = 0.5 *1.224*Vcr^2;
CL = MTOW/(q*S);
a = aM(1);
rho = 8.80349E-2;

for i = 1:n
    lt = l + (h0-h(i))*cbar;
    mu = MTOW/(rho*9.81*S*lt);
    CLT = (a1/a)*(1-ea)*gs*CL + a1*((gs*CL)/(2*mu)) + (a2*eta*0.9);
    y(i) = -((((h0-h(i))*CL))/(CLT)/(l/cbar));
end
plot(h,y,'DisplayName','Man-Cruise');

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%TAKEOFF
V = 56.12;
q = 0.5 *1.2107*V^2;
CL = MTOW/(q*S);
a = aM(2);
rho = 1.2107;
for i = 1:n
    lt = l + (h0-h(i))*cbar;
    mu = MTOW/(rho*9.81*S*lt);
    CLT = (a1/a)*(1-ea)*gs*CL + a1*((gs*CL)/(2*mu)) + (a2*eta*0.9);
    y(i) = -((((h0-h(i))*CL))/(CLT)/(l/cbar));
end
plot(h,y,'DisplayName','Man-TO');

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%APPROACH
q = 0.5 *1.2107*VApp^2;
CL = MLW/(q*S);
a = aM(2);
rho = 1.2107;

for i = 1:n
    lt = l + (h0-h(i))*cbar;
    mu = MLW/(rho*9.81*S*lt);
    CLT = (a1/a)*(1-ea)*gs*CL + a1*((gs*CL)/(2*mu)) + (a2*eta*0.9);
    y(i) = -((((h0-h(i))*CL))/(CLT)/(l/cbar));
end
plot(h,y,'DisplayName','Man-App')

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%============================static Margin==============================
K_2 = 0.0932;
Kn = 0.05;

%Takeoff
a = aM(2);
CL = 3.112;
dCddCL = CL * K_2;
for i = 1:n
    y(i) = (Kn - (h0-h(i))  + (zd/cbar)*dCddCL)/((a1/a)*(1-ea));
end
plot(h,y,'DisplayName','K-TO');

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%Cruise
a = aM(1);
CL = 1.72;
dCddCL = CL * K_2;
for i = 1:n
    y(i) = (Kn - (h0-h(i))  + (zd/cbar)*dCddCL)/((a1/a)*(1-ea));
end
plot(h,y,'DisplayName','K-Cruise');

crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;


%Approach
a = aM(2);
CL = 4.112;
dCddCL = CL * K_2;
for i = 1:n
    y(i) = (Kn - (h0-h(i))  + (zd/cbar)*dCddCL)/((a1/a)*(1-ea));
end
plot(h,y,'DisplayName','K-App')
crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;


%===================TAILPLANE SHOULD NEVER STALL===========================

%USE LANDING CONFIGURATION AND STALL SPEEDS (with CLmax)


CLTMAX = -0.91;

%For cruise
CL = 1.55;
T = (thCR*Pmax)/VSCR;
q = 0.5 *1.2107*VSCR^2;
CT = T/(q*S);
CD = 0.017 + 0.0466*CL^2;

for i = 1:n
    y(i) = (CM0 - (h0-h(i))*CL - CT*(zt/cbar) + CD*(zd/cbar))/(CLTMAX*(l/cbar));
end

plot(h,y,'DisplayName','Stall Cruise')
crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%For takeoff
T = (thTO*Pmax)/VSTO;
q = 0.5 *1.2107*VSTO^2;
CT = T/(q*S);
CD = 0.045 + 0.0466*CL^2;
CL = 2.088;

for i = 1:n
    y(i) = (CM0 - (h0-h(i))*CL - CT*(zt/cbar) + CD*(zd/cbar))/(CLTMAX*(l/cbar));
end
plot(h,y,'DisplayName','Stall Takeoff')
crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;

%For landing
T = (thID*Pmax)/VSAPP;
q = 0.5 *1.2107*VSAPP^2;
CT = T/(q*S);
CD = 0.072 + 0.0466*CL^2;
CL = 2.278;
for i = 1:n
    y(i) = (CM0 - (h0-h(i))*CL - CT*(zt/cbar) + CD*(zd/cbar))/(CLTMAX*(l/cbar));
end
plot(h,y,'DisplayName','Stall Approach')
crits(pos,1) = y(305);
crits(pos,2) = y(431);
pos = pos + 1;


%================OUTPUT MINIMUM TAILPLANE AREA=============================
%==========================(and styling)===================================
ylabel('$S_T/S$','Interpreter','latex')
xlabel('h/$\bar{c}$','Interpreter','latex')

fprintf("\n==================================\n MINIMUM REQUIRED TAILPLANE AREA:\n==================================\n")
disp(max(crits, [], 'all'))