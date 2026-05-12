
function [MxV,MxB] = constraintsChangedelR(a_r)


%This programme calculates the minimum fin area required for directional
%stability, and then outputs the sideslip angle from engine out in
%crosswind to verify if within acceptable limits for a varying rudder
%deflection

%Define critical velocity
%Minimal ground control speed
%- performance: halfway between stall and rotation- below decision speed
%(CS)
VMGC = 45.53;
%Minimum control speed when airborne- 2/3rd between VS and V1
VMCA = 46.19;
%Approach speed of 1.3 times VMS on approach
VApp = 36.04;

%Aircraft parameters
S = 101.79;     %Wing area (m2)
lvMAC = 10.13;  %Fin lever arm from c/4 (m)
cbar = 3.305;   % MAC (m)
h0 = 3.72; %distance of c/4 from nose per MAC (m)

crits = [];

%Weathercock must be positive, and we will define a margin of 0.1
CNBetaMin = 0.1;

%set up centre of gravity array
cgmin = 3.457;
cgmax = 3.654;
h = linspace(cgmin,cgmax,100);
y = zeros(1,length(h));
%SCENARIO ONE OEI on ground, must have zero roll and sideslip
%Total required thrust per engine
T = 6552/2;
q = 0.5 * 1.225 * (VMGC)^2;
CT = T/(q*S);
%Windmilling drag
SHP = 6587.1;   %Max shaft horsepower (hp)
qImp = q / 47.88; %Units of psf
SImp = S * 10.7639; %Units in square feet
UImp = VMGC * 3.28084; %units in feet per second
CDWM = 33 * (1/(qImp*SImp)) * SHP * (1/UImp);



yt = 4.1; %thrust moment arm in y axis (m)
kr = 0.9; %effectiveness factor
delR = (5*pi())/36; %maximum rudder deflection


%fin area for OEI on ground with WM
for i = 1:length(h)
    lv = ((h0-h(i))*cbar) + lvMAC;
    y(i) = ((CT + CDWM) * (yt/cbar))/((lv/cbar) * a_r * kr * delR);
end

crits(end+1) = max(y(i));


%NOW CHECK WEATHERCOCK STABILITY
a_f = -3.41;        %fin lift curve slope (rad-1)
WBSS = -0.162;      %wing body sideslip (rad-1)

for i = 1:length(h)
    lv = ((h0-h(i))*cbar) + lvMAC;
    CnBetaWBN = -0.246 - (5.26e-3 * (h(i)*cbar-12.43));
    y(i) = (CnBetaWBN - ((h0-h(i))*WBSS) - CNBetaMin)/((lv/cbar)*a_f);
end

crits(end+1) = max(y(i));



%CROSSWIND LANDING
VCW = 12.86; %CROSSWIND SPEED (M/S)
delR = pi()/10;
Beta = atan(VCW/VApp);
for i = 1:length(h)
    lv = ((h0-h(i))*cbar) + lvMAC;
    CnBetaWBN = -0.246 - (5.26e-3 * (h(i)*cbar-12.43));

    num = (CnBetaWBN - WBSS * (h0-h(i))) * Beta;
    dom = ((lv/cbar) * (a_r*kr*delR + a_f * Beta));
    y(i) = num/dom;
end

crits(end+1) = max(y(i));



%SCENARIO ONE ENGINE OUT WITH ROLL
T = 6552/2;
q = 0.5 * 1.225 * (VMCA)^2;
CT = T/(q*S);
W = 25374.33 * 9.81; %MTOW
cl = W/(q*S);
%Windmilling drag

qImp = q / 47.88; %Units of psf
SImp = S * 10.7639; %Units in square feet
UImp = VMGC * 3.28084; %units in feet per second
CDWM = 33 * (1/(qImp*SImp)) * SHP * (1/UImp);
delR = -pi()/10;
Roll = pi()/36;
Vv = max(crits);

%ground value, enough area to balance OEI in flight
num = -1 * (cl*Roll + Vv*a_r*kr*delR);
dom = WBSS + a_f*Vv;
MxB = (num/dom)*(180/pi());
MxV = max(crits);