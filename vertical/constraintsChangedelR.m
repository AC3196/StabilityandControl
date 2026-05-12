
function [MxV] = constraintsChangedelR(ar,af)
%THIS PROGRAMME VARIES THE RUDDER PLACEMENT TO DETERMINE THE CHANGE IN
%REQUIRED CONTROL SURFACE SIZE


%===========================aero derivs==================================

WBSS = -0.132;      %wing body sideslip (rad-1)
NvMid = -0.083;     %MID BODY WB YAW MOMENT
kr = 0.9; %effectiveness factor


T = 65524.4/2;      %MAXIMUM THRUST AT TAKEOFF, PER ENGINE
%================Define critical velocities============================

%Minimal ground control speed
%- performance: halfway between stall and rotation- below decision speed
%(CS)
VMGC = 45.53;
%Minimum control speed when airborne- 2/3rd between VS and V1
VMCA = 46.19;
%Approach speed of 1.3 times VMS on approach
VApp = 36.04;

%=======================Aircraft parameters===============================

S = 101.79;     %Wing area (m2)
lvMAC = 12;  %Fin lever arm from c/4 (m)
cbar = 3.305;   % MAC (m)
b = 30.8;       %Span (m)
h0 = 3.72; %distance of c/4 from nose per MAC (m)
yt = 4.1; %thrust moment arm in y axis (m)


crits = [];


%==================WEATHERCOCK STABILITY MINIMUM===========================
%Weathercock must be positive, and we will define a margin of 0.1
CNBetaMin = 0.1;

%set up centre of gravity array
cgmin = 3.456;
cgmax = 3.645;
h = linspace(cgmin,cgmax,100);
y = zeros(1,length(h));

%=============================SCENARIO ONE================================
% =========OEI on ground, must have zero roll and sideslip================ 
q = 0.5 * 1.225 * (VMGC)^2;
CT = T/(q*S);

%Windmilling drag
SHP = 6587.1;   %Max shaft horsepower (hp)
qImp = q / 47.88; %Units of psf
SImp = S * 10.7639; %Units in square feet
UImp = VMGC * 3.28084; %units in feet per second
CDWM = 33 * (1/(qImp*SImp)) * SHP * (1/UImp);



delR = (5*pi())/36; %maximum rudder deflection


%fin area for OEI on ground with WM
for i = 1:length(h)
    lv = ((h0-h(i))*cbar) + lvMAC;          %tail moment arm from cg
    y(i) = ((CT + CDWM) * (yt/b))/((lv/b) * ar * kr * delR);
end

crits(end+1) = max(y(i));
%=====================WEATHERCOCK STABILITY================================


for i = 1:length(h)
    lv = ((h0-h(i))*cbar) + lvMAC;
    x = h(i)*cbar;                  %cg from nose
    y(i)=(CNBetaMin - NvMid - ((x-12.425)/b)*WBSS)/(-1*(lv/b)*af);
                                    %12.425 = half fuselage width
end

crits(end+1) = max(y(i));


%========================CROSSWIND LANDING=================================
VCW = 12.86; %CROSSWIND SPEED (M/S)
delR = pi()/10;
Beta = atan(VCW/VApp);
for i = 1:length(h)
    lv = ((h0-h(i))*cbar) + lvMAC;
    x = h(i)*cbar;
    num = ((NvMid + ((x-12.425)/b)*WBSS))*Beta;
    dom = ((lv/b) * (ar*kr*delR + af * Beta));
    y(i) = num/dom;
end

crits(end+1) = max(y(i));


%=====================ENGINE OUT WITH ROLL================================
%assuming maximum thrust at takeoff throttle setting
%Total power adjusted for throttle and then thrust = power/velocity
q = 0.5 * 1.225 * (VMCA)^2;

CT = T/(q*S);

%Windmilling drag
qImp = q / 47.88; %Units of psf
SImp = S * 10.7639; %Units in square feet
UImp = VMCA * 3.28084; %units in feet per second
CDWM = 33 * (1/(qImp*SImp)) * SHP * (1/UImp);

%control deflections
delR = 5*pi()/36;       %worst case, rudder maximum
Beta =-0.262; %DEFINED BY ROSKAM AS MAXIMUM ALLOWABLE
for i = 1:length(h)
    lv = ((h0-h(i))*cbar) + lvMAC;
    x = h(i)*cbar;
    num = ((NvMid + ((x-12.425)/b)*WBSS))*Beta+ (CT+CDWM)*(yt/b);
    dom = ((lv/b) * (ar*kr*delR + af * Beta));
    y(i) = num/dom;
    y(i) = num/dom;
end

crits(end+1) = max(y(i));

MxV=max(crits);