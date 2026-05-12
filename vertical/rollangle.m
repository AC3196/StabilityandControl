%THIS PROGRAMMES PURPOSE IS TO SHOW THE CHANGE IN REQUIRED RUDDER AND
%SIDESLIP ANGLES DURING OEI YAW, BY ROLLING TOWARDS THE INOPERATIVE ENGINE

%BY BANKING THE REQUIRED SIDESLIP TO MAINTAIN A STEADY STATE LATERAL
%MOVEMENT IS REDUCED, AT THE EXPENSE OF INCREASED RUDDER DEFLECTION BEING
%REQUIRED

%THIS IS PURELY TO BENEFIT HANDLING, AS SO THE MOMENT BALANCE MUST STILL BE
%IN EQUILIBRIUM

%NOTE THAT, DUE TO BANKING, THE VELOCITY VECTOR AT THE FIN ROTATES SUCH
%THAT A COMPONENT RUNS PARALLELTO THE SURFACE, HOWEVER AT SMALL ANGLES THIS
%HAS BEEN DEEMED NEGLIGIBLE

%THE MOST AFT CG LOCATION IS CONSIDERED AS THE FINS MOMENT ARM IS A MINIMUM
%AT THIS POINT

%=========================================================================
%=========================DEFINE PARAMETERS===============================
%=========================================================================

a_r = 1.68;         %rudder sideforce derivative (rad-1)
a_f = -2.89;        %fin sideforce derivative (rad-1)
WBSS = -0.132;      %wing body sideslip (rad-1)
NvMid = -0.083;     %MID BODY WB YAW MOMENT
kr = 0.9; %effectiveness factor

S = 101.79;     %Wing area (m2)
lvMAC = 12;  %Fin lever arm from c/4 (m)
cbar = 3.305;   % MAC (m)
b = 30.8;       %Span (m)
h0 = 3.72; %distance of c/4 from nose per MAC (m)
yt = 4.1/b; %thrust moment arm in y axis (m)
bf = 12.425;        %Half of fuselage length
h = 3.645*cbar;
lWB = (h-bf)/b;
lv = ((h0*cbar-h) + lvMAC)/b;

Vv = 0.1578;        %Fin to wing area ratio

T = 65524.4/2;      %MAXIMUM THRUST AT TAKEOFF, PER ENGINE
SHP = 6587.1;   %Max shaft horsepower (hp)
VMCA = 46.19;
q = 0.5 * 1.225 * (VMCA)^2;


CT = T/(q*S);
W = 25374.33 * 9.81; %MTOW
cl = 1.435;         %Given by performance

%Windmilling drag
qImp = q / 47.88; %Units of psf
SImp = S * 10.7639; %Units in square feet
UImp = VMCA * 3.28084; %units in feet per second
CDWM = 33 * (1/(qImp*SImp)) * SHP * (1/UImp);

%===========================SET CONSTANTS================================

a1 = WBSS + Vv*a_f;
a2 = Vv*a_r*kr;
a3 = linspace((-pi/36),0,100).*cl;
a4 = NvMid + WBSS*lWB - lv*Vv*a_f;
a5 = lv*Vv*a_r*kr;
a6 = (CT+CDWM)*yt;

ANGLES = zeros(100,2);

for i = 1:100
    A = [a1,a2;a4,-a5];
    B = [-a3(i);-a6];
    ANGLES(i,:)=A\B;
end

x = (a3/cl).*(180/pi);
y = ANGLES.*(180/pi);

plot(x, y(:,1), 'k-', x, y(:,2), 'k-.')
yline(15,LineStyle=":"), yline(30,LineStyle=":") %Limit on beta and delR
xline(-3.93,LineStyle="--") %Required roll angle for zero sideslip

hold on
plot(-0.404, 15, 'X',LineWidth=2, color = 'k')
plot(-2.5253, 30, 'X',LineWidth=2, color = 'k')
legend('$\beta$','$\delta r$','Interpreter','latex')

xlabel('$\phi , ^o$','Interpreter','latex')
ylabel('$angle, ^o$','Interpreter','latex')

xticks(-5:0.5:0)


figure(2)
delR = linspace(-30,30,100).*(pi/180);
Beta = (delR*a5 - a6)/a4;

delR = delR*(180/pi);
Beta = Beta*(180/pi);


plot(delR,Beta)
xlabel('$\delta r , ^o$','Interpreter','latex')
ylabel('$\beta$','Interpreter','latex')
hold off