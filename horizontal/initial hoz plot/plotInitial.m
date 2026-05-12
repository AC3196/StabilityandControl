%THIS PROGRAMME ASSUMES DEFLECTION ANGLES GIVEN BY AIRBUS, THEY MAY BE
%CHANGED IF REQUIRED AND ACCEPTABLE FROM AERODYNAMICS TEAM, IF WITHIN
%LINEAR LIMITS


% load matrix of parameters
clear
load P.mat

W = W*9.81;
a0 = alpha_0;
%estimate range of h to be 3-4.5 MAC
h = linspace(3,4.5,10000);

hold on
%%
%Stability from neutral point
y = zeros(1,length(h));
for i = 1:length(h)
    y(i) = ((0.05-(h0-h(i))) / ((a1/a)*(1-ea))) * (c/l);
end
plot(h,y);


%%
clear i
%FWD cg limit

Cl = (2*W)/(S*1.225*(1.3*VMS)^2);


%no elevator deflection, maximum tailplane deflection
dom = ((a1/a)*Cl*(1-ea))+a1*(-0.236 - e0);

for i = 1:length(h)
    num=CM0-(h0-h(i))*Cl;
    y(i) = (num/dom)*(c/l);
end
plot(h,y)


%%
clear i
%Take off rotation

q = 0.5*1.225*((1.05*VMU)^2);

Cl_wbn= a*a0;


%pre-defined tailplane angle, maximum elevator deflection (take off
%positions [THS])

%0.9 included for tailplane effectiveness
CLT = a1*(-0.0698-0.0262) + a2*(-0.524*0.9);

CW = W/(q*S);

for i = 1:length(h)
    y(i) = (1/(CLT*((lm/c)-(l/c)+h0)))*(CM0 - CW*((lm/c)-h(i)) - Cl_wbn*(h0-(lm/c)));
end

plot(h,y)

legend("rotation")
%%
clear i
%Manoeuvre margin

%used initial estimate at 20000 feet
rho = 0.4595;


for i = 1:length(h)
    lt = ((h0-h(i))*c)+l;
    mu = W/(rho*9.81*S*lt);
    dom = ((a1/a)*(1-ea))+(a1/(2*mu));
    num = 0.05-(h0-h(i));
    y(i) = (num/dom)*(c/l);
end

plot(h,y)

%for no margin
for i = 1:length(h)
    lt = ((h0-h(i))*c)+l;
    mu = W/(rho*9.81*S*lt);
    dom = ((a1/a)*(1-ea))+(a1/(2*mu));
    num = 0.00-(h0-h(i));
    y(i) = (num/dom)*(c/l);
end
plot(h,y)

%%
clear i
%Stall recovery
Cl = (2*W)/(1.225*S*((1.3*VMS)^2));
for i = 1:length(h)
    y(i) = (1/-1.2)*(c/l)*(CM0-((h0-h(i))*Cl));
end

plot(h,y)

%%

%Nose wheel

h = (1/(40*c))*(ln + 39*lm);

xline(h)

ylabel('$S_T/S$','Interpreter','latex')
xlabel('h/$\bar{c}$','Interpreter','latex')

%forward and aft limits

xline(fwd,LineStyle="--")
xline(aft,LineStyle="--")

legend("neutral point","fwd cg","rotation","manoeuvre","man no margin","stall","nose","fwd","aft")

clear