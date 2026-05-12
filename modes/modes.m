%THIS PROGRAMME SHOWS THE TRANSIENT RESPONSE TO A PERTURBATION OF THE
%DYNAMIC MODES SPO, PHUGOID, SUBSIDENCE, DUTCH ROLL, SPIRAL

%EACH MODE IS EXCITED IN A SINGLE DEGREE OF FREEDOM TO SHOW THE RESPONSE

%COEFFS IN ORDER SPO PHUGOID DUTCH SUBSIDENCE SPIRAL

c = [0,-1.69;0.075,-4.05E-3;0.968,-0.412;0,-2.84;0,0.0223];

%the general modal response may be modelled as x = x0e^c1t (cos(c2t)) where
%c1 and c2 are the corresponding columns in the nth row of c

%excitation variables rates in rad/s, displacements in rad

p = [0.0870,0.0349];

t = linspace(0,4,10000);
y = zeros(1,length(t));


%SPO plotted against pitch rate
figure(1)
for i = 1:length(t)
    y(i) = p(2)*exp(c(1,2)*t(i)) * (cos(c(1,1)*t(i)));
end
plot(t,y)
title("SPO")
xlabel('$time(s)$','Interpreter','latex')
ylabel('$q (rad/s)$','Interpreter','latex')


%phugoid against u

t = linspace(0,1500,10000);
y = zeros(1,length(t));

figure(2)
for i = 1:length(t)
    y(i) = p(2)*exp(c(2,2)*t(i)) * (cos(c(2,1)*t(i)));
end
plot(t,y)
title("phugoid")
xlabel('$time(s)$','Interpreter','latex')
ylabel('$\Delta u (rad/s)$','Interpreter','latex')


%dutch roll against r

t = linspace(0,10,10000);
y = zeros(1,length(t));

figure(3)
for i = 1:length(t)
    y(i) = p(2)*exp(c(3,2)*t(i)) * (cos(c(3,1)*t(i)));
end
plot(t,y)
title("dutch roll")
xlabel('$time(s)$','Interpreter','latex')
ylabel('$ r (rad/s)$','Interpreter','latex')

%dutch roll against p

t = linspace(0,3,10000);
y = zeros(1,length(t));

figure(4)
for i = 1:length(t)
    y(i) = p(2)*exp(c(4,2)*t(i)) * (cos(c(4,1)*t(i)));
end
plot(t,y)
title("subsidence")
xlabel('$time(s)$','Interpreter','latex')
ylabel('$ p (rad/s)$','Interpreter','latex')

%spiral against bank angle

t = linspace(0,1000,10000);
y = zeros(1,length(t));

figure(5)
for i = 1:length(t)
    y(i) = p(1)*exp(c(5,2)*t(i)) * (cos(c(5,1)*t(i)));
end
plot(t,y)
title("spiral")
xlabel('$time(s)$','Interpreter','latex')
ylabel('$ \phi (rad/s)$','Interpreter','latex')

%root locus of longitudinal modes
figure(6)
hold on
xlabel('$Re(\lambda)-\sigma$','Interpreter','latex')
ylabel('$Im(\lambda) - j\omega$','Interpreter','latex')
yline(0,'--')

%SPO
plot(-14.12,0,'x',LineWidth=2,Color='b')
plot(-5.42,0,'x',LineWidth=2,Color='b')

%PHU
plot(-0.017,0.308,'x',LineWidth=2,Color='g')
plot(-0.017,-0.308,'x',LineWidth=2,Color='g')

title("Root Locus plot: longitudinal")

hold off


%root locus of lat-dir modes
figure(7)

hold on
xlabel('$Re(\lambda)-\sigma$','Interpreter','latex')
ylabel('$Im(\lambda) - j\omega$','Interpreter','latex')
yline(0,'--')

%DUTCH
plot(-3.446,8.08,'x',LineWidth=2,Color='b')
plot(-3.446,-8.08,'x',LineWidth=2,Color='b')


%SPIRAL
plot(0.0933,0,'x',LineWidth=2,Color='r')
plot(0.0933,0,'x',LineWidth=2,Color='r')


%ROLL
plot(-23.74,0,'x',LineWidth=2,Color='g')

title("Root Locus plot: lat-dir")
