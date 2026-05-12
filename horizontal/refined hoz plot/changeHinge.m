%RUNS THE REFINED PROGRAMME BUT VARIES HINGE LINE TO CHANGE THE REQUIRED
%TAILPLANE AREA


ae = linspace(1.63,2.44,100);     %elevator lift curve slope
A = zeros(length(ae),1);
%extract tailplane size for each elevator position
for t = 1:100
    [ST] = refinedHinge(ae(t));
    A(t) = ST;
end

plot(ae,A)
ylabel('$S_T/S$','Interpreter','latex')
xlabel('$a_2$','Interpreter','latex')