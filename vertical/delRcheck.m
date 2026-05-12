%THIS PROGRAMME VARIES THE CHORD OF THE RUDDER TO FIN RATIO TO DETERMINE
%EFFECTS OF ALTERING RUDDER EFFECTIVENESS THE FIN AREA IS CALCULATED FROM
%THE CRITICAL FLIGHT PHASE (LIKELY OEI TAKEOFF), AND THEN DETERMINES, WITH
%THIS FIN AREA, THE SIDESLIP ANGLE TO AID THE RUDDER. BY VARYING THE RUDDER
%CHORD THE REQUIRED FIN AREA CHANGES, AND SO ALSO THE REQUIRED SIDESLIP AS
%CHANGES AMOUNT FIN CONTRIBUTES

%FROM ASPECT RATIO AND SPAN, CAN CHECK IF FIN AREA SITS WITHIN VALIDATION
%RANGE

%FIRSTLY, WE OUTPUT THE SET OF FEASIBLE TAIL AREA RATIOS AND THE
%MINIMUM SIDESLIP ANGLE, CORRESPONDING TO MAXIMUM ROLL AT 3 DEGREES 

n = 1000;     %num of test points
af = -2.89;     %fin side force derivative
ar = linspace(1.05,1.81,n);     %rudder side force derivative wrt delta r
A = zeros(length(ar),1);
%extract Vv for given ar, and then corresponding beta
for i = 1:length(ar)
    A(i,1) = constraintsChangedelR(ar(i),af);
end
plot(ar,A);

disp(max(A))
xlabel('$a_r$','Interpreter','latex')
ylabel('$S_v/S$','Interpreter','latex')