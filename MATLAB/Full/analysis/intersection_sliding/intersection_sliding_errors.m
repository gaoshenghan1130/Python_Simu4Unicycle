function [e,J] = intersection_sliding_errors(x,d)
%INTERSECTION_SLIDING_ERRORS Seven errors normal to the equilibrium curve.
theta=x(7);[r,~,~,dr]=intersection_curve(theta,d);
e=[x(1);x(4);x(9)-r;x(3)+d.kappa*theta-d.C0; ...
 x(2)-x(3)*tan(theta)-d.V; ...
 x(5)-x(3)*tan(theta);x(10)];
J=zeros(7,12);J(1,1)=1;J(2,4)=1;
J(3,9)=1;J(3,7)=-dr;J(4,3)=1;J(4,7)=d.kappa;
J(5,2)=1;J(5,3)=-tan(theta);J(5,7)=-x(3)/cos(theta)^2;
J(6,5)=1;J(6,3)=-tan(theta);J(6,7)=-x(3)/cos(theta)^2;
J(7,10)=1;
end
