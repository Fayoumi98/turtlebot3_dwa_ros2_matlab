function heading=CalcHeadingEval(x,goal)
% Calculates heading evaluation score based on alignment with the goal

    theta=rad2deg(x(3));
    goalTheta=rad2deg(atan2(goal(2)-x(2),goal(1)-x(1)));
    
    if goalTheta>theta
        targetTheta=goalTheta-theta;
    else
        targetTheta=theta-goalTheta;
    end
    
    heading = deg2rad(180 - targetTheta);
