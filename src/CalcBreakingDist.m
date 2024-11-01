function stopDist=CalcBreakingDist(vel,model)
% Calculates stopping distance based on current speed and deceleration model
    global dt;
    stopDist=0;
    while vel>0
        stopDist=stopDist+vel*dt; 
        % Reduce speed by max deceleration
        vel=vel-model(3)*dt; 
    end