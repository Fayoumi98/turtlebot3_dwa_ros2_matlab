function [u,trajDB]=DynamicWindowApproach(x,model,goal,evalParam,ob,R,Robot,previous_time)

% Computes the control input using the Dynamic Window Approach

   
    %% Calculate the dynamic window [vmin, vmax, ωmin, ωmax]
    current_time = ros2time(Robot,"now");
    sec = (double(current_time.sec) - double(previous_time.sec));
    nsec = (double(current_time.nanosec) - double(previous_time.nanosec))*10^-9;
    dt = sec + nsec;

    % Velocity Window based on vehicle model limits
    Vs = [0 model(1) -model(2) model(2)];
    
    % Displacement Window based on kinematic limits
    Vd=[x(4)-model(3)*dt x(4)+model(3)*dt x(5)-model(4)*dt x(5)+model(4)*dt];
    
    % Combine both constraints for the final dynamic window
    Vtmp=[Vs;Vd];
    
    % [vmin,vmax,ωmin,ωmax]
    Vr=[max(Vtmp(:,1)) min(Vtmp(:,2)) max(Vtmp(:,3)) min(Vtmp(:,4))];
    
    %% calculation final input with dynamic window
    
    evalDB=[];
    trajDB=[];
    
    % Iterate over linear and angular speeds in the dynamic window
    for vt=Vr(1):model(5):Vr(2)
        for ot=Vr(3):model(6):Vr(4)
            % Generate trajectory for current speed (vt) and angular speed (ot)
            [xt,traj]=GenerateTrajectory(x,vt,ot,evalParam(4),model,Robot,previous_time);

            % Calculate evaluation scores for heading, distance, and velocity
            heading=CalcHeadingEval(xt,goal);
            dist=CalcDistEval(xt,ob,R);
            vel=abs(vt);
            
            % Store the evaluations and trajectory
            evalDB=[evalDB;[vt ot heading dist vel]];
            trajDB=[trajDB;traj'];

            xt_size = size(xt);
            traj_size = size(traj);
            evalDB_Size = size(evalDB);
            trajDB_Size = size(trajDB);
        end
    end
    %% If no feasible path found, set control input to zero

    if isempty(evalDB)
        disp('no path to goal!!');
        u=[0;0];return;
    end

    %% Normalize the evaluation scores

    evalDB=NormalizeEval(evalDB);

    %% Calculate final evaluation score for each trajectory
    feval=[];
    for id=1:length(evalDB(:,1))
        feval=[feval;evalParam(1:3)*evalDB(id,3:5)'];
    end
    evalDB=[evalDB feval];
    
    %% Select the best trajectory based on maximum score
    [maxv,ind]=max(feval);
    u=evalDB(ind,1:2)';
   