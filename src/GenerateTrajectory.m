function [x,traj]=GenerateTrajectory(x,vt,ot,evaldt,model,Robot,previous_time)
% Generates trajectory for a given linear and angular speed over a time window
    current_time = ros2time(Robot,"now");
    sec = (double(current_time.sec) - double(previous_time.sec));
    nsec = (double(current_time.nanosec) - double(previous_time.nanosec))*10^-9;
    dt = sec + nsec;
    time=0;
    u=[vt;ot];
    traj=x;

    while time<=evaldt
        time=time+dt;

        x=f(x,u,dt);
        traj=[traj x];

        current_time = ros2time(Robot,"now");
        sec = (double(current_time.sec) - double(previous_time.sec));
        nsec = (double(current_time.nanosec) - double(previous_time.nanosec))*10^-9;
        dt = sec + nsec;

    end
