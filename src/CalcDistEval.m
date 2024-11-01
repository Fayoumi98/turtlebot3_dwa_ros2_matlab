function dist=CalcDistEval(x,ob,R)
% Calculates distance evaluation score based on proximity to obstacles

    dist=2;
    for io=1:length(ob(:,1))
        disttmp=norm(ob(io,:)-x(1:2)')-R;
        if dist>disttmp
            dist=disttmp;
        end
    end

