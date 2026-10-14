%% PID_Auto_Tuning.m -- four-stage PID calibration for Driving_around_MARS
% Run from the folder containing this file, Driving_around_MARS_Test.m,
% and the professor's mars_elevation.jpg. Requires Image Processing Toolbox.
% Scores are minimized. Weights/thresholds are OUR tuning choices, not
% specified by the professor. Never modify professor's dynamics for tuning.
% IMPORTANT: Stage 2 uses a bounded +/-2 fine-step neighborhood per center
% to prevent an excessively large grid. All trials use 200 steps.

clear; clc;
max_steps = 200;
seeds12 = [1 42];
seeds2 = [1 10 42];
seeds345 = [1 10 42 100 2026];

% Columns: Xc Yc target_speed mass delta_t max_torque
scenarios = [ ...
    .5 .5 10 50 .010 2.5; ...
    .5 .5 10 80 .010 2.5; ...
    .5 .5 10 20 .010 2.5; ...
    .5 .5 10 50 .010 1.5; ...
    .5 .5 10 50 .010 1.0; ...
    .5 .5  5 50 .010 2.5; ...
    .5 .5 15 50 .010 2.5; ...
    .5 .5 10 50 .005 2.5; ...
    .5 .5 10 50 .020 2.5; ...
    .3 .3 10 50 .010 2.5; ...
    .7 .7 10 50 .010 2.5; ...
    .3 .7 10 80 .020 1.5];

% Fixed reference scales for Stages 3 and 4 (do NOT refit by stage).
% F,S measured in m/s; T in steps; O in m/s per step.
refs = [.5 .5 200 .5];
% Failed trials receive consistent finite penalties, and failure rate is
% also a primary sorting key in every stage.
fail_metrics = [5 5 max_steps 1];

fprintf('\n=== STAGE 1: BROAD GRID ===\n');
[kp,ki,kd] = ndgrid(.05:.05:.50,0:.001:.010,.1:.1:1.5);
candidates1 = [kp(:),ki(:),kd(:)];
stage1 = evaluate_candidates(candidates1,scenarios,seeds12,max_steps,1,refs,fail_metrics);
stage1 = sortrows(stage1,{'FailureRate','Score'},{'ascend','ascend'});
writetable(stage1,'PID_Stage1_All.csv');
top20 = stage1(1:min(20,height(stage1)),:);
writetable(top20,'PID_Stage1_Top20.csv');
save('PID_Stage1.mat','stage1','top20');

fprintf('\n=== STAGE 2: LOCAL FINE GRID ===\n');
% Each top-20 center contributes at most 5^3=125 nearby combinations.
% Unique rounded parameter triples avoid redundant evaluations.
fine = zeros(0,3);
for i = 1:height(top20)
    a = max(.001,top20.Kp(i)+(-2:2)*.01);
    b = max(0,top20.Ki(i)+(-2:2)*.0005);
    c = max(.001,top20.Kd(i)+(-2:2)*.02);
    [aa,bb,cc] = ndgrid(a,b,c);
    fine = [fine; [aa(:),bb(:),cc(:)]]; %#ok<AGROW>
end
fine = unique(round(fine*1e6)/1e6,'rows');
stage2 = evaluate_candidates(fine,scenarios,seeds2,max_steps,2,refs,fail_metrics);
stage2 = sortrows(stage2,{'FailureRate','Score'},{'ascend','ascend'});
writetable(stage2,'PID_Stage2_All.csv');
top10 = stage2(1:min(10,height(stage2)),:);
writetable(top10,'PID_Stage2_Top10.csv');
save('PID_Stage2.mat','stage2','top10');

fprintf('\n=== STAGE 3: COMPREHENSIVE SCREEN ===\n');
params3 = [top10.Kp top10.Ki top10.Kd];
stage3 = evaluate_candidates(params3,scenarios,seeds345,max_steps,3,refs,fail_metrics);
stage3 = sortrows(stage3,{'FailureRate','Score'},{'ascend','ascend'});
writetable(stage3,'PID_Stage3_All.csv');
top5 = stage3(1:min(5,height(stage3)),:);
writetable(top5,'PID_Stage3_Top5.csv');
save('PID_Stage3.mat','stage3','top5');

fprintf('\n=== STAGE 4: ROBUSTNESS ===\n');
% 3 positions x 3 speeds x 3 masses x 3 turn rates x 3 torques = 243.
positions = [.3 .3; .5 .5; .7 .7];
speeds = [5 10 15]; masses = [20 50 80];
turns = [.005 .01 .02]; torques = [1 1.5 2.5];
robust = zeros(243,6);
k = 0;
for p = 1:3
    for s = 1:3
        for m = 1:3
            for d = 1:3
                for q = 1:3
                    k = k+1;
                    robust(k,:) = [positions(p,:),speeds(s),masses(m),turns(d),torques(q)];
                end
            end
        end
    end
end
params4 = [top5.Kp top5.Ki top5.Kd];
stage4 = evaluate_candidates(params4,robust,seeds345,max_steps,4,refs,fail_metrics);
stage4 = sortrows(stage4,{'FailureRate','Score'},{'ascend','ascend'});
writetable(stage4,'PID_Stage4_All.csv');
best = stage4(1,:);
writetable(best,'PID_Best.csv');
save('PID_Final.mat','stage1','stage2','stage3','stage4','best','refs', ...
    'scenarios','robust','max_steps');

fprintf('\n=== BEST PID ===\n');
fprintf('Kp=%.6f, Ki=%.6f, Kd=%.6f\n',best.Kp,best.Ki,best.Kd);
fprintf('Score=%.6f, failure rate=%.2f%%\n',best.Score,100*best.FailureRate);
fprintf('Mean Final RMS=%.6f; Mean Steady RMS=%.6f\n', ...
    best.MeanFinalRMS,best.MeanSteadyRMS);
fprintf('Mean Settling Steps=%.2f; Mean Oscillation=%.6f\n', ...
    best.MeanSettlingSteps,best.MeanOscillation);
fprintf('Saved: PID_Best.csv and PID_Final.mat\n');
fprintf('Check Ki requirement with professor; validate the chosen gains in original code.\n');

function tbl = evaluate_candidates(candidates,scenarios,seeds,max_steps,stage,refs,fail_metrics)
n = size(candidates,1);
ntrials = size(scenarios,1)*numel(seeds);
vals = zeros(n,10);
for i = 1:n
    metrics = zeros(ntrials,4);
    fails = false(ntrials,1);
    ix = 0;
    for j = 1:size(scenarios,1)
        for z = 1:numel(seeds)
            ix = ix+1;
            rng(seeds(z),'twister');
            x = scenarios(j,:);
            r = Driving_around_MARS_Test(x(1),x(2),x(3),x(4), ...
                x(5),x(6),candidates(i,1),candidates(i,2), ...
                candidates(i,3),max_steps);
            fails(ix) = r.failed;
            if r.failed
                metrics(ix,:) = fail_metrics;
            else
                metrics(ix,:) = [r.final_rms,r.steady_rms, ...
                    r.settling_steps,r.oscillation];
            end
        end
    end
    means = mean(metrics,1); % includes penalties for failed runs
    failure_rate = mean(fails);
    switch stage
        case 1
            score = means(1);
        case 2
            score = .6*means(1)+.4*means(2);
        otherwise
            normalized = means./refs;
            score = .4*normalized(1)+.3*normalized(2)+ ...
                .2*normalized(3)+.1*normalized(4);
    end
    vals(i,:) = [candidates(i,:),score,failure_rate,means, ...
        max(metrics(:,1))];
    if i==1 || mod(i,50)==0 || i==n
        fprintf('Stage %d: %d/%d | Kp=%.4f Ki=%.5f Kd=%.4f | Score=%.5f Fail=%.1f%%\n', ...
            stage,i,n,candidates(i,1),candidates(i,2),candidates(i,3), ...
            score,100*failure_rate);
    end
end
tbl = array2table(vals,'VariableNames', ...
    {'Kp','Ki','Kd','Score','FailureRate','MeanFinalRMS', ...
    'MeanSteadyRMS','MeanSettlingSteps','MeanOscillation','WorstFinalRMS'});
end
