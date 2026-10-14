function result = Driving_around_MARS_Test(Xc,Yc,Tgt_speed,Rover_mass,delta_t,max_torque,Kp,Ki,Kd,max_steps)
% Headless replica of the supplied professor Mars rover dynamics.
% RNG is controlled by the caller: rng(seed,'twister') before each run.
% Outputs: final_rms, steady_rms, settling_steps, oscillation, failed,
%          steps_completed, velocity_history.
% NOTE: This function does not alter Driving_around_MARS.m.

if nargin < 10, max_steps = 200; end
if Xc<0 || Xc>1 || Yc<0 || Yc>1 || Tgt_speed<0 || Tgt_speed>20 || ...
        Rover_mass<10 || Rover_mass>100 || max_torque<.065 || max_torque>2.5 || ...
        delta_t<0 || delta_t>pi/8
    error('Driving_around_MARS_Test:InvalidInput','Parameters outside professor''s allowed ranges.');
end

persistent map_big
if isempty(map_big)
    if exist('mars_elevation.jpg','file') ~= 2
        error('Driving_around_MARS_Test:MissingMap', ...
            'mars_elevation.jpg must be on the MATLAB path/current folder.');
    end
    map_big = double(imread('mars_elevation.jpg'));
    map_big = mean(map_big,3)/255;
    gbl = [0.06136 0.24477 0.38774 0.24477 0.06136];
    map_big = imfilter(map_big,gbl,'replicate');
    map_big = imfilter(map_big,gbl','replicate');
end

Xc = max(1,min(size(map_big,2),round(Xc*size(map_big,2))));
Yc = max(1,min(size(map_big,1),round(Yc*size(map_big,1))));
v = [1 0 0];
cur_U = 0;
old_dang = 0;
old_err = Tgt_speed - norm(v);
int_err = zeros(1,100);
speeds = zeros(max_steps+1,1);
speeds(1) = norm(v);
failed = false;
steps_completed = 0;

for step = 1:max_steps
    h1 = map_big(round(Yc),round(Xc));
    x2 = Xc+(v(1)/10);
    y2 = Yc+(v(2)/10);
    if round(x2)<1 || round(x2)>size(map_big,2) || ...
            round(y2)<1 || round(y2)>size(map_big,1)
        failed = true;
        break;
    end
    h2 = map_big(round(y2),round(x2));
    dr = [x2-Xc y2-Yc h2-h1];
    dr = dr/norm(dr);

    % Exact same PID structure as the user's supplied professor file.
    err = Tgt_speed - norm(v);
    int_err = [int_err(2:end), err];
    integral = sum(int_err);
    der_err = err-old_err;
    old_err = err;
    U = Kp*err + Ki*integral + Kd*der_err;
    U = max(-1,min(1,U));

    % Dynamics and delayed control copied from professor's original.
    Ext = Rover_mass*3.721*[0 0 -1];
    tdf = 1-(1/(1+exp(-5*(norm(v)-25))));
    F = tdf*max_torque*cur_U/.065;
    totalF = (F*dr)+((Ext*dr')*dr);
    a = totalF/Rover_mass;
    v = v+a;
    Xc = x2;
    Yc = y2;
    U = min(1,max(-1,U));
    if cur_U ~= U
        if cur_U>U
            cur_U = max(U,cur_U-.25);
        else
            cur_U = min(U,cur_U+.25);
        end
    end

    % Original Vs is recorded before the random direction rotation.
    speeds(step+1) = norm(v);
    steps_completed = step;
    if old_dang<0
        dang = ((2*rand)-1.25)*delta_t;
    else
        dang = ((2*rand)-.75)*delta_t;
    end
    old_dang = dang;
    v = [cos(dang) -sin(dang) 0; ...
        sin(dang) cos(dang) 0; ...
        0 0 1]*v';
    v = v';
end

speeds = speeds(1:steps_completed+1);
result = struct('final_rms',NaN,'steady_rms',NaN, ...
    'settling_steps',max_steps,'oscillation',NaN, ...
    'failed',failed,'steps_completed',steps_completed, ...
    'velocity_history',speeds);
if failed || steps_completed ~= max_steps || any(~isfinite(speeds))
    result.failed = true;
    return;
end

% Professor's exact last-26-samples RMS formula (V(end-25:end)).
result.final_rms = sqrt(mean((speeds(end-25:end)-Tgt_speed).^2));
% Steps 101..200 correspond to speeds(102:201); exclude initial sample.
steady = speeds(floor(max_steps/2)+2:end);
result.steady_rms = sqrt(mean((steady-Tgt_speed).^2));
result.oscillation = mean(abs(diff(steady)));

% First step after which EVERY remaining measured speed is within 0.5 m/s.
within = abs(speeds(2:end)-Tgt_speed) <= 0.5;
last_bad = find(~within,1,'last');
if isempty(last_bad)
    result.settling_steps = 1;
elseif last_bad < max_steps
    result.settling_steps = last_bad+1;
else
    result.settling_steps = max_steps; % never settled within the horizon
end
end
