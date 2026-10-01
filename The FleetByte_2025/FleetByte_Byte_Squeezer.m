%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% CSC C85 - Fundamentals of Robotics and Automated Systems
% UTSC - Fall 2021
%
% Starter code (c) F. Estrada, August 2021
%
% Sensors and Signal Processing
%
%  You may have heard there are all kinds of plans to
% send humans to Mars. Eventually, some think we may
% establish long-term habitats on the martian surface
% occupied for long periods by 'martians'.
%
%  One of the challenges of maintaining a long term
% presence on Mars is that martian gravity is much
% weaker than Earth's, and though it's still much
% better than long-term living in space, martian
% explorers would need to keep a serious exercise
% program in order to prevent physical deterioration.
%
%  To help with this task, we've developed the
% FleetByte(tm). A device worn on a person's wrist
% that keeps track of their exercise. It's similar to
% devices you may be familiar with (or indeed which
% you may be wearing). Our goal here is to design
% the sensor and signal processing software that
% will convert the raw measurements provided by
% sensors in the device into accurate estimates
% of what the human wearing it is doing.
%
% Your task is to:
%
% a) Understand the different sensors available,
%    the values they report, and their noise profile.
% b) Implement suitable noise reduction and estimation
%    routines so as to obtain estimates of state variables
%    that are as close as possible to their actual values.
% c) Apply the ideas we discussed in lecture: Noise
%    filtering, consistency, and information redundancy
%    in order to obtain good estimates for state variables.
%
% [xyzRMS,velRMS,angRMS,hrRMS]=FleetByte(secs, map, deb)
%
%   secs - number of (virtual) seconds to run the simulation for.
%          Each call to Sim1() returns sensor readings for 1 sec,
%          so this is in effect the numbe or rounds of simulation
%          you want.
%
%   map - Select map (1 or 2), each is a crop from the global Mars
%         elevation map from NASA - image in public domain. Note
%         that motion on the map is *not to scale*, the map corrsponds
%         to a huge area on Mars, and I want to show motion on this
%         map. So we will pretend it corresponds to an area roughly
%         .5 x .5 Km in size.
%
%  deb - If set to 1, this script will plot the returned hearrate
%          sensor output (so you can see what it looks like and think
%          about how to get a heartrate out of it), and print out
%          the sensor readings returned by Sim1(). You can add your
%          own debug/testing output as well.
%
% - delta_t - maximum change in rover direction per unit of time, in radians
%
% Return values:
%
% xyzRMS - The RMS error for position estimates obtained over the spevified number of frames in meters
% velRMS - The RMS error for velocity estimates (Km/h)
% angRMS - The RMS error for running direction estimates (in radians)
% hrRMS - The RMS error in heartrate estimates, in BPM.
%
%  On Board Sensors:
%
%  MPS - Martian Positioning System - reports 3D position anywhere on Mars
%        to within a small displacement from actual location. Like its
%        Earthly cousin, MPS has an expected location error. For
%        a typical wearable device, on Earth, location error is
%        within 5m of the actual location
%        (https://www.gps.gov/systems/gps/performance/accuracy/)
%        Our FleetByte has a similar receiver, but due to the lower
%        density of Martian atmosphere, distortion due to armospheric
%        effects is lower. Under open sky this means a typical location
%        accuracy of less than 1.5m.
%
%        Note: On Mars we don't have to worry about buildings. On Earth things
%          are more difficult since buildings reflect GPS signals leading
%          to increased error in position estimates.
%
%  Heart Rate Sensor (HRS) - This one is interesting. Modern wearable
%        HR monitors typically use light reflection from
%        arterial blood to determine the heart rate - the
%        pulsing blood creates a periodic waveform in the
%        reflected light. Issues with noise, low signal-to-noise
%        ratio, and effects due to skin colour, thickness, and
%        even ambient light combine to produce a fairly noisy
%        signal. The HR sensor will return an array consisting
%        of the signal measured over the last 10 seconds, from
%        which you will estimate the actual heartrate.
%        If you're very curious, this manufacturer has a
%        very thorough description of how their sensor works and
%        the different technical issues involved in computing a
%        heartrate from it ** YOU ARE NOT EXPECTED TO READ
%        THROUGH AND IMPLEMENT THIS, IT'S THERE IN CASE YOU
%        WANT TO LEARN MORE **
%        https://www.maximintegrated.com/en/products/interface/sensor-interface/MAX30102.html#product-details
%
%  Rate gyro (RG) - A fairly standard rate gyro, returns the measured
%              change in angle for the direction of motion (i.e.
%              tells you by how many radians this direction changed
%              in between readings).
%
%              Somewhat noisy, but this assuming the user doesn't
%              move their arms in weird directions while running
%              it won't be affected by periodic arm motions.
%
%  ** The simulation returns to you the values measured by each
%  ** of these sensors at 1 second intervals. It's up to you to
%  ** decide how best to use/combine/denoise/filter/manipulate
%  ** the sensor readings to produce a good estimate of the actual
%  ** values of the relevant variables (which are also returned
%  ** by the simulation for the purpose of evaluating your
%  ** estimates' accuracy - needless to say, you can't use these
%  ** in any way, shape, or form, to accompish your task.
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

function [xyzRMS,velRMS,angRMS,hrRMS]=FleetByte(secs, map, deb)

%pkg load image;             %%% Comment this out for MATLAB

close all;
%%%%%%%%%% YOU CAN ADD ANY VARIABLES YOU MAY NEED BETWEEN THIS LINE... %%%%%%%%%%%%%%%%%
mps_history = [];
change_history = [];
velocity_history = [];

previous_estimate_xyz = [];
previous_direction = [];
previous_Rg = [];
previous_hr = [];


%%%%%%%%%% ... AND THIS LINE %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

idx=1;
while(idx<=secs)               %% Main simulation loop

    [MPS,HRS,Rg]=Sim1(map);       % Simulates 1-second of running and returns the sensor readings

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % TO DO:
    %  Sim1() returns noisy readings for global position (x,y,z), a heart-rate
    %    sensor signal array for the last 10 seconds, and a value for the rate
    %    gyro (the amount of rotation in radians by which the running direction
    %    changed over the last second).
    %
    %    In the space below, write code to:
    %
    %    - Estimate as closely as possible the actual 3D position of the jogger
    %
    %    - Compute the current hear-rate (this will require some thought, make
    %      sure to look closely at the plot of HRS, and think of ways in which
    %      you can determine the heart rate from this). Remember the data
    %      in the plot corresponds to the last 10 seconds. And, just FYI, it's
    %      based on what the actual data returned from a typical wrist-worn
    %      heart rate monitor returns. So it's fairly realistic in terms of what
    %      you'd need to process if you were actually implementing a FleetByte
    %
    %    - Estimate the running direction (huh? but the rate gyro only returns
    %      the change in angle over the last second! we don't know the initial
    %      running direction right?) - well, you don't, but you can figure it
    %      out :) - that's part of the exercise.
    %      * REFERENCE: - given a direction vector, if you want to apply a
    %         rotation by a particular angle to this vector, you simply
    %         multiply the vector by the corresponding rotation matrix:
    %
    %            d1=R*d;
    %
    %         Where d is the input direction vector (a unit-length, column
    %         vector with 2 components). R is the rotation matrix for
    %         the amount of rotation you want:
    %
    %           R=[cos(theta) -sin(theta)
    %              sin(theta) cos(theta)];
    %
    %         'theta' is in radians. Finally, d1 is the resulting direction vector.
    %
    %    - Estimate the running speed in Km/h - This is *not* returned by any
    %      of the sensor readings, so you have to estimate it (carefully).
    %
    %    Goal: To get the estimates as close as possible to the real value for
    %          the relevant quantities above. The last part of the script calls
    %          the imulation code to plot the real values against your estimares
    %          so you can see how well you're doing. In particular, you want the
    %          RMS of each measurement to be as close to 0 as possible.
    %          RMS is a common measure of error, and corresponds to the square
    %          root of the average squared error between a measurement and the
    %          corresponding estimate, taken over time.
    %
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

    mps_history(end+1,:) = MPS;

    if size(mps_history, 1) >= 2
        position_change = mps_history(end,:) - mps_history(end-1,:);
        change_history(end+1,:) = position_change;
    end

    xyz_filter_window = 3;

    if size(change_history, 1) >= xyz_filter_window
        filtered_change = mean(change_history(end-xyz_filter_window+1:end,:), 1);
    elseif size(change_history, 1) >= 1
        filtered_change = mean(change_history, 1);
    else
        filtered_change = [0 0 0];
    end

    if isempty(previous_estimate_xyz)
        alg_predicted_xyz = MPS;
    else
        alg_predicted_xyz = previous_estimate_xyz + filtered_change;
    end

    xyz_belief_rate = 0.9;

    xyz = (1 - xyz_belief_rate) * MPS ...
        + xyz_belief_rate * alg_predicted_xyz;

    xyz = max(xyz, 0);

    if isempty(previous_estimate_xyz)
        di = [0 1];

    else

        dx = xyz(1) - previous_estimate_xyz(1);
        dy = xyz(2) - previous_estimate_xyz(2);

        position_direction = [dx; dy];

        if norm(position_direction) > 0
            position_direction = position_direction / norm(position_direction);

            if isempty(previous_direction)
                direction = position_direction;

            elseif isempty(previous_Rg)
                direction = position_direction;

            else
                R = [cos(previous_Rg) -sin(previous_Rg);
                    sin(previous_Rg)  cos(previous_Rg)];

                gyro_direction = R * previous_direction;

                direction_belief_rate = 0.5;
                direction = (1 - direction_belief_rate) * position_direction + direction_belief_rate * gyro_direction;

                direction = direction / norm(direction);
            end

            previous_direction = direction;

            di = direction';

        else
            if isempty(previous_direction)
                di = [0 1];
            else
                di = previous_direction';
            end
        end
    end

    previous_Rg = Rg;

    if isempty(previous_estimate_xyz)
        vel = 0;

    else
        velocity_position_change = xyz - previous_estimate_xyz;
        position_velocity = norm(velocity_position_change(1:2)) * 3.6;

        direction_velocity = abs(dot(velocity_position_change(1:2), di)) * 3.6;

        velocity_belief_rate = 0.3;
        current_velocity = (1 - velocity_belief_rate) * position_velocity + velocity_belief_rate * direction_velocity;

        velocity_history(end+1) = current_velocity;

        velocity_filter_window = 5;
        if length(velocity_history) >= velocity_filter_window
            vel = mean(velocity_history(end-velocity_filter_window+1:end));
        else
            vel = mean(velocity_history);
        end
    end

    previous_estimate_xyz = xyz;

    total_samples = length(HRS);

    signal_duration = 10;
    sample_rate = total_samples / signal_duration;

    recent_duration = 5;
    recent_samples = round(sample_rate * recent_duration);

    HRS_recent = HRS(end-recent_samples+1:end);

    hrs_centered = HRS_recent - mean(HRS_recent);

    fft_samples = length(hrs_centered);
    hrs_dft = fft(hrs_centered);
    hrs_magnitude = abs(hrs_dft);

    max_frequency = sample_rate / 2;
    frequencies = 0:(sample_rate / fft_samples):max_frequency;

    hrs_magnitude = hrs_magnitude(1:length(frequencies));
    hrs_magnitude = hrs_magnitude(:)';

    magnitude_score = hrs_magnitude / max(hrs_magnitude);

    peak_indices = [];

    for k = 2:length(hrs_magnitude)-1
        if hrs_magnitude(k) > hrs_magnitude(k-1) && ...
                hrs_magnitude(k) > hrs_magnitude(k+1)

            peak_indices(end+1) = k;
        end
    end

    if isempty(previous_hr)
        combined_score = magnitude_score;
    else
        previous_frequency = previous_hr / 60;

        frequency_distance = abs(frequencies - previous_frequency);

        sigma = 1.0;
        history_score = exp(-(frequency_distance.^2) / (2 * sigma^2));

        hr_belief_rate = 0.3;

        combined_score = (1 - hr_belief_rate) * magnitude_score + hr_belief_rate * history_score;
    end

    if isempty(peak_indices)
        [~, best_idx] = max(combined_score);

    else
        [~, relative_idx] = max(combined_score(peak_indices));

        best_idx = peak_indices(relative_idx);

    end

    heart_frequency = frequencies(best_idx);
    hr = heart_frequency * 60;

    previous_hr = hr;

    if (deb==1)
        figure(5);clf;plot(HRS);
        fprintf(2,'****** For this frame: *******\n');
        fprintf(2,'MPS=[%f %f %f]\n',MPS(1),MPS(2),MPS(3));
        fprintf(2,'Rate gyro=%f\n',Rg);
        fprintf(2,'---> Press [ENTER] on the Matlab/Octave terminal to continue...\n');
        drawnow;
        pause;
    end;

    %%% SOLUTION:

    %%%%%%%%%%%%%%%%%%  DO NOT CHANGE ANY CODE BELOW THIS LINE %%%%%%%%%%%%%%%%%%%%%
    % Let's use the simulation script to plot your estimates against the real values
    % of the quantities of interest and obtain error measures - notice we ignore the
    % returned XYZ, HRSt, and Rg values since they're the same we got above.
    [t1,t2,t3,xyzRMS,velRMS,angRMS,hrRMS]=Sim1(map, xyz,hr,di,vel);
    idx=idx+1;
end;

%%%%% Interesting links you may want to browse - I used these while designing this exercise.
% https://www.rohm.com/electronics-basics/sensor/pulse-sensor
% https://valencell.com/blog/optical-heart-rate-monitoring-what-you-need-to-know/
% https://www.maximintegrated.com/en/products/interface/sensor-interface/MAX30102.html#product-details
