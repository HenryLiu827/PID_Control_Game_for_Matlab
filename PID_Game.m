clc; clear; close all;

%% Main function
% run the game, level selection, preview, and simulation

level = input('Choose level (1-6): ');
[segments, blocks, p, levelName] = makeLevel(level);

T = segments(end,2);         % Total simulation time from last segment end time.
N = round(T/p.dt);           % Total number of simulation steps.

previewLevel(segments, blocks, p, levelName);

a = inputdlg({'Kp','Ki','Kd'}, ['PID for ' levelName], [1 30], {'1.2','0.05','2.0'});
if isempty(a), return; end

Kp = str2double(a{1});
Ki = str2double(a{2});
Kd = str2double(a{3});

if any(isnan([Kp Ki Kd]))
    error('Kp, Ki, Kd must be numeric');
end

y = 0;          % Current height.
v = 0;          % Current vertical velocity.
ie = 0;         % Integral of tracking error.

fig = figure('Color','w','Name',['PID Game - ' levelName],'NumberTitle','off');

ax = axes(fig);
hold(ax,'on'); grid(ax,'on');
xlabel('Time'); ylabel('Height');
title(['Automatic PID Control - ' levelName]);

% Draw target height line for each time segment.
for i = 1:size(segments,1)
    plot([segments(i,1) segments(i,2)], [segments(i,3) segments(i,3)], ...
        'r--', 'LineWidth', 1.5);
end

% Draw forbidden obstacle region for each block.
for i = 1:size(blocks,1)
    patch([blocks(i,1) blocks(i,2) blocks(i,2) blocks(i,1)], ...
          [blocks(i,3) blocks(i,3) blocks(i,4) blocks(i,4)], ...
          [0.45 0.45 0.45], 'EdgeColor','none', 'FaceAlpha',0.55);
end

h_traj = plot(nan, nan, 'b-', 'LineWidth', 1.6);
h_pt   = plot(0, 0, 'bo', 'MarkerFaceColor', 'b');
h_txt  = text(0, 0, '');

t_data = nan(1,N);
y_data = nan(1,N);

ylim([0 p.y_max]);
xlim([0 p.win]);

%% Main simulation loop
% update system state, check failure, and refresh plot.

for k = 1:N
    if ~ishandle(fig), break; end

    t = k * p.dt;
    target = getTarget(t, segments);

    ie = ie + (target - y) * p.dt;
    u = Kp*(target - y) + Ki*ie - Kd*v;
    u = max(p.u_min, min(p.u_max, u));

    v = v + (u - p.g + p.noise_sigma * randn) * p.dt;
    y = y + v * p.dt;

    if y < 0      % hit the ground, reset variables
        y = 0;
        v = 0;
        ie = 0;
    end

% Fail if drone exceeds upper height limit.
    if y > p.y_max
        title(['FAIL: too high - ' levelName]);
        break;
    end
    
% Fail if drone enters any obstacle block.
    if hitBlock(t, y, blocks)
        title(['FAIL: hit block - ' levelName]);
        break;
    end

    t_data(k) = t;         % Save current time.
    y_data(k) = y;         % Save current height.

    set(h_traj, 'XData', t_data(1:k), 'YData', y_data(1:k));
    set(h_pt, 'XData', t, 'YData', y);

    trigger_x = 0.7 * p.win;           % Start scrolling 
    if t <= trigger_x
        xlim([0 p.win]);
    else
        xlim([t - trigger_x, t - trigger_x + p.win]);
    end

    xl = xlim(ax);
    yl = ylim(ax);
    set(h_txt, 'Position', [xl(1)+0.02*(xl(2)-xl(1)), yl(1)+0.94*(yl(2)-yl(1)), 0], ...
        'String', sprintf('%s | Target %.1f | y %.2f | u %.2f', levelName, target, y, u));
 
% Win if simulation reaches the end without failure.
    if k == N
        title(['WIN - ' levelName]);
    end

    drawnow
    pause(p.delay)
end

%% Functions

% Create level-specific target segments, obstacle blocks, and simulation parameters.
function [segments, blocks, p, levelName] = makeLevel(level)
p.dt = 0.02;
p.g = 9.81;
p.u_min = 0;
p.u_max = 20;
p.y_max = 75;
p.noise_sigma = 0.18;
p.win = 12;
p.delay = 0.001;

% Level designer
switch level
    case 1
        levelName = 'Level 1 - Basic Hold';
        segments = [
            0    10   30
            10   60   20
        ];
        
        blocks = [
            %5   10    0   24
            %15  20   25   60
            
        ];
        
    case 2
        levelName = 'Level 2 - Test P';
        segments = [
            0    10   30
            10   20   10
            20   30   50
        ];
        blocks = [
            3   10   0   26
            13  20   14  75
            23  30   0   45
        ];

    case 3
        levelName = 'Level 3 - Test D';
        segments = [
            0    8    15
            8    16   30
            16   24   20
            24   32   25
            32   40   10
        ];
        blocks = [
            0    8    18   75
            8    16   33   75
            16   24   0    17
            24   32   28   75
            32   40   0    7
        ];

    case 4
        levelName = 'Level 4 - Test I';
        segments = [
            0    12   15
            12   24   22
            24   35   22
        ];
        blocks = [
            25   31    0   21.2
            25   31   22.8 60
        ];
        p.noise_sigma = 0.22;
   
    case 5
        levelName = 'Level 5 - Combined Control I';
        segments = [
            0   10   16
            10  20   32
            20  30   18
            30  42   24
        ];
        blocks = [
            12   16   36   60   
            22   26    0   14   
            34   37    0   23.0 
            34   37   25.0 60   
        ];
        p.noise_sigma = 0.24;

    case 6
        levelName = 'Level 6 - Combined Control II';
        segments = [
            0    8   15
            8   16   30
            16  24   12
            24  34   26
            34  46   22
            46  56   22
        ];
        blocks = [
            9.5   13.5   34   60   
            17.5  21.5    0    9   
            27.0  31.0   30   60   
            40.0  43.0    0   21.1 
            40.0  43.0   22.9 60   
            48.0  51.0    0   21.3 
            48.0  51.0   22.7 60   
        ];
        p.noise_sigma = 0.28;


    otherwise
        error('Level must be 1-6.');
end
end

% Return the current target height based on the current simulation time.
function target = getTarget(t, segments)
for i = 1:size(segments,1)
    if t >= segments(i,1) && t < segments(i,2)
        target = segments(i,3);
        return
    end
end
target = segments(end,3);
end

% Check whether the drone is inside any forbidden obstacle block.
function tf = hitBlock(t, y, blocks)
tf = false;
for i = 1:size(blocks,1)
    if t >= blocks(i,1) && t <= blocks(i,2) && y >= blocks(i,3) && y <= blocks(i,4)
        tf = true;
        return
    end
end
end

% Show a preview map of the current level before the user enters PID gains.
function previewLevel(segments, blocks, p, levelName)
fig = figure('Color','w', ...
    'Name',['Preview - ' levelName], ...
    'NumberTitle','off');

ax = axes(fig);
hold(ax,'on');
grid(ax,'on');
xlabel('Time');
ylabel('Height');
title(['Preview: ' levelName]);

% draw target lines
for i = 1:size(segments,1)
    plot([segments(i,1) segments(i,2)], [segments(i,3) segments(i,3)], ...
        'r--', 'LineWidth', 1.8);
end

% draw blocks
for i = 1:size(blocks,1)
    patch([blocks(i,1) blocks(i,2) blocks(i,2) blocks(i,1)], ...
          [blocks(i,3) blocks(i,3) blocks(i,4) blocks(i,4)], ...
          [0.45 0.45 0.45], ...
          'EdgeColor','none', 'FaceAlpha',0.55);
end

xlim([0 segments(end,2)]);
ylim([0 p.y_max]);

text(0.02*segments(end,2), 0.95*p.y_max, ...
    'Press any key to continue', ...
    'FontSize', 11, 'FontWeight', 'bold');

waitforbuttonpress;
if ishandle(fig)
    close(fig);
end
end