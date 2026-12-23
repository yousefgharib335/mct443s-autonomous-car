function recordVideo(task, outputFile, frameTimes)
%RECORDVIDEO Make a video of the last saved run of Task 1 or Task 2.
%   recordVideo(2)                 saves results/task2_matlab.mp4
%   recordVideo(2,'my video.mp4')  saves somewhere else
% Run runTask1 or runTask2 first. The car's motion, controller state and
% detections come from the saved run. The camera picture is drawn again from
% the saved positions, and so is the ultrasonic distance, without its noise.
% FRAMETIMES (optional) saves PNG stills at these times instead of a video.

    projectDir = fileparts(mfilename('fullpath'));
    addpath(projectDir, '-begin');
    parameters; %#ok<*NODEF> sets the light plot theme
    saved = load(fullfile(projectDir,'results',sprintf('task%d_results.mat',task)));
    log = saved.logData;
    p = saved.p;
    if nargin < 2 || isempty(outputFile)
        outputFile = fullfile(projectDir,'results',sprintf('task%d_matlab.mp4',task));
    end
    quiet = p;
    quiet.ultrasonicNoiseStd = 0;
    quiet.ultrasonicMissedRate = 0;

    frameRate = 15;
    runTime = log.time(end);
    times = [0:1/frameRate:runTime, runTime*ones(1,3*frameRate)]; % hold the end 3 s
    stills = nargin > 2;
    if stills, times = frameTimes; end

    dark = [0.17 0.19 0.20]; blue = [0.29 0.58 0.95]; orange = [0.95 0.62 0.18];
    fig = figure('Visible','off','Color',[0.90 0.92 0.96],'Units','pixels', ...
        'Position',[50 50 1280 720],'MenuBar','none','ToolBar','none');
    clean = onCleanup(@() close(fig));

    % ---- View from behind the car ----
    scene = axes(fig,'Units','normalized','Position',[0 0.18 1 0.82]);
    hold(scene,'on'); axis(scene,'off');
    set(scene,'DataAspectRatio',[1 1 1],'Projection','perspective','Clipping','off');
    if task == 1, tapes = [-0.2 0.2]; lanes = 0; else, tapes = [-0.4 0 0.4]; lanes = 1; end
    patch(scene,[-3 16 16 -3],[-5 -5 5 5],[0 0 0 0],[0.82 0.83 0.82],'EdgeColor','none');
    L = p.trackLength; w = p.tapeWidth/2;
    for y = tapes
        patch(scene,[0 L L 0],[y-w y-w y+w y+w],0.002*[1 1 1 1],'k','EdgeColor','none');
    end
    edge = max(tapes);
    patch(scene,[L L+0.03 L+0.03 L],[-edge -edge edge edge],0.002*[1 1 1 1], ...
        [0.25 0.65 0.30],'EdgeColor','none');
    if lanes
        for k = 1:size(p.obstacles,1)
            box3(scene,p.obstacles(k,1)+p.obstacleLength/2*[-1 1], ...
                p.obstacles(k,2)+p.obstacleWidth/2*[-1 1],[0 p.obstacleHeight],[0.85 0.66 0.30]);
        end
    end
    car = hgtransform('Parent',scene);
    half = p.vehicleLength/2;
    axleX = -0.062;
    body = hgtransform('Parent',car,'Matrix',makehgtform('translate',[axleX 0 p.r], ...
        'yrotate',p.bodyPitch,'translate',[-axleX 0 -p.r])); % leans about the rear axle
    box3(body,[-half half-0.03],[-0.095 0.095],[0.03 0.125],[0.36 0.39 0.42]);
    box3(body,[half-0.03 half],[-0.04 0.04],[0.075 0.105],[0.16 0.17 0.18]);
    box3(body,[half-0.055 half-0.02],[-0.035 0.035],[0.125 0.16],[0.16 0.17 0.18]);
    for sy = [-1 1]
        wheel(car,axleX,sy*(p.vehicleWidth/2-0.0135),p.r,0.027,[0.24 0.47 0.72]);
    end
    box3(car,p.casterX+[-0.012 0.012],[-0.012 0.012],[p.casterRadius 0.03],[0.55 0.57 0.60]);
    [bx,by,bz] = sphere(16);
    surface(p.casterX+p.casterRadius*bx,p.casterRadius*by,p.casterRadius*(1+bz), ...
        'Parent',car,'FaceColor',[0.80 0.82 0.85],'EdgeColor','none');

    % ---- The car from the side, to show the caster ----
    panel(fig,[0.010 0.470 0.170 0.180],dark);
    label(fig,[0.016 0.612 0.16 0.036],'Caster version, side view',12,'normal');
    side = axes(fig,'Units','normalized','Position',[0.016 0.480 0.158 0.130]);
    copyobj(car,side);
    line(side,[-0.19 0.19],[0 0],[0 0],'Color','w','LineWidth',1.5);
    view(side,0,0); axis(side,'off');
    set(side,'DataAspectRatio',[1 1 1],'XLim',[-0.19 0.19],'ZLim',[-0.005 0.175]);

    % ---- Camera picture ----
    panel(fig,[0.010 0.665 0.255 0.320],dark);
    label(fig,[0.016 0.945 0.24 0.036],'Car camera (simulated)',12,'normal');
    cameraAxes = axes(fig,'Units','normalized','Position',[0.0125 0.672 0.250 0.270]);
    picture = image(cameraAxes,repmat(uint8(220),p.cameraHeight,p.cameraWidth));
    colormap(cameraAxes,gray(256)); hold(cameraAxes,'on'); axis(cameraAxes,'off');
    set(cameraAxes,'YLim',[120 240]);
    centreMark = plot(cameraAxes,[1 1],[156 216],'Color',[0.90 0.20 0.20],'LineWidth',2);

    % ---- Live values ----
    panel(fig,[0.700 0.640 0.290 0.345],dark);
    titles = {'Task 1: lane following','Task 2: two lanes, obstacles'};
    useEkf = isfield(p,'poseEstimator') && strcmp(p.poseEstimator,'ekf');
    if useEkf, titles = {'Task 1: lane following, EKF','Task 2: two lanes, EKF'}; end
    label(fig,[0.708 0.935 0.28 0.042],titles{task},15,'bold');
    values = label(fig,[0.708 0.645 0.28 0.285],'',13,'normal');

    % ---- Map ----
    panel(fig,[0 0 1 0.18],dark);
    map = axes(fig,'Units','normalized','Position',[0.05 0.02 0.88 0.14]);
    hold(map,'on'); axis(map,'off');
    set(map,'XLim',[-0.1 L+0.1],'YLim',(edge+0.08)*[-1 1]);
    for y = tapes, plot(map,[0 L],[y y],'Color',[0.9 0.9 0.9],'LineWidth',1.5); end
    plot(map,[L L],edge*[-1.1 1.1],'Color',[0.5 0.85 0.5],'LineWidth',2);
    text(map,L+0.08,0,'10 m','Color','w','FontSize',12);
    if lanes
        plot(map,p.obstacles(:,1),p.obstacles(:,2),'s','MarkerSize',13, ...
            'MarkerFaceColor',orange,'MarkerEdgeColor','none');
    end
    path = plot(map,NaN,NaN,'Color',blue,'LineWidth',2);
    dot = plot(map,NaN,NaN,'o','MarkerSize',10,'MarkerFaceColor',blue,'MarkerEdgeColor','w');

    if ~stills
        video = VideoWriter(outputFile,'MPEG-4'); %#ok<TNMLP>
        video.FrameRate = frameRate;
        video.Quality = 90;
        open(video);
    end
    for n = 1:numel(times)
        i = max(2,min(numel(log.time), 1+round(times(n)/p.Ts))); % sample 1 has no readings yet
        pose = [log.x(i); log.y(i); log.yaw(i)];
        set(car,'Matrix',makehgtform('translate',[pose(1) pose(2) 0],'zrotate',pose(3)));
        ahead = [cos(pose(3)) sin(pose(3))];
        campos(scene,[pose(1:2)'-0.95*ahead, 0.62]);
        camtarget(scene,[pose(1:2)'+0.55*ahead, 0]);
        camup(scene,[0 0 1]);
        camva(scene,48);

        set(picture,'CData',cameraSensor(pose,p,task));
        if log.cameraFound(i)
            column = 1+(log.cameraError(i)+1)/2*(p.cameraWidth-1);
            set(centreMark,'XData',[column column],'Visible','on');
            seen = 'Camera: sees the lane';
        else
            set(centreMark,'Visible','off');
            seen = 'Camera: lane not seen';
        end
        lines = {sprintf('Time  %.1f s',log.time(i)), sprintf('Distance  %.2f m',pose(1)), ...
            sprintf('Speed  %.2f m/s',log.speed(i)), sprintf('Turning  %+.2f rad/s',log.omega(i))};
        if task == 1
            lines = [lines, {sprintf('From lane center  %.1f mm',1000*abs(pose(2))), seen}]; %#ok<AGROW>
        else
            if log.obstacleCount(i) == 0
                echo = [sensorName(p) ': no echo'];
            else
                found = obstacleDetection(obstacleSensor(pose,quiet),quiet);
                if isempty(found), echo = [sensorName(p) ': echo'];
                else, echo = sprintf('%s: %.2f m',sensorName(p),min(found(:,1))); end
            end
            state = strrep(log.stateLabel{i},'_',' ');
            if isempty(state), state = 'starting'; end
            state(1) = upper(state(1));
            lines = [lines, {echo, seen, state}]; %#ok<AGROW>
        end
        if useEkf
            lines = [lines(1:end-1), {sprintf('EKF sideways error  %.1f mm', ...
                1000*abs(log.estimateY(i)-pose(2)))}, lines(end)];
        end
        if ~stills && n > numel(times)-3*frameRate || times(n) >= runTime
            lines{end} = sprintf('Finished in %.1f s',runTime);
        end
        set(values,'String',lines);
        set(path,'XData',log.x(1:15:i),'YData',log.y(1:15:i));
        set(dot,'XData',pose(1),'YData',pose(2));
        drawnow;
        frame = getframe(fig).cdata;      % larger than 1280x720 on a scaled display
        frame = frame(1:min(end,2*floor(size(frame,2)*9/32)),1:2*floor(end/2),:);
        if stills
            [folder,name] = fileparts(outputFile);
            imwrite(frame,fullfile(folder,sprintf('%s_%03.0f.png',name,times(n))));
        else
            writeVideo(video,frame);
        end
    end
    if ~stills, close(video); end
    fprintf('Saved %s (%d x %d)\n',outputFile,size(frame,2),size(frame,1));
end

function name = sensorName(p)
    if strcmp(p.obstacleSensor,'ultrasonic'), name = 'Ultrasonic'; else, name = 'LiDAR'; end
end

function panel(fig,position,color)
    % An axes, because annotations are always drawn on top of the axes.
    axes(fig,'Units','normalized','Position',position,'Color',color, ...
        'XColor','none','YColor','none','XTick',[],'YTick',[]);
end

function h = label(fig,position,str,fontSize,weight)
    h = annotation(fig,'textbox',position,'String',str,'Color','w','EdgeColor','none', ...
        'FontSize',fontSize,'FontWeight',weight,'Interpreter','none','Margin',2, ...
        'VerticalAlignment','top');
end

function box3(parent,x,y,z,color)
    [X,Y,Z] = ndgrid(x,y,z);
    faces = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
    shade = [0.6; 1.0; 0.75; 0.75; 0.85; 0.7];
    patch('Parent',parent,'Vertices',[X(:) Y(:) Z(:)],'Faces',faces, ...
        'FaceVertexCData',shade*color,'FaceColor','flat','EdgeColor','none');
end

function wheel(parent,x,y,radius,width,color)
    a = linspace(0,2*pi,25);
    X = x+radius*cos([a;a]); Z = radius+radius*sin([a;a]);
    Y = y+width/2*[-ones(size(a)); ones(size(a))];
    surface(X,Y,Z,'Parent',parent,'FaceColor',0.8*color,'EdgeColor','none');
    for side = 1:2
        patch('Parent',parent,'XData',X(side,:),'YData',Y(side,:),'ZData',Z(side,:), ...
            'FaceColor',color,'EdgeColor','none');
    end
end
