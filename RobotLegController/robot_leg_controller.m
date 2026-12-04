function robot_leg_controller(cfg)
%ROBOT_LEG_CONTROLLER Plot the leg, generate a path and follow it.
    % Add the shared servo functions only while this app is open.
    helperDir = fullfile(fileparts(mfilename('fullpath')), 'servo_helpers');
    helperPathAdded = ~any(strcmpi(strsplit(path, pathsep), helperDir));
    if helperPathAdded
        addpath(helperDir);
        helperPathCleanup = onCleanup(@() rmpath(helperDir)); %#ok<NASGU>
    end
    if nargin == 0
        cfg = leg_config();
    end
    leg_validate_config(cfg);

    % Show the starting pose's DH rows in the Command Window.
    [~, ~, dh] = leg_fk(cfg.initialDeg, cfg);
    fprintf('DH table [a(mm), alpha(rad), d(mm), theta(rad)]:\n');
    disp(dh);

    sampleCount = max(3, ceil(cfg.cycleSec/cfg.intervalSec));
    if sampleCount > 100000
        error('leg:PlanSize', 'Reduce cycle duration or increase command interval.');
    end
    % Include the first point again at the end so the plotted path closes.
    phase = linspace(0, 1, sampleCount + 1)';
    pathNames = {'Circle','Horizontal line','Vertical line','Semicircle','Triangle'};
    points = [];
    qCommand = cfg.initialDeg;
    running = false;
    closing = false;
    srv = [];

    fig = figure('Name','Robot leg: steps 0-2','NumberTitle','off', ...
        'Position',[100 120 900 600],'CloseRequestFcn',@closeApp);
    ax = axes('Parent',fig,'Position',[0.07 0.12 0.60 0.80]);
    hold(ax,'on');
    grid(ax,'on');
    axis(ax,'equal');
    reach = cfg.thighMm + cfg.shankMm + 20;
    axis(ax,[-reach reach -reach reach]);
    xlabel(ax,'X (mm)');
    ylabel(ax,'Y (mm)');
    plot(ax,[-reach reach],[0 0],':','Color',[0.75 0.75 0.75], ...
        'HandleVisibility','off');
    plot(ax,[0 0],[-reach reach],':','Color',[0.75 0.75 0.75], ...
        'HandleVisibility','off');
    pathLine = plot(ax,NaN,NaN,'k--','LineWidth',1.2);
    thighLine = plot(ax,NaN,NaN,'-','Color',[0.8 0.25 0.1],'LineWidth',6);
    shankLine = plot(ax,NaN,NaN,'-','Color',[0.15 0.6 0.25],'LineWidth',5);
    joints = plot(ax,NaN,NaN,'ko','MarkerFaceColor','w','MarkerSize',8);
    targetDot = plot(ax,NaN,NaN,'rx','LineWidth',2,'MarkerSize',10);
    legend(ax,[pathLine thighLine shankLine targetDot], ...
        {'Path','Thigh','Shank','Target'},'Location','northoutside');
    title(ax,'Robot pose');

    uicontrol(fig,'Style','text','Units','normalized', ...
        'Position',[0.72 0.87 0.23 0.06],'String','Step 1: Choose a path');
    pathMenu = uicontrol(fig,'Style','popupmenu','Units','normalized', ...
        'Position',[0.72 0.82 0.23 0.06],'String',pathNames, ...
        'Callback',@pathChanged);
    generateButton = uicontrol(fig,'Style','pushbutton','Units','normalized', ...
        'Position',[0.72 0.70 0.23 0.08],'String','Generate points', ...
        'Callback',@generatePath);
    followButton = uicontrol(fig,'Style','pushbutton','Units','normalized', ...
        'Position',[0.72 0.59 0.23 0.08],'String','Step 2: Follow path', ...
        'Callback',@followPath);
    stopButton = uicontrol(fig,'Style','pushbutton','Units','normalized', ...
        'Position',[0.72 0.48 0.23 0.08],'String','Stop / release', ...
        'BackgroundColor',[1 0.65 0.6],'Enable','off','Callback',@stopPath);
    angleDisplay = uicontrol(fig,'Style','text','Units','normalized', ...
        'Position',[0.72 0.34 0.23 0.12], ...
        'String','Joint angles (commanded)','FontSize',12,'FontWeight','bold', ...
        'HorizontalAlignment','left');
    modeText = 'Animation only. Enable hardware in leg_config.m to send servo commands.';
    if cfg.hardwareEnabled
        modeText = sprintf('Animation + servos on %s',cfg.port);
    end
    uicontrol(fig,'Style','text','Units','normalized', ...
        'Position',[0.72 0.24 0.23 0.08],'String',modeText, ...
        'HorizontalAlignment','left');
    status = uicontrol(fig,'Style','text','Units','normalized', ...
        'Position',[0.72 0.08 0.23 0.14],'String', ...
        'Step 0: Robot drawn. DH values are in the Command Window.', ...
        'HorizontalAlignment','left');

    drawRobot([]);

    function pathChanged(~,~)
        points = [];
        set(pathLine,'XData',NaN,'YData',NaN);
        set(targetDot,'XData',NaN,'YData',NaN);
        set(status,'String','Choose Generate points to create the new path.');
    end

    function generatePath(~,~)
        selected = pathNames{get(pathMenu,'Value')};
        % Each path shape has its own point generator.
        switch selected
            case 'Circle'
                points = leg_circle(phase,cfg,cfg.arcDirection);
            case 'Horizontal line'
                points = leg_straight_line_horizontal(phase,cfg);
            case 'Vertical line'
                points = leg_straight_line_vertical(phase,cfg);
            case 'Semicircle'
                points = leg_semicircle(phase,cfg,cfg.arcDirection);
            case 'Triangle'
                points = leg_triangle(phase,cfg);
        end
        set(pathLine,'XData',points(:,1),'YData',points(:,2));
        set(targetDot,'XData',NaN,'YData',NaN);
        set(status,'String',sprintf('Step 1 complete: %d points generated.', ...
            size(points,1)));
    end

    function followPath(~,~)
        if running
            return;
        end
        if isempty(points)
            errordlg('Generate a path before following it.','No path');
            return;
        end
        try
            % Solve and check the whole path before connecting or moving.
            plan = leg_plan(points,cfg,qCommand);
            if cfg.hardwareEnabled
                % The controller has no sensor for the servos' actual positions.
                answer = questdlg([ ...
                    'Support the leg and clear its movement area. ' ...
                    'The first move may jump to match its unknown position. ' ...
                    'Confirm calibration and continue?'], ...
                    'Confirm movement','Continue','Cancel','Cancel');
                if ~strcmp(answer,'Continue')
                    return;
                end
            end

            running = true;
            set([pathMenu generateButton followButton],'Enable','off');
            set(stopButton,'Enable','on');
            cleanup = onCleanup(@finishRun);
            set(status,'String','Following path. Press Stop / release to finish.');

            if cfg.hardwareEnabled
                srv = servo_connect(cfg.port,cfg.baud,cfg.serialTimeoutSec);
                srv = servo_stop(srv);
            end

            qState = qCommand;
            while running && isgraphics(fig)
                for k = 1:size(plan.qDeg,1)
                    if ~running || ~isgraphics(fig)
                        break;
                    end
                    tick = tic;
                    [nextState,pulses,nextQ] = leg_step( ...
                        qState,plan.qDeg(k,:),cfg.intervalSec,cfg);
                    if cfg.hardwareEnabled
                        servo_send_raw(srv,pulses);
                    end
                    qState = nextState;
                    qCommand = nextQ;
                    drawRobot(points(k,:));
                    drawnow;
                    % Allow time for the configured command interval.
                    pause(max(0,cfg.intervalSec-toc(tick)));
                end
            end
            clear cleanup;
        catch exception
            if exist('cleanup','var')
                clear cleanup;
            elseif running
                finishRun();
            end
            if isgraphics(status)
                set(status,'String',['Error: ' exception.message]);
            end
            warning('leg:RunFailed','%s', ...
                getReport(exception,'basic','hyperlinks','off'));
            if ~closing
                errordlg(exception.message,'Robot leg');
            end
        end
    end

    function drawRobot(target)
        [foot,knee] = leg_fk(qCommand,cfg);
        set(thighLine,'XData',[0 knee(1)],'YData',[0 knee(2)]);
        set(shankLine,'XData',[knee(1) foot(1)],'YData',[knee(2) foot(2)]);
        set(joints,'XData',[0 knee(1) foot(1)],'YData',[0 knee(2) foot(2)]);
        if isempty(target)
            set(targetDot,'XData',NaN,'YData',NaN);
        else
            set(targetDot,'XData',target(1),'YData',target(2));
        end
        set(angleDisplay,'String',sprintf( ...
            'Joint angles (commanded)\nHip: %.1f deg\nKnee: %.1f deg',qCommand));
    end

    function stopPath(~,~)
        running = false;
        if isgraphics(status)
            set(status,'String','Stopping and releasing the servos...');
        end
    end

    function finishRun()
        running = false;
        if ~isempty(srv)
            % Attempt STOP before disconnecting, even after an error.
            try
                srv = servo_stop(srv);
            catch exception
                warning('leg:StopFailed','STOP failed: %s',exception.message);
                if isgraphics(status)
                    set(status,'String',['STOP failed: ' exception.message]);
                end
            end
            try
                servo_disconnect(srv);
            catch exception
                warning('leg:DisconnectFailed','Disconnect failed: %s',exception.message);
            end
            srv = [];
        end
        if closing
            if isgraphics(fig)
                delete(fig);
            end
        elseif isgraphics(fig)
            set([pathMenu generateButton followButton],'Enable','on');
            set(stopButton,'Enable','off');
            set(status,'String','Stopped. Generate or follow another path.');
        end
    end

    function closeApp(~,~)
        closing = true;
        if running
            % Let the run cleanup release the servos before closing the figure.
            running = false;
        elseif isgraphics(fig)
            delete(fig);
        end
    end
end
