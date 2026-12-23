function createTrack(task, p)
%CREATETRACK Draw the 10 m course for Task 1 or Task 2.

    figure('Color','w','Name',sprintf('Task %d - Track', task));
    hold on; grid on; axis equal;
    xlabel('X position (m)'); ylabel('Y position (m)');

    if task == 1
        lanes = [-0.2 0.2];
        title('Task 1 - Lane Following');
        ylim([-0.45 0.45]);
    elseif task == 2
        lanes = [-0.4 0 0.4];
        title('Task 2 - Obstacle Avoidance with Lane Switching');
        ylim([-0.65 0.65]);
        for i = 1:size(p.obstacles,1)
            x = p.obstacles(i,1);
            y = p.obstacles(i,2);
            rectangle('Position', [x-p.obstacleLength/2, y-p.obstacleWidth/2, ...
                p.obstacleLength, p.obstacleWidth], ...
                'FaceColor',[0.80 0.30 0.20], 'EdgeColor','k');
            text(x, y+0.15, sprintf('Obstacle %d', i), ...
                'HorizontalAlignment','center','FontSize',8);
        end
    else
        error('task must be 1 or 2.');
    end

    for y = lanes
        plot([0 p.trackLength],[y y],'k','LineWidth',2.2);
    end
    xlim([-0.3 p.trackLength+0.3]);
    hold off;
end
