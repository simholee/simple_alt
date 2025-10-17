% -------------------------------------------------------------------------
% Example of interepreting the result file.
% -------------------------------------------------------------------------
clear;
clc;
close all;

configStr = "20_60/";
% convert the results file to (6x1) vector pose estimates
for mapNum = 0:10
    
    mapNumStr = sprintf("%02d", mapNum);
    
    % Add MapNum into these file directories
    filePathPgo = "../../outputs/scSectorRing/" + configStr + mapNumStr + "_pgo_poses.txt";
    filePathGt = "../../../KITTI_gt/" + mapNumStr + ".txt";
    loopsPath = "../../outputs/scSectorRing/" + configStr + mapNumStr + "_loops.txt";
    loops = readmatrix(loopsPath);

    gtPath = readmatrix(filePathGt);
    groundTruthCoords = zeros(length(gtPath),6);

    for i = 1:length(gtPath)
        groundTruthCoords(i,:) = hom2rpyxyz([gtPath(i,1:4);
                                         gtPath(i,5:8);
                                         gtPath(i,9:12);
                                         0 0 0 1]);
    end
    
    pgoPath = readmatrix(filePathPgo);
    poseEstimates = zeros(length(pgoPath),6);

    for i = 1:length(pgoPath)
        poseEstimates(i,:) = hom2rpyxyz([pgoPath(i,1:4);
                                         pgoPath(i,5:8);
                                         pgoPath(i,9:12);
                                         0 0 0 1]);
    end
    incArray = 1:length(pgoPath);
    incArray = incArray * 0.1;
    poseEstimates(:,6) = incArray;

    figure;
    hold on;
    box on;
    axis equal;
    grid on;
    plot3(poseEstimates(:,4),poseEstimates(:,5),poseEstimates(:,6),'.b');

    for row = 1:size(loops,1)
        pose1 = poseEstimates(loops(row,1), 4:6);
        pose2 = poseEstimates(loops(row,2), 4:6);
        poses = [pose1; pose2];

        gtPose1 = groundTruthCoords(loops(row,1), 4:6);
        gtPose2 = groundTruthCoords(loops(row,2), 4:6);
        gtDist = norm(gtPose1 - gtPose2);
        
        if gtDist < 5
            line(poses(:,1), poses(:,2), poses(:,3), 'Color', 'green');
        else
            line(poses(:,1), poses(:,2), poses(:,3), 'Color', 'red');
        end


    end
    
    % plot the result
    
    labelFontSize = 20;
    xlabel('$X $ [m]','Interpreter','latex','FontSize',labelFontSize);
    ylabel('$Y $ [m]','Interpreter','latex','FontSize',labelFontSize);
    zlabel('$Z $ [m]','Interpreter','latex','FontSize',labelFontSize);
    set(gca,'TickLabelInterpreter','latex','FontSize',labelFontSize);
    view(45,20)
    
    % outputFileLoc = "xxx"; % Edit This
    % saveas(gcf, outputFileLoc + mapNumStr + '.png');

end

% -------------------------------------------------------------------------
% Helper functions.
% -------------------------------------------------------------------------
function rpyxyz = hom2rpyxyz(T)
% helper function for converting a (4x4) homogenous matrix to 
% a 6x1 (roll[rad],pitch[rad],yaw[rad],x[m],y[m],z[m]) vector.
    rot = T(1:3,1:3);
    roll = atan2(rot(3,2),rot(3,3));
    pitch = asin(-rot(3,1));
    yaw = atan2(rot(2,1),rot(1,1));
    x = T(1,4);
    y = T(2,4);
    z = T(3,4);
    rpyxyz = [roll, pitch, yaw, x, y, z];
end
