% -------------------------------------------------------------------------
% Example of interepreting the result file.
% -------------------------------------------------------------------------
clear;
clc;
close all;

configStr = "20_60/";

% convert the results file to (6x1) vector pose estimates
for mapNum = 0:10
    
    mapNumStr = sprintf('%02d', mapNum);
    
    % Add MapNum into these file directories
    filePathGt = "../../../KITTI_gt/" + mapNumStr + ".txt";
    filePathSimple = "../../outputs/scSectorRing/" + configStr + mapNumStr + ".txt";
    filePathPgo = "../../outputs/scSectorRing/" + configStr + mapNumStr + "_pgo_poses.txt";
    filePaths = [filePathSimple, filePathPgo, filePathGt];
    
    figure('position',[0,0,1920,700]);
    hold on;
    addToolbarExplorationButtons(gcf);

    hold on;
    box on;
    grid on;
    axis equal;

    resA = readmatrix(filePaths(1));
    poseEstimatesA = zeros(length(resA),6);
    for i = 1:length(resA)
        poseEstimatesA(i,:) = hom2rpyxyz([resA(i,1:4);
            resA(i,5:8);
            resA(i,9:12);
            0 0 0 1]);
    end
    P1 = plot3(poseEstimatesA(:,4),poseEstimatesA(:,5),poseEstimatesA(:,6),'--b', 'LineWidth', 0.5);

    resB = readmatrix(filePaths(2));
    poseEstimatesB = zeros(length(resB),6);
    for i = 1:length(resB)
        poseEstimatesB(i,:) = hom2rpyxyz([resB(i,1:4);
            resB(i,5:8);
            resB(i,9:12);
            0 0 0 1]);
    end
    P2 = plot3(poseEstimatesB(:,4),poseEstimatesB(:,5),poseEstimatesB(:,6),'-g', 'LineWidth', 0.5);

    resC = readmatrix(filePaths(3));
    poseEstimatesC = zeros(length(resC),6);
    for i = 1:length(resC)
        poseEstimatesC(i,:) = hom2rpyxyz([resC(i,1:4);
            resC(i,5:8);
            resC(i,9:12);
            0 0 0 1]);
    end
    P3 = plot3(poseEstimatesC(:,4),poseEstimatesC(:,5),poseEstimatesC(:,6),'.-r', 'LineWidth', 0.5);


    minX = min([poseEstimatesA(:,4); poseEstimatesB(:,4); poseEstimatesC(:,4)]);
    minY = min([poseEstimatesA(:,5); poseEstimatesB(:,5); poseEstimatesC(:,5)]);
    minZ = min([poseEstimatesA(:,6); poseEstimatesB(:,6); poseEstimatesC(:,6)]);
    maxX = max([poseEstimatesA(:,4); poseEstimatesB(:,4); poseEstimatesC(:,4)]);
    maxY = max([poseEstimatesA(:,5); poseEstimatesB(:,5); poseEstimatesC(:,5)]);
    maxZ = max([poseEstimatesA(:,6); poseEstimatesB(:,6); poseEstimatesC(:,6)]);
    axis([minX,maxX,minY,maxY,minZ,maxZ]);

    set(gca,'position',[0.07,0.12,0.91,0.815]);

    hold off;
    set(gcf,'color','w');

    % plot the result
    
    labelFontSize = 20;
    xlabel('$X $ [m]','Interpreter','latex','FontSize',labelFontSize);
    ylabel('$Y $ [m]','Interpreter','latex','FontSize',labelFontSize);
    zlabel('$Z $ [m]','Interpreter','latex','FontSize',labelFontSize);
    set(gca,'TickLabelInterpreter','latex','FontSize',labelFontSize);
    view(30,20)
    grid on;
    legend([P1,P2,P3],["SiMpLE", "PGO", "Ground Truth"],'location','northeast');
    title(['$20\_60/$', mapNumStr],'fontsize',labelFontSize,'interpreter','latex');
    
    outputFileLoc = "xxx"; % Edit This
    saveas(gcf, outputFileLoc + mapNumStr + '.png');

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
