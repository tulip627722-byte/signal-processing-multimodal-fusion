function outputPath = visualize_lidar_radar_calibration(translationReportPath, rigidReportPath, outputPath)
%VISUALIZE_LIDAR_RADAR_CALIBRATION Create a LiDAR-only vs radar validation figure.
% The camera/depth reference used by the extractor is intentionally omitted
% from the plotted series. The figure is a diagnostic and does not promote
% either candidate into view_take's automatic extrinsics search path.

if nargin < 3 || isempty(outputPath)
    outputPath = fullfile(fileparts(translationReportPath), ...
        'lidar_radar_calibration_diagnostic.png');
end
translation = load(translationReportPath, 'report');
rigid = load(rigidReportPath, 'report');
translation = translation.report;
rigid = rigid.report;

samples = translation.samples;
lidarNative = vertcat(samples.lidarCenterNative);
radar = vertcat(samples.radarCenter);
valid = all(isfinite(radar), 2);
if ~any(valid)
    error('visualize_lidar_radar_calibration:NoRadarPoints', ...
        'No finite radar validation centers are available.');
end

initial = transform_points(lidarNative, ...
    translation.extrinsics.initialLidarToRadarR, ...
    translation.extrinsics.initialLidarOriginInRadarM);
translated = transform_points(lidarNative, ...
    translation.extrinsics.lidarToRadarR, ...
    translation.extrinsics.lidarOriginInRadarM);
rotated = transform_points(lidarNative, ...
    rigid.extrinsics.lidarToRadarR, rigid.extrinsics.lidarOriginInRadarM);

distanceLabels = strings(numel(samples), 1);
for index = 1:numel(samples)
    token = regexp(samples(index).name, '(\d+)米$', 'tokens', 'once');
    if isempty(token), distanceLabels(index) = string(index); ...
    else, distanceLabels(index) = token{1} + " m"; end
end

colors = struct('radar',[.85 .12 .12], 'initial',[.95 .55 .08], ...
    'translation',[.08 .38 .92], 'rigid',[.00 .62 .52]);
figureHandle = figure('Color','w','Position',[30 30 1680 940],'Visible','off');
layout = tiledlayout(2,2,'TileSpacing','compact','Padding','compact');

axisHandle = nexttile(layout); hold(axisHandle,'on');
handles = plot_view(axisHandle, radar, initial, translated, rotated, valid, 1, 2, colors);
xlabel(axisHandle,'X 右 / m'); ylabel(axisHandle,'Y 前 / m');
title(axisHandle,'俯视 X-Y：LiDAR 板心与毫米波实测目标');
legend(axisHandle,handles,{'毫米波实测目标','LiDAR 安装初值','LiDAR 仅平移候选','LiDAR 刚体候选'}, ...
    'Location','northwest');
annotate_samples(axisHandle, radar, distanceLabels, valid, 1, 2);

axisHandle = nexttile(layout); hold(axisHandle,'on');
plot_view(axisHandle, radar, initial, translated, rotated, valid, 2, 3, colors);
xlabel(axisHandle,'Y 前 / m'); ylabel(axisHandle,'Z 上 / m');
title(axisHandle,'侧视 Y-Z：检查约 10° 俯仰趋势');
annotate_samples(axisHandle, radar, distanceLabels, valid, 2, 3);

axisHandle = nexttile(layout); hold(axisHandle,'on');
errorInitial = vecnorm(initial-radar,2,2)*1000;
errorTranslation = vecnorm(translated-radar,2,2)*1000;
errorRigid = vecnorm(rotated-radar,2,2)*1000;
bar(axisHandle,[errorInitial errorTranslation errorRigid]);
grid(axisHandle,'on'); ylabel(axisHandle,'LiDAR 板心到毫米波目标距离 / mm');
set(axisHandle,'XTick',1:numel(samples),'XTickLabel',distanceLabels);
legend(axisHandle,{'安装初值','仅平移候选','刚体候选'},'Location','northwest');
title(axisHandle,'跨传感器实测距离（毫米波散射中心不一定等于棋盘几何中心）');

axisHandle = nexttile(layout); axis(axisHandle,'off');
translationMedian = translation.extrinsics.fitMedianErrorM*1000;
translationLoo = translation.extrinsics.leaveOneOutMedianErrorM*1000;
rigidMedian = rigid.extrinsics.fitMedianErrorM*1000;
rigidLoo = rigid.extrinsics.leaveOneOutMedianErrorM*1000;
lines = {
    '12-2-2 雷达—LiDAR 标定诊断（非正式外参）'
    sprintf('自动提取：2–4 m 可复核；5 m 平面倾角约 88°（疑似背景）；6–7 m 未找到板面')
    sprintf('仅平移：拟合中位 %.0f mm，留一中位 %.0f mm',translationMedian,translationLoo)
    sprintf('刚体候选：旋转修正 %.2f°，拟合中位 %.0f mm，留一中位 %.0f mm', ...
        rigid.extrinsics.rotationCorrectionFromMeasuredDeg,rigidMedian,rigidLoo)
    sprintf('安装初值 t = [%+.3f %+.3f %+.3f] m', ...
        translation.extrinsics.initialLidarOriginInRadarM)
    sprintf('仅平移 t = [%+.3f %+.3f %+.3f] m',translation.extrinsics.lidarOriginInRadarM)
    sprintf('刚体候选 t = [%+.3f %+.3f %+.3f] m',rigid.extrinsics.lidarOriginInRadarM)
    ''
    '注意：当前 camera→radar 旋转仍是假定水平的固定轴变换。'
    '现场相机约上仰 10°，因此 12.68° 可能被错误吸收到 LiDAR→radar 候选中。'
    '本图只作复核；两套候选保存在 diagnostics，不会被 view_take 自动选用。'
    };
text(axisHandle,.02,.98,lines,'Units','normalized','VerticalAlignment','top', ...
    'FontSize',12,'Interpreter','none');

title(layout,'ADT7880 毫米波雷达 ↔ Livox MID-70 独立标定可视化', ...
    'FontSize',18,'FontWeight','bold');
exportgraphics(figureHandle,outputPath,'Resolution',180);
close(figureHandle);
fprintf('已生成雷达—LiDAR 独立标定图：%s\n', outputPath);
end

function output = transform_points(points, rotation, translation)
output = (double(rotation)*double(points).').'+reshape(double(translation),1,3);
end

function handles = plot_view(axisHandle, radar, initial, translated, rotated, valid, xIndex, yIndex, colors)
handles(1) = plot(axisHandle,radar(valid,xIndex),radar(valid,yIndex),'p', ...
    'Color',colors.radar,'MarkerFaceColor',colors.radar,'MarkerSize',13,'LineWidth',1.5);
handles(2) = plot(axisHandle,initial(valid,xIndex),initial(valid,yIndex),'x', ...
    'Color',colors.initial,'MarkerSize',11,'LineWidth',2);
handles(3) = plot(axisHandle,translated(valid,xIndex),translated(valid,yIndex),'o', ...
    'Color',colors.translation,'MarkerSize',9,'LineWidth',2);
handles(4) = plot(axisHandle,rotated(valid,xIndex),rotated(valid,yIndex),'s', ...
    'Color',colors.rigid,'MarkerSize',9,'LineWidth',2);
for index = find(valid).'
    plot(axisHandle,[radar(index,xIndex) translated(index,xIndex)], ...
        [radar(index,yIndex) translated(index,yIndex)],':','Color',colors.translation);
    plot(axisHandle,[radar(index,xIndex) rotated(index,xIndex)], ...
        [radar(index,yIndex) rotated(index,yIndex)],':','Color',colors.rigid);
end
grid(axisHandle,'on'); axis(axisHandle,'equal');
end

function annotate_samples(axisHandle, radar, labels, valid, xIndex, yIndex)
for index = find(valid).'
    text(axisHandle,radar(index,xIndex),radar(index,yIndex),"  "+labels(index), ...
        'FontSize',9,'Color',[.35 .05 .05],'VerticalAlignment','bottom');
end
end
