function compute_all(count, opts)
%COMPUTE_ALL 批量计算：默认把所有还没算过的 take 全算一遍
%
%   compute_all                     % 全部 take（已算过的自动跳过）
%   compute_all(5)                  % 只看最新 5 组
%   compute_all([], struct('force', true))     % 全部强制重算
%   compute_all(5, struct('stride', 4))
%   compute_all([], struct('autoCalibrate', true))
%
% 「算过了」的判定（三条件同时成立才跳过）：
%   1) results\<take>_res.mat 存在
%   2) 里面的参数（stride / eps / minPts / floorZ）与本次一致
%   3) res.mat 比源数据（radar_pointcloud.csv 或 radar_adc.mat）新
% 任一条不满足就重算：参数改了就重算、重新采过数据也重算。

if nargin < 1 || isempty(count), count = inf; end   % 默认：全部
if nargin < 2, opts = struct(); end

force = false;
if isfield(opts, 'force')
    force = logical(opts.force);
    opts = rmfield(opts, 'force');
end

% Keep the complete capture -> process -> LiDAR calibration workflow enabled
% by default. Pass struct('autoCalibrate', false) for radar/depth-only runs.
autoCalibrate = true;
if isfield(opts, 'autoCalibrate')
    autoCalibrate = logical(opts.autoCalibrate);
    opts = rmfield(opts, 'autoCalibrate');
end

here = fileparts(mfilename('fullpath'));
addpath(here, '-begin');

P = paths();
takesRoot = P.captureTakes;
if isfield(opts, 'root') && ~isempty(opts.root)
    takesRoot = opts.root;      % 允许指定别的采集根目录（比如 takes\11-4）
end

calibrationConfig = [];
if autoCalibrate
    addpath(fullfile(here, 'lidar'), '-begin');
    calibrationConfig = lidar_radar_calibration_config();
    if ~isempty(calibrationConfig.cameraOriginInRadarM)
        opts.cameraOriginInRadarM = calibrationConfig.cameraOriginInRadarM;
    end
    if ~isempty(calibrationConfig.cameraToRadarR)
        opts.cameraToRadarR = calibrationConfig.cameraToRadarR;
    end
end
resDir = P.takesDir;
if ~isfolder(takesRoot)
    error(['采集目录不存在：%s' char(10) ...
           '请检查 paths.m 里的 captureTakes，或传入 opts.root。'], takesRoot);
end

list = dir(takesRoot);
list = list([list.isdir]);
list = list(~ismember({list.name}, {'.', '..', '_report'}));
% 只处理真实采集目录，避免把同级的 FFT 结果目录当成 take。
isTake = arrayfun(@(x) (isfile(fullfile(x.folder, x.name, 'radar_adc.mat')) || ...
                         isfile(fullfile(x.folder, x.name, 'radar_pointcloud.csv'))) && ...
                        isfile(fullfile(x.folder, x.name, 'meta.json')), list);
list = list(isTake);
[~, ord] = sort([list.datenum], 'descend');
names = {list.name};
names = names(ord);
targets = names(1:min(count, numel(names)));

fprintf('\n===== 批量计算 %d 组 =====\n', numel(targets));

doneNames = {}; skipped = {};
fprintf('\n%-34s %8s %7s %8s\n', 'take', '点数中位', '簇中位', '耗时中位');
fprintf('%s\n', repmat('-', 1, 62));
for i = 1:numel(targets)
    takeDir = fullfile(takesRoot, targets{i});
    [ok, why] = is_up_to_date(resDir, targets{i}, takeDir, opts);
    if ~force && ok
        fprintf('  [跳过] %-30s （%s）\n', targets{i}, why);
        skipped{end+1} = targets{i}; %#ok<SAGROW>
        continue;
    end

    try
        [~, s] = compute_take(takeDir, opts);
        fprintf('  [新算] %-30s %8.0f %7.0f %8.0f\n', targets{i}, ...
            s.ptsMedian, s.cluMedian, s.msMedian);
        doneNames{end+1} = targets{i}; %#ok<SAGROW>
    catch ex
        fprintf(2, '  [失败] %s：%s\n', targets{i}, ex.message);
    end
end

if ~isempty(skipped)
    fprintf('\n跳过 %d 组（要重算加 force = true）\n', numel(skipped));
end
if ~isempty(doneNames)
    fprintf('新算 %d 组\n', numel(doneNames));
end

if autoCalibrate
    fprintf('\n===== 自动 LiDAR -> 雷达标定 =====\n');
    try
        calibrationConfig.dataRoot = takesRoot;
        calibrationConfig.resultsRoot = resDir;
        calibrationConfig.takeNames = string(targets(:));
        calibrationConfig.autoComputeMissingResults = false;
        report = run_lidar_radar_auto_calibration(calibrationConfig);
        if isfield(report, 'jsonPath')
            fprintf('标定候选已生成：%s\n', report.jsonPath);
        end
        if isfield(report, 'extrinsics') && isfield(report.extrinsics, 'applicable') && report.extrinsics.applicable
            fprintf('标定通过；view_take 将自动使用这个最新有效外参。\n');
        else
            fprintf(2, '标定结果未通过 applicable 检查；view_take 不会强行融合。\n');
        end
    catch ex
        fprintf(2, '自动标定失败：%s\n', ex.message);
        fprintf(2, '已保留已有结果；view_take 将继续使用最近一次有效外参。\n');
    end
end
fprintf('\n播放：view_take\n');
end

% ============================================================
function [ok, why] = is_up_to_date(resDir, takeName, takeDir, o)
ok = false; why = '';
resFile = fullfile(resDir, [takeName '_res.mat']);
if ~isfile(resFile)
    why = '还没有 res.mat';
    return;
end

try
    m = load(resFile, 'metaOut');
catch
    why = 'res.mat 读不出来';
    return;
end
if ~isfield(m, 'metaOut')
    why = 'res.mat 里没有 metaOut';
    return;
end
meta = m.metaOut;

% Defaults are part of the cache key too. Older results without cleaning
% metadata must be recomputed rather than silently reused.
if ~isfield(o, 'depthCleaningEnabled'), o.depthCleaningEnabled = true; end
if ~isfield(o, 'depthCleaning'), o.depthCleaning = struct(); end
o.depthCleaning = depth_cleaning_defaults(o.depthCleaning);
if ~isfield(meta, 'depthCleaningEnabled') || ~isfield(meta, 'depthCleaning')
    why = '结果缺少深度清理版本信息';
    return;
end

% 默认外参也参与缓存判断，避免修改 JSON 后仍误用旧点云。
try
    extPath = [];
    if isfield(o, 'extrinsicsFile'), extPath = o.extrinsicsFile; end
    E = load_radar_camera_extrinsics(extPath);
    if ~isfield(meta, 'cameraToRadarR') || ~isfield(meta, 'cameraOriginInRadarM') || ...
            any(abs(double(meta.cameraToRadarR(:)) - E.cameraToRadarR(:)) > 1e-9) || ...
            any(abs(double(meta.cameraOriginInRadarM(:)) - E.cameraOriginInRadarM(:)) > 1e-9)
        why = '雷达/相机外参已新增或发生变化';
        return;
    end
    dExt = dir(E.path);
    dRes = dir(resFile);
    if dRes.datenum < dExt.datenum
        why = '外参文件比 res.mat 新';
        return;
    end
catch ex
    why = ['外参检查失败：' ex.message];
    return;
end

% 参数比对（只有传进来的字段才比）
fields = {'stride', 'eps', 'minPts', 'floorZ', 'mirrorDepth', 'useFloorAlignment', ...
          'depthCleaningEnabled', 'depthCleaning', ...
          'cameraToRadarR', 'cameraOriginInRadarM', ...
          'radarRangeBiasM', 'radarAzimuthBiasDeg', 'radarElevationBiasDeg'};
for i = 1:numel(fields)
    f = fields{i};
    if isfield(o, f) && isfield(meta, f)
        a = o.(f); b = meta.(f);
        if isstruct(a) || isstruct(b)
            changed = ~strcmp(jsonencode(a), jsonencode(b));
        else
            a = double(a); b = double(b);
            changed = ~isequal(size(a), size(b)) || any(abs(a(:) - b(:)) > 1e-9);
        end
        if changed
            why = sprintf('%s 发生变化', f);
            return;
        end
    end
end

% 源数据时间戳比对
if isfield(meta, 'sourceStamp') && meta.sourceStamp > 0
    d = dir(resFile);
    if d.datenum < meta.sourceStamp
        why = '源数据比 res.mat 新';
        return;
    end
end

ok = true;
why = sprintf('算于 %s', meta.createdAt);
end

function o = depth_cleaning_defaults(o)
d = struct('rangeM', [0.3 12], 'edgeThresholdM', 0.025, ...
    'edgeRelativeThreshold', 0.015, 'minimumLocalSamples', 4, ...
    'minimumComponentPixels', 6, 'roiX', [-3 3], 'roiY', [0 9], ...
    'roiZ', [-1.4 1.6], 'voxelM', 0.015, 'minVoxelNeighbors', 1);
fields = fieldnames(d);
for index = 1:numel(fields)
    if ~isfield(o, fields{index}), o.(fields{index}) = d.(fields{index}); end
end
end
