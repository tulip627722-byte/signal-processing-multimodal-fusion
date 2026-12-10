function [resFile, summary] = compute_take(takeDir, opts)
%COMPUTE_TAKE 计算脚本：把一次采集算成可视化能直接播的 res.mat
%
%   compute_take('D:\7880\Realtime\capture\takes\20261027_181021_室内3米站立-10s')
%   compute_take(takeDir, struct('stride',4,'eps',0.25,'minPts',3,'floorZ',-1.15))
%
% 做的事（只算不画）：
%   1) 新 SDK take 直接读 radar/*.npy；历史 take 读取 radar_adc.mat
%   2) SDK 点云统一为 [X Y Z 强度 距离 速度]；历史 ADC 调 process_final
%   3) 调 algorithm\cluster_points 做 DBSCAN
%   4) 按 align.csv 找同一时刻的深度/彩色帧，反投影成带颜色的点云
%   5) 全部存进 results\<take>_res.mat，交给 view_take 播
%
% 产物字段：
%   frames      雷达完整帧号
%   pts{i}      N×6 [X Y Z 强度dB 距离 速度]
%   labels{i}   N×1 簇编号（0=噪点）
%   nClusters   簇数
%   depthPts{i} M×3 米（雷达坐标系，清理后主点云）
%   depthPtsRaw{i} 原始深度反投影的 stride 抽样，用于审计和前后对比
%   depthCol{i} M×3 uint8 RGB
%   depthFrame / colorFrame / depthDt / ms

here = fileparts(mfilename('fullpath'));
PT = paths();          % 注意：变量名不能叫 P，下文 P 是点云
if nargin < 2, opts = struct(); end
o = setdef(opts, here);
addpath(fullfile(here, 'algorithm'), '-begin');
addpath(fullfile(here, 'algorithm', 'lib'), '-begin');   % hamming / pctile / CFAR mex 都在这里

if ~isfolder(takeDir), error('找不到 take 目录：%s', takeDir); end
[~, takeName] = fileparts(takeDir);
fprintf('\n===== 计算 %s =====\n', takeName);

% ---------------- meta / 内参 ----------------
meta = jsondecode(fileread(fullfile(takeDir, 'meta.json')));
fx = 570.3422; fy = 570.3422; cx = 319.5; cy = 239.5;
depthScale = 0.001;
if isfield(meta, 'camera') && isfield(meta.camera, 'depthIntrinsics')
    K = meta.camera.depthIntrinsics;
    if isfield(K, 'fx'), fx = K.fx; fy = K.fy; cx = K.cx; cy = K.cy; end
    if isfield(K, 'depthScale'), depthScale = K.depthScale; end
end
if isfield(meta, 'depth') && isfield(meta.depth, 'depthScaleMetersPerUnit')
    depthScale = meta.depth.depthScaleMetersPerUnit;
end

% ---------------- 雷达输入 ----------------
% 板端实时点云 take 直接读取 radar/*.npy；历史 ADC take 继续走原 FFT 链。
pointCloudMode = isfile(fullfile(takeDir, 'radar_pointcloud.csv')) && ...
    isfolder(fullfile(takeDir, 'radar'));
adt = []; sortedIds = []; sortIdx = []; per = 2048; payloadBytes = 0;
if pointCloudMode
    radarRows = read_pointcloud_index(fullfile(takeDir, 'radar_pointcloud.csv'));
    done = (1:numel(radarRows))';
    fullFrameCount = numel(done);
    if fullFrameCount == 0, error('radar_pointcloud.csv 里没有完整点云帧'); end
else
    S = load(fullfile(takeDir, 'radar_adc.mat'), 'ADCData');
    adt = S.ADCData;
    payloadBytes = numel(adt{1, 4});
    ids = zeros(size(adt, 1), 1);
    for i = 1:size(adt, 1)
        v = adt{i, 2}; if iscell(v) && numel(v) == 1, v = v{1}; end
        ids(i) = double(v(1));
    end
    [sortedIds, sortIdx] = sort(ids);
    fidx = floor(sortedIds / per) + 1;
    [uf, ~, grp] = unique(fidx);
    cnt = accumarray(grp, 1);
    done = sort(uf(cnt == per));
    if isempty(done), error('radar_adc.mat 里没有完整帧'); end
    fullFrameCount = numel(done);
end
if ~isempty(o.maxFrames) && numel(done) > o.maxFrames
    sel = round(linspace(1, numel(done), o.maxFrames));
    done = done(sel);
end
if fullFrameCount ~= numel(done) && isempty(o.outputFile)
    error(['抽样计算禁止覆盖正式结果。请通过 opts.outputFile 指定临时输出文件；' ...
        '当前完整帧 %d，抽样帧 %d。'], fullFrameCount, numel(done));
end
fprintf('完整帧 %d 个\n', numel(done));
frames = done(:);                      % 存档用

% ---------------- 对齐表 ----------------
al = read_align(fullfile(takeDir, 'align.csv'));

% ---------------- 逐帧计算 ----------------
cfg = struct('detectMode', '8T', 'relativeGateRatio', 0.5, ...
             'rangeOffsetM', -o.radarRangeBiasM, ...
             'azimuthOffsetDeg', -o.radarAzimuthBiasDeg, ...
             'elevationOffsetDeg', -o.radarElevationBiasDeg); % 门限走默认值（1.53）
nF = numel(done);
pts = cell(nF, 1); labels = cell(nF, 1); nClusters = zeros(nF, 1);
depthPts = cell(nF, 1); depthPtsRaw = cell(nF, 1);
depthCol = cell(nF, 1); depthUV = cell(nF, 1);
depthFilterStats = repmat(passthrough_stats(0, 0), nF, 1);
depthFrame = zeros(nF, 1); colorFrame = zeros(nF, 1);
depthDt = nan(nF, 1); colorDt = nan(nF, 1);
ms = zeros(nF, 1); radarT = nan(nF, 1);

for i = 1:nF
    f = done(i);
    t0 = tic;
    if pointCloudMode
        rawPointCloud = read_npy_float32(fullfile(takeDir, radarRows(f).File));
        if size(rawPointCloud,2) ~= 6, error('雷达点云 %s 不是 N×6', radarRows(f).File); end
        % 盘上 SDK 格式：[x y z intensity radial_velocity cluster]。
        % MATLAB 历史处理结果统一格式：[x y z intensity range velocity]。
        % 必须在这里重排，否则下游会把簇号当速度、把速度当距离。
        lab = round(rawPointCloud(:,6));
        rangeM = sqrt(sum(double(rawPointCloud(:,1:3)).^2, 2));
        P = [rawPointCloud(:,1:4), cast(rangeM, 'like', rawPointCloud), rawPointCloud(:,5)];
        cl = unique(lab(lab > 0));
    else
        raw = assemble(adt, sortedIds, sortIdx, f, per, payloadBytes);
        try
            [P, ~] = process_final(raw, cfg);
            [lab, cl] = cluster_points(P, o.eps, o.minPts);
        catch ex
            fprintf(2, '  帧 %d 算法失败：%s\n', f, ex.message);
            P = zeros(0, 6); lab = zeros(0, 1); cl = struct('n', {});
        end
    end
    ms(i) = toc(t0) * 1000;
    pts{i} = P; labels{i} = lab; nClusters(i) = numel(cl);
    % 对齐：优先按雷达帧号查表
    row = find(al.radar == f, 1);
    if isempty(row)
        row = max(1, min(numel(al.radar), round(i / nF * numel(al.radar))));
    end
    if pointCloudMode
        radarT(i) = radarRows(f).RelMs;
    else
        radarT(i) = al.radarT(row);
    end
    depthFrame(i) = al.depth(row);
    colorFrame(i) = al.color(row);
    depthDt(i) = al.depthDt(row);
    colorDt(i) = al.colorDt(row);

    [rawDp, rawDc, rawUv, depthImageSize] = build_depth_cloud(takeDir, depthFrame(i), colorFrame(i), ...
        fx, fy, cx, cy, depthScale, o.stride, o.withColor, o.mirrorDepth, ...
        o.cameraToRadarR, o.cameraOriginInRadarM, o.useFloorAlignment, o.floorZ);
    rawSample = mod(double(rawUv(:,1)), o.stride) == 0 & mod(double(rawUv(:,2)), o.stride) == 0;
    depthPtsRaw{i} = single(rawDp(rawSample, :));
    if o.depthCleaningEnabled
        [dp, ~, depthFilterStats(i), sourceIndices] = clean_depth_cloud( ...
            rawDp, rawUv, depthImageSize, o.depthCleaning);
        dc = rawDc(sourceIndices, :); uv = rawUv(sourceIndices, :);
    else
        dp = rawDp(rawSample, :); dc = rawDc(rawSample, :); uv = rawUv(rawSample, :);
        depthFilterStats(i) = passthrough_stats(size(rawDp,1), size(dp,1));
    end
    depthPts{i} = single(dp);
    depthCol{i} = dc;
    depthUV{i} = uv;

    if mod(i, 5) == 0 || i == nF
        fprintf('  %d/%d  帧 %d  %d 点 / %d 簇  %d 深度点  %.0f ms\n', ...
            i, nF, f, size(P, 1), nClusters(i), size(dp, 1), ms(i));
    end
end

% ---------------- 存盘 ----------------
resDir = PT.takesDir;
if ~isfolder(resDir), mkdir(resDir); end
if isempty(o.outputFile)
    resFile = fullfile(resDir, [takeName '_res.mat']);
else
    resFile = char(o.outputFile);
    outputDir = fileparts(resFile);
    if ~isempty(outputDir) && ~isfolder(outputDir), mkdir(outputDir); end
end
isPartial = fullFrameCount ~= nF;
if isPartial, resultMode = 'sampled'; else, resultMode = 'full'; end
metaOut = struct('takeDir', takeDir, 'takeName', takeName, ...
                 'fx', fx, 'fy', fy, 'cx', cx, 'cy', cy, 'depthScale', depthScale, ...
                 'floorZ', o.floorZ, 'stride', o.stride, 'mirrorDepth', o.mirrorDepth, ...
                 'useFloorAlignment', o.useFloorAlignment, ...
                 'depthCleaningEnabled', o.depthCleaningEnabled, ...
                 'depthCleaning', o.depthCleaning, ...
                 'cameraToRadarR', o.cameraToRadarR, ...
                 'cameraOriginInRadarM', o.cameraOriginInRadarM, ...
                 'extrinsicsFile', o.extrinsicsFile, ...
                 'radarRangeBiasM', o.radarRangeBiasM, ...
                 'radarAzimuthBiasDeg', o.radarAzimuthBiasDeg, ...
                 'radarElevationBiasDeg', o.radarElevationBiasDeg, ...
                 'radarCorrectionStatus', o.radarCorrectionStatus, ...
                 'radarCorrectionNote', o.radarCorrectionNote, ...
                 'spatialAlignmentStatus', o.spatialAlignmentStatus, ...
                 'spatialAlignmentNote', o.spatialAlignmentNote, ...
                 'temporalAlignmentMethod', 'radar_receive_window_midpoint_nearest_camera', ...
                 'resultMode', resultMode, 'isPartial', isPartial, ...
                 'fullFrameCount', fullFrameCount, 'processedFrameCount', nF, ...
                 'eps', o.eps, 'minPts', o.minPts, ...
                 'cfg', cfg, 'createdAt', datestr(now, 'yyyy-mm-dd HH:MM:SS'), ...
                 'radarPointSchema', '[X Y Z intensity range velocity]', ...
                 'radarLabelSource', ternary(pointCloudMode, 'PDC board cluster id', 'local DBSCAN'), ...
                 'algorithm', ternary(pointCloudMode, 'ADT7880 SDK board realtime point cloud (PDC)', '3.0 process_final + angle_nf_bartlett（无 MEX 测角）'));
% 源数据时间戳：用来判断 res.mat 是不是过期了
stamp = 0;
stampFiles = {'radar_adc.mat', 'radar_pointcloud.csv', 'meta.json', 'align.csv'};
for ii = 1:numel(stampFiles)
    fp = fullfile(takeDir, stampFiles{ii});
    if isfile(fp)
        d = dir(fp);
        stamp = max(stamp, d.datenum);
    end
end
if isfile(o.extrinsicsFile)
    d = dir(o.extrinsicsFile);
    stamp = max(stamp, d.datenum);
end
metaOut.sourceStamp = stamp;
save(resFile, 'frames', 'radarT', 'pts', 'labels', 'nClusters', ...
     'depthPts', 'depthPtsRaw', 'depthFilterStats', 'depthCol', 'depthUV', 'depthFrame', 'colorFrame', ...
     'depthDt', 'colorDt', 'ms', ...
     'metaOut', '-v7.3');

summary = struct('take', takeName, 'frames', nF, 'msMedian', median(ms), ...
                 'ptsMedian', median(cellfun(@(x) size(x, 1), pts)), ...
                 'cluMedian', median(nClusters), 'file', resFile);
fprintf('点云中位 %d 点 / %d 簇，单帧中位 %.0f ms\n', ...
    summary.ptsMedian, summary.cluMedian, summary.msMedian);
fprintf('已存：%s\n', resFile);
fprintf('看：view_take(''%s'')\n', resFile);
end

% ============================================================
function [dp, dc, uv, imageSize] = build_depth_cloud(takeDir, depthNo, colorNo, fx, fy, cx, cy, ...
    depthScale, stride, withColor, mirror, Rrc, cameraOriginRadar, useFloorAlignment, floorZ)
if nargin < 10 || isempty(mirror), mirror = true; end   % 深度图默认左右镜像
if nargin < 9, withColor = false; end
dp = zeros(0, 3); dc = zeros(0, 3, 'uint8'); uv = zeros(0, 2, 'uint16'); imageSize = [0 0];
p = fullfile(takeDir, 'depth', sprintf('%06d.png', depthNo));
if ~isfile(p), return; end
D = imread(p);
if size(D, 3) > 1, D = D(:, :, 1); end
if mirror
    % 设备输出的深度图左右是反的（和彩色、和雷达 X 方向相反），这里翻回来。
    % 主点跟着镜像一起翻，否则非对称主点会引入横向偏移。
    D = fliplr(D);
    cx = (size(D, 2) - 1) - cx;
end
Zm = double(D) * depthScale;
[dh, dw] = size(Zm);
imageSize = [dh dw];

[U, V] = meshgrid(0:dw-1, 0:dh-1);
Xc = (U - cx) .* Zm / fx;
Yc = (V - cy) .* Zm / fy;
Zc = Zm;

valid0 = Zm > 0.3 & Zm < 12;
if ~any(valid0(:)), return; end

% OpenNI 相机系：X 右 / Y 下 / Z 前。通过固定外参转到雷达系：
% X 右 / Y 前 / Z 上。默认外参来自装机尺寸，不是精密标定值。
cameraPoints = [Xc(valid0), Yc(valid0), Zc(valid0)];
radarPoints = (Rrc * cameraPoints.').';
radarPoints = radarPoints + reshape(cameraOriginRadar, 1, 3);

if useFloorAlignment
    % 仅供复现旧结果：场景遮挡会使此补偿在不同 take 间漂移。
    radarPoints(:, 3) = radarPoints(:, 3) + ...
        (floorZ - pctile(radarPoints(:, 3), 2));
end

dp = radarPoints;
uv = uint16([U(valid0), V(valid0)]);
dc = repmat(uint8([150 170 200]), size(dp, 1), 1);

cp = fullfile(takeDir, 'color', sprintf('%06d.png', colorNo));
if withColor && colorNo > 0 && isfile(cp)
    C = imread(cp);
    R = double(C(:, :, 1)); G = double(C(:, :, 2)); B = double(C(:, :, 3));
    if size(C, 1) ~= dh || size(C, 2) ~= dw
        R = resize_nn(R, dh, dw); G = resize_nn(G, dh, dw); B = resize_nn(B, dh, dw);
    end
    dc = uint8([R(valid0), G(valid0), B(valid0)]);
end
end

function stats = passthrough_stats(inputCount, outputCount)
stats = struct('inputCount', inputCount, 'finiteCount', inputCount, ...
    'rangeCount', inputCount, 'roiCount', inputCount, 'edgeCount', inputCount, ...
    'componentCount', inputCount, 'preVoxelCount', inputCount, ...
    'voxelCount', outputCount, 'outputCount', outputCount, ...
    'retainedRatio', outputCount / max(inputCount, 1));
end

% ============================================================
function rows = read_align(path)
rows = struct('radar', [], 'radarT', [], 'depth', [], 'color', [], ...
              'depthDt', [], 'colorDt', []);
alignedPath = fullfile(fileparts(path), 'aligned_frames.csv');
if isfile(alignedPath)
    T = readtable(alignedPath, 'TextType', 'string');
    if ~isempty(T)
        rows.radar = double(T.radar_frame);
        rows.radarT = double(T.radar_center_t_ms);
        rows.depth = double(T.depth_frame);
        rows.depthDt = double(T.depth_dt_ms);
        rows.color = double(T.color_frame);
        rows.colorDt = double(T.color_dt_ms);
        return;
    end
end
if isfile(path)
    fid = fopen(path, 'r'); fgetl(fid);
    A = textscan(fid, '%f%f%f%f%f%f', 'Delimiter', ','); fclose(fid);
    rows.radar = A{1}; rows.radarT = A{2}; rows.depth = A{3};
    rows.depthDt = A{4}; rows.color = A{5}; rows.colorDt = A{6};
    return;
end

% 没有 align.csv 就用 manifest.csv 现场算（换机器、没装采集程序也能跑）
rows = align_from_manifest(fileparts(path));
fprintf('  （没找到 align.csv，已用 manifest.csv 现场对齐 %d 帧）\n', numel(rows.radar));
end

% ============================================================
function raw = assemble(adt, sortedIds, sortIdx, frameNumber, per, payloadBytes)
lo = (frameNumber - 1) * per;
p1 = find(sortedIds >= lo, 1, 'first');
raw = zeros(payloadBytes, per, 'uint8');
for i = 1:per
    raw(:, i) = uint8(adt{sortIdx(p1 + i - 1), 4}(:));
end
end

function rows = read_pointcloud_index(path)
fid = fopen(path, 'r'); if fid < 0, error('打不开 %s', path); end
cleanup = onCleanup(@() fclose(fid)); fgetl(fid);
C = textscan(fid, '%f%f%s%f%f%f%s', 'Delimiter', ',');
rows = struct('File', {}, 'RelMs', {});
for i = 1:numel(C{1})
    file = strrep(C{7}{i}, '\', '/');
    if startsWith(file, 'radar/', 'IgnoreCase', true)
        rows(i).File = file;
    else
        rows(i).File = ['radar/' file];
    end
    rows(i).RelMs = C{5}(i);
end
end

function A = read_npy_float32(path)
fid = fopen(path, 'rb'); if fid < 0, error('打不开雷达 NPY：%s', path); end
cleanup = onCleanup(@() fclose(fid));
magic = fread(fid, 6, '*uint8')';
if numel(magic) ~= 6 || ~isequal(magic, uint8([147 78 85 77 80 89]))
    error('不是 NPY 文件：%s', path);
end
ver = fread(fid, 2, '*uint8')';
if isempty(ver) || ver(1) ~= 1, error('只支持 NPY v1.0：%s', path); end
n = fread(fid, 1, '*uint16'); header = char(fread(fid, double(n), '*uint8')');
if isempty(strfind(header, '''descr'': ''<f4''')) || isempty(strfind(header, '''fortran_order'': False'))
    error('NPY 必须是 little-endian float32 C-order：%s', path);
end
tok = regexp(header, 'shape'': \((\d+)\s*,\s*(\d+)\)', 'tokens', 'once');
if isempty(tok), error('NPY shape 无法解析：%s', path); end
rows = str2double(tok{1}); cols = str2double(tok{2});
if cols ~= 6, error('雷达 NPY 必须为 N×6：%s', path); end
data = fread(fid, rows*cols, '*single');
if numel(data) ~= rows*cols, error('NPY 数据长度不完整：%s', path); end
A = reshape(data, [cols rows])';
end

function value = ternary(condition, yes, no)
if condition, value = yes; else, value = no; end
end

% ============================================================
function o = setdef(o, here)
hasR = isfield(o, 'cameraToRadarR');
hasT = isfield(o, 'cameraOriginInRadarM');
hasRangeBias = isfield(o, 'radarRangeBiasM');
hasAzBias = isfield(o, 'radarAzimuthBiasDeg');
hasElBias = isfield(o, 'radarElevationBiasDeg');
d = struct('stride', 4, 'eps', 0.25, 'minPts', 3, 'floorZ', -1.15, 'maxFrames', [], ...
           'outputFile', '', ...
           'withColor', false, 'mirrorDepth', true, ...
           'depthCleaningEnabled', true, 'depthCleaning', struct(), ...
           'extrinsicsFile', fullfile(here, 'radar_camera_extrinsics.json'), ...
           'radarRangeBiasM', 0, 'radarAzimuthBiasDeg', 0, ...
           'radarElevationBiasDeg', 0, ...
           'useFloorAlignment', false);
f = fieldnames(d);
for i = 1:numel(f)
    if ~isfield(o, f{i}), o.(f{i}) = d.(f{i}); end
end
E = load_radar_camera_extrinsics(o.extrinsicsFile);
if ~E.applicable
    error('候选外参未通过质检，拒绝应用：%s', E.note);
end
if ~hasR, o.cameraToRadarR = E.cameraToRadarR; end
if ~hasT, o.cameraOriginInRadarM = E.cameraOriginInRadarM; end
if ~hasRangeBias, o.radarRangeBiasM = E.radarRangeBiasM; end
if ~hasAzBias, o.radarAzimuthBiasDeg = 0; end
if ~hasElBias, o.radarElevationBiasDeg = 0; end
if any(abs([o.radarRangeBiasM, o.radarAzimuthBiasDeg, o.radarElevationBiasDeg]) > 0)
    o.radarCorrectionStatus = 'runtime_override';
    o.radarCorrectionNote = '雷达距离/方位/俯仰补偿由 compute_take opts 显式传入。';
else
    o.radarCorrectionStatus = 'disabled';
    o.radarCorrectionNote = '稳定主分支默认不应用 provisional 雷达测量补偿。';
end
o.spatialAlignmentStatus = E.status;
o.spatialAlignmentNote = E.note;
if hasR || hasT
    o.spatialAlignmentStatus = 'runtime_override';
    o.spatialAlignmentNote = 'cameraToRadarR 或 cameraOriginInRadarM 由 compute_take 的 opts 覆盖。';
end
validateattributes(o.cameraToRadarR, {'numeric'}, {'size', [3 3], 'finite'});
validateattributes(o.cameraOriginInRadarM, {'numeric'}, {'numel', 3, 'finite'});
validateattributes(o.radarRangeBiasM, {'numeric'}, {'scalar', 'finite', 'nonnegative'});
validateattributes(o.radarAzimuthBiasDeg, {'numeric'}, {'scalar', 'finite'});
validateattributes(o.radarElevationBiasDeg, {'numeric'}, {'scalar', 'finite'});
o.cameraOriginInRadarM = reshape(double(o.cameraOriginInRadarM), 1, 3);
o.depthCleaning = depth_cleaning_defaults(o.depthCleaning);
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
