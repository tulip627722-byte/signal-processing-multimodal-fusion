function report = calibrate_rgb_depth_offline(outputDir)
%CALIBRATE_RGB_DEPTH_OFFLINE Estimate Astra RGB->Depth from saved checkerboards.
% Uses RGB checkerboard poses and robust planes fitted in the synchronized
% depth images.  This creates candidates only; it never changes formal files.

here = fileparts(mfilename('fullpath'));
projectRoot = fileparts(fileparts(here));
if nargin < 1 || isempty(outputDir)
    outputDir = fullfile(projectRoot, 'results', ...
        ['rgb_depth_calibration_' char(datetime('now','Format','yyyyMMdd_HHmmss'))]);
end
if ~isfolder(outputDir), mkdir(outputDir); end

roots = {fullfile(projectRoot,'..','12-2-2'), ...
         fullfile(projectRoot,'..','12-2-3')};
roots = cellfun(@char, roots, 'UniformOutput', false);
squareSize = 0.050; % checkerboard square, measured 50 mm
rgbK = [591.022803 0 325.667193; 0 592.270616 250.123026; 0 0 1];
rgbIntr = cameraIntrinsics([rgbK(1,1) rgbK(2,2)], [rgbK(1,3) rgbK(2,3)], ...
    [480 640], 'RadialDistortion', [0.0303959525 0.372506518 0], ...
    'TangentialDistortion', [0 0]);
depthK = [570.3422 0 319.5; 0 570.3422 239.5; 0 0 1];
depthScale = 0.001;

samples = repmat(empty_sample(), 0, 1);
for ri = 1:numel(roots)
    dirs = dir(roots{ri}); dirs = dirs([dirs.isdir]);
    for di = 1:numel(dirs)
        takeDir = fullfile(dirs(di).folder, dirs(di).name);
        if ~isfile(fullfile(takeDir,'aligned_frames.csv')), continue; end
        rows = readtable(fullfile(takeDir,'aligned_frames.csv'), 'TextType','string');
        if isempty(rows), continue; end
        good = strcmpi(string(rows.valid), 'true') | strcmpi(string(rows.valid), '1');
        rows = rows(good,:);
        if isempty(rows), continue; end
        pick = unique(round(linspace(1,height(rows),min(4,height(rows)))));
        for pi = pick(:).'
            s = extract_sample(takeDir, rows(pi,:), rgbIntr, depthK, depthScale, squareSize);
            if s.ok, samples(end+1,1) = s; end %#ok<AGROW>
        end
    end
end
if numel(samples) < 6
    error('有效 RGB/Depth 棋盘样本不足：%d', numel(samples));
end

nr = vertcat(samples.rgbNormal);
nd = vertcat(samples.depthNormal);
% Orthogonal Procrustes: depthNormal = R * rgbNormal.
[U,~,V] = svd(nd.' * nr);
R = U * V.';
if det(R) < 0
    U(:,3) = -U(:,3); R = U * V.';
end
rhs = vertcat(samples.rgbPlaneD) - vertcat(samples.depthPlaneD);
t = (nd \ rhs).';

% Small nonlinear refinement balances normal and plane-offset residuals.
if exist('lsqnonlin','file') == 2
    q0 = [rotvec_from_R(R), t];
    opts = optimoptions('lsqnonlin','Display','off','MaxIterations',500, ...
        'FunctionTolerance',1e-12,'StepTolerance',1e-12);
    q = lsqnonlin(@(q) residual(q, samples), q0, [], [], opts);
    R = rotvec_to_R(q(1:3)); t = q(4:6);
end

normalErr = zeros(numel(samples),1); offsetErr = zeros(numel(samples),1);
for k = 1:numel(samples)
    predN = (R * samples(k).rgbNormal.').';
    normalErr(k) = acosd(max(-1,min(1,dot(predN,samples(k).depthNormal))));
    predD = samples(k).rgbPlaneD - dot(samples(k).depthNormal,t);
    offsetErr(k) = predD - samples(k).depthPlaneD;
    samples(k).normalErrorDeg = normalErr(k);
    samples(k).offsetErrorM = offsetErr(k);
end

% Compose with the existing formal depth->radar and lidar->radar transforms.
depthToRadarR = [1 0 0; 0 0 1; 0 -1 0];
depthOriginRadar = [-0.0093 -0.0063 0.1000];
lidarToRadarR = [0.042292521853859261 -0.9987531716584187 -0.026522531883100886; ...
                 0.9970902910633849 0.0405072381117699 0.0645764285764612; ...
                -0.0634215583407980 -0.0291764590518733 0.9975602438824531];
lidarOriginRadar = [0 0 -0.145];
rgbToRadarR = depthToRadarR * R;
rgbOriginRadar = (depthToRadarR * t(:)).' + depthOriginRadar;
radarToRgbR = rgbToRadarR.';
radarOriginRgb = -(rgbToRadarR.' * rgbOriginRadar(:)).';
lidarToRgbR = radarToRgbR * lidarToRadarR;
lidarOriginRgb = (radarToRgbR * (lidarOriginRadar(:)-rgbOriginRadar(:))).';

candidate = struct();
candidate.version = 1;
candidate.sourceFrame = 'rgb_optical';
candidate.targetFrame = 'depth_camera_openni';
candidate.units = 'm';
candidate.rgbAxes = 'X right, Y down, Z forward';
candidate.depthAxes = 'X right, Y down, Z forward (after horizontal mirror correction)';
candidate.rgbToDepthR = R;
candidate.rgbToDepthT = t;
candidate.direction = 'P_depth = rgbToDepthR * P_rgb + rgbToDepthT';
candidate.sampleCount = numel(samples);
candidate.medianNormalErrorDeg = median(normalErr);
candidate.p95NormalErrorDeg = percentile(normalErr,95);
candidate.medianPlaneOffsetErrorM = median(abs(offsetErr));
candidate.p95PlaneOffsetErrorM = percentile(abs(offsetErr),95);
candidate.status = ternary(candidate.medianNormalErrorDeg < 2 && ...
    candidate.p95PlaneOffsetErrorM < 0.08, 'candidate_pass', 'candidate_review');
candidate.note = 'Offline candidate from 12-2-2 and 12-2-3 synchronized checkerboards; validate against EEPROM or held-out views before promotion.';

rgbRadar = struct('version',1,'sourceFrame','rgb_optical','targetFrame','adt7880_radar', ...
    'units','m','rotation',rgbToRadarR,'translation',rgbOriginRadar, ...
    'direction','P_radar = rotation * P_rgb + translation', ...
    'source','offline RGB-depth candidate composed with formal depth-radar extrinsic');
rgbLidar = struct('version',1,'sourceFrame','livox_sensor','targetFrame','rgb_optical', ...
    'units','m','rotation',lidarToRgbR,'translation',lidarOriginRgb, ...
    'direction','P_rgb = rotation * P_lidar + translation', ...
    'source','formal MID-70-radar composed with offline RGB-depth candidate');
write_json(fullfile(outputDir,'rgb_depth_extrinsics_candidate.json'), candidate);
write_json(fullfile(outputDir,'rgb_radar_extrinsics_candidate.json'), rgbRadar);
write_json(fullfile(outputDir,'mid70_rgb_extrinsics_candidate.json'), rgbLidar);

T = table(string({samples.take}).', [samples.colorFrame].', [samples.depthFrame].', ...
    normalErr, offsetErr, 'VariableNames', ...
    {'take','colorFrame','depthFrame','normalErrorDeg','planeOffsetErrorM'});
writetable(T, fullfile(outputDir,'sample_errors.csv'));
report = struct('outputDir',outputDir,'samples',samples,'candidate',candidate, ...
    'rgbRadar',rgbRadar,'mid70Rgb',rgbLidar,'errors',T);
save(fullfile(outputDir,'report.mat'),'report','-v7.3');
fprintf('RGB->Depth offline candidate: %s\n', candidate.status);
fprintf('samples=%d, median normal %.3f deg, P95 offset %.1f mm\n', ...
    numel(samples),candidate.medianNormalErrorDeg,candidate.p95PlaneOffsetErrorM*1000);
fprintf('output: %s\n',outputDir);
end

function s = extract_sample(takeDir,row,intr,depthK,scale,squareSize)
s = empty_sample(); s.take = string(takeDir); s.colorFrame = double(row.color_frame); s.depthFrame = double(row.depth_frame);
cp = fullfile(takeDir,'color',sprintf('%06d.png',s.colorFrame));
dp = fullfile(takeDir,'depth',sprintf('%06d.png',s.depthFrame));
if ~isfile(cp) || ~isfile(dp), return; end
I = imread(cp); [corners,boardSize] = detectCheckerboardPoints(I);
if isempty(corners) || size(corners,1) < 20, return; end
world = generateCheckerboardPoints(boardSize,squareSize);
[Rw,tw] = extrinsics(corners,world,intr);
nr = Rw(3,:); center = [mean(world,1) 0]*Rw + tw; nr = nr / norm(nr);
if nr(3) < 0, nr = -nr; end
dr = -dot(nr,center);

D = imread(dp); if size(D,3)>1, D=D(:,:,1); end
D = fliplr(D); cx=(size(D,2)-1)-depthK(1,3); cy=depthK(2,3);
[h,w] = size(D); [u,v] = meshgrid(0:w-1,0:h-1); z=double(D)*scale;
% RGB/depth baseline is small; a padded RGB ROI captures the board before refinement.
bb = [min(corners,[],1)-80, max(corners,[],1)+80];
mask = u>=max(0,bb(1)) & u<=min(w-1,bb(3)) & v>=max(0,bb(2)) & v<=min(h-1,bb(4));
% Keep points near the RGB-predicted range; this rejects the wall behind the board.
% RGB and depth are not hardware synchronized; use a broad range here and
% let the depth-plane RANSAC reject the background.
mask = mask & z>0.3 & z<12;
uu=u(mask); vv=v(mask); zz=z(mask);
if numel(zz) < 80, return; end
P=[(uu-cx).*zz/depthK(1,1), (vv-cy).*zz/depthK(2,2), zz];
[nd,dd,inlier] = plane_ransac(P);
if nnz(inlier)<50, return; end
if nd(3)<0, nd=-nd; dd=-dd; end
s.ok=true; s.rgbNormal=nr; s.rgbPlaneD=dr; s.depthNormal=nd; s.depthPlaneD=dd;
s.depthInliers=nnz(inlier); s.imagePath=string(cp);
end

function [n,d,inlier] = plane_ransac(P)
n=[0 0 1]; d=0; inlier=false(size(P,1),1); best=0;
N=size(P,1); trials=min(1200,max(200,round(N/4)));
for k=1:trials
    ix=randperm(N,3); q1=P(ix(1),:); q2=P(ix(2),:); q3=P(ix(3),:);
    nn=cross(q2-q1,q3-q1); ln=norm(nn); if ln<1e-5,continue;end; nn=nn/ln; dd=-dot(nn,q1);
    ii=abs(P*nn.'+dd)<0.035; c=nnz(ii);
    if c>best, best=c; n=nn; d=dd; inlier=ii; end
end
if best>=3
    Q=P(inlier,:); [~,~,V]=svd(Q-mean(Q,1),0); n=V(:,3).'; n=n/norm(n); d=-dot(n,mean(Q,1)); inlier=abs(P*n.'+d)<0.035;
end
end

function r = residual(q,samples)
R=rotvec_to_R(q(1:3)); t=q(4:6); r=zeros(4*numel(samples),1); j=0;
for k=1:numel(samples)
    j=j+1; r(j:j+2)=0.15*(R*samples(k).rgbNormal.'-samples(k).depthNormal.');
    j=j+3; r(j)=samples(k).rgbPlaneD-dot(samples(k).depthNormal,t)-samples(k).depthPlaneD;
end
end

function R=rotvec_to_R(v)
a=norm(v); if a<1e-12, R=eye(3); return; end
k=v(:)/a; K=[0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0]; R=eye(3)+sin(a)*K+(1-cos(a))*(K*K);
end
function v=rotvec_from_R(R)
a=acos(max(-1,min(1,(trace(R)-1)/2))); if a<1e-12,v=[0 0 0];return;end
v=a/(2*sin(a))*[R(3,2)-R(2,3),R(1,3)-R(3,1),R(2,1)-R(1,2)];
end
function p=percentile(x,q)
x=sort(x(isfinite(x))); if isempty(x),p=nan;return;end
z=1+(numel(x)-1)*q/100; lo=floor(z); hi=ceil(z); if lo==hi,p=x(lo);else,p=x(lo)+(z-lo)*(x(hi)-x(lo));end
end
function s=empty_sample()
s=struct('ok',false,'take','','colorFrame',0,'depthFrame',0,'rgbNormal',zeros(1,3), ...
    'rgbPlaneD',0,'depthNormal',zeros(1,3),'depthPlaneD',0,'depthInliers',0, ...
    'normalErrorDeg',nan,'offsetErrorM',nan,'imagePath','');
end
function write_json(path,value)
fid=fopen(path,'w'); if fid<0,error('无法写入 %s',path);end; c=onCleanup(@()fclose(fid)); fprintf(fid,'%s',jsonencode(value,'PrettyPrint',true));
end
function out=ternary(c,a,b),if c,out=a;else,out=b;end,end
