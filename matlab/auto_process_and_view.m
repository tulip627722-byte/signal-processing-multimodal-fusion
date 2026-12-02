function result = auto_process_and_view(varargin)
%AUTO_PROCESS_AND_VIEW Process new captures, calibrate, and open view_take.
%
%   auto_process_and_view
%   auto_process_and_view('root', 'E:\\leida\\12-2-3')
%   auto_process_and_view('force', true)
%
% The normal path is now one command after a capture session.  compute_all
% automatically recomputes stale takes, runs the LiDAR->radar calibration,
% and writes a timestamped candidate.  view_take recursively selects the
% newest candidate with applicable=true. Failed calibrations are rejected by
% the existing gate and view_take keeps using the last valid candidate.

here = fileparts(mfilename('fullpath'));
addpath(here, '-begin');
ip = inputParser;
ip.addParameter('root', '', @(v) ischar(v) || (isstring(v) && isscalar(v)));
ip.addParameter('force', false, @(v) (islogical(v) || isnumeric(v)) && isscalar(v));
ip.addParameter('count', [], @(v) isempty(v) || (isnumeric(v) && isscalar(v) && v > 0));
ip.parse(varargin{:});
p = ip.Results;

opts = struct('autoCalibrate', true, 'force', logical(p.force));
if ~isempty(p.root), opts.root = char(p.root); end
if isempty(p.count)
    compute_all([], opts);
else
    compute_all(round(p.count), opts);
end

P = paths();
resDir = P.takesDir;
files = dir(fullfile(resDir, '*_res.mat'));
if isempty(files)
    error('auto_process_and_view:NoResults', '没有找到可播放的处理结果：%s', resDir);
end
[~, order] = sort([files.datenum], 'descend');
resFile = fullfile(files(order(1)).folder, files(order(1)).name);
view_take(resFile);
result = struct('resFile', resFile, 'resultsDir', resDir);
end
