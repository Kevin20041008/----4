function [points, gtLines] = generatePointCloud(params)
%GENERATEPOINTCLOUD 生成带噪声和离群点的二维点云
%
% 输出：
%   points  : N×2 点云
%   gtLines : 真实线段结构体，用于可视化参考

noiseSigma = params.noiseSigma;
outlierRatio = params.outlierRatio;
n = params.pointsPerLine;

gtLines = {};

% 4条线段：矩形/走廊环境中常见边界
lineDefs = {
    [0 0; 5 0]
    [5 0; 5 3]
    [5 3; 0 3]
    [0 3; 0 0]
};

points = [];
for i = 1:numel(lineDefs)
    p1 = lineDefs{i}(1,:);
    p2 = lineDefs{i}(2,:);
    t = linspace(0, 1, n)';
    p = p1 + t .* (p2 - p1);
    p = p + noiseSigma * randn(size(p));
    points = [points; p]; %#ok<AGROW>
    gtLines{i}.p = [p1; p2]; %#ok<AGROW>
end

% 添加离群点
numOutlier = round(outlierRatio * size(points,1));
outliers = [5.4 * rand(numOutlier,1)-0.2, 3.4 * rand(numOutlier,1)-0.2];
points = [points; outliers];

% 模拟激光扫描点云：按极角排序，让 Split-and-Merge 更符合扫描场景
center = mean(points,1);
theta = atan2(points(:,2)-center(2), points(:,1)-center(1));
[~, idx] = sort(theta);
points = points(idx,:);
end
