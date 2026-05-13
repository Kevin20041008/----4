function lines = ransacLinesExtract(points, params)
%RANSACLINESEXTRACT RANSAC多直线提取
%
% 输入：
%   points : N×2 点云，可无序
%   params.distThreshold  内点距离阈值
%   params.minInliers     一条直线最少内点数
%   params.maxIter        每条线最大采样次数
%   params.maxLines       最多提取直线数
%
% 输出：
%   lines : 直线段结构体数组

remaining = points;
remainingIdx = (1:size(points,1))';

lines = repmat(emptyLine(), 0, 1);

for lineId = 1:params.maxLines
    if size(remaining,1) < params.minInliers
        break;
    end

    bestInliers = [];
    bestNormal = [];
    bestC = [];

    for iter = 1:params.maxIter
        % 随机取两个不同点
        sampleIdx = randperm(size(remaining,1), 2);
        p1 = remaining(sampleIdx(1),:);
        p2 = remaining(sampleIdx(2),:);

        v = p2 - p1;
        if norm(v) < 1e-10
            continue;
        end
        direction = v / norm(v);
        normal = [-direction(2), direction(1)];
        c = -dot(normal, p1);

        dist = abs(pointLineDistance(remaining, normal, c));
        inliers = find(dist < params.distThreshold);

        if numel(inliers) > numel(bestInliers)
            bestInliers = inliers;
            bestNormal = normal;
            bestC = c;
        end
    end

    if numel(bestInliers) < params.minInliers
        break;
    end

    % 使用全部内点重新拟合，提高精度
    inlierPts = remaining(bestInliers,:);
    line = fitLinePCA(inlierPts);
    line.indices = remainingIdx(bestInliers);
    line.points = inlierPts;

    % 防止短小误检：长度太小则终止
    if line.length < 0.30
        break;
    end

    lines(end+1) = line; %#ok<AGROW>

    % 删除已经解释的内点，继续找下一条直线
    mask = true(size(remaining,1), 1);
    mask(bestInliers) = false;
    remaining = remaining(mask,:);
    remainingIdx = remainingIdx(mask);
end
end

function line = emptyLine()
line = struct('point',[],'direction',[],'normal',[],'c',[], ...
    'p1',[],'p2',[],'endpoints',[],'numPoints',0,'length',0, ...
    'rmse',0,'indices',[],'points',[],'iMin',[],'iMax',[]);
end
